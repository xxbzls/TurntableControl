"""步骤4动态精测：1ms阶跃响应（固件快照+探针读取）

固件自动触发机制：s_target_vel 变化 → 快照Armed → 1ms×500点缓存
{滤波速度, 斜坡指令, 输出电压}。本脚本：
  1. SWD置态 VEL+使能（从STOP静止）
  2. 依次写目标 +500 / -500 / +100 / +1000（每次触发一轮快照）
  3. 读取快照数组，分析：ramp到达时间 / vel进入±2%带时间 / 超调 /
     时间常数τ(63%) / 稳态均值
输出：摘要 + step4b_response.csv（全帧数据）
"""
import csv
import re
import struct
import sys
import time

from mklink.device import connect

MAP = r"MDK-ARM\H743_testApp\H743_testApp.map"
AXF = r"MDK-ARM\H743_testApp\H743_testApp.axf"
WANT = ["s_mode", "s_enabled", "s_en_pending", "s_i_vel", "s_out_v",
        "s_ramp_vel", "s_target_vel", "s_vel_filt_dps", "s_sample_age_ms",
        "s_acc_limit_alias", "snap_vel", "snap_ramp", "snap_out",
        "snap_idx", "snap_active", "snap_tgt"]


def parse_addrs(map_path, names):
    addrs = {}
    pat = re.compile(r"^\s+(\w+)\s+(0x[0-9A-Fa-f]{8})\s+Data\s+(\d+)\s+(\S+)$")
    for line in open(map_path, encoding="utf-8", errors="ignore"):
        m = pat.match(line)
        if m and m.group(1) in names:
            addrs.setdefault(m.group(1), int(m.group(2), 16))
    missing = [n for n in names if n not in addrs]
    if missing:
        raise RuntimeError(f"map未找到: {missing}")
    return addrs


def f32(data, off):
    return struct.unpack_from("<f", data, off)[0]


def main():
    # acc_limit 符号在 map 中的真名（.bss.s_param 内部子段可能无名）——
    # 退而求其次：acc_limit 不单独读，通过快照的ramp通道即可观察。
    names = [n for n in WANT if n != "s_acc_limit_alias"]
    addrs = parse_addrs(MAP, names)
    a_target = addrs["s_target_vel"]
    a_vel = addrs["snap_vel"]
    a_ramp = addrs["snap_ramp"]
    a_out = addrs["snap_out"]
    a_idx = addrs["snap_idx"]
    a_act = addrs["snap_active"]
    print("[*] 地址:", {k: hex(v) for k, v in sorted(addrs.items(), key=lambda x: x[1])})

    dev = connect(port="COM21", axf=AXF)

    def rd32(addr):
        return struct.unpack("<f", dev.read_memory(addr, 4))[0]

    def snap_state():
        return dev.read_memory(a_idx, 1)[0], dev.read_memory(a_act, 1)[0]

    # ---------- SWD置态 VEL+使能（STOP静止前提） ----------
    mode = dev.read_memory(addrs["s_mode"], 1)[0]
    en = dev.read_memory(addrs["s_enabled"], 1)[0]
    vel = f32(dev.read_memory(addrs["s_vel_filt_dps"], 4), 0)
    age = struct.unpack("<H", dev.read_memory(addrs["s_sample_age_ms"], 2))[0]
    print(f"[*] 状态: mode={mode} en={en} vel={vel:.3f} age={age}")
    if mode != 2 or en != 1:
        if mode != 0 or abs(vel) > 5.0:
            print("[FAIL] 非STOP静止，需人工检查")
            return 1
        dev.write_memory(addrs["s_ramp_vel"], struct.pack("<f", vel))
        dev.write_memory(addrs["s_i_vel"], struct.pack("<f", 0.0))
        dev.write_memory(addrs["s_out_v"], struct.pack("<f", 0.0))
        dev.write_memory(addrs["s_mode"], bytes([2]))
        dev.write_memory(addrs["s_en_pending"], bytes([2]))
        time.sleep(0.1)
        mode = dev.read_memory(addrs["s_mode"], 1)[0]
        en = dev.read_memory(addrs["s_enabled"], 1)[0]
        if mode != 2 or en != 1:
            print(f"[FAIL] 置态失败 mode={mode} en={en}")
            return 1
        print("[*] 置态成功 VEL+使能")

    # ---------- 阶跃序列 ----------
    all_rows = []
    summary = []
    for tgt in (500.0, -500.0, 100.0, 1000.0, 50.0, 20.0, 10.0):
        dev.write_memory(a_target, struct.pack("<f", tgt))
        time.sleep(0.75)                       # 快照500ms采样完成
        idx = struct.unpack("<H", dev.read_memory(a_idx, 2))[0]
        n = min(idx, 500)
        vel_b = dev.read_memory(a_vel, n * 4)
        ramp_b = dev.read_memory(a_ramp, n * 4)
        out_b = dev.read_memory(a_out, n * 4)
        frames = []
        for i in range(n):
            frames.append({
                "i": i,
                "vel": struct.unpack_from("<f", vel_b, i * 4)[0],
                "ramp": struct.unpack_from("<f", ramp_b, i * 4)[0],
                "out": struct.unpack_from("<f", out_b, i * 4)[0],
            })
        for r in frames:
            all_rows.append({"tgt": tgt, **r})
        print(f"[*] 目标 {tgt:+.0f}: 快照 {n} 帧")

        # 动态分析（快照0~500ms）
        sign = 1.0 if tgt > 0 else -1.0
        band = abs(tgt) * 0.02
        t_ramp = t_settle = t_tau = None
        tau_level = tgt * 0.632
        for fr in frames:
            if t_ramp is None and abs(fr["ramp"] - tgt) <= abs(tgt) * 0.01:
                t_ramp = fr["i"]
            if t_settle is None and abs(fr["vel"] - tgt) <= band:
                t_settle = fr["i"]
            if t_tau is None and abs(tgt) > 1 and \
               (fr["vel"] - tau_level) * sign >= 0:
                t_tau = fr["i"]
        over = max(0.0, max((fr["vel"] - tgt) * sign for fr in frames[:200]))

        # 真稳态：额外等待收敛后采样（驱动器调软后收敛需秒级）
        time.sleep(2.5)
        svs = []
        for _ in range(30):
            svs.append(f32(dev.read_memory(addrs["s_vel_filt_dps"], 4), 0))
            time.sleep(0.01)
        mean = sum(svs) / len(svs)
        ripple = max(svs) - min(svs)
        err = abs(mean - tgt) / abs(tgt) * 100
        print(f"    动态: ramp到位 {t_ramp} ms | 进±2%带 {t_settle} ms | "
              f"τ63% {t_tau} ms | 0~200ms超调 {over:.1f}°/s")
        print(f"    稳态(2.5s收敛后): mean={mean:.1f}  err={err:.2f}%  "
              f"纹波峰峰={ripple:.1f}°/s")
        summary.append((tgt, t_ramp, t_settle, t_tau, over, mean, ripple))

    dev.write_memory(a_target, struct.pack("<f", 0.0))
    dev.close()

    with open("step4b_response.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["target", "i_ms", "vel", "ramp", "out"])
        for r in all_rows:
            w.writerow([f"{r['tgt']:.0f}", r["i"],
                        f"{r['vel']:.4f}", f"{r['ramp']:.2f}", f"{r['out']:.5f}"])
    print("[OK] 全帧数据 -> step4b_response.csv")

    print("\n===== 响应速度汇总 =====")
    print("目标°/s | ramp到位ms | ±2%带ms | τ63%ms | 超调% | 稳态°/s | 纹波°/s")
    for tgt, tr, ts, tt, over, mean, ripple in summary:
        print(f"{tgt:+7.0f} | {str(tr):>10} | {str(ts):>7} | {str(tt):>6} | "
              f"{over / abs(tgt) * 100:4.1f} | {mean:7.1f} | {ripple:5.1f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
