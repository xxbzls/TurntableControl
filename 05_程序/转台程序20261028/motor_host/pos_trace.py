"""位置环 1ms 定位过程捕捉（固件轨迹缓冲 + 探针 SWD 触发/导出）

为什么不用串口轮询：
  采集与控制本来就在 TIM1 的 1ms 中断里完成，**数据时刻本来就是准的**。
  轮询破坏的是**观测密度**——两次问之间发生的事看不见，画出来是混叠的。
  本脚本走固件内的 1ms 轨迹缓冲：数据时刻精确 1ms、无丢帧、无主机抖动，
  比串口流更可信；代价是离线导出、长度固定（3000 点 = 3s）。

固件侧缓冲（motor_ctrl.c，v4）：
  trace_tpos  位置目标 θ*（°）        trace_rpos  轨迹位置 θr（°）
  trace_ang   实际角度 θ（°）         trace_out   输出电压指令（V）
  trace_ipos  位置积分（°/s）         trace_vel   滤波速度（°/s）
  trace_ivel  速度环积分（V）         trace_flags bit0=in_position, bit1=pos_fine
  trace_idx（进度）、trace_busy（1=采集中）、trace_done（完成次数）
  长度 MOTOR_TRACE_N = 3000 点 = 3s

触发：写 s_target_pos / s_target_vel（自动触发）或写 trace_arm_req=1（手动）。

用法：
  python pos_trace.py --psel 90                 # 置 POS+使能 → 目标 90° → 抓一次
  python pos_trace.py --psel 359 --no-setup     # 已在 POS 运行中，只改目标
  python pos_trace.py --arm                     # 不改目标，手动抓当前 3s
  python pos_trace.py --psel 5 --tol 0.05       # 放宽到位判据（细定位没收敛时用）
"""
import argparse
import csv
import os
import re
import struct
import sys
import time

from mklink.device import connect

_HERE = os.path.dirname(os.path.abspath(__file__))
_APP = os.path.abspath(os.path.join(_HERE, "..", ".."))
DEFAULT_MAP = os.path.join(_APP, "MDK-ARM", "H743_testApp", "H743_testApp.map")
DEFAULT_AXF = os.path.join(_APP, "MDK-ARM", "H743_testApp", "H743_testApp.axf")

_MAP_PAT = re.compile(r"^\s+(\w+)\s+(0x[0-9A-Fa-f]{8})\s+Data\s+(\d+)\s+(\S+)")

WANT = ["s_mode", "s_enabled", "s_en_pending", "s_safe_lock",
        "s_sample_age_ms", "s_fault_code",
        "s_ramp_pos", "s_ramp_vel", "s_i_vel", "s_target_pos", "s_angle_deg",
        "trace_tpos", "trace_rpos", "trace_ang", "trace_out",
        "trace_ipos", "trace_vel", "trace_ivel", "trace_flags",
        "trace_idx", "trace_busy", "trace_done", "trace_arm_req"]

TRACE_N = 3000          # 与固件 MOTOR_TRACE_N 一致；脚本会以 trace_idx 实际值收尾
CHUNK = 2048            # SWD 分块读取字节数


def parse_map_vars(map_path, names):
    addrs = {}
    with open(map_path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = _MAP_PAT.match(line)
            if m and m.group(1) in names:
                addrs.setdefault(m.group(1), (int(m.group(2), 16), int(m.group(3))))
    missing = [n for n in names if n not in addrs]
    if missing:
        raise RuntimeError(f"map 中未找到变量: {missing}（是否已编译 v4 固件？）")
    return addrs


def wrap180(e):
    while e > 180.0:
        e -= 360.0
    while e < -180.0:
        e += 360.0
    return e


def read_chunked(dev, addr, size):
    """分块 SWD 读取（大缓冲一次读太长易超时/失败）。"""
    out = bytearray()
    off = 0
    while off < size:
        n = min(CHUNK, size - off)
        out += dev.read_memory(addr + off, n)
        off += n
    return bytes(out)


def read_floats(dev, addr, size, n):
    raw = read_chunked(dev, addr, size)
    return list(struct.unpack_from("<%df" % n, raw, 0))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--psel", type=float, default=None,
                    help="设置位置目标（°），会触发一次采集")
    ap.add_argument("--arm", action="store_true",
                    help="不改目标，手动触发一次采集")
    ap.add_argument("--no-setup", action="store_true",
                    help="跳过 STOP→POS+使能 置态")
    ap.add_argument("--out", default="pos_trace.csv")
    ap.add_argument("--port", default="COM21")
    ap.add_argument("--map", default=DEFAULT_MAP)
    ap.add_argument("--axf", default=DEFAULT_AXF)
    ap.add_argument("--tol", type=float, default=0.01,
                    help="到位判据（°，与固件 MOTOR_POS_SETTLE_TOL 一致）")
    ap.add_argument("--wait", type=float, default=5.0,
                    help="等待采集完成的超时（s）")
    ap.add_argument("--keep-enabled", action="store_true",
                    help="采集后不恢复 STOP（默认会自动回 STOP 并撤销使能）")
    args = ap.parse_args()

    a = parse_map_vars(args.map, WANT)
    addr = {k: v[0] for k, v in a.items()}
    print("[*] 变量地址:", {k: hex(v) for k, v in sorted(addr.items(),
                                                      key=lambda x: x[1])})

    dev = connect(port=args.port, axf=args.axf)

    def rd_f(name):
        return struct.unpack("<f", dev.read_memory(addr[name], 4))[0]

    def rd_u8(name):
        return dev.read_memory(addr[name], 1)[0]

    def rd_u16(name):
        return struct.unpack("<H", dev.read_memory(addr[name], 2))[0]

    def rd_u32(name):
        return struct.unpack("<I", dev.read_memory(addr[name], 4))[0]

    try:
        # ---------------- 置态（可选） ----------------
        mode = rd_u8("s_mode")
        en = rd_u8("s_enabled")
        safe = rd_u8("s_safe_lock")
        ang = rd_f("s_angle_deg")
        print(f"[*] 状态: mode={mode} en={en} safe={safe} ang={ang:.4f}")
        if safe:
            print("[FAIL] SAFE 锁定中，先 $set,ENABLE,1 清故障")
            return 1
        if not args.no_setup and (mode != 3 or en != 1):
            if mode != 0:
                print("[FAIL] 非 POS 且非 STOP，需人工处理")
                return 1
            ok = False
            for attempt in range(1, 4):
                print(f"[*] SWD 置态 (第{attempt}次): STOP -> POS + 使能时序")
                dev.write_memory(addr["s_ramp_pos"], struct.pack("<f", ang))
                dev.write_memory(addr["s_ramp_vel"], struct.pack("<f", 0.0))
                dev.write_memory(addr["s_i_vel"], struct.pack("<f", 0.0))
                # 顺序：先写使能倒计时、再写模式。
                # 若安全监测在此期间把模式拉回 STOP（它会顺手清 en_pending），
                # 反序写法会丢掉 en_pending 导致永远使能不上；正序则可重试修复。
                dev.write_memory(addr["s_en_pending"], bytes([2]))
                dev.write_memory(addr["s_mode"], bytes([3]))
                for _ in range(20):
                    time.sleep(0.02)
                    m, e = rd_u8("s_mode"), rd_u8("s_enabled")
                    if m == 3 and e == 1:
                        ok = True
                        break
                if ok:
                    break
                print(f"    [诊断] mode={m} en={e} age={rd_u16('s_sample_age_ms')} "
                      f"safe={rd_u8('s_safe_lock')} fault={rd_u8('s_fault_code')}")
                if rd_u8("s_safe_lock") != 0:
                    print("[FAIL] SAFE 锁定，停止置态（需先 $set,ENABLE,1 清故障）")
                    return 1
            if not ok:
                print("[FAIL] 置态失败（已重试 3 次）")
                return 1
            print("[*] 置态成功（POS + 使能）")

        # ---------------- 等上一次采集结束（若有） ----------------
        t_wait = time.perf_counter()
        while rd_u8("trace_busy") != 0 and time.perf_counter() - t_wait < 6.0:
            time.sleep(0.05)

        # ---------------- 触发采集 ----------------
        # 顺序很重要：**先写目标、靠自动触发**，这样第 0 点就是目标变更的时刻；
        # 若先 arm 再写目标，arm 会把已开始的采集重置，丢掉开头几毫秒。
        done_before = rd_u32("trace_done")
        if args.psel is not None:
            tgt = wrap180(args.psel) % 360.0
            print(f"[*] 写目标 s_target_pos = {tgt:.4f}°（自动触发采集）")
            dev.write_memory(addr["s_target_pos"], struct.pack("<f", tgt))
        # 目标未变化等情况下不会自动触发，补一次手动 arm
        time.sleep(0.02)
        if rd_u32("trace_done") == done_before and rd_u8("trace_busy") == 0:
            print("[*] 未自动触发，改用手动 arm")
            dev.write_memory(addr["trace_arm_req"], bytes([1]))
        t_arm = time.perf_counter()

        # ---------------- 等待采满 ----------------
        while time.perf_counter() - t_arm < args.wait:
            if rd_u32("trace_done") != done_before and rd_u8("trace_busy") == 0:
                break
            time.sleep(0.02)
        else:
            print(f"[FAIL] 等待采集超时（busy={rd_u8('trace_busy')} "
                  f"idx={rd_u16('trace_idx')} done={rd_u32('trace_done')}）")
            return 1

        idx = rd_u16("trace_idx")
        n = min(idx, TRACE_N)
        if n < 10:
            print(f"[FAIL] 仅采到 {n} 点")
            return 1
        dt_dump = time.perf_counter() - t_arm
        print(f"[*] 采集完成: {n} 点（1ms 间隔，{n / 1000.0:.2f}s），"
              f"从触发到导出耗时 {dt_dump:.2f}s")

        # ---------------- 导出 ----------------
        tpos = read_floats(dev, addr["trace_tpos"], 4 * n, n)
        rpos = read_floats(dev, addr["trace_rpos"], 4 * n, n)
        angv = read_floats(dev, addr["trace_ang"], 4 * n, n)
        outv = read_floats(dev, addr["trace_out"], 4 * n, n)
        ipos = read_floats(dev, addr["trace_ipos"], 4 * n, n)
        velv = read_floats(dev, addr["trace_vel"], 4 * n, n)
        ivel = read_floats(dev, addr["trace_ivel"], 4 * n, n)
        flags = read_chunked(dev, addr["trace_flags"], n)
    finally:
        # 安全收尾：目标跟随当前角度、输出0V、退STOP、撤销使能。
        # （置 s_mode=0 后 ISR 每拍写 0V；置 s_enabled=0 后不会自行再使能）
        if not args.keep_enabled:
            try:
                ang_now = struct.unpack("<f", dev.read_memory(addr["s_angle_deg"], 4))[0]
                dev.write_memory(addr["s_target_pos"], struct.pack("<f", ang_now))
                dev.write_memory(addr["s_ramp_pos"], struct.pack("<f", ang_now))
                dev.write_memory(addr["s_ramp_vel"], struct.pack("<f", 0.0))
                dev.write_memory(addr["s_i_vel"], struct.pack("<f", 0.0))
                dev.write_memory(addr["s_mode"], bytes([0]))
                dev.write_memory(addr["s_enabled"], bytes([0]))
                print(f"[*] 已恢复 STOP（目标跟随 {ang_now:.4f}°，输出0V，已撤销使能）")
            except Exception as e:
                print(f"[WARN] 恢复 STOP 失败，请人工确认（{e}）")
        try:
            dev.close()
        except Exception:
            pass

    # ---------------- 分析 ----------------
    errs = [wrap180(tpos[i] - angv[i]) for i in range(n)]
    fine_ms = next((i for i in range(n) if flags[i] & 0x02), -1)
    inpos_ms = next((i for i in range(n) if flags[i] & 0x01), -1)

    # 到位时间：最后一次 |err| >= tol 之后的第一点
    last_bad = -1
    for i in range(n):
        if abs(errs[i]) >= args.tol:
            last_bad = i
    settle_ms = last_bad + 1 if last_bad + 1 < n else -1

    tail = errs[max(0, n - 200):n]
    final_mean = sum(tail) / len(tail)
    final_max = max(abs(e) for e in tail)
    max_err = max(errs)
    min_err = min(errs)
    # 过冲：与主运动方向相反一侧的最大偏离
    direction = 1.0 if (errs[0] >= 0.0) else -1.0
    overshoot = (max(0.0, -min_err) if direction > 0 else max(0.0, max_err))
    peak_vel = max(abs(v) for v in velv)

    print()
    print(f"  细定位切入        : {fine_ms} ms" if fine_ms >= 0
          else "  细定位切入        : 未进入（检查 s_pos_fine / 配置）")
    print(f"  到位(|e|<{args.tol:g}°) : {settle_ms} ms" if settle_ms >= 0
          else f"  到位(|e|<{args.tol:g}°) : 未达标（细定位未收敛或需调参）")
    print(f"  in_position 标志   : {inpos_ms} ms")
    print(f"  过冲               : {overshoot:.4f}°")
    print(f"  峰值速度           : {peak_vel:.1f} °/s")
    print(f"  末段400ms静差      : mean={final_mean:+.5f}°  max|e|={final_max:.5f}°")
    print(f"  误差极值           : max={max_err:+.5f}°  min={min_err:+.5f}°")
    print(f"  末端位置积分(维持) : {ipos[n - 1]:+.4f} °/s")
    print(f"  末端速度环积分     : {ivel[n - 1]:+.5f} V")

    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["i_ms", "tgt", "rpos", "ang", "err", "out_v",
                    "i_pos", "vel", "i_vel", "fine", "in_pos"])
        for i in range(n):
            w.writerow([i, f"{tpos[i]:.5f}", f"{rpos[i]:.5f}", f"{angv[i]:.5f}",
                        f"{errs[i]:+.6f}", f"{outv[i]:.5f}", f"{ipos[i]:+.5f}",
                        f"{velv[i]:.4f}", f"{ivel[i]:+.5f}",
                        (flags[i] >> 1) & 1, flags[i] & 1])
    print(f"\n[OK] {n} 点 -> {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
