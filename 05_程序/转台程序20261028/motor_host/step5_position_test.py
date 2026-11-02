"""步骤5自动位置测试：探针SWD置态/发位置目标/采集/分析（全自动）

与 step4_dynamic_test.py 同框架；变量地址从 map 文件自动解析
（固件重编译后无需改脚本）。序列覆盖计划验收工况：
  90° → 5°（短行程） → 359°（长行程跨零） → 180° → 5° → 90°（重复定位）
每个目标：等待到位 → 记录静差（wrap180(target-actual)）与到位时间。
"""
import csv
import re
import struct
import sys
import time

from mklink.device import connect

MAP = r"MDK-ARM\H743_testApp\H743_testApp.map"
AXF = r"MDK-ARM\H743_testApp\H743_testApp.axf"
WANT = ["s_mode", "s_enabled", "s_safe_lock", "s_i_vel", "s_out_v",
        "s_ramp_pos", "s_target_pos", "s_ramp_vel", "s_in_pos",
        "s_angle_deg", "s_vel_filt_dps", "s_sample_age_ms",
        "s_en_pending"]


def parse_map_vars(map_path, names):
    addrs = {}
    pat = re.compile(r"^\s+(\w+)\s+(0x[0-9A-Fa-f]{8})\s+Data\s+(\d+)\s+(\S+)$")
    for line in open(map_path, encoding="utf-8", errors="ignore"):
        m = pat.match(line)
        if m and m.group(1) in names and m.group(4) + ".o" in line or \
           (m and m.group(1) in names):
            name, addr = m.group(1), int(m.group(2), 16)
            addrs.setdefault(name, addr)
    missing = [n for n in names if n not in addrs]
    if missing:
        raise RuntimeError(f"map中未找到变量: {missing}")
    return addrs


def main():
    addrs = parse_map_vars(MAP, WANT)
    print("[*] 变量地址:", {k: hex(v) for k, v in sorted(addrs.items(), key=lambda x: x[1])})
    lo, hi = min(addrs.values()), max(addrs.values()) + 4
    base = lo & ~3
    size = ((hi - base + 3) & ~3) + 4
    off = {n: addrs[n] - base for n in addrs}

    dev = connect(port="COM21", axf=AXF)
    rows = []

    def snap(t):
        # 电机运动时功率级噪声可能造成SWD瞬时访问失败：短读/异常重试。
        last_err = None
        for _ in range(4):
            try:
                d = dev.read_memory(base, size)
                if len(d) >= size:
                    break
                last_err = f"短读 {len(d)}/{size}"
            except Exception as e:
                last_err = str(e)
            time.sleep(0.005)
        else:
            print(f"    [WARN] SWD读取重试失败，跳过本帧: {last_err}")
            return None
        rec = {
            "t_ms": (time.perf_counter() - t0) * 1000.0,
            "mode": d[off["s_mode"]], "enabled": d[off["s_enabled"]],
            "safe": d[off["s_safe_lock"]],
            "out_v": struct.unpack_from("<f", d, off["s_out_v"])[0],
            "ramp_pos": struct.unpack_from("<f", d, off["s_ramp_pos"])[0],
            "target_pos": struct.unpack_from("<f", d, off["s_target_pos"])[0],
            "ramp_vel": struct.unpack_from("<f", d, off["s_ramp_vel"])[0],
            "angle": struct.unpack_from("<f", d, off["s_angle_deg"])[0],
            "vel": struct.unpack_from("<f", d, off["s_vel_filt_dps"])[0],
            "in_pos": d[off["s_in_pos"]],
            "age": struct.unpack_from("<H", d, off["s_sample_age_ms"])[0],
        }
        rows.append(rec)
        return rec

    def wrap180(e):
        while e > 180.0:
            e -= 360.0
        while e < -180.0:
            e += 360.0
        return e

    def set_target_pos(deg):
        dev.write_memory(addrs["s_target_pos"], struct.pack("<f", wrap180(deg) % 360.0))

    try:
        t0 = time.perf_counter()
        st = snap(t0)
        print(f"[*] 状态: mode={st['mode']} en={st['enabled']} safe={st['safe']} "
              f"ang={st['angle']:.3f} vel={st['vel']:.3f}")
        if st["safe"]:
            print("[FAIL] SAFE锁定中")
            return 1
        if st["mode"] != 3 or st["enabled"] != 1:
            if st["mode"] != 0 or abs(st["vel"]) > 5.0:
                print("[FAIL] 非POS/使能且非STOP静止，需人工检查")
                return 1
            print("[*] SWD置态: STOP -> POS + 使能时序")
            dev.write_memory(addrs["s_ramp_pos"],
                             struct.pack("<f", st["angle"]))
            dev.write_memory(addrs["s_ramp_vel"],
                             struct.pack("<f", st["vel"]))
            dev.write_memory(addrs["s_i_vel"], struct.pack("<f", st["out_v"]))
            dev.write_memory(addrs["s_mode"], bytes([3]))
            dev.write_memory(addrs["s_en_pending"], bytes([2]))
            time.sleep(0.05)
            st = snap(t0)
            if st["mode"] != 3 or st["enabled"] != 1:
                print(f"[FAIL] 置态失败 mode={st['mode']} en={st['enabled']}")
                return 1
            print("[*] 置态成功（POS+使能）")

        # ---------------- 位置序列 ----------------
        seq = [(90.0, 4.0), (5.0, 4.0), (359.0, 6.0), (180.0, 5.0),
               (5.0, 5.0), (90.0, 3.0), (90.0, 3.0), (90.0, 3.0),
               (90.0, 3.0), (90.0, 3.0), (90.0, 3.0)]
        results = []
        for tgt, dur in seq:
            set_target_pos(tgt)
            t_wr = time.perf_counter() - t0
            print(f"[*] t={t_wr * 1000:8.1f}ms  PSEL -> {tgt}")
            end_rel = (time.perf_counter() - t0) + dur
            settle = None
            while (time.perf_counter() - t0) < end_rel:
                r = snap(t0)
                if r is None:
                    continue
                err = wrap180(r["target_pos"] - r["angle"])
                if settle is None and abs(err) < 0.01 and abs(r["vel"]) < 1.0 \
                        and (time.perf_counter() - t0) * 1000.0 - t_wr * 1000.0 > 50.0:
                    settle = (time.perf_counter() - t0) * 1000.0 - t_wr * 1000.0
            # 稳态静差：最后1s均值
            tail = [r for r in rows if r["t_ms"] > (end_rel - 1.0) * 1000.0]
            errs = [wrap180(r["target_pos"] - r["angle"]) for r in tail]
            mean_err = sum(errs) / len(errs)
            results.append({
                "target": tgt, "settle_ms": settle,
                "mean_err": mean_err,
                "max_err": max(abs(e) for e in errs),
                "final": errs[-1],
            })
            print(f"    到位(±0.01°): {settle if settle else -1:.0f}ms  "
                  f"稳态静差 mean={mean_err:+.4f}°  max={max(abs(e) for e in errs):.4f}°")

        # 重复定位统计（对90°目标）
        reps = [r["final"] for r in results if r["target"] == 90.0]
        if len(reps) >= 2:
            mean = sum(reps) / len(reps)
            var = sum((e - mean) ** 2 for e in reps) / (len(reps) - 1)
            print(f"\n[重复定位] {len(reps)}次@90°: mean={mean:+.4f}° "
                  f"max|dev|={max(abs(e - mean) for e in reps):.4f}° "
                  f"σ={(var) ** 0.5:.4f}°")
    finally:
        try:
            dev.write_memory(addrs["s_target_pos"], struct.pack("<f", 0.0))
            dev.close()
        except Exception:
            pass

    with open("step5_position.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", "mode", "enabled", "safe", "out_v", "ramp_pos",
                    "target_pos", "ramp_vel", "angle", "vel", "in_pos", "age"])
        for r in rows:
            w.writerow([f"{r['t_ms']:.1f}", r["mode"], r["enabled"], r["safe"],
                        f"{r['out_v']:.5f}", f"{r['ramp_pos']:.4f}",
                        f"{r['target_pos']:.4f}", f"{r['ramp_vel']:.2f}",
                        f"{r['angle']:.5f}", f"{r['vel']:.4f}", r["in_pos"],
                        r["age"]])
    print(f"[OK] 采集 {len(rows)} 帧 -> step5_position.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
