"""死区电压自动标定：OPEN模式电压爬梯，找起动电压与低速V→ω曲线

探针SWD：置OPEN态 → 逐档写 s_open_v → 每档读稳态vel_filt。
输出：起动电压V_dead（首个|vel|>5°/s的档位）、低速V→ω表。
"""
import re
import struct
import sys
import time

from mklink.device import connect

MAP = r"MDK-ARM\H743_testApp\H743_testApp.map"
WANT = ["s_mode", "s_enabled", "s_en_pending", "s_open_v",
        "s_ramp_vel", "s_vel_filt_dps", "s_sample_age_ms", "s_vel_first"]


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


def main():
    addrs = parse_addrs(MAP, WANT)
    dev = connect(port="COM21", axf=r"MDK-ARM\H743_testApp\H743_testApp.axf")

    def rd(name):
        a = addrs[name]
        if name in ("s_mode", "s_enabled", "s_en_pending"):
            return dev.read_memory(a, 1)[0]
        return struct.unpack("<f", dev.read_memory(a, 4))[0]

    def wr(name, val):
        dev.write_memory(addrs[name],
                         bytes([val]) if name in ("s_mode", "s_enabled",
                                                  "s_en_pending")
                         else struct.pack("<f", val))

    # 前置：STOP 静止 → OPEN（未使能也行：OPEN未使能输出0V。
    # 标定需要真实电压输出，因此置OPEN后走使能时序：先保证open_v=0）
    mode, en = rd("s_mode"), rd("s_enabled")
    vel = rd("s_vel_filt_dps")
    print(f"[*] 状态: mode={mode} en={en} vel={vel:.3f}")
    if abs(vel) > 5.0:
        print("[FAIL] 电机未静止")
        return 1
    if mode != 1:                          # 1=OPEN
        wr("s_open_v", 0.0)
        wr("s_mode", 1)                    # OPEN（从STOP进入）
        time.sleep(0.05)
        mode = rd("s_mode")
        if mode != 1:
            print(f"[FAIL] 进入OPEN失败 mode={mode}")
            return 1
        print("[*] 已进入OPEN（未使能）")
    if en != 1:
        wr("s_open_v", 0.0)                # 使能时序要求输出为0
        time.sleep(0.01)
        wr("s_en_pending", 2)              # 触发使能时序（0V→2拍→PC10）
        time.sleep(0.1)
        en = rd("s_enabled")
        if en != 1:
            print(f"[FAIL] 使能失败 en={en}")
            return 1
        print("[*] 已使能（输出0V）")

    # 电压爬梯标定
    steps = [0.00, 0.02, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15,
             0.20, 0.30, 0.50, -0.02, -0.04, -0.06, -0.08, -0.10,
             -0.12, -0.15, -0.20, -0.30, -0.50]
    print("\n  V(V)   vel_filt(°/s)   状态")
    v_dead_p = v_dead_n = None
    for v in steps:
        wr("s_open_v", v)
        time.sleep(0.8)                    # 稳定
        samples = [rd("s_vel_filt_dps") for _ in range(8)]
        mean = sum(samples) / len(samples)
        moving = abs(mean) > 5.0
        tag = ""
        if moving and v > 0 and v_dead_p is None:
            v_dead_p = v
            tag = "  <-- 正向起动"
        if moving and v < 0 and v_dead_n is None:
            v_dead_n = v
            tag = "  <-- 反向起动"
        print(f"  {v:+.2f}   {mean:+9.2f}      {'运动' if moving else '静止'}{tag}")

    wr("s_open_v", 0.0)
    print(f"\n[结论] 正向起动电压≈{v_dead_p}V  反向起动电压≈{v_dead_n}V")
    print("[提示] 建议摩擦补偿电压 V_comp 取起动电压的 1.2~1.5 倍")
    dev.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
