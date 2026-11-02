"""RAM变量高速采集（阶跃响应动态验证用）

通过 MKLink 探针（SWD）以数百Hz连续读取下位机 motor_ctrl 内部变量，
输出 CSV。用于步骤4 速度环阶跃响应的超调/振荡/稳态精测（不依赖
固件STREAM模式，也不占用目标串口——用户可同时在上位机发命令）。

用法：
  python ram_capture.py --duration 10 --out cap1.csv

变量地址从 H743_testApp.map **自动解析**（固件重编译后无需改脚本）。
采集变量：
  s_enabled(u8) s_mode(u8) s_i_vel(f32) s_out_v(f32) s_ramp_vel(f32)
  s_target_vel(f32) s_vel_filt_dps(f32) s_vel_raw_dps(f32)
  s_sample_age_ms(u16) s_angle_deg(f32)

⚠ 关键看 vel_raw（未滤波的1ms差分速度）与 age：
  - vel_raw 平滑、angle 平滑、age恒0  → 跳变来自被控对象/控制器；
  - vel_raw 单点尖峰                   → 测速/读取链路问题（窗口撕裂、漏帧等）；
  - age>0                              → 当拍没有新样本（FPGA发布/主控节拍失配）。
"""
import argparse
import csv
import os
import re
import struct
import sys
import time

from mklink.flash import MKLinkFlash
from mklink.memory_access import parse_read_ram_response

_HERE = os.path.dirname(os.path.abspath(__file__))
_APP = os.path.abspath(os.path.join(_HERE, "..", ".."))
DEFAULT_MAP = os.path.join(_APP, "MDK-ARM", "H743_testApp", "H743_testApp.map")

# 变量名 -> 类型；类型仅用于解析校验与打印
VARS = [
    ("s_enabled", "u8"),
    ("s_mode", "u8"),
    ("s_angle_deg", "f32"),
    ("s_i_vel", "f32"),
    ("s_out_v", "f32"),
    ("s_ramp_vel", "f32"),
    ("s_target_vel", "f32"),
    ("s_vel_filt_dps", "f32"),
    ("s_vel_raw_dps", "f32"),
    ("s_sample_age_ms", "u16"),
]

_MAP_PAT = re.compile(r"^\s+(\w+)\s+(0x[0-9A-Fa-f]{8})\s+Data\s+(\d+)\s+(\S+)")


def parse_map_vars(map_path, names):
    """从 Keil .map 的 Data 段解析变量地址。"""
    addrs = {}
    with open(map_path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            m = _MAP_PAT.match(line)
            if m and m.group(1) in names:
                addrs.setdefault(m.group(1), int(m.group(2), 16))
    missing = [n for n in names if n not in addrs]
    if missing:
        raise RuntimeError(f"map 中未找到变量: {missing}（是否已重新编译？）")
    return addrs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--out", default="ram_capture.csv")
    ap.add_argument("--port", default="COM21")
    ap.add_argument("--map", default=DEFAULT_MAP, help="Keil .map 路径")
    args = ap.parse_args()

    addrs = parse_map_vars(args.map, [n for n, _ in VARS])
    print("[*] 变量地址:", {k: hex(v) for k, v in
                          sorted(addrs.items(), key=lambda x: x[1])})

    # 用实际变量跨度确定一次读的块（最小/最大地址对齐到4字节）
    names = list(addrs.keys())
    lo = min(addrs.values())
    hi = max(addrs.values()) + 4
    base = lo & ~3
    size = ((hi - base + 3) & ~3) + 4
    off = {n: addrs[n] - base for n in names}

    flash = MKLinkFlash.connect(args.port)
    print(f"[*] 已连接 {args.port}，读块 0x{base:08X}({size}B)，"
          f"开始采集 {args.duration}s ...")
    rows = []
    t0 = time.perf_counter()
    last_report = t0
    n = 0
    try:
        while time.perf_counter() - t0 < args.duration:
            now = time.perf_counter() - t0
            raw = flash._bridge.send_command(
                f"cmd.read_ram(0x{base:08X}, {size})", timeout=5.0)
            data = parse_read_ram_response(raw)
            if len(data) < size:
                continue
            rows.append([
                f"{now * 1000:.2f}",                       # t_ms
                data[off["s_enabled"]], data[off["s_mode"]],  # enabled, mode
                struct.unpack_from("<H", data, off["s_sample_age_ms"])[0],
                f"{struct.unpack_from('<f', data, off['s_angle_deg'])[0]:.4f}",
                f"{struct.unpack_from('<f', data, off['s_i_vel'])[0]:.5f}",
                f"{struct.unpack_from('<f', data, off['s_out_v'])[0]:.5f}",
                f"{struct.unpack_from('<f', data, off['s_ramp_vel'])[0]:.3f}",
                f"{struct.unpack_from('<f', data, off['s_target_vel'])[0]:.3f}",
                f"{struct.unpack_from('<f', data, off['s_vel_filt_dps'])[0]:.4f}",
                f"{struct.unpack_from('<f', data, off['s_vel_raw_dps'])[0]:.4f}",
            ])
            n += 1
            if time.perf_counter() - last_report >= 1.0:
                print(f"    t={now:6.2f}s  frames={n}  "
                      f"rate={n / (now):.0f}Hz")
                last_report = time.perf_counter()
    finally:
        flash.close()

    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", "enabled", "mode", "age_ms", "angle_deg", "i_vel",
                    "out_v", "ramp_vel", "target_vel", "vel_filt", "vel_raw"])
        w.writerows(rows)
    print(f"[OK] 采集完成: {n} 帧 -> {args.out} "
          f"(平均 {n / args.duration:.0f}Hz)")


if __name__ == "__main__":
    main()
