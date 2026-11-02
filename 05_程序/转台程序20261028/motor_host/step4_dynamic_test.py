"""步骤4动态验证：探针单连接自动闭环测试（采集+SWD阶跃+分析）

原理：MKLink探针单CDC口上，同一连接内交替执行
  - cmd.read_ram 读motor_ctrl内部变量（~21Hz）
  - cmd.flush_memory 写 s_target_vel 制造速度阶跃（SWD直写，绕过UART命令通道）
前置条件（脚本自检，不满足则退出）：mode=VEL(2)、enabled=1、静止。

序列：基线1.5s → +500(4s) → -500(4s) → 0(2.5s)；加速度限幅临时改为
1000°/s²放大时间轴（21Hz采样下斜坡段≈10帧），结束后恢复5000。

地址来自 H743_testApp.map（与板上固件同版本编译；固件重编译后需核对）。
"""
import csv
import struct
import sys
import time

from mklink.device import connect

AXF = r"MDK-ARM\H743_testApp\H743_testApp.axf"
BASE = 0x24013E10
SIZE = 0x80
A_EN, A_MODE = 0x24013E19, 0x24013E26
A_IVEL, A_OUTV = 0x24013E1C, 0x24013E2C
A_ACC = 0x24013E3C
A_RAMP, A_TARGET, A_VELF, A_VELR = 0x24013E5C, 0x24013E74, 0x24013E7C, 0x24013E8C
A_EN_PENDING, A_OPEN_V = 0x24013E18, 0x24013E28


def f32(data, off):
    return struct.unpack_from("<f", data, off)[0]


def main():
    dev = connect(port="COM21", axf=AXF)
    rows = []

    def snap(t):
        d = dev.read_memory(BASE, SIZE)
        rec = {
            "t_ms": (time.perf_counter() - t0) * 1000.0,
            "enabled": d[A_EN - BASE], "mode": d[A_MODE - BASE],
            "i_vel": f32(d, A_IVEL - BASE), "out_v": f32(d, A_OUTV - BASE),
            "ramp": f32(d, A_RAMP - BASE), "target": f32(d, A_TARGET - BASE),
            "vel": f32(d, A_VELF - BASE), "vel_raw": f32(d, A_VELR - BASE),
        }
        rows.append(rec)
        return rec

    try:
        t0 = time.perf_counter()
        st = snap(t0)
        print(f"[*] 状态自检: mode={st['mode']} enabled={st['enabled']} "
              f"vel={st['vel']:.3f} target={st['target']:.1f}")
        if st["mode"] != 2 or st["enabled"] != 1:
            # SWD自动状态准备：按SetMode(VEL)的无扰逻辑写状态机变量
            # （斜坡=当前速度、积分=当前输出、mode=VEL、触发使能时序2拍）。
            # 仅允许从STOP且静止进入（vel≈0时与命令路径完全等效）。
            if st["mode"] != 0 or abs(st["vel"]) > 5.0:
                print("[FAIL] 状态既非VEL+使能也非STOP静止，需人工检查")
                return 1
            print("[*] SWD自动置态: STOP/静止 -> VEL + 使能时序")
            dev.write_memory(A_RAMP, struct.pack("<f", st["vel"]))
            dev.write_memory(A_IVEL, struct.pack("<f", st["out_v"]))
            dev.write_memory(A_MODE, bytes([2]))
            dev.write_memory(A_EN_PENDING, bytes([2]))
            time.sleep(0.05)
            st = snap(t0)
            if st["mode"] != 2 or st["enabled"] != 1:
                print(f"[FAIL] 自动置态失败: mode={st['mode']} enabled={st['enabled']}")
                return 1
            print(f"[*] 置态成功: mode={st['mode']} enabled={st['enabled']}")
        # 加速度限幅临时降为1000°/s²（放大时间轴，21Hz采样可分辨斜坡/超调）
        acc0 = f32(dev.read_memory(A_ACC, 4), 0)
        dev.write_memory(A_ACC, struct.pack("<f", 1000.0))
        print(f"[*] acc_limit {acc0:.0f} -> 1000 °/s²（测试后恢复）")

        def step(v, dur):
            dev.write_memory(A_TARGET, struct.pack("<f", v))
            t_wr = time.perf_counter()
            print(f"[*] t={((t_wr - t0) * 1000):8.1f}ms  target -> {v:+d}")
            end = time.perf_counter() + dur
            while time.perf_counter() < end:
                snap(t0)

        step(0, 1.5)      # 基线
        step(500, 4.0)    # 正向阶跃（斜坡500ms+稳态）
        step(-500, 4.0)   # 反向阶跃
        step(0, 2.5)      # 回零
    finally:
        try:
            dev.write_memory(A_TARGET, struct.pack("<f", 0.0))
            dev.write_memory(A_ACC, struct.pack("<f", 5000.0))
            dev.close()
        except Exception:
            pass

    with open("step4_dynamic.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_ms", "enabled", "mode", "i_vel", "out_v",
                    "ramp", "target", "vel", "vel_raw"])
        for r in rows:
            w.writerow([f"{r['t_ms']:.1f}", r["enabled"], r["mode"],
                        f"{r['i_vel']:.5f}", f"{r['out_v']:.5f}",
                        f"{r['ramp']:.2f}", f"{r['target']:.1f}",
                        f"{r['vel']:.4f}", f"{r['vel_raw']:.4f}"])
    print(f"[OK] 采集 {len(rows)} 帧 -> step4_dynamic.csv")

    # ---------------- 自动分析 ----------------
    print("\n===== 阶跃响应分析 =====")
    # 按 target 写入时刻分段（脚本内已知）：段=(起始索引, target值)
    marks = []
    last_t = None
    for i, r in enumerate(rows):
        if r["target"] != last_t:
            marks.append((i, r["target"]))
            last_t = r["target"]
    for k, (i0, tgt) in enumerate(marks):
        i1 = marks[k + 1][0] if k + 1 < len(marks) else len(rows)
        seg = rows[i0:i1]
        if len(seg) < 5:
            continue
        if abs(tgt) < 1e-6:
            tail = seg[-max(1, len(seg) // 4):]
            vals = [r["vel"] for r in tail]
            print(f"[段{k}] target=0（{len(seg)}帧）：回零稳态 "
                  f"mean={sum(vals) / len(vals):+.3f}  "
                  f"peak={max(abs(v) for v in (min(vals), max(vals))):.3f}")
            continue
        sign = 1.0 if tgt > 0 else -1.0
        band = abs(tgt) * 0.02
        t_wr = seg[0]["t_ms"]
        t_settle = None
        for r in seg:
            if abs(r["vel"] - tgt) <= band:
                t_settle = r["t_ms"] - t_wr
                break
        tail = seg[-max(1, len(seg) // 4):]
        vss = [r["vel"] for r in tail]
        mean = sum(vss) / len(vss)
        overshoot = max(0.0, max((r["vel"] - tgt) * sign for r in seg))
        print(f"[段{k}] target={tgt:+.0f}（{len(seg)}帧）")
        print(f"    进入±2%带时间: {t_settle if t_settle is not None else float('nan'):.0f} ms")
        print(f"    超调: {overshoot:.1f} °/s ({overshoot / abs(tgt) * 100:.1f}%)  "
              f"验收<10% -> {'PASS' if overshoot / abs(tgt) < 0.10 else 'FAIL'}")
        print(f"    稳态: mean={mean:.1f}  err={abs(mean - tgt) / abs(tgt) * 100:.2f}% "
              f"(验收<1% -> {'PASS' if abs(mean - tgt) / abs(tgt) < 0.01 else 'FAIL'})  "
              f"波动峰峰={max(vss) - min(vss):.1f} °/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
