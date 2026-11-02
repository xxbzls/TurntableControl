"""步骤6安全策略实机测试（RS422_1控制台，COM口默认COM13@921600）

覆盖（无需物理故障注入的部分）：
  T1 上电状态：STOP/无SAFE/age=0/bits=0/FAULT=NONE
  T2 VEL运行基线：进模式+使能+VSEL100，bits=EN|VEL
  T3 ESTOP：立即SAFE（flt=1, en=0, out=0V），往返检测时间打印
  T4 SAFE锁定中命令拒绝：MODE/VSEL/PSEL全ERR,3
  T5 $get,FAULT 详情
  T6 恢复路径：ENABLE→STOP→再进VEL→使能→运行（全流程）
  T7 干净收尾：VSEL 0→MODE STOP→最终STA核对

用法：python step6_console_test.py [COM口]
"""
import re
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM13"
BAUD = 921600

g_pass = g_fail = 0


def check(desc, cond, detail=""):
    global g_pass, g_fail
    tag = "PASS" if cond else "FAIL"
    if cond:
        g_pass += 1
    else:
        g_fail += 1
    print(f"  [{tag}] {desc}" + (f"  ({detail})" if detail and not cond else ""))


class Console:
    def __init__(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.15)
        self.ser.reset_input_buffer()

    def cmd(self, c, wait=0.02):
        self.ser.write(c.encode() + b"\n")
        self.ser.flush()
        time.sleep(wait)
        return self.ser.read(512).decode(errors="replace").strip()

    def sta(self):
        m = {}
        line = ""
        for _ in range(3):
            r = self.cmd("$get,STATUS")
            for ln in r.splitlines():
                if ln.startswith("STA,"):
                    line = ln
                    break
            if line:
                break
        for kv in line[len("STA,"):].split(","):
            if "=" in kv:
                k, v = kv.split("=", 1)
                m[k] = v
        m["_raw"] = line
        return m


def flt_name(code):
    return {0: "NONE", 1: "ESTOP", 2: "AGE", 3: "SEQ_STALL",
            4: "ENC_QUALITY", 5: "ENC_BURST", 6: "FPGA"}.get(code, "?")


def main():
    c = Console(PORT)
    print(f"===== 步骤6安全策略实机测试 @ {PORT} =====\n")

    # ---- T1 上电状态 ----
    print("[T1] 上电状态（复位后默认STOP+0V+无故障）")
    st = c.sta()
    print(f"  {st['_raw']}")
    check("mode=STOP", st.get("mode") == "STOP")
    check("safe=0", st.get("safe") == "0")
    check("en=0", st.get("en") == "0")
    check("out=0.000V", st.get("out") == "0.000V")
    check("flt=0", st.get("flt") == "0")
    check("age=0（编码器在线）", st.get("age") == "0")
    check("bits=0x0000", st.get("bits") == "0x0000", st.get("bits", ""))
    f = c.cmd("$get,FAULT")
    check("FAULT=NONE", "code=0(NONE)" in f, f)

    # ---- T2 VEL运行基线 ----
    print("\n[T2] VEL运行基线：进模式+使能+100°/s")
    print("  $set,MODE,VEL ->", c.cmd("$set,MODE,VEL"))
    print("  $set,ENABLE,1 ->", c.cmd("$set,ENABLE,1"))
    time.sleep(0.1)
    print("  $set,VSEL,100 ->", c.cmd("$set,VSEL,100"))
    time.sleep(2.0)
    st = c.sta()
    print(f"  {st['_raw']}")
    check("en=1", st.get("en") == "1")
    check("mode=VEL", st.get("mode") == "VEL")
    check("bits含EN|VEL(0x0009)", st.get("bits") == "0x0009", st.get("bits", ""))
    v = float(st.get("vel", "0"))
    check("速度≈100°/s", abs(v - 100.0) < 5.0, st.get("vel", ""))
    check("运行中无SAFE", st.get("safe") == "0")

    # ---- T3 ESTOP ----
    print("\n[T3] ESTOP：立即SAFE")
    t0 = time.perf_counter()
    c.ser.write(b"$set,ESTOP\n"); c.ser.flush()
    # 快速轮询直至safe=1
    t_safe = None
    while time.perf_counter() - t0 < 0.5:
        st = c.sta()
        if st.get("safe") == "1":
            t_safe = (time.perf_counter() - t0) * 1000.0
            break
    print(f"  ESTOP->SAFE检出延时（含串口轮询）: {t_safe:.1f} ms" if t_safe else "  未检出SAFE!")
    check("ESTOP后SAFE", t_safe is not None)
    check("en=0（PC10拉低）", st.get("en") == "0")
    check("out=0.000V", st.get("out") == "0.000V")
    check("flt=1(ESTOP)", st.get("flt") == "1")
    check("bits=0x0002(SAFE)", st.get("bits") == "0x0002", st.get("bits", ""))

    # ---- T4 SAFE锁定中命令拒绝 ----
    print("\n[T4] SAFE锁定中命令拒绝")
    r = c.cmd("$set,MODE,VEL")
    check("MODE,VEL被拒ERR,3", "ERR,3" in r, r)
    r = c.cmd("$set,VSEL,50")
    check("VSEL被拒ERR,3", "ERR,3" in r, r)
    r = c.cmd("$set,PSEL,90")
    check("PSEL被拒ERR,3", "ERR,3" in r, r)
    r = c.cmd("$set,MODE,OPEN")
    check("MODE,OPEN被拒ERR,3", "ERR,3" in r, r)

    # ---- T5 FAULT详情 ----
    print("\n[T5] $get,FAULT 详情")
    f = c.cmd("$get,FAULT")
    print(f"  {f}")
    check("code=1(ESTOP)", "code=1(ESTOP)" in f, f)

    # ---- T6 恢复全流程 ----
    print("\n[T6] 恢复路径：ENABLE->STOP->再进VEL->使能->运行")
    r = c.cmd("$set,ENABLE,1")
    check("恢复OK", r.startswith("OK"), r)
    st = c.sta()
    check("恢复后STOP", st.get("mode") == "STOP")
    check("safe解除", st.get("safe") == "0")
    check("flt清零", st.get("flt") == "0")
    print("  $set,MODE,VEL ->", c.cmd("$set,MODE,VEL"))
    print("  $set,ENABLE,1 ->", c.cmd("$set,ENABLE,1"))
    print("  $set,VSEL,100 ->", c.cmd("$set,VSEL,100"))
    time.sleep(1.5)
    st = c.sta()
    print(f"  {st['_raw']}")
    check("再次使能运行", st.get("en") == "1" and st.get("mode") == "VEL")
    v = float(st.get("vel", "0"))
    check("速度再次≈100°/s", abs(v - 100.0) < 5.0, st.get("vel", ""))

    # ---- T7 干净收尾 ----
    print("\n[T7] 收尾：VSEL 0 -> MODE STOP")
    c.cmd("$set,VSEL,0")
    time.sleep(0.5)
    print("  $set,MODE,STOP ->", c.cmd("$set,MODE,STOP"))
    time.sleep(0.2)
    st = c.sta()
    print(f"  {st['_raw']}")
    check("最终STOP", st.get("mode") == "STOP" and st.get("en") == "0")

    c.ser.close()
    print(f"\n===== 结果: {g_pass} 通过, {g_fail} 失败 =====")
    return 0 if g_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
