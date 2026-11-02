"""通讯协议常量与命令构造（与固件 H743_testApp 的 CONSOLE/STREAM 定义对齐）

与 qt_motor_host/src/protocol.h 一一对应。

命令：NMEA风格ASCII文本，'\\n'结尾；串口 RS422_1（USART1）921600-8-N-1。
  $set,MODE,STOP|OPEN|VEL|POS   $set,ENABLE,1   $set,ESTOP
  $set,VSEL,<dps>  $set,PSEL,<deg>  $set,PIDV,<kp>,<ki>  $set,PIDP,<kp>,<ki>,<kd>
  $set,PVMAX,<dps>  $set,PACC,<dps2>  $set,PDEC,<dps2>  $set,PJERK,<dps3>
  $get,STATUS / $get,FAULT / $get,STATS / $get,POSSTAT / $get,PMOTION
  应答：OK / ERR,<码>,<原因> / STA,... 文本行

遥测帧（VOFA+ JustFloat兼容）：N×float32小端 + 帧尾 0x00 0x00 0x80 0x7F，1kHz。
当前默认对齐 H743_baseApp STREAM（44字节10通道）。
"""

MAX_CHANNELS = 16
DEFAULT_CHANNELS = 10
DEFAULT_BAUD = 921600

# JustFloat帧尾字节序列（小端 0x7F800000）
FRAME_TAIL = b"\x00\x00\x80\x7f"

# 遥测通道显示名（下标=通道号；与固件帧定义对齐后在此修改）
CHANNEL_NAMES = [
    "编码器CH0°", "编码器CH1°", "编码器CH2°", "帧计数",
    "DIN", "目标速度°/s", "实际速度°/s", "输出电压V",
    "位置目标°", "CH2错误计数", "ch10", "ch11",
    "ch12", "ch13", "ch14", "ch15",
]

# 曲线颜色（16通道循环，与 Qt 版 QColor 取值一致）
CHANNEL_COLORS = [
    "#e41a1c", "#377eb8", "#4daf4a", "#984ea3",
    "#ff7f00", "#a65628", "#f781bf", "#009688",
    "#9e9e9e", "#5e35b1", "#795548", "#3f51b5",
    "#00796b", "#827717", "#d81b60", "#455a64",
]


def channel_name(ch: int) -> str:
    return CHANNEL_NAMES[ch % MAX_CHANNELS]


def channel_color(ch: int) -> str:
    return CHANNEL_COLORS[ch % 16]


def num(value: float, prec: int = 2) -> str:
    """数值统一 C locale（小数点'.'），固件 sscanf %f 直接解析。"""
    return f"{value:.{prec}f}"


# ---- 命令构造（全部以 '\n' 结尾） ----
def cmd_mode(mode: str) -> str:
    return f"$set,MODE,{mode}\n"


def cmd_enable() -> str:
    return "$set,ENABLE,1\n"


def cmd_estop() -> str:
    return "$set,ESTOP\n"


def cmd_get_status() -> str:
    return "$get,STATUS\n"


def cmd_target_vel(dps: float) -> str:
    return f"$set,VSEL,{num(dps, 2)}\n"


def cmd_target_pos(deg: float) -> str:
    return f"$set,PSEL,{num(deg, 3)}\n"


# 位置模式规划参数（0.001~2000 °/s；加/减速度 0.001~100000 °/s²；加加速度 0.001~1e7 °/s³）
def cmd_pos_vel_max(dps: float) -> str:
    return f"$set,PVMAX,{num(dps, 3)}\n"


def cmd_pos_acc(dps2: float) -> str:
    return f"$set,PACC,{num(dps2, 3)}\n"


def cmd_pos_dec(dps2: float) -> str:
    return f"$set,PDEC,{num(dps2, 3)}\n"


def cmd_pos_jerk(dps3: float) -> str:
    return f"$set,PJERK,{num(dps3, 3)}\n"


def cmd_pid_vel(kp: float, ki: float) -> str:
    return f"$set,PIDV,{num(kp, 4)},{num(ki, 4)}\n"


def cmd_pid_pos(kp: float, ki: float, kd: float) -> str:
    return f"$set,PIDP,{num(kp, 4)},{num(ki, 4)},{num(kd, 4)}\n"


def cmd_raw(text: str) -> str:
    t = text.strip()
    return t if t.endswith("\n") else t + "\n"
