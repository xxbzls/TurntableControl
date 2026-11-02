# 电机调试上位机（motor_host，Python 版）

配套固件 `H743_testApp` / `H743_baseApp` 电机闭环调试。本版本按
`../qt_motor_host` 的 Qt 版对齐主要功能（旧的 STATUS 轮询界面已被替换；
稳态统计功能已按要求从 Python 版移除）：

- 1kHz **VOFA+ JustFloat** 遥测流解析（N×float32 小端 + 帧尾 `00 00 80 7F`），
  与 ASCII 应答（`OK` / `ERR` / `STA` / `[ENC]`）自动分流；
- 16 通道曲线：通道勾选框即图例、时间窗 2~3600 s、自动 XY / 手动缩放、
  暂停 / 清除、长窗 min/max 包络降采样（1kHz 尖峰不丢）；
- 测试命令：MODE(STOP/OPEN/VEL/POS)、ENABLE、**ESTOP**、VSEL、PSEL、
  位置规划 PVMAX/PACC/PDEC/PJERK、PIDV/PIDP、原始命令、常用查询；
- 自动命令：VSEL/PSEL × 递增递减（三角往复）/ 正弦，发送频率 1~100 Hz；
- 收发日志（暂停 / 清空），状态栏实时帧率 / 帧数 / 丢帧 / 失同步 / 文本行。

## 环境与启动

```bash
pip install -r requirements.txt     # PySide6 / pyqtgraph / pyserial / numpy
python motor_host.py                # 或双击 start.bat
```

Python ≥ 3.9，Windows/Linux 均可。

## 使用流程

1. 选端口 → 波特率默认 921600 → **打开串口**；
2. 曲线上方点 **流开**（`$set,STREAM,1`）开始接收 1kHz 遥测；
3. 定位流程：`POS` → `使能 ENABLE` → 设目标位置 `PSEL` 并发送；
   调速流程：`VEL` → `使能 ENABLE` → 设目标速度 `VSEL` 并发送；
4. 曲线：默认勾选"自动XY"跟随时间窗；滚轮缩放/拖动平移会自动取消跟随，
   重新勾选恢复；通道勾选框文字颜色即曲线颜色，未选为灰色（5 个/行）；
5. 急停按钮 / 关闭窗口都会发 `$set,ESTOP`。

## 界面与线程

```
串口线程 SerialWorker：readyRead → 混流解析(JustFloat帧+文本行) → 20ms 批量
UI 线程 MainWindow：批量入 numpy 定长缓存 → 30Hz 定时器抽样重绘
```

- 解析全部在串口线程完成，1kHz 数据不进 UI 线程；绘图每通道每次最多约
  3000 个包络点，长窗自动降刷新率，短窗保持 30Hz；
- 缓存保留 **1 小时**（1kHz×3600s/通道，float32 约 29MB/通道，10 通道≈288MB）；
  所有通道始终缓存，勾选框只控制显示、不影响采集。

## 协议对齐（与 Qt 版一致）

- **STREAM（默认 10 通道 44 字节）**：ch0~ch2 三路编码器角度°、ch3 帧计数
  （斜率应恒为 1000/s，跳变=丢帧）、ch4 DIN、ch5 闭环目标速度、ch6 闭环实际
  速度、ch7 闭环输出电压、ch8 位置目标、ch9 CH2 错误帧计数；
  通道名在 `protocol.py` 的 `CHANNEL_NAMES` 中修改。
- 每条命令固定损失约 1 帧流数据（固件时隙化应答），丢帧计数上涨属预期。
- `[ENC]` 周期性文本行已过滤，不刷日志。

## 与 Qt 版的差异

- 绘图使用 pyqtgraph（Qt 版为 QCustomPlot）：**拖动平移 / 滚轮缩放**；
  Qt 版是"左键框选放大、右键拖动平移"，交互方式略有不同，功能等价；
- **稳态统计已移除**（工具栏不再有统计窗口/开始统计/复制），其余命令、
  曲线、自动命令功能与 Qt 版一致；
- 未内置 CSV 录制（Qt 版亦无）。原 STATUS 轮询 CSV 功能随旧界面移除；
  需要离线数据可用 `pos_trace.py` / `step4b_response_test.py` 等脚本。

## 目录

```
motor_host.py        主窗口：面板 / 曲线 / 日志 / 自动命令
serial_worker.py     串口线程：JustFloat + 文本混流解析、20ms 批量上报
protocol.py          命令构造 / 通道名 / 通道色 / 帧尾常量
requirements.txt     运行依赖
start.bat            Windows 启动脚本
```

其余 `pos_trace.py`、`step*.py`、`ram_capture.py`、`friction_calib.py` 等为
SWD 离线采集/标定脚本，与本上位机并行使用，未改动。
