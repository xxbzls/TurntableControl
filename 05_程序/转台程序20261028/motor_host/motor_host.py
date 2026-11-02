"""电机调试上位机

配套固件 H743_baseApp 电机闭环控制调试：
  - 串口连接（默认 921600-8-N-1），混流解析 VOFA+ JustFloat 1kHz 遥测帧
    与 ASCII 应答（OK / ERR / STA / [ENC]）；
  - 16 通道曲线：通道勾选框即图例，时间窗 2~3600s，自动 XY 跟随 /
    手动缩放，暂停 / 清除，1kHz 全量数据（长窗 min/max 包络降采样）；
  - 测试命令：MODE(STOP/OPEN/VEL/POS)、ENABLE、ESTOP、VSEL、PSEL、
    位置规划 PVMAX/PACC/PDEC/PJERK、PIDV/PIDP、原始命令、常用查询；
  - 自动命令：VSEL/PSEL × 递增递减（三角往复）/ 正弦，1~100Hz；
  - 收发日志（暂停/清空），状态栏实时帧率/帧数/丢帧/失同步/文本行。


依赖：pip install -r requirements.txt（PySide6 / pyqtgraph / pyserial / numpy）
启动：python motor_host.py（或双击 start.bat）
"""
import math
import sys
import time

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTime, QTimer
from PySide6.QtGui import QFont
from PySide6.QtSerialPort import QSerialPortInfo
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDockWidget, QDoubleSpinBox, QFrame,
    QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit, QMainWindow,
    QPlainTextEdit, QPushButton, QScrollArea, QSpinBox, QVBoxLayout, QWidget,
)

import protocol
from protocol import (
    DEFAULT_BAUD, DEFAULT_CHANNELS, MAX_CHANNELS,
    channel_color, channel_name,
)
from serial_worker import SerialWorker


class ChanBuf:
    """单通道定长 numpy 环形缓存（x=相对秒 float32，y=float32）。

    预分配 cap 个点，满后按 1% 余量批量前移，避免每批都做整块拷贝。
    1kHz×3600s = 360 万点/通道 ≈ 28.8MB（10 通道约 288MB，与 Qt 版一致）。
    """

    __slots__ = ("x", "y", "n", "cap")

    def __init__(self, cap: int):
        self.cap = int(cap)
        self.x = None
        self.y = None
        self.n = 0

    def clear(self) -> None:
        self.n = 0

    def append(self, ts: np.ndarray, vals: np.ndarray) -> None:
        m = int(ts.size)
        if m == 0:
            return
        if self.x is None:
            self.x = np.empty(self.cap, dtype=np.float32)
            self.y = np.empty(self.cap, dtype=np.float32)

        if m > self.cap:
            ts = ts[-self.cap:]
            vals = vals[-self.cap:]
            m = int(ts.size)
            self.n = 0
        elif self.n + m > self.cap:
            margin = max(self.cap // 100, m)
            keep = max(0, self.cap - m - margin)
            if self.n > keep:
                if keep > 0:
                    self.x[:keep] = self.x[self.n - keep:self.n].copy()
                    self.y[:keep] = self.y[self.n - keep:self.n].copy()
                self.n = keep

        self.x[self.n:self.n + m] = ts
        self.y[self.n:self.n + m] = vals
        self.n += m

    def window(self, lo: float, hi: float):
        """返回 [lo, hi] 内的 (x, y) 视图；无数据返回 None。"""
        if self.x is None or self.n < 1:
            return None
        xs = self.x[:self.n]
        i0 = int(np.searchsorted(xs, lo, side="left"))
        i1 = int(np.searchsorted(xs, hi, side="right"))
        if i1 <= i0:
            return None
        return xs[i0:i1], self.y[i0:i1]


class MainWindow(QMainWindow):
    KEEP_SECONDS = 3600              # 缓存保留时长（按 1kHz 折算点数）
    MAX_LOG_BLOCKS = 20000           # 日志防膨胀上限
    MAX_PLOT_POINTS = 3000           # 每条曲线每次重绘的包络分桶点数

    def __init__(self):
        super().__init__()
        self.setWindowTitle("电机调试上位机 — H743_testApp（Python 版）")
        self.resize(1560, 920)

        # ---- 数据缓存 ----
        cap = self.KEEP_SECONDS * 1000
        self.chan = [ChanBuf(cap) for _ in range(MAX_CHANNELS)]
        self.total_frames = 0
        self.loss_accum = 0.0
        self.last_frame_cnt = -1
        self.plot_last_t = 0.0
        self.connected = False

        # ---- 自动命令状态 ----
        self.auto_run = False
        self.auto_dir_up = True
        self.auto_value = 0.0
        self.auto_clock = 0.0

        # ---- 串口线程 ----
        self.worker = SerialWorker(self)
        self.worker.opened.connect(self.on_opened)
        self.worker.portClosed.connect(self.on_port_closed)
        self.worker.error.connect(self.on_worker_error)
        self.worker.framesBatch.connect(self.on_frames_batch)
        self.worker.textLine.connect(self.on_text_line)
        self.worker.commandSent.connect(self.on_command_sent)

        self._build_ui()

        # 曲线重绘：30Hz，与串口线程解耦（耗时长自适应降频）
        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self.refresh_plot)
        self.ui_timer.start(33)

        # 自动命令：PreciseTimer（Windows 默认粗粒度定时器抖动 ~15ms）
        self.auto_timer = QTimer(self)
        self.auto_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.auto_timer.timeout.connect(self.on_auto_tick)

        self.refresh_ports()
        self.set_ui_connected(False)
        self.append_log(
            "SYS",
            "就绪。打开串口后按 MODE → ENABLE → PSEL/VSEL 顺序下发；"
            "紧急情况直接点红色急停。")

    # ================================================================ UI

    def _build_ui(self) -> None:
        left = QWidget(self)
        left_lay = QVBoxLayout(left)
        left_lay.setContentsMargins(4, 4, 4, 4)
        left_lay.addWidget(self._build_serial_panel())

        scroll = QScrollArea(left)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setWidget(self._build_command_panel())
        left_lay.addWidget(scroll, 3)
        left_lay.addWidget(self._build_log_panel(), 2)

        dock = QDockWidget("串口 / 命令 / 日志", self)
        dock.setWidget(left)
        dock.setFeatures(QDockWidget.DockWidgetFeature.NoDockWidgetFeatures)
        dock.setFixedWidth(400)
        self.addDockWidget(Qt.DockWidgetArea.LeftDockWidgetArea, dock)

        self.setCentralWidget(self._build_plot_area())

        self.conn_label = QLabel("未连接", self)
        self.frame_stat_label = QLabel("帧率 -- Hz", self)
        self.statusBar().addWidget(self.conn_label)
        self.statusBar().addPermanentWidget(self.frame_stat_label)

    def _build_serial_panel(self) -> QWidget:
        box = QGroupBox("串口设置", self)
        g = QGridLayout(box)

        self.port_combo = QComboBox(box)
        self.port_combo.setEditable(True)
        refresh_btn = QPushButton("刷新", box)
        refresh_btn.clicked.connect(self.refresh_ports)

        self.baud_combo = QComboBox(box)
        self.baud_combo.addItems(["921600", "460800", "230400", "115200", "9600"])
        self.baud_combo.setCurrentText(str(DEFAULT_BAUD))

        self.ch_spin = QSpinBox(box)
        self.ch_spin.setRange(1, MAX_CHANNELS)
        self.ch_spin.setValue(DEFAULT_CHANNELS)
        self.ch_spin.setToolTip("JustFloat遥测帧通道数（固件步骤7设计52字节=12通道）")
        self.ch_spin.valueChanged.connect(self.on_channel_count_changed)

        self.open_btn = QPushButton("打开串口", box)
        self.open_btn.setCheckable(True)
        self.open_btn.clicked.connect(self.toggle_connection)

        g.addWidget(QLabel("端口", box), 0, 0)
        g.addWidget(self.port_combo, 0, 1)
        g.addWidget(refresh_btn, 0, 2)
        g.addWidget(QLabel("波特率", box), 1, 0)
        g.addWidget(self.baud_combo, 1, 1, 1, 2)
        g.addWidget(QLabel("遥测通道数", box), 2, 0)
        g.addWidget(self.ch_spin, 2, 1, 1, 2)
        g.addWidget(self.open_btn, 3, 0, 1, 3)
        return box

    @staticmethod
    def _dspin(parent, lo: float, hi: float, dec: int, val: float,
               step: float, suffix: str = "", tip: str = "") -> QDoubleSpinBox:
        s = QDoubleSpinBox(parent)
        s.setRange(lo, hi)
        s.setDecimals(dec)
        s.setSingleStep(step)
        s.setValue(val)
        if suffix:
            s.setSuffix(suffix)
        if tip:
            s.setToolTip(tip)
        return s

    def _build_command_panel(self) -> QWidget:
        box = QGroupBox("测试命令", self)
        v = QVBoxLayout(box)
        v.setContentsMargins(6, 6, 6, 6)
        v.setSpacing(6)

        # ---- 模式 ----
        mode_lay = QGridLayout()
        for i, m in enumerate(("STOP", "OPEN", "VEL", "POS")):
            b = QPushButton(m, box)
            b.clicked.connect(lambda _=False, mode=m: self.on_mode(mode))
            mode_lay.addWidget(b, 0, i)
        v.addLayout(mode_lay)

        # ---- 使能 / 急停 ----
        en_lay = QHBoxLayout()
        en_btn = QPushButton("使能 ENABLE", box)
        en_btn.clicked.connect(lambda: self.send_cmd(protocol.cmd_enable()))
        self.estop_btn = QPushButton("急停 ESTOP", box)
        self.estop_btn.setStyleSheet(
            "QPushButton{background:#d32f2f;color:white;font-weight:bold;}"
            "QPushButton:pressed{background:#b71c1c;}")
        self.estop_btn.clicked.connect(self.on_estop)
        en_lay.addWidget(en_btn)
        en_lay.addWidget(self.estop_btn)
        v.addLayout(en_lay)

        # ---- 目标速度 ----
        vel_lay = QGridLayout()
        self.vel_spin = self._dspin(box, -2000.0, 2000.0, 1, 100.0, 10.0, " °/s")
        vel_btn = QPushButton("发送", box)
        vel_btn.clicked.connect(
            lambda: self.send_cmd(protocol.cmd_target_vel(self.vel_spin.value())))
        vel_lay.addWidget(QLabel("目标速度", box), 0, 0)
        vel_lay.addWidget(self.vel_spin, 0, 1)
        vel_lay.addWidget(vel_btn, 0, 2)
        v.addLayout(vel_lay)

        # ---- 目标位置 ----
        pos_lay = QGridLayout()
        self.pos_spin = self._dspin(box, 0.0, 359.999, 3, 90.0, 5.0, " °")
        pos_btn = QPushButton("发送", box)
        pos_btn.clicked.connect(
            lambda: self.send_cmd(protocol.cmd_target_pos(self.pos_spin.value())))
        pos_lay.addWidget(QLabel("目标位置", box), 0, 0)
        pos_lay.addWidget(self.pos_spin, 0, 1)
        pos_lay.addWidget(pos_btn, 0, 2)
        v.addLayout(pos_lay)

        # ---- 位置规划参数 ----
        prof_lay = QGridLayout()
        self.pvmax_spin = self._dspin(
            box, 0.001, 2000.0, 3, 50.0, 10.0, " °/s",
            "$set,PVMAX,<dps> 位置模式最大运行速度（0.001~2000 °/s）")
        self.pacc_spin = self._dspin(
            box, 0.001, 100000.0, 3, 100.0, 100.0, " °/s²",
            "$set,PACC,<dps2> 位置模式加速度（0.001~100000 °/s²）")
        self.pdec_spin = self._dspin(
            box, 0.001, 100000.0, 3, 200.0, 100.0, " °/s²",
            "$set,PDEC,<dps2> 位置模式减速度（0.001~100000 °/s²）")
        self.pjerk_spin = self._dspin(
            box, 0.001, 10000000.0, 3, 1000.0, 1000.0, " °/s³",
            "$set,PJERK,<dps3> 位置模式加加速度（0.001~10000000 °/s³）")
        for row, (label, spin, cmd) in enumerate((
                ("最大速度", self.pvmax_spin, protocol.cmd_pos_vel_max),
                ("加速度", self.pacc_spin, protocol.cmd_pos_acc),
                ("减速度", self.pdec_spin, protocol.cmd_pos_dec),
                ("加加速度", self.pjerk_spin, protocol.cmd_pos_jerk))):
            btn = QPushButton(label, box)
            btn.clicked.connect(
                lambda _=False, s=spin, c=cmd: self.send_cmd(c(s.value())))
            prof_lay.addWidget(QLabel(label, box), row, 0)
            prof_lay.addWidget(spin, row, 1)
            prof_lay.addWidget(btn, row, 2)
        v.addLayout(prof_lay)

        # ---- PID ----
        pid_lay = QGridLayout()
        self.kp_vel_spin = self._dspin(box, 0.0, 10.0, 4, 0.0010, 0.0005)
        self.ki_vel_spin = self._dspin(box, 0.0, 100.0, 4, 0.0200, 0.005)
        self.kp_pos_spin = self._dspin(box, 0.0, 1000.0, 3, 5.000, 0.010)
        self.ki_pos_spin = self._dspin(box, 0.0, 1000.0, 3, 0.000, 0.100)
        self.kd_pos_spin = self._dspin(box, 0.0, 1000.0, 3, 15.000, 0.001)
        pidv_btn = QPushButton("PIDV", box)
        pidv_btn.clicked.connect(lambda: self.send_cmd(
            protocol.cmd_pid_vel(self.kp_vel_spin.value(),
                                 self.ki_vel_spin.value())))
        pidp_btn = QPushButton("PIDP", box)
        pidp_btn.clicked.connect(lambda: self.send_cmd(
            protocol.cmd_pid_pos(self.kp_pos_spin.value(),
                                 self.ki_pos_spin.value(),
                                 self.kd_pos_spin.value())))
        pid_lay.addWidget(QLabel("速度环Kp/Ki", box), 0, 0)
        pid_lay.addWidget(self.kp_vel_spin, 0, 1)
        pid_lay.addWidget(self.ki_vel_spin, 0, 2)
        pid_lay.addWidget(pidv_btn, 0, 3)
        pid_lay.addWidget(QLabel("位置环Kp/Ki/Kd", box), 1, 0)
        pid_lay.addWidget(self.kp_pos_spin, 1, 1)
        pid_lay.addWidget(self.ki_pos_spin, 1, 2)
        pid_lay.addWidget(self.kd_pos_spin, 1, 3)
        pid_lay.addWidget(pidp_btn, 1, 4)
        v.addLayout(pid_lay)

        v.addWidget(self._build_auto_box(box))
        v.addLayout(self._build_raw_row(box))
        v.addLayout(self._build_quick_row(box))

        self.cmd_panel = box
        return box

    def _build_auto_box(self, parent) -> QWidget:
        """自动命令（连续变化测试）。"""
        auto_box = QGroupBox("自动命令（连续变化测试）", parent)
        ag = QGridLayout(auto_box)

        ag.addWidget(QLabel("类型", auto_box), 0, 0)
        self.auto_type_combo = QComboBox(auto_box)
        self.auto_type_combo.addItem("速度 VSEL")
        self.auto_type_combo.addItem("位置 PSEL")
        self.auto_type_combo.setToolTip("速度：$set,VSEL / 位置：$set,PSEL")
        ag.addWidget(self.auto_type_combo, 0, 1)

        ag.addWidget(QLabel("模式", auto_box), 0, 2)
        self.auto_mode_combo = QComboBox(auto_box)
        self.auto_mode_combo.addItem("递增递减")
        self.auto_mode_combo.addItem("正弦")
        self.auto_mode_combo.setToolTip("递增递减＝三角往复；正弦按绝对时基算相位")
        ag.addWidget(self.auto_mode_combo, 0, 3)

        ag.addWidget(QLabel("频率", auto_box), 0, 4)
        self.auto_freq_spin = self._dspin(
            auto_box, 1.0, 100.0, 1, 10.0, 1.0, " Hz",
            "每秒发送命令条数（1~100Hz）。每条命令固定损失1帧流数据")
        ag.addWidget(self.auto_freq_spin, 0, 5)

        # 递增递减参数行
        self.auto_ramp_row = QWidget(auto_box)
        rg = QGridLayout(self.auto_ramp_row)
        rg.setContentsMargins(0, 0, 0, 0)
        self.auto_start_spin = self._dspin(
            self.auto_ramp_row, -2000.0, 2000.0, 3, 0.0, 5.0,
            tip="启动时的初值，之后按步进递增/递减")
        self.auto_step_spin = self._dspin(
            self.auto_ramp_row, 0.001, 1000.0, 3, 5.0, 1.0,
            tip="每拍增减量；等效斜率=发送频率×步进量")
        self.auto_min_spin = self._dspin(
            self.auto_ramp_row, -2000.0, 2000.0, 3, -200.0, 10.0,
            tip="递减到下限自动反向（三角往复）")
        self.auto_max_spin = self._dspin(
            self.auto_ramp_row, -2000.0, 2000.0, 3, 200.0, 10.0,
            tip="递增到上限自动反向（三角往复）")
        rg.addWidget(QLabel("起始值", self.auto_ramp_row), 0, 0)
        rg.addWidget(self.auto_start_spin, 0, 1)
        rg.addWidget(QLabel("步进量", self.auto_ramp_row), 0, 2)
        rg.addWidget(self.auto_step_spin, 0, 3)
        rg.addWidget(QLabel("下限", self.auto_ramp_row), 1, 0)
        rg.addWidget(self.auto_min_spin, 1, 1)
        rg.addWidget(QLabel("上限", self.auto_ramp_row), 1, 2)
        rg.addWidget(self.auto_max_spin, 1, 3)
        ag.addWidget(self.auto_ramp_row, 1, 0, 1, 6)

        # 正弦参数行
        self.auto_sine_row = QWidget(auto_box)
        sg = QGridLayout(self.auto_sine_row)
        sg.setContentsMargins(0, 0, 0, 0)
        self.auto_center_spin = self._dspin(
            self.auto_sine_row, -2000.0, 2000.0, 3, 0.0, 10.0,
            tip="正弦中心（位置模式建议180°）")
        self.auto_amp_spin = self._dspin(
            self.auto_sine_row, 0.0, 2000.0, 3, 100.0, 10.0,
            tip="正弦幅度（峰值），须>0")
        self.auto_period_spin = self._dspin(
            self.auto_sine_row, 0.1, 600.0, 2, 10.0, 1.0, " s",
            tip="正弦周期；位置模式建议发送频率≥10×正弦频率")
        sg.addWidget(QLabel("中心值", self.auto_sine_row), 0, 0)
        sg.addWidget(self.auto_center_spin, 0, 1)
        sg.addWidget(QLabel("幅度", self.auto_sine_row), 0, 2)
        sg.addWidget(self.auto_amp_spin, 0, 3)
        sg.addWidget(QLabel("周期", self.auto_sine_row), 0, 4)
        sg.addWidget(self.auto_period_spin, 0, 5)
        ag.addWidget(self.auto_sine_row, 2, 0, 1, 6)

        self.auto_btn = QPushButton("启动自动发送", auto_box)
        self.auto_btn.setStyleSheet(
            "QPushButton{background:#2e7d32;color:white;font-weight:bold;}"
            "QPushButton:pressed{background:#1b5e20;}")
        self.auto_btn.clicked.connect(self.on_auto_toggle)
        ag.addWidget(self.auto_btn, 3, 0, 1, 6)

        self.auto_type_combo.currentIndexChanged.connect(self.auto_apply_type_preset)
        self.auto_mode_combo.currentIndexChanged.connect(self.on_auto_mode_changed)
        self.auto_locked_widgets = [
            self.auto_type_combo, self.auto_mode_combo, self.auto_freq_spin,
            self.auto_start_spin, self.auto_step_spin, self.auto_min_spin,
            self.auto_max_spin, self.auto_center_spin, self.auto_amp_spin,
            self.auto_period_spin,
        ]
        self.auto_apply_type_preset()
        self.auto_ramp_row.setVisible(True)
        self.auto_sine_row.setVisible(False)
        return auto_box

    def _build_raw_row(self, parent) -> QHBoxLayout:
        row = QHBoxLayout()
        self.raw_edit = QLineEdit(parent)
        self.raw_edit.setPlaceholderText("$get,STATUS（回车发送）")
        self.raw_edit.returnPressed.connect(self.send_raw)
        raw_btn = QPushButton("发送", parent)
        raw_btn.clicked.connect(self.send_raw)
        row.addWidget(self.raw_edit, 1)
        row.addWidget(raw_btn)
        return row

    def _build_quick_row(self, parent) -> QGridLayout:
        quick_lay = QGridLayout()
        quick = (
            ("流开", "$set,STREAM,1"),
            ("流关", "$set,STREAM,0"),
            ("STATUS", "$get,STATUS"),
            ("POSSTAT", "$get,POSSTAT"),
            ("STATS", "$get,STATS"),
            ("PMOTION", "$get,PMOTION"),
        )
        for i, (caption, cmd) in enumerate(quick):
            b = QPushButton(caption, parent)
            b.setToolTip(cmd)
            b.clicked.connect(lambda _=False, c=cmd: self.send_cmd(c + "\n"))
            quick_lay.addWidget(b, i // 3, i % 3)
        return quick_lay

    def _build_log_panel(self) -> QWidget:
        panel = QWidget(self)
        v = QVBoxLayout(panel)
        v.setContentsMargins(0, 0, 0, 0)
        tools = QHBoxLayout()
        self.log_pause = QCheckBox("暂停日志", panel)
        self.log = QPlainTextEdit(panel)
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(0)        # 手动防膨胀
        self.log.setFont(QFont("Consolas", 9))
        clear_btn = QPushButton("清空", panel)
        clear_btn.clicked.connect(self.log.clear)
        tools.addWidget(self.log_pause)
        tools.addStretch(1)
        tools.addWidget(clear_btn)
        v.addLayout(tools)
        v.addWidget(self.log, 1)
        return panel

    def _build_plot_area(self) -> QWidget:
        area = QWidget(self)
        v = QVBoxLayout(area)

        # ---- 工具行 ----
        tools = QHBoxLayout()
        self.pause_check = QCheckBox("暂停", area)
        self.autoscale_check = QCheckBox("自动XY", area)
        self.autoscale_check.setChecked(True)
        self.autoscale_check.setToolTip(
            "勾选：X轴跟随时间窗、Y轴自适应。\n"
            "滚轮缩放/拖动平移会自动取消勾选（手动模式）；重新勾选恢复跟随。")
        self.autoscale_check.toggled.connect(self.on_autoscale_toggled)
        self.window_combo = QComboBox(area)
        self.window_combo.addItems(
            ["2", "5", "10", "30", "60", "120", "300", "1800", "3600"])
        self.window_combo.setCurrentIndex(1)
        self.window_combo.setToolTip(
            "最长3600s=1小时（缓存保留1小时，约29MB/通道）")
        clear_btn = QPushButton("清除曲线", area)
        clear_btn.clicked.connect(self.clear_curves)
        tools.addWidget(self.pause_check)
        tools.addWidget(self.autoscale_check)
        tools.addWidget(QLabel("时间窗(s)", area))
        tools.addWidget(self.window_combo)
        tools.addWidget(clear_btn)
        tools.addStretch(1)
        v.addLayout(tools)

        # ---- 曲线 ----
        self.plot = pg.PlotWidget(area)
        self.plot.setBackground("w")
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("bottom", "t (s)")
        self.plot.setLabel("left", "value")
        self.plot.setXRange(0.0, 5.0, padding=0)
        self.plot.setYRange(-1.0, 1.0, padding=0)
        self.plot.setMouseEnabled(x=True, y=True)
        self.plot.hideButtons()
        self.plot.getViewBox().sigRangeChangedManually.connect(self.on_manual_range)

        self.curves = []
        for c in range(MAX_CHANNELS):
            curve = pg.PlotDataItem(pen=pg.mkPen(channel_color(c), width=1))
            curve.setClipToView(True)
            curve.setDownsampling(auto=False)
            self.plot.addItem(curve)
            curve.setVisible(c < DEFAULT_CHANNELS)
            self.curves.append(curve)

        # 通道勾选行＝图例（文字颜色=曲线颜色，未选灰色，5个/行）
        ch_grid = QGridLayout()
        ch_grid.setHorizontalSpacing(10)
        ch_grid.setVerticalSpacing(0)
        self.ch_visible = []
        for c in range(MAX_CHANNELS):
            cb = QCheckBox(channel_name(c), area)
            cb.setChecked(c < DEFAULT_CHANNELS)
            cb.setToolTip(f"通道{c}：勾选显示曲线，文字颜色即曲线颜色")
            cb.toggled.connect(
                lambda on, ch=c: self.on_channel_toggled(ch, on))
            self.ch_visible.append(cb)
            color = channel_color(c) if cb.isChecked() else "#969696"
            cb.setStyleSheet(f"QCheckBox{{color:{color};}}")
            ch_grid.addWidget(cb, c // 5, c % 5)
        v.addLayout(ch_grid)

        v.addWidget(self.plot, 1)
        return area

    # ============================================================ 串口连接

    def refresh_ports(self) -> None:
        self.port_combo.clear()
        for info in QSerialPortInfo.availablePorts():
            self.port_combo.addItem(info.portName())

    def toggle_connection(self) -> None:
        if not self.connected:
            port = self.port_combo.currentText().strip()
            if not port:
                self.append_log("SYS", "请先选择串口")
                self.open_btn.setChecked(False)
                return
            self.open_btn.setEnabled(False)
            self.worker.connect_port(port, int(self.baud_combo.currentText()),
                                     self.ch_spin.value())
        else:
            self.worker.close_port()

    def on_opened(self, ok: bool, message: str) -> None:
        self.open_btn.setEnabled(True)
        self.append_log("SYS" if ok else "ERR", message)
        if ok:
            self.clear_curves()                 # 重连时间轴回零，曲线重计
            self.worker.set_channel_count(self.ch_spin.value())
            self.set_ui_connected(True)
        else:
            self.open_btn.setChecked(False)

    def on_port_closed(self) -> None:
        self.auto_stop("串口关闭")
        self.set_ui_connected(False)
        self.append_log("SYS", "串口已关闭")

    def on_worker_error(self, message: str) -> None:
        self.append_log("ERR", message)

    def set_ui_connected(self, connected: bool) -> None:
        self.connected = connected
        self.open_btn.setText("关闭串口" if connected else "打开串口")
        self.open_btn.setChecked(connected)
        self.port_combo.setEnabled(not connected)
        self.baud_combo.setEnabled(not connected)
        if getattr(self, "cmd_panel", None) is not None:
            self.cmd_panel.setEnabled(connected)
        self.conn_label.setText("已连接" if connected else "未连接")
        if not connected:
            self.frame_stat_label.setText("帧率 -- Hz")

    def on_channel_count_changed(self, value: int) -> None:
        if self.worker is not None:
            self.worker.set_channel_count(value)

    # ============================================================ 命令发送

    def send_cmd(self, cmd: str) -> None:
        if not self.connected:
            self.append_log("SYS", "串口未打开，命令未发送")
            return
        self.worker.send_line(cmd)

    def on_command_sent(self, cmd: str) -> None:
        self.append_log("TX", cmd.strip())

    def on_mode(self, mode: str) -> None:
        self.auto_stop("切换模式")              # 模式切换清目标，自动发送须终止
        self.send_cmd(protocol.cmd_mode(mode))

    def on_estop(self) -> None:
        self.auto_stop("急停")
        self.send_cmd(protocol.cmd_estop())

    def send_raw(self) -> None:
        text = self.raw_edit.text().strip()
        if not text:
            return
        if ("STOP" in text) or ("ESTOP" in text):
            self.auto_stop("原始命令停机")
        self.send_cmd(protocol.cmd_raw(text))
        self.raw_edit.clear()

    # ============================================================ 数据接收

    def on_text_line(self, line: str) -> None:
        # 周期性数据行进日志会刷屏（固件开流后自动停发，仍做兜底过滤）
        if line.startswith("[ENC]"):
            return
        self.append_log("RX", line)

    def on_frames_batch(self, frames, fps, lost_sync, line_count) -> None:
        if frames:
            n = len(frames)
            nch = min(len(f[1]) for f in frames)
            ts = np.fromiter((f[0] for f in frames), dtype=np.float32, count=n)
            vals = np.empty((n, nch), dtype=np.float32)
            for i in range(n):
                vals[i, :] = frames[i][1][:nch]

            # 丢帧检测：ch3=固件帧计数（低24位回绕），相邻差>1即忙丢弃
            if nch > 3:
                cnt = vals[:, 3].astype(np.int64) & 0xFFFFFF
                if self.last_frame_cnt >= 0:
                    diff = np.empty(n, dtype=np.int64)
                    diff[0] = (cnt[0] - self.last_frame_cnt) & 0xFFFFFF
                    if n > 1:
                        diff[1:] = (cnt[1:] - cnt[:-1]) & 0xFFFFFF
                    mask = (diff > 1) & (diff < 0x800000)
                    if mask.any():
                        self.loss_accum += float((diff[mask] - 1).sum())
                self.last_frame_cnt = int(cnt[-1])

            for c in range(nch):
                self.chan[c].append(ts, vals[:, c])
            self.total_frames += n
            self.plot_last_t = float(ts[-1])

        self.frame_stat_label.setText(
            f"帧率 {fps:.0f} Hz | 帧 {self.total_frames} | "
            f"丢帧 {self.loss_accum:.0f} | 失同步 {lost_sync} | "
            f"文本行 {line_count}")

    # ============================================================ 日志

    def append_log(self, tag: str, text: str) -> None:
        if getattr(self, "log", None) is None:
            return
        if self.log_pause.isChecked() and tag != "SYS":
            return
        ts = QTime.currentTime().toString("HH:mm:ss.zzz")
        self.log.appendPlainText(f"[{ts}] {tag} {text}")
        if self.log.blockCount() > self.MAX_LOG_BLOCKS:
            self.log.clear()
            self.append_log("SYS", "日志过长已自动清空")

    # ============================================================ 曲线

    def on_channel_toggled(self, ch: int, on: bool) -> None:
        if ch < len(self.curves):
            self.curves[ch].setVisible(on)
        color = channel_color(ch) if on else "#969696"
        self.ch_visible[ch].setStyleSheet(f"QCheckBox{{color:{color};}}")

    def on_autoscale_toggled(self, on: bool) -> None:
        if on:
            self.plot.setMouseEnabled(x=True, y=True)

    def on_manual_range(self, *args) -> None:
        """鼠标缩放/平移后退出自动跟随（避免刷新覆盖用户视图）。"""
        if self.autoscale_check.isChecked():
            self.autoscale_check.setChecked(False)

    def clear_curves(self) -> None:
        for c in range(MAX_CHANNELS):
            self.chan[c].clear()
            self.curves[c].setData([], [])
        self.loss_accum = 0.0
        self.last_frame_cnt = -1
        self.plot_last_t = 0.0
        self.total_frames = 0

    @staticmethod
    def _decimate(x: np.ndarray, y: np.ndarray, max_points: int):
        """min/max 包络降采样：任何采样点极值不丢。"""
        n = x.size
        if n <= max_points:
            return x, y
        buckets = max(2, max_points // 2)
        step = int(math.ceil(n / buckets))
        m = (n // step) * step
        if m < 2:
            return x, y
        yb = y[:m].reshape(-1, step)
        xb = x[:m].reshape(-1, step)
        imin = yb.argmin(axis=1)
        imax = yb.argmax(axis=1)
        rows = np.arange(yb.shape[0])
        first_min = imin <= imax
        xo = np.empty(yb.shape[0] * 2, dtype=np.float32)
        yo = np.empty(yb.shape[0] * 2, dtype=np.float32)
        xo[0::2] = np.where(first_min, xb[rows, imin], xb[rows, imax])
        yo[0::2] = np.where(first_min, yb[rows, imin], yb[rows, imax])
        xo[1::2] = np.where(first_min, xb[rows, imax], xb[rows, imin])
        yo[1::2] = np.where(first_min, yb[rows, imax], yb[rows, imin])
        if m < n:                              # 尾点保证上屏
            xo = np.append(xo, x[-1])
            yo = np.append(yo, y[-1])
        return xo, yo

    def refresh_plot(self) -> None:
        if self.pause_check.isChecked() or not self.connected:
            return
        t_start = time.perf_counter()

        try:
            window = float(self.window_combo.currentText())
        except ValueError:
            window = 5.0
        follow = self.autoscale_check.isChecked()
        t1 = self.plot_last_t
        t0 = t1 - window
        if follow:
            x_lo, x_hi = t0, t1
        else:
            x_lo, x_hi = self.plot.viewRange()[0]

        ymin = math.inf
        ymax = -math.inf
        for c in range(MAX_CHANNELS):
            if not self.ch_visible[c].isChecked():
                continue
            res = self.chan[c].window(x_lo, x_hi)
            if res is None:
                self.curves[c].setData([], [])
                continue
            x, y = res
            if x.size > self.MAX_PLOT_POINTS:
                x, y = self._decimate(x, y, self.MAX_PLOT_POINTS)
            self.curves[c].setData(x, y)
            if y.size:
                vmin = float(y.min())
                vmax = float(y.max())
                if vmin < ymin:
                    ymin = vmin
                if vmax > ymax:
                    ymax = vmax

        if follow:
            self.plot.setXRange(t0, t1, padding=0)
            if not math.isfinite(ymin) or ymin > ymax:
                ymin, ymax = -1.0, 1.0
            elif ymax - ymin < 1e-9:
                ymin -= 0.5
                ymax += 0.5
            else:
                pad = (ymax - ymin) * 0.08
                ymin -= pad
                ymax += pad
            self.plot.setYRange(ymin, ymax, padding=0)

        # 自适应刷新周期：长窗/多通道耗时长则降频，短窗保持 30Hz
        cost_ms = (time.perf_counter() - t_start) * 1000.0
        self.ui_timer.setInterval(
            int(min(max(33.0, cost_ms * 3.0 + 5.0), 1000.0)))

    # ============================================================ 自动命令

    def auto_apply_type_preset(self, *args) -> None:
        vel = (self.auto_type_combo.currentIndex() == 0)
        suffix = " °/s" if vel else " °"
        for s in (self.auto_start_spin, self.auto_step_spin,
                  self.auto_min_spin, self.auto_max_spin,
                  self.auto_center_spin):
            s.setSuffix(suffix)
        if vel:
            self.auto_start_spin.setRange(-2000.0, 2000.0)
            self.auto_start_spin.setValue(0.0)
            self.auto_step_spin.setRange(0.001, 1000.0)
            self.auto_step_spin.setValue(5.0)
            self.auto_min_spin.setRange(-2000.0, 2000.0)
            self.auto_min_spin.setValue(-200.0)
            self.auto_max_spin.setRange(-2000.0, 2000.0)
            self.auto_max_spin.setValue(200.0)
            self.auto_center_spin.setRange(-2000.0, 2000.0)
            self.auto_center_spin.setValue(0.0)
            self.auto_amp_spin.setRange(0.0, 2000.0)
            self.auto_amp_spin.setValue(100.0)
            self.auto_period_spin.setValue(10.0)
        else:
            self.auto_start_spin.setRange(0.0, 359.999)
            self.auto_start_spin.setValue(0.0)
            self.auto_step_spin.setRange(0.001, 179.0)
            self.auto_step_spin.setValue(5.0)
            self.auto_min_spin.setRange(0.0, 359.999)
            self.auto_min_spin.setValue(0.0)
            self.auto_max_spin.setRange(0.0, 359.999)
            self.auto_max_spin.setValue(180.0)
            self.auto_center_spin.setRange(0.0, 359.999)
            self.auto_center_spin.setValue(180.0)
            self.auto_amp_spin.setRange(0.0, 179.999)
            self.auto_amp_spin.setValue(90.0)
            self.auto_period_spin.setValue(20.0)

    def on_auto_mode_changed(self, idx: int) -> None:
        self.auto_ramp_row.setVisible(idx == 0)
        self.auto_sine_row.setVisible(idx == 1)

    def auto_send_value(self, v: float) -> None:
        if self.auto_type_combo.currentIndex() == 0:
            v = max(-2000.0, min(2000.0, v))
            self.vel_spin.setValue(v)
            self.send_cmd(protocol.cmd_target_vel(v))
        else:
            v = max(0.0, min(359.999, v))
            self.pos_spin.setValue(v)
            self.send_cmd(protocol.cmd_target_pos(v))

    def on_auto_toggle(self) -> None:
        if self.auto_run:
            self.auto_stop("手动停止")
            return
        if not self.connected:
            self.append_log("SYS", "自动发送：串口未连接")
            return
        ramp = (self.auto_mode_combo.currentIndex() == 0)
        if ramp:
            if (self.auto_min_spin.value() >= self.auto_max_spin.value()
                    or self.auto_step_spin.value() <= 0.0):
                self.append_log("SYS", "自动发送参数无效：需 下限<上限 且 步进量>0")
                return
        else:
            if (self.auto_amp_spin.value() <= 0.0
                    or self.auto_period_spin.value() <= 0.0):
                self.append_log("SYS", "自动发送参数无效：需 幅度>0 且 周期>0")
                return

        self.auto_run = True
        self.auto_dir_up = True
        self.auto_value = (self.auto_start_spin.value() if ramp
                           else self.auto_center_spin.value())
        self.auto_send_value(self.auto_value)   # 立即发初始值
        self.auto_clock = time.monotonic()
        self.auto_timer.start(
            int(1000.0 / self.auto_freq_spin.value() + 0.5))

        for w in self.auto_locked_widgets:
            w.setEnabled(False)
        self.auto_btn.setText("停止自动发送")
        self.auto_btn.setStyleSheet(
            "QPushButton{background:#d32f2f;color:white;font-weight:bold;}"
            "QPushButton:pressed{background:#b71c1c;}")
        self.append_log(
            "SYS",
            f"自动发送已启动：{self.auto_type_combo.currentText()} "
            f"{self.auto_mode_combo.currentText()} @{self.auto_freq_spin.text()}")

    def on_auto_tick(self) -> None:
        if not self.auto_run:
            return
        if not self.connected:
            self.auto_stop("串口断开")
            return
        if self.auto_mode_combo.currentIndex() == 0:    # 递增递减（三角往复）
            nv = self.auto_value + (
                1.0 if self.auto_dir_up else -1.0) * self.auto_step_spin.value()
            lo = self.auto_min_spin.value()
            hi = self.auto_max_spin.value()
            if nv >= hi:
                nv = hi
                self.auto_dir_up = False
            elif nv <= lo:
                nv = lo
                self.auto_dir_up = True
            self.auto_value = nv
            v = nv
        else:                                           # 正弦：绝对时基算相位
            w = 2.0 * math.pi / self.auto_period_spin.value()
            v = self.auto_center_spin.value() + self.auto_amp_spin.value() * math.sin(
                w * (time.monotonic() - self.auto_clock))
        self.auto_send_value(v)

    def auto_stop(self, reason: str) -> None:
        if not self.auto_run:
            return
        self.auto_run = False
        self.auto_timer.stop()
        for w in self.auto_locked_widgets:
            w.setEnabled(True)
        self.auto_btn.setText("启动自动发送")
        self.auto_btn.setStyleSheet(
            "QPushButton{background:#2e7d32;color:white;font-weight:bold;}"
            "QPushButton:pressed{background:#1b5e20;}")
        self.append_log("SYS", f"自动发送已停止（{reason}）")

    # ============================================================ 关闭

    def closeEvent(self, event) -> None:
        self.auto_stop("关闭窗口")
        self.ui_timer.stop()
        self.auto_timer.stop()
        if self.connected:
            # 关窗安全兜底：连接中先补发急停再退出（同 Qt 版行为）
            self.worker.close_port(b"$set,ESTOP\n")
        event.accept()


def main() -> None:
    app = QApplication(sys.argv)
    pg.setConfigOptions(antialias=False, background="w", foreground="k")
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
