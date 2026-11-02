"""串口通信工作线程（motor_host 调试上位机）

与 qt_motor_host/src/serialworker.cpp 职责一致：
- 串口开关；
- 接收缓冲混流解析：JustFloat 二进制遥测帧 + ASCII 文本行；
- 命令发送（线程安全队列）；
- 20ms 批量上报，解析全部在串口线程完成，UI 线程只收批量结果——
  1000Hz 帧率下数据不进 UI 线程，不干扰界面。

混流解析策略：
  1) 缓冲中搜索 JustFloat 帧尾特征 (00 00 80 7F)：找到则按"通道数×4+4"
     字节锁定帧长连续解析（帧尾校验失败=假特征/通道数不对，丢 1 字节
     重新搜索并计失同步）；
  2) 特征之前的字节一律按 ASCII 文本处理（按 '\\n' 切行发 UI 日志，
     兼容 OK/ERR/STA/[ENC] 等应答与 1kHz 流共存的场景）；
  3) 无特征时同样按文本处理，保留末尾 3 字节防止帧尾特征被截断。

时间戳：相对连接建立的秒数（曲线 X 轴）。串口常把 2~5 帧攒成一包送达，
按"上一帧 +1ms"摊开，避免多帧同一 X 造成伪竖线；空闲后自动跳回真实时刻。
"""
import queue
import struct
import threading
import time

import serial
from PySide6.QtCore import QThread, Signal

from protocol import DEFAULT_CHANNELS, FRAME_TAIL, MAX_CHANNELS


class SerialWorker(QThread):
    """串口线程：收缓冲解析 + 命令发送。"""

    opened = Signal(bool, str)              # ok, message
    portClosed = Signal()
    error = Signal(str)
    # frames: list[(tSec, tuple[float,...])], fps, lostSync, lineCount
    framesBatch = Signal(object, float, object, object)
    textLine = Signal(str)
    commandSent = Signal(str)

    BATCH_FLUSH_SEC = 0.02          # 20ms 批量上报
    BATCH_MAX_FRAMES = 400          # 批量上限（背压保护）
    BUF_CAP = 1024 * 1024           # 收缓冲上限 1MB
    TEXT_STUCK_CAP = 4096           # 无行结束符文本上限

    def __init__(self, parent=None):
        super().__init__(parent)
        self._lock = threading.Lock()
        self._ser = None
        self._rx_buf = bytearray()
        self._tx_q = queue.Queue()
        self._pending = []
        self._running = False
        self._finalized = True

        self._channels = DEFAULT_CHANNELS
        self._frame_len = DEFAULT_CHANNELS * 4 + 4
        self._locked = False

        # 统计
        self._frame_count = 0
        self._lost_sync = 0
        self._line_count = 0
        self._window_frames = 0
        self._fps = 0.0
        self._t0 = time.monotonic()
        self._t_last = -1.0
        self._last_flush = self._t0

    # ------------------------------------------------------------ UI调用接口

    def connect_port(self, port: str, baud: int,
                     channels: int = DEFAULT_CHANNELS) -> None:
        """打开串口并启动接收线程。

        ⚠️ 信号必须在释放 self._lock 之后发出：接收槽（on_opened/on_error）
        与 connect_port 同在主线程，Qt 按同线程直连同步执行。
        """
        err = None
        with self._lock:
            if self._running:
                return
            self._channels = max(1, min(int(channels), MAX_CHANNELS))
            self._frame_len = self._channels * 4 + 4
            try:
                self._ser = serial.Serial(port, int(baud), timeout=0.005)
            except (serial.SerialException, OSError, ValueError) as e:
                self._ser = None
                err = f"{port} 打开失败：{e}"
            else:
                self._reset_state()
                self._running = True
                self._finalized = False
        if err is not None:
            self.opened.emit(False, err)
            return
        self.opened.emit(True, f"{port} @ {int(baud)} 8N1 已打开")
        self.start()

    def close_port(self, final_cmd: bytes = None) -> None:
        """停止线程并关闭串口。final_cmd 在关闭前尽力写出（安全兜底）。"""
        with self._lock:
            if not self._running and self._finalized:
                return
            ser = self._ser
        if final_cmd and ser is not None:
            try:
                ser.write(final_cmd)
                ser.flush()
            except Exception:
                pass    # 串口可能已失效，尽力而为
        with self._lock:
            self._running = False
        if self.isRunning():
            self.wait(2000)
        self._finalize()

    def send_line(self, text: str) -> bool:
        """发送一行命令（自动补 '\\n'）。未连接时返回 False。"""
        with self._lock:
            if not self._running or self._ser is None:
                return False
            self._tx_q.put((text.strip() + "\n").encode("ascii", "replace"))
        return True

    def set_channel_count(self, channels: int) -> None:
        """设置 JustFloat 帧通道数（帧长变化后重新同步）。"""
        ch = max(1, min(int(channels), MAX_CHANNELS))
        if ch == self._channels:
            return
        self._channels = ch
        self._frame_len = ch * 4 + 4
        self._locked = False

    def is_connected(self) -> bool:
        with self._lock:
            return self._running

    # ------------------------------------------------------------ 后台线程

    def run(self) -> None:
        try:
            while self._running:
                # 写：清空发送队列
                try:
                    while True:
                        try:
                            cmd = self._tx_q.get_nowait()
                        except queue.Empty:
                            break
                        ser = self._ser
                        if ser is None:
                            continue
                        ser.write(cmd)
                        self.commandSent.emit(cmd.decode("latin-1").strip())
                except (serial.SerialException, OSError) as e:
                    self.error.emit(f"串口异常断开: {e}")
                    break

                # 读：阻塞批量读（timeout 5ms），按混流策略解析
                try:
                    ser = self._ser
                    if ser is None:
                        break
                    data = ser.read(4096)
                except (serial.SerialException, OSError) as e:
                    self.error.emit(f"串口异常断开: {e}")
                    break

                if data:
                    self._rx_buf.extend(data)
                    if len(self._rx_buf) > self.BUF_CAP:
                        del self._rx_buf[: len(self._rx_buf) - self.BUF_CAP]
                        self._locked = False
                    self._parse_buffer()
                    if len(self._pending) >= self.BATCH_MAX_FRAMES:
                        self._flush()

                if time.monotonic() - self._last_flush >= self.BATCH_FLUSH_SEC:
                    self._flush()
        finally:
            self._finalize()

    def _finalize(self) -> None:
        """关闭串口并通知 UI（幂等，线程/UI 两侧调用安全）。"""
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
            self._running = False
            ser, self._ser = self._ser, None
            # 剩余数据：解析并交给 UI 后再关闭
            try:
                self._parse_buffer()
            except Exception:
                pass
            self._flush(force=True)
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
        self.portClosed.emit()

    def _reset_state(self) -> None:
        self._rx_buf = bytearray()
        self._pending = []
        self._locked = False
        self._frame_count = 0
        self._lost_sync = 0
        self._line_count = 0
        self._window_frames = 0
        self._fps = 0.0
        self._t0 = time.monotonic()
        self._t_last = -1.0
        self._last_flush = self._t0

    # ------------------------------------------------------------ 解析

    def _parse_buffer(self) -> None:
        buf = self._rx_buf
        while True:
            if not self._locked:
                idx = buf.find(FRAME_TAIL)
                if idx < 0:
                    # 无特征：按纯文本处理，保留末尾 3 字节
                    if len(buf) > self.TEXT_STUCK_CAP:
                        cut = len(buf) - 3
                        self._emit_text(bytes(buf[:cut]))
                        del buf[:cut]
                    else:
                        nl = buf.rfind(b"\n")
                        keep = nl + 1
                        if keep > len(buf) - 3:
                            keep = max(0, len(buf) - 3)
                        if keep > 0:
                            self._emit_text(bytes(buf[:keep]))
                            del buf[:keep]
                    break
                # 特征之前的完整行按文本处理
                if idx > 0:
                    nl = buf.rfind(b"\n", 0, idx)
                    text_end = nl + 1 if nl >= 0 else 0
                    if text_end > 0:
                        self._emit_text(bytes(buf[:text_end]))
                        del buf[:text_end]
                self._locked = True
            else:
                flen = self._frame_len
                if len(buf) < flen:
                    break
                if bytes(buf[flen - 4:flen]) != FRAME_TAIL:
                    # 假特征/通道数不对：丢 1 字节重新搜索
                    del buf[:1]
                    self._locked = False
                    self._lost_sync += 1
                    continue
                # 时间戳单调递增且间隔 >=1ms（攒帧摊开）
                t = max(self._t_last + 0.001, time.monotonic() - self._t0)
                self._t_last = t
                vals = struct.unpack_from("<%df" % self._channels, buf, 0)
                self._pending.append((t, vals))
                del buf[:flen]
                self._frame_count += 1
                self._window_frames += 1

    def _emit_text(self, chunk: bytes) -> None:
        for raw in chunk.split(b"\n"):
            if raw.endswith(b"\r"):
                raw = raw[:-1]
            if not raw:
                continue
            self._line_count += 1
            self.textLine.emit(raw.decode("latin-1"))

    def _flush(self, force: bool = False) -> None:
        if not self._running and not force:
            return
        now = time.monotonic()
        dt = now - self._last_flush
        if dt > 0.0:
            inst = self._window_frames / dt
            self._fps = inst if self._fps <= 0.0 else (0.7 * self._fps + 0.3 * inst)
            self._window_frames = 0
            self._last_flush = now
        batch, self._pending = self._pending, []
        self.framesBatch.emit(batch, self._fps, self._lost_sync, self._line_count)
