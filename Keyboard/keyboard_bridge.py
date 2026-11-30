"""Keyboard + VOFA TCP bridge. No automatic PID tuning; no serial opens on import.

Only this process owns the Bluetooth COM port. VOFA connects to localhost TCP
and keeps its existing JustFloat plots and manual command sliders.
"""
from pathlib import Path
import math
import queue
import select
import socket
import struct
import sys
import threading
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "vendor"))
KEYS = "WSADQE"
NAMES = dict(zip(KEYS, ("前进", "后退", "左平移", "右平移", "逆时针", "顺时针")))
TAIL = b"\x00\x00\x80\x7f"
FRAME_FLOATS = {1023: 20, 1024: 22, 1025: 23, 1026: 25, 1027: 25, 1028: 25, 1029: 25, 1030: 25, 1031: 25, 1032: 25, 1033: 25, 1034: 25, 1035: 25, 1036: 25, 1038: 25, 1039: 25, 1040: 25, 1041: 25, 1042: 25, 1043: 25, 1044: 25, 1045: 25, 1046: 25, 1047: 25, 1048: 25}


def movement(value):
    if value in "0123456" and len(value) == 1:
        return "0" if value == "0" else KEYS[int(value) - 1]
    return value if value in KEYS and len(value) == 1 else None


class KeyState:
    """Window-local keys; two movement keys stop until all are released."""
    def __init__(self, send):
        self.send = send
        self.pressed = set()
        self.latched = False
        self.blocked = False

    def down(self, key):
        key = key.upper()
        if key in ("SPACE", "ESCAPE"):
            self.stop()
        elif key in KEYS and len(key) == 1 and key not in self.pressed:
            self.pressed.add(key)
            if len(self.pressed) > 1:
                self.blocked = True
                self.send("KEY=0")
            elif not self.blocked:
                self.send("KEY=" + key)

    def up(self, key):
        key = key.upper()
        if key not in self.pressed:
            return
        self.pressed.discard(key)
        if not self.pressed:
            self.blocked = False
        if not self.latched:
            self.send("KEY=0")

    def stop(self):
        self.blocked = bool(self.pressed)
        self.send("KEY=0")

    def focus_lost(self):
        if not self.latched:
            self.stop()
            self.pressed.clear()
            self.blocked = False

    def set_latched(self, enabled):
        self.stop()
        self.latched = enabled


class TelemetryDecoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        search = 0
        while True:
            end = self.buffer.find(TAIL, search)
            if end < 0:
                break
            # Tail-like bytes can span adjacent floats, even across separate
            # reads. Consume only a complete frame matching its version/size.
            values = None
            for version, count in FRAME_FLOATS.items():
                size = count * 4
                if end < size:
                    continue
                candidate = struct.unpack("<" + str(count) + "f", self.buffer[end - size:end])
                if (all(math.isfinite(v) for v in candidate)
                        and candidate[16] == version
                        and candidate[6] in (1, 2, 3, 4)
                        and candidate[17] in ((0, 1, 2, 3) if version >= 1027 else (0, 1, 2))
                        and (count < 25 or candidate[24] in
                             ((0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20) if version >= 1048 else
                              (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19) if version >= 1046 else
                              (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17) if version >= 1043 else
                              (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16) if version >= 1041 else
                              (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13) if version >= 1036 else
                              (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11) if version >= 1035 else
                              (0, 1, 2, 3, 4, 5, 6, 7, 8, 9) if version >= 1034 else
                              (0, 1, 2, 3, 4, 5, 6, 7, 8) if version >= 1032 else
                              (0, 1, 2, 3, 4, 5, 6, 7) if version >= 1031 else
                              (0, 1, 2, 3, 4, 5, 6) if version >= 1029 else
                              ((0, 1, 2, 3, 4) if version >= 1028 else
                               ((0, 1, 2, 3) if version >= 1027 else (0, 1)))))):
                    values = candidate
                    break
            if values is not None:
                result.append(values)
                del self.buffer[:end + 4]
                search = 0
                continue
            search = end + 1
        if len(self.buffer) > 4096:
            del self.buffer[:-(max(FRAME_FLOATS.values()) * 4 + len(TAIL) - 1)]
        return result


def telemetry_text(values):
    if values[16] == 1048 and values[24] == 20:
        from position_test_support import track_text
        return track_text(values)
    if values[16] in (1046, 1047, 1048) and values[24] == 19:
        from position_test_support import smooth_parameter_fields, smooth_parameter_text
        return smooth_parameter_text(smooth_parameter_fields(values))
    if values[16] in (1046, 1047, 1048) and values[24] == 18:
        from position_test_support import smooth_text
        return smooth_text(values)
    if values[16] >= 1036 and values[24] in (12, 13):
        fault_page = values[24] == 13
        status = values[19] if fault_page else values[20]
        page = "远端手板故障快照" if fault_page else "远端手板IMU诊断"
        if status == 0:
            return f"{page} {values[16]:.0f} | 未收到完整远端诊断，数值为占位，不能判断手板健康"
        freshness = "新鲜诊断（非连续实时采样）" if status == 1 else "已过期，仅显示历史数据，不能判断当前健康"
        age = values[3] if fault_page else values[11]
        boot = (int(values[5]) * 65536 + int(values[4])) if fault_page else (int(values[19]) * 65536 + int(values[18]))
        prefix = f"{page} {values[16]:.0f} | {freshness}   诊断年龄 {age:.0f}ms   手板启动标识 {boot}"
        if fault_page:
            state = f"   采样时IMU状态 {values[20]:.0f}/错误 {values[21]:.0f}"
            if not values[9]:
                return prefix + "   尚无故障快照（数值占位，不代表零噪声）" + state
            source = {1: "触发样本", 2: "最后缓存样本，非新触发样本", 3: "尚无样本"}.get(values[18], "未知来源")
            tick = int(values[23]) * 65536 + int(values[22])
            note = "   含无效字段，0/-1为占位" if values[9] == 2 else ""
            return (prefix + f"   首次错误 {values[10]:.0f}   {source}"
                    f"   加速度XYZ {values[12]:.6f}/{values[13]:.6f}/{values[14]:.6f}m/s²"
                    f"   模长 {values[7]:.6f}   倾角 {values[11]:.3f}°"
                    f"   原始陀螺XYZ {values[0]:.4f}/{values[1]:.4f}/{values[2]:.4f}°/s"
                    f"   故障触发计时 {tick}ms" + state + note)
        return (prefix + f"   手板固件 {values[5]:.0f}   采样时IMU状态 {values[0]:.0f}/错误 {values[1]:.0f}"
                f"   采样时健康标志 {values[2]:.0f}   故障快照有效 {values[3]:.0f}/首次错误 {values[4]:.0f}"
                f"   故障模长 {values[12]:.6f}   故障倾角 {values[13]:.3f}°"
                f"   车板跟随状态 {values[10]:.0f}/故障 {values[9]:.0f}")
    if values[16] >= 1035 and values[24] == 10:
        return (f"CAN2诊断 {values[16]:.0f} | RX {values[0]:.0f} / TX {values[1]:.0f}"
                f"   对端年龄 {values[11]:.0f}ms / 标志 {values[12]:.0f}"
                f"   状态 {values[10]:.0f} / 传输故障 {values[20]:.0f}")
    if values[16] >= 1035 and values[24] == 11:
        return (f"双板设置 {values[16]:.0f} | AP {values[0]:.3f} / FRIC {values[12]:.0f} raw"
                f"   阶段 {values[18]:.0f} / Speed上限 {values[19]:.0f}"
                f"   角色 {values[11]:.0f} / 状态 {values[10]:.0f}"
                f"   会话剩余 {values[23]:.0f}ms")
    if values[16] >= 1034 and values[24] == 9:
        return (f"单板设置 {values[16]:.0f} | AP {values[0]:.3f} / AD {values[1]:.3f}"
                f"   FRIC {values[12]:.0f} raw（0关闭，上限{values[13]:.0f}）"
                f"   实际补偿 {values[23]:.1f} raw；非RPM/非安培")
    if values[16] >= 1032 and values[24] == 8:
        return (f"单板角度 {values[16]:.0f} | 目标 {values[0]:.2f}° / 实际 {values[1]:.2f}° / 误差 {values[2]:.2f}°"
                f"   零点有效 {values[7]:.0f}   状态 {values[10]:.0f} / 故障 {values[9]:.0f}"
                f"   阶段 {values[18]:.0f}   Speed上限 {values[19]:.0f}"
                f"   保持剩余 {values[21]:.0f}ms / 运行剩余 {values[23]:.0f}ms"
                f"   IMU状态 {values[20]:.0f}/错误 {values[22]:.0f}")
    if values[16] >= 1031 and values[24] == 7:
        if not values[9]:
            return (f"故障快照 {values[16]:.0f} | 尚无快照（数值占位，不代表零噪声）"
                    f"   当前IMU状态 {values[20]:.0f}/错误 {values[21]:.0f}")
        source = {1: "触发样本", 2: "最后缓存样本，非新触发样本", 3: "尚无样本"}.get(values[18], "未知来源")
        tick = int(values[23]) * 65536 + int(values[22])
        note = "   含无效字段，0/-1为占位" if values[9] == 2 else ""
        return (f"故障快照 {values[16]:.0f} | 首次错误 {values[10]:.0f}   {source}"
                f"   加速度XYZ {values[12]:.6f}/{values[13]:.6f}/{values[14]:.6f}m/s²"
                f"   模长 {values[7]:.6f}   倾角 {values[11]:.3f}°"
                f"   原始陀螺XYZ {values[0]:.4f}/{values[1]:.4f}/{values[2]:.4f}°/s"
                f"   触发计时 {tick}ms   当前IMU状态 {values[20]:.0f}/错误 {values[21]:.0f}" + note)
    if values[16] >= 1029 and values[24] in (5, 6):
        rejected = values[24] == 6
        page = "最近方差拒绝窗口" if rejected else "当前校准窗口"
        mask = int(values[18] if rejected else values[23])
        axes = "+".join(axis for bit, axis in enumerate("XYZ") if mask & (1 << bit)) or "无"
        extra = f"   拒绝年龄 {values[23]:.0f}ms" if rejected else f"   最近拒绝轴掩码 {values[18]:.0f}"
        return (f"{page} {values[16]:.0f} | 方差XYZ {values[0]:.6f}/{values[1]:.6f}/{values[2]:.6f}(°/s)²"
                f"   标准差XYZ {values[12]:.4f}/{values[13]:.4f}/{values[14]:.4f}°/s"
                f"   超限轴 {axes}   方差门槛 {values[11]:.4f}"
                f"   窗口 {values[22]:.0f}ms/{values[7]:.0f}样本   方差拒绝 {values[15]:.0f}次"
                f"   重置 {values[9]:.0f}次/原因 {values[10]:.0f}"
                f"   状态 {values[20]:.0f}/错误 {values[21]:.0f}" + extra)
    if values[16] >= 1028 and values[24] == 4:
        return (f"IMU诊断 {values[16]:.0f} | 原始陀螺 {values[0]:.3f}/{values[1]:.3f}/{values[2]:.3f}°/s"
                f"   加速度模长 {values[7]:.3f}   校准 {values[22]:.0f}ms"
                f"   重置 {values[9]:.0f} 次/原因 {values[10]:.0f}"
                f"   样本 {values[18]:.0f} / DRDY中断 {values[23]:.0f}"
                f"   状态 {values[20]:.0f}/错误 {values[21]:.0f}")
    if values[16] >= 1027 and values[24] == 2:
        role = {1: "底盘", 2: "手持"}.get(values[7], "未知")
        return (f"{role} {values[16]:.0f} | 目标 {values[0]:.2f}° / 本板 {values[1]:.2f}° / 误差 {values[2]:.2f}°"
                f"   跟随状态 {values[10]:.0f} / 故障 {values[9]:.0f} / 电机故障 {values[8]:.0f}"
                f"   IMU状态 {values[20]:.0f} / 错误 {values[22]:.0f}   对端年龄 {values[21]:.0f}ms"
                f"   阶段 {values[18]:.0f}   Speed上限 {values[19]:.0f}")
    if values[16] >= 1027 and values[24] == 3:
        return (f"跟随参数 {values[16]:.0f} | AP={values[0]:.3f} AD={values[1]:.3f}"
                f" ATOL={values[2]:.3f} AEXIT={values[7]:.3f}"
                f"   角色 {values[10]:.0f}   倾斜 {values[11]:.1f}°   温度 {values[15]:.1f}℃"
                f"   校准 {values[22]:.0f}ms   随机会话种子有效 {values[23]:.0f}")
    text = (f"目标 {values[0]:.0f} / 原始 {values[1]:.0f} RPM   "
            f"选轮 {values[6]:.0f}   I8={values[8]:.0f}   I9={values[9]:.0f}   "
            f"固件 {values[16]:.0f}   速度设置 {values[19]:.0f}")
    if len(values) >= 22:
        text += f"   滤波 {values[20]:.0f} RPM   滤波时间常数 {values[21]:.0f} ms"
    if len(values) >= 23:
        text += f"   5秒均速 {values[22]:.1f} RPM"
    if len(values) >= 25:
        source = "卡尔曼" if values[24] == 1 else "旧低通"
        text += f"   卡尔曼估速 {values[23]:.1f} RPM   控制反馈 {source}"
    return text


def open_serial(port, baud):
    import serial
    return serial.Serial(port, baud, timeout=0, write_timeout=0.2,
                         bytesize=8, parity="N", stopbits=1,
                         xonxoff=False, rtscts=False, dsrdtr=False)


class Bridge(threading.Thread):
    def __init__(self, com, baud=9600, tcp_port=1346, serial_factory=open_serial):
        super().__init__(daemon=True)
        self.com, self.baud, self.tcp_port = com, baud, tcp_port
        self.serial_factory = serial_factory
        self.commands = queue.Queue()
        self.events = queue.Queue()
        self.closing = threading.Event()
        self.ready = threading.Event()
        self.motion = "0"
        self.last_key = 0.0
        self.last_frame = 0.0
        self.telemetry = None
        self.serial = self.client = self.listener = None
        self.client_buffer = bytearray()
        self.decoder = TelemetryDecoder()

    def submit(self, line):
        self.commands.put(line)

    def write(self, line):
        data = (line + "\n").encode("ascii")
        if self.serial.write(data) != len(data):
            raise OSError("串口未完整写入命令")

    def stop_motion(self, reason):
        self.motion = "0"
        self.write("KEY=0")
        self.events.put(("stopped", reason))

    def route(self, line):
        """All serial writes and lease renewals stay on this one worker thread."""
        if not line or len(line) > 63 or any(ord(c) < 32 or ord(c) > 126 for c in line):
            self.stop_motion("丢弃格式错误的命令")
            return
        if line.startswith(("KEY=", "MOVE=")):
            value = movement(line.split("=", 1)[1])
            if value is None:
                self.stop_motion("方向命令无效")
            elif value == "0":
                self.stop_motion("已停止")
            elif self.telemetry is None or time.monotonic() - self.last_frame > 1.0:
                self.stop_motion("等待 1023～1032 固件有效遥测，再按方向键")
            elif self.telemetry[8] != 0:
                self.stop_motion("故障尚未清除；先检查 I8，再点 STOP")
            elif self.telemetry[17] == 3:
                self.stop_motion("跟随模式不接受方向键；先明确发送 MODE=KEY")
            else:
                self.motion = value
                self.write("KEY=" + value)
                self.last_key = time.monotonic()
                self.events.put(("motion", NAMES[value]))
            return
        try:
            zero_speed = line.startswith("SPEED=") and float(line[6:]) == 0
        except ValueError:
            zero_speed = False
        if line == "STOP" or line.startswith(("MODE=", "SINGLE=")) or zero_speed:
            self.stop_motion("控制已停止")
        # Other ASCII commands pass unchanged: SPEED, WHEEL, KP, KI, KD, DIR, FILTER.
        self.write(line)

    def client_gone(self):
        if self.client is not None:
            self.client.close()
            self.client = None
            self.client_buffer.clear()
            self.stop_motion("VOFA 已断开，运动已停止")

    def run(self):
        final_status = "连接已关闭"
        try:
            self.listener = socket.socket()
            self.listener.bind(("127.0.0.1", self.tcp_port))
            self.tcp_port = self.listener.getsockname()[1]
            self.listener.listen(1)
            self.listener.setblocking(False)
            self.serial = self.serial_factory(self.com, self.baud)
            self.write("STOP")
            self.write("MODE=KEY")
            self.events.put(("connected", self.tcp_port))
            self.ready.set()
            while not self.closing.is_set():
                now = time.monotonic()
                for _ in range(32):
                    try:
                        self.route(self.commands.get_nowait())
                    except queue.Empty:
                        break
                sources = [self.listener] + ([self.client] if self.client is not None else [])
                readable, _, _ = select.select(sources, [], [], 0.005)
                if self.listener in readable:
                    peer, _ = self.listener.accept()
                    if self.client is not None:
                        peer.close()
                    else:
                        peer.settimeout(0.02)
                        self.client = peer
                        self.events.put(("status", "VOFA 已连接"))
                if self.client is not None and self.client in readable:
                    try:
                        chunk = self.client.recv(4096)
                    except (ConnectionError, OSError):
                        chunk = b""
                    if not chunk:
                        self.client_gone()
                    else:
                        self.client_buffer.extend(chunk)
                        while b"\n" in self.client_buffer:
                            line, _, remainder = self.client_buffer.partition(b"\n")
                            self.client_buffer = bytearray(remainder)
                            try:
                                self.route(line.rstrip(b"\r").decode("ascii"))
                            except UnicodeError:
                                self.stop_motion("VOFA 命令必须使用 ASCII")
                        if len(self.client_buffer) > 63:
                            self.client_buffer.clear()
                            self.stop_motion("命令过长或缺少 LF 换行")
                available = self.serial.in_waiting
                if available:
                    data = self.serial.read(min(4096, available))
                    for values in self.decoder.feed(data):
                        self.last_frame = time.monotonic()
                        self.telemetry = values
                        self.events.put(("telemetry", values))
                        if values[8] and self.motion != "0":
                            self.stop_motion("固件故障 I8=" + str(int(values[8])))
                    if self.client is not None:
                        try:
                            self.client.sendall(data)  # JustFloat bytes unchanged.
                        except (ConnectionError, OSError):
                            self.client_gone()
                now = time.monotonic()
                if self.motion != "0":
                    if now - self.last_frame > 1.0:
                        self.stop_motion("超过 1 秒没有有效遥测，已停止")
                    elif now - self.last_key >= 0.1:
                        self.write("KEY=" + self.motion)
                        self.last_key = now
        except Exception as exc:
            final_status = "连接已关闭；原因：" + str(exc)
            self.events.put(("error", str(exc)))
        finally:
            self.motion = "0"
            if self.serial is not None:
                try:
                    self.write("STOP")
                except Exception:
                    pass
                self.serial.close()
            for sock in (self.client, self.listener):
                if sock is not None:
                    sock.close()
            self.ready.set()
            self.events.put(("disconnected", final_status))


def main():
    import tkinter as tk
    from tkinter import ttk, messagebox
    from serial.tools import list_ports

    root = tk.Tk()
    root.title("M3508 键盘控制 + VOFA · 1024（兼容 1023）")
    root.geometry("660x500")
    root.minsize(660, 500)
    root.columnconfigure(0, weight=1)
    bridge = None
    port = tk.StringVar()
    status = tk.StringVar(value="先关闭 VOFA 串口连接，再连接此窗口；速度统一用 VOFA 的 Speed 四轮速度滑竿。")
    readback = tk.StringVar(value="等待固件遥测")
    latch = tk.BooleanVar(value=False)
    top = ttk.Frame(root, padding=12);top.grid(sticky="ew")
    ttk.Label(top, text="蓝牙输出 COM：").grid(row=0, column=0)
    combo = ttk.Combobox(top, textvariable=port, width=13)
    combo.grid(row=0, column=1)

    def refresh():
        combo["values"] = [p.device for p in list_ports.comports()]
        if not port.get() and combo["values"]:
            port.set(combo["values"][0])

    def send(line):
        if bridge is not None and bridge.is_alive():
            bridge.submit(line)

    state = KeyState(send)

    def connect():
        nonlocal bridge
        if bridge is not None and bridge.is_alive():
            return
        if not port.get().strip().upper().startswith("COM"):
            messagebox.showerror("串口", "请选择 HC-04 的输出 COM 口。")
            return
        bridge = Bridge(port.get().strip())
        bridge.start()
        status.set("正在连接；不会自动启动电机。")

    def disconnect():
        state.stop()
        if bridge is not None:
            bridge.closing.set()

    ttk.Button(top, text="刷新", command=refresh).grid(row=0, column=2, padx=4)
    ttk.Button(top, text="连接", command=connect).grid(row=0, column=3, padx=4)
    ttk.Button(top, text="断开", command=disconnect).grid(row=0, column=4)
    ttk.Label(top, text="速度统一用 VOFA 的 Speed 四轮速度滑竿；键盘只控制方向。").grid(
        row=1, column=0, columnspan=5, pady=10, sticky="w")
    ttk.Label(root, text="VOFA：TCP 客户端 → 127.0.0.1 : 1346，JustFloat；1024 的 Δt=125 ms").grid(pady=3)
    ttk.Checkbutton(root, text="松键保持运动（用于切到 VOFA 调 PID；用 STOP 停止）", variable=latch,
                    command=lambda: state.set_latched(latch.get())).grid(pady=8)
    pad = tk.Frame(root, relief="groove", borderwidth=2, takefocus=True)
    pad.grid(padx=15, pady=8, sticky="nsew")
    ttk.Label(pad, text="点击此控制区后使用键盘；默认松键/失焦停止。空格或 Esc 停止。", anchor="center").grid(row=0, column=0, columnspan=3, pady=8)
    for row, keys in enumerate(("QWE", "ASD"), start=1):
        for col, key in enumerate(keys):
            button = tk.Label(pad, text=key + " · " + NAMES[key], relief="raised", padx=12, pady=6)
            button.grid(row=row, column=col, sticky="ew", padx=7, pady=6, ipady=7)
            button.bind("<ButtonPress-1>", lambda e, k=key: (pad.focus_set(), state.down(k)))
            button.bind("<ButtonRelease-1>", lambda e, k=key: state.up(k))
    for col in range(3):
        pad.columnconfigure(col, weight=1)
    pad.bind("<Button-1>", lambda e: pad.focus_set())
    pad.bind("<KeyPress>", lambda e: state.down(e.keysym))
    pad.bind("<KeyRelease>", lambda e: state.up(e.keysym))
    pad.bind("<FocusOut>", lambda e: state.focus_lost())

    def stop():
        state.stop()
        send("STOP")

    ttk.Button(root, text="STOP · 停止四轮 / 清除故障", command=stop).grid(pady=6, ipadx=50, ipady=5)
    ttk.Label(root, textvariable=status, wraplength=630).grid(pady=4)
    ttk.Label(root, textvariable=readback, wraplength=630).grid(pady=4)

    def poll():
        if bridge is not None:
            while True:
                try:
                    kind, value = bridge.events.get_nowait()
                except queue.Empty:
                    break
                if kind == "telemetry":
                    readback.set(telemetry_text(value))
                elif kind == "connected":
                    status.set(f"已连接。VOFA 改用 TCP 客户端 127.0.0.1:{value}，用 Speed 四轮速度滑竿设速度，再点击控制区按方向键。")
                else:
                    status.set(str(value))
                    if kind in ("stopped", "error", "disconnected"):
                        state.blocked = bool(state.pressed)
        root.after(50, poll)

    def close():
        disconnect()
        if bridge is not None:
            bridge.join(timeout=1.0)
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    refresh()
    poll()
    root.mainloop()


if __name__ == "__main__":
    main()
