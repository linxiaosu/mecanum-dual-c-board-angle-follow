"""Manual LOCAL panel:1040 +/-5 turns/70s, legacy1034..1039 +/-90deg/30s.

Only the worker owns the serial port. Importing this module opens no hardware.
Calibration, zeroing and every run are confirmed by JustFloat readback.
"""
from dataclasses import dataclass
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path
import json
import math
import queue
import re
import threading
import time
from imu_capture import atomic_json
from position_test_support import (tolerance_pair, pair_from_frame, tolerance_commands,
                                   position_summary, summary_text, launch_other_panel,
                                   smooth_choice, smooth_fields, smooth_text, SMOOTH_LABELS,
                                   smooth_parameters, merge_smooth_parameters, smooth_parameter_command,
                                   smooth_parameter_fields, smooth_parameter_match, smooth_parameter_text,
                                   smooth_parameter_controls, SMOOTH_PARAMETER_KEYS,
                                   SMOOTH_CAPABILITIES, require_smooth_capability,
                                   LEGACY_SPEED_LIMIT, EXTENDED_SPEED_LIMIT)

from keyboard_bridge import TelemetryDecoder, open_serial

HERE = Path(__file__).resolve().parent
KEEP_SECONDS = 0.2
FRAME_TIMEOUT = 0.8
RUN_SECONDS = 70.0
PROBE_SECONDS = 0.8
PANEL_REVISION = "R9平滑定位"
REQUIRED_FIRMWARE = 1040
COMPATIBLE_FIRMWARE = (1034, 1035, 1036, 1038, 1039, 1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048)
FRICTION_LIMIT_RAW = 600
TRACE_DIR = HERE.parent / "data" / "local_runs"
STAGES = {"DRY（只计算）": 0, "单电机": 1, "四轮整车": 2}
CONTROL_ERRORS = {
    1: "IMU 不健康，请保持水平并重新校准", 2: "对端通信超时",
    3: "会话异常", 4: "对齐超时", 5: "对齐时发生移动", 6: "CAN 通信故障",
    7: "电机故障，请检查电调供电、ID 和 CAN 接线", 8: "停止按键触发",
    9: "KEEP 超时，本次运行已停止", 10: "固件单次硬时限已到，需要再次点击运行",
    11: "超过固件允许的角度或速度上限",
    15: "累计角观测中断，圈数不可确信；需保持静止后重新准备设零",
}


def source_speed_limit():
    """UI maximum; >700 additionally requires actual capability104602 readback."""
    return EXTENDED_SPEED_LIMIT


@dataclass(frozen=True)
class RunRequest:
    angle: float
    speed: int
    stage: int
    wheel: int
    ap: float = 5.0
    friction: int = 0
    seconds: int = 30  # Legacy API default; the1040 GUI explicitly defaults to70.
    tolerance: float | None = None
    exit_tolerance: float | None = None
    smooth: bool | None = None
    smooth_params: tuple | None = None


def target_degrees(value, unit="degrees"):
    value = str(value).strip()
    digits, places, maximum = (4, 3, 1800) if unit == "degrees" else (1, 6, 5)
    if unit not in ("degrees", "turns") or not re.fullmatch(
            rf"[+-]?\d{{1,{digits}}}(?:\.\d{{1,{places}}})?", value):
        raise ValueError("角度请输入±1800°以内、最多3位小数；圈数±5以内、最多6位小数")
    number = Decimal(value)
    if abs(number) > maximum:
        raise ValueError("单板目标上限±5圈，即±1800°（相对设零位置）")
    if unit == "turns":
        number = (number * 360).quantize(Decimal("0.001"), rounding=ROUND_HALF_UP)
    return float(number)


def local_limits(version):
    if version not in COMPATIBLE_FIRMWARE:
        raise ValueError("不支持的LOCAL固件")
    return (1800., 70) if version in (1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048) else (90., 30)


def run_request(angle, speed, stage, wheel, limit, ap="5", friction="0", seconds="30",
                tolerance=None, exit_tolerance=None, smooth=None, smooth_params=None):
    angle, speed = str(angle).strip(), str(speed).strip()
    value = target_degrees(angle)
    if not re.fullmatch(r"\d{1,4}", speed) or not 1 <= int(speed) <= limit:
        raise ValueError(f"SPEED 请输入 1～{limit} 的整数；停车请点击停止")
    if stage not in (0, 1, 2) or wheel not in (1, 2, 3, 4):
        raise ValueError("请选择阶段和电调 ID")
    ap, friction = str(ap).strip(), str(friction).strip()
    if not re.fullmatch(r"\d{1,2}(?:\.\d{1,3})?", ap) or not 0 <= float(ap) <= 30:
        raise ValueError("AP 请输入0～30，最多3位小数；初次沿用已测的7")
    if not re.fullmatch(r"\d{1,3}", friction) or not 0 <= int(friction) <= FRICTION_LIMIT_RAW:
        raise ValueError(f"FRIC请输入0～{FRICTION_LIMIT_RAW}的整数raw；0关闭，不是RPM")
    seconds = str(seconds).strip()
    if not re.fullmatch(r"\d{1,2}", seconds) or not 1 <= int(seconds) <= 70:
        raise ValueError("单次时限请输入1～70秒整数；旧固件仍最多30秒")
    atol, aexit = tolerance_pair(tolerance, exit_tolerance)
    return RunRequest(value, int(speed), stage, wheel, float(ap), int(friction), int(seconds), atol, aexit,
                      smooth_choice(smooth), smooth_parameters(smooth_params))


class Cancelled(Exception):
    pass


class PanelError(Exception):
    pass


def save_trace(record):
    TRACE_DIR.mkdir(parents=True, exist_ok=True)
    path = TRACE_DIR / (time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns()}.json")
    with path.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, ensure_ascii=False, indent=2, allow_nan=False)
    return str(path)


def motor_diagnostic(frame):
    """MOTOR-page RPM is direction-normalized; undo that for raw CAN RPM.

    FOLLOW assigns the same direction sign to all four slots before control.
    The selected current is already signed and must NOT be multiplied again.
    """
    if len(frame) != 25 or frame[24] not in (0, 1) or frame[17] != 3 or frame[11] not in (-1, 1):
        raise PanelError("电机诊断页面/方向字段无效，已取消")
    direction = int(frame[11])
    return {"wheel": int(frame[6]), "raw_target_rpm": frame[0] * direction,
            "raw_measured_rpm": [v * direction for v in frame[12:16]],
            "selected_current_raw": frame[2]}


class LocalWorker(threading.Thread):
    def __init__(self, port, serial_factory=open_serial, clock=time.monotonic, trace_sink=save_trace,
                 auto_prepare=True):
        super().__init__(daemon=True)
        self.port, self.serial_factory, self.clock = port, serial_factory, clock
        self.events, self.requests = queue.Queue(), queue.Queue()
        self.stopping, self.closing = threading.Event(), threading.Event()
        self.serial = None
        self.decoder = TelemetryDecoder()
        self.frame = None
        self.frame_time = float("-inf")
        self.frame_number = 0
        self.ready = self.active = self.arming = False
        self.busy = False
        self.last_keep = self.run_started = 0.0
        self.expected = None
        self.trace_sink, self.trace = trace_sink, None
        self.motor_view_requested = False
        self.smooth_view_requested = False
        self.last_smooth_request = 0.0
        self.last_local_frame = None
        self.last_local_frame_time = float('-inf')
        self.smooth_readback = None
        self.run_limit = RUN_SECONDS
        self.firmware = None
        self.guard_angle = self.guard_error = 0.0
        self.auto_prepare = auto_prepare

    def submit(self, action, value=None):
        if self.busy or self.closing.is_set() or self.stopping.is_set():
            return False
        self.busy = True
        self.requests.put((action, value))
        return True

    def stop(self):
        self.stopping.set()  # Out-of-band: also interrupts calibration/waits.

    def close(self):
        self.stopping.set()
        self.closing.set()

    def send(self, *lines, emergency=False):
        if not emergency and (self.stopping.is_set() or self.closing.is_set()):
            raise Cancelled()
        if not lines or any(not line or "\n" in line or "\r" in line for line in lines):
            raise ValueError("Each command must be one nonempty ASCII line")
        packet = ("\n".join(lines) + "\n").encode("ascii")
        if self.serial.write(packet) != len(packet):
            raise OSError("串口命令未完整写入")
        if lines != ("LOCAL=KEEP",):
            self.events.put(("log", "发送：" + " → ".join(lines)))

    def clear_requests(self):
        while True:
            try:
                self.requests.get_nowait()
            except queue.Empty:
                return

    def halt(self, message):
        self.active = self.arming = False
        self.expected = None
        self.clear_requests()
        if self.serial is not None:
            self.send("STOP", emergency=True)
            if self.motor_view_requested or self.smooth_view_requested:
                self.send("VIEW=LOCAL", emergency=True)
                self.motor_view_requested = False
                self.smooth_view_requested = False
        self.finish_trace(message)
        self.events.put(("stopped", message))

    def finish_trace(self, reason):
        if self.trace is None:
            return
        record, self.trace = self.trace, None
        record["stop_reason"] = reason
        record["duration_s"] = max(0.0, self.clock() - self.run_started)
        record['position_summary'] = position_summary(record)
        self.events.put(('position_summary', summary_text(record['position_summary'])))
        try:
            path = self.trace_sink(record)
            if path:
                self.events.put(("log", "运行记录已保存：" + path))
        except Exception as exc:
            self.events.put(("log", "记录保存失败（STOP 已发送）：" + str(exc)))

    def local_frame(self):
        return (self.frame is not None and len(self.frame) == 25
                and self.frame[16] in COMPATIBLE_FIRMWARE and self.frame[24] == 8
                and (self.firmware is None or self.frame[16] == self.firmware)
                and self.frame[17] == 3)

    def pump(self):
        if self.stopping.is_set() or self.closing.is_set():
            raise Cancelled()
        available = self.serial.in_waiting
        if available:
            for frame in self.decoder.feed(self.serial.read(min(4096, available))):
                self.frame, self.frame_time = frame, self.clock()
                if frame[24] == 8:
                    self.last_local_frame, self.last_local_frame_time = frame, self.frame_time
                self.frame_number += 1
                self.events.put(("telemetry", frame))
                if self.trace is not None and len(self.trace["frames"]) < 1024:
                    self.trace["frames"].append({"elapsed_s": self.clock() - self.run_started,
                                                   "page": int(frame[24]), "values": list(frame)})
                if self.active or self.arming:
                    if frame[24] == 18 and self.firmware in (1046, 1047, 1048):
                        try:
                            observed = smooth_fields(frame)
                        except ValueError as exc:
                            raise PanelError(str(exc)) from exc
                        req = self.expected
                        if (frame[17] != 3 or frame[8] or frame[9] or frame[7] != 1
                                or frame[20] != 1 or frame[22]
                                or (self.active and frame[10] != 3)
                                or (req is not None and (frame[6] != req.wheel or frame[18] != req.stage
                                    or frame[19] != req.speed))
                                or self.smooth_readback is None
                                or observed['enabled'] != self.smooth_readback['enabled']):
                            raise PanelError('平滑状态/保护/参数发生变化，已停止')
                        self.events.put(('smooth', smooth_text(frame)))
                        if self.smooth_view_requested and not self.motor_view_requested:
                            self.send('VIEW=LOCAL')
                        self.smooth_view_requested = False
                        # Retain the true age of the last angle page. A stream
                        # containing only diagnostics cannot renew angle freshness.
                        self.frame, self.frame_time = self.last_local_frame, self.last_local_frame_time
                        continue
                    if self.motor_view_requested and frame[24] in (0, 1):
                        if frame[16] != self.firmware or frame[17] != 3 or frame[8]:
                            raise PanelError(f"电机诊断故障（I8={frame[8]:.0f}），已停止")
                        sample = motor_diagnostic(frame)
                        self.events.put(("motor", sample))
                        continue  # Only explicitly requested, bounded sampling may use MOTOR.
                    if not self.local_frame():
                        self.ready = False
                        raise PanelError("控制页面/固件发生变化，已停止；请重新准备")
                    if frame[20] != 1 or frame[22] != 0 or frame[7] != 1:
                        self.ready = False
                        raise PanelError(f"IMU/零点异常（I20={frame[20]:.0f}, I22={frame[22]:.0f}），请重新准备")
                    if frame[8] or frame[9] or frame[10] == 4:
                        detail = CONTROL_ERRORS.get(int(frame[9]), "控制故障")
                        raise PanelError(f"{detail}（I8={frame[8]:.0f}, I9={frame[9]:.0f}）")
                    if frame[10] == 3 and frame[18] == 2:
                        progress = frame[1] - self.guard_angle
                        if self.firmware not in (1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048):
                            progress = wrap(progress)
                        if (abs(progress) > 3 and progress * self.guard_error < 0
                                and abs(frame[2]) > abs(self.guard_error) + 3):
                            self.events.put(("log", f"反向运动帧：实际={frame[1]:.3f}°，误差={frame[2]:.3f}°，"
                                             f"角速度={frame[11]:.3f}°/s，计算轮速={list(frame[12:16])}"))
                            raise PanelError("测得整车向目标反方向偏离超过 3°，已发送 STOP；请保留运行记录")
                    if self.active and frame[10] != 3:
                        raise PanelError("固件已停止；再次运行需要点击运行按钮")
                    if self.active and self.expected is not None:
                        req = self.expected
                        if (frame[18] != req.stage or frame[6] != req.wheel
                                or frame[19] != req.speed or abs(frame[0] - req.angle) > 0.002):
                            raise PanelError("运行参数回读发生变化，已停止")
        now = self.clock()
        if self.active or self.arming:
            if now - self.frame_time > FRAME_TIMEOUT:
                self.ready = False
                raise PanelError("超过 0.8 秒没有有效遥测，已停止；请检查蓝牙后重新准备")
            if now - self.run_started >= self.run_limit:
                raise PanelError("0.8 秒方向诊断时限已到，已停止" if self.run_limit == PROBE_SECONDS
                                 else f"本次已到 {self.run_limit:g} 秒，需要再次点击运行")
            if now - self.last_keep >= KEEP_SECONDS:
                self.send("LOCAL=KEEP")
                self.last_keep = now

    def read_smooth_parameters(self, inspection=False):
        version=self.firmware or (int(self.frame[16]) if self.frame is not None else None)
        if version not in (1046, 1047, 1048):
            raise PanelError('平滑参数需可调参数版1046/1047/1048，未修改参数')
        self.send('VIEW=SMOOTHSETUP')
        f=self.wait_for(lambda f:f[24]==19 and f[16]==version and f[15] in SMOOTH_CAPABILITIES
            and f[13]==1 and f[11]==1 and (inspection or
            (f[17]==3 and f[10]==0 and not f[8] and not f[9] and f[20]==1 and not f[22])),3,
            '平滑参数未回读，需重新烧录可调参数版1046/1047/1048；未启动')
        try:
            values = smooth_parameter_fields(f)
            self.parameter_capability = int(f[15])
            return values
        except ValueError as exc:
            raise PanelError(str(exc)) from exc

    def wait_for(self, predicate, timeout, message, after=None):
        """Wait for new readback; two frames avoid accepting a pre-command frame."""
        baseline = self.frame_number
        deadline = self.clock() + timeout
        while self.clock() < deadline:
            self.pump()
            if (self.frame_number >= baseline + 2 and self.frame is not None
                    and (after is None or self.frame_time >= after)
                    and predicate(self.frame)):
                return self.frame
            self.stopping.wait(0.005)
        raise PanelError(message)

    def prepare(self, recalibrate=True):
        self.ready = False
        self.halt("准备中：保持 C 板水平静止，正在检查固件")
        self.send("VIEW=SETUP")
        frame = self.wait_for(lambda f: len(f) == 25 and f[24] == 3, 4,
                              "未收到 SETUP 页面；请检查 COM 口、9600 波特率和固件")
        if frame[16] not in COMPATIBLE_FIRMWARE or frame[10] != 1:
            raise PanelError(f"需要 {REQUIRED_FIRMWARE} Follow_Chassis 低速补偿版；请重新编译烧录，当前版本/角色不匹配")
        self.firmware = int(frame[16])
        self.send("MODE=LOCAL")
        self.wait_for(lambda f: f[24] == 8 and f[17] == 3 and f[10] == 0 and f[7] == 0,
                      3, "MODE=LOCAL 未生效，未启动电机")
        if recalibrate:
            self.events.put(("status", "正在校准：保持 C 板水平静止（通常需数秒）"))
            self.send("IMU=CAL")
            self.wait_for(lambda f: f[24] == 8 and f[20] == 0, 3,
                          "校准未开始，请检查板子后重新准备")
        else:
            self.events.put(('status', '快速准备：沿用已有校准，等待IMU就绪后把当前位置设零'))
        def calibrated(f):
            if f[24] != 8:
                return False
            if f[20] == 2:
                raise PanelError(f"校准出现 IMU 错误 I22={f[22]:.0f}；请保持水平后重新准备")
            return f[20] == 1 and f[22] == 0
        self.wait_for(calibrated, 30 if recalibrate else 15,
                      "IMU尚未就绪；未自动校准，请保持水平静止后重试")
        self.send("LOCAL=ZERO")
        self.wait_for(lambda f: f[24] == 8 and f[7] == 1 and f[10] == 0, 3,
                      "零点设置未成功；请保持板子静止后重新准备")
        self.ready = True
        maximum, seconds = local_limits(self.firmware)
        self.events.put(("ready", f"准备完成：当前位置为0°；固件{self.firmware}支持±{maximum:g}°/{seconds}秒。"
                            "输入角度或圈数、SPEED，点击运行。"))

    def start_run(self, req, run_limit=None):
        if not isinstance(req, RunRequest):
            raise PanelError("运行参数无效")
        try:
            normalized = run_request(req.angle, req.speed, req.stage, req.wheel,
                                     source_speed_limit(), req.ap, req.friction, req.seconds,
                                     req.tolerance, req.exit_tolerance, req.smooth, req.smooth_params)
        except ValueError as exc:
            raise PanelError("运行参数无效：" + str(exc)) from exc
        if req != normalized:
            raise PanelError("运行参数无效")
        if (not self.ready or not self.local_frame()
                or self.clock() - self.frame_time > FRAME_TIMEOUT):
            if self.ready and self.frame is not None and self.frame[24] in (3, 9, 18, 19):
                self.send('VIEW=LOCAL')
                self.wait_for(lambda f:f[24] == 8 and f[7] == 1 and f[10] == 0, 3,
                              'LOCAL页未恢复；零点未自动重设')
            else:
                raise PanelError("请先连接并准备；断线或重启后需要重新准备")
        if self.frame[20] != 1 or self.frame[22] != 0 or self.frame[7] != 1:
            self.ready = False
            raise PanelError("IMU/零点无效，请重新准备")
        maximum, max_seconds = local_limits(self.firmware)
        if self.firmware not in (1046, 1047, 1048) and (req.smooth is not None or req.smooth_params is not None):
            raise PanelError('平滑开关需要1046/1047/1048固件；旧版未发送SMOOTH，未启动')
        if self.firmware not in (1046, 1047, 1048) and req.speed > LEGACY_SPEED_LIMIT:
            raise PanelError('超过700RPM需1046扩展范围版；未启动')
        run_limit = req.seconds if run_limit is None else run_limit
        if abs(req.angle) > maximum or req.seconds > max_seconds:
            raise PanelError(f"固件{self.firmware}仅支持±{maximum:g}°/{max_seconds}秒；多圈/70秒需1040，未启动")
        if not math.isfinite(run_limit) or not 0 < run_limit <= max_seconds:
            raise PanelError("运行时限超出实际固件能力")
        distance = req.angle - self.frame[1]
        if self.firmware not in (1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048):
            distance = wrap(distance)
        if abs(distance) > maximum:
            raise PanelError(f"本次位移超过{maximum:g}°；请分段或重新准备设零，不会自动绕近路")
        # Explicit run/update always stops first. It never changes the origin.
        self.active = self.arming = False
        self.expected = None
        self.send("STOP")
        self.finish_trace("用户点击运行/更新目标，上一运行已停止")
        self.wait_for(lambda f: f[24] == 8 and f[10] == 0 and f[8] == 0 and f[9] == 0,
                      3, "STOP 未回读成功，已取消启动")
        # Manual settings only, with explicit firmware readback BEFORE arming.
        self.send(f"AP={req.ap:.3f}", f"FRIC={req.friction}", "VIEW=LOCALSETUP")
        profile = self.wait_for(lambda f: f[24] == 9 and f[16] == self.firmware
                                and f[10] == 1 and abs(f[0] - req.ap) < 0.002
                                and f[12] == req.friction and f[13] == FRICTION_LIMIT_RAW,
                                3, "AP/FRIC未回读成功，已取消启动；没有驱动电机")
        try:
            current = pair_from_frame(profile)
            wanted = tolerance_pair(req.tolerance, req.exit_tolerance)
        except ValueError as exc:
            raise PanelError('容差回读无效：' + str(exc)) from exc
        commands = tolerance_commands(current, wanted)
        if commands:
            for command in commands:
                self.send(command)
            self.send('VIEW=LOCALSETUP')
            profile = self.wait_for(lambda f:f[24] == 9 and abs(f[2]-wanted[0])<.002
                                    and abs(f[7]-wanted[1])<.002 and f[18] == 0,
                                    3, '容差未完整回读，已取消启动；请检查板上值后重试')
            current = pair_from_frame(profile)
        self.smooth_readback = None
        if self.firmware in (1046, 1047, 1048):
            if req.smooth is not None:
                self.send(f'SMOOTH={int(req.smooth)}')
            self.send('VIEW=SMOOTH')
            observed = self.wait_for(lambda f:f[24] == 18 and f[16] == self.firmware
                and f[17] == 3 and f[10] == 0 and not f[8] and not f[9]
                and f[20] == 1 and not f[22], 3, '平滑设置未回读，已取消启动')
            try:
                self.smooth_readback = smooth_fields(observed)
            except ValueError as exc:
                raise PanelError(str(exc)) from exc
            if req.smooth is not None and self.smooth_readback['enabled'] != req.smooth:
                raise PanelError('平滑开关未按输入生效，已取消启动')
            self.events.put(('smooth', smooth_text(observed)))
        actual_parameters = None
        if req.smooth_params is not None or req.speed > LEGACY_SPEED_LIMIT:
            current_parameters = self.read_smooth_parameters()
            try:
                wanted_parameters=merge_smooth_parameters(current_parameters,req.smooth_params)
                require_smooth_capability(self.parameter_capability,wanted_parameters,req.speed)
            except ValueError as exc:
                raise PanelError(str(exc)) from exc
            if req.smooth_params is not None:
                self.send(smooth_parameter_command(wanted_parameters))
                actual_parameters=self.read_smooth_parameters()
            else:
                actual_parameters=current_parameters
            if not smooth_parameter_match(actual_parameters,wanted_parameters):
                raise PanelError('平滑参数未按输入生效，已取消启动')
            self.events.put(('smooth_parameters',smooth_parameter_text(actual_parameters)))
        settings_readback = {'ap':profile[0], 'friction':profile[12],
                             'tolerance':current[0], 'exit_tolerance':current[1]}
        if self.smooth_readback is not None:
            settings_readback.update(smooth=self.smooth_readback['enabled'], smooth_limits={
                key:self.smooth_readback[key] for key in
                ('accel_limit_rpm_s','decel_limit_rpm_s','jerk_limit_rpm_s2')})
        if actual_parameters is not None:
            settings_readback['smooth_parameters']=actual_parameters
            settings_readback['parameter_capability']=self.parameter_capability
            settings_readback['smooth_limits']={
                'accel_limit_rpm_s':actual_parameters['accel_rpm_s'],
                'decel_limit_rpm_s':actual_parameters['decel_rpm_s'],
                'jerk_limit_rpm_s2':actual_parameters['jerk_rpm_s2']}
        self.events.put(("settings", settings_readback))
        self.send("VIEW=LOCAL")
        self.wait_for(lambda f: f[24] == 8 and f[10] == 0 and f[7] == 1,
                      3, "参数已设置，但LOCAL页未恢复，已取消启动")
        stage = ("DRY", "SINGLE", "ALL")[req.stage]
        self.send(f"WHEEL={req.wheel}", f"STAGE={stage}",
                  f"ANGLE={req.angle:.3f}", f"SPEED={req.speed}")
        self.wait_for(lambda f: f[24] == 8 and f[10] == 0 and f[7] == 1
                      and f[6] == req.wheel and f[18] == req.stage
                      and abs(f[0] - req.angle) < 0.002 and f[19] == req.speed, 3,
                      "ANGLE/SPEED/阶段未回读成功，已取消启动；检查是否仍有其他控制程序")
        self.run_started = self.last_keep = self.clock()
        self.last_smooth_request = self.run_started
        self.run_limit = run_limit
        self.guard_angle = self.frame[1]
        self.guard_error = req.angle - self.frame[1]
        if self.firmware not in (1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048):
            self.guard_error = wrap(self.guard_error)
        self.trace = {"schema": 1, "panel": PANEL_REVISION, "panel_file": str(Path(__file__).resolve()),
                      "request": {"angle": req.angle, "speed": req.speed, "stage": req.stage, "wheel": req.wheel,
                                  "ap": profile[0], "friction_raw": profile[12],
                                  "turns": req.angle / 360., "seconds": req.seconds, 'smooth':req.smooth,
                                  'smooth_params':req.smooth_params},
                      "start_actual_deg": self.guard_angle, "start_error_deg": self.guard_error,
                      'settings_readback':settings_readback,
                      "run_limit_s": run_limit, "frames": []}
        self.send("LOCAL=KEEP", "LOCAL=ON")
        self.arming = True
        self.wait_for(lambda f: f[24] == 8 and f[10] == 3, 2,
                      "启动被拒绝：检查板子是否静止、电调反馈，以及烧录固件的速度上限")
        self.arming, self.active, self.expected = False, True, req
        self.events.put(("running", f"已启动（I10=3），自动发送 KEEP；最多运行 {run_limit:g} 秒"))

    def direction_probe(self, req):
        if req.stage == 0:
            raise PanelError("方向诊断请选择单电机或四轮整车；DRY 不输出电流")
        self.start_run(req, run_limit=PROBE_SECONDS)
        self.capture_motor_and_stop("起步短时方向诊断")

    def sample_running_motor(self):
        """Read the CURRENT run, preserving accumulated PID until the sample.

        No STOP, re-zero, retarget, gain update or ON is sent before readback.
        The existing KEEP/run deadlines remain in force. Stop after sampling.
        """
        if (not self.active or not self.local_frame() or self.frame[10] != 3
                or self.frame[18] not in (1, 2)
                or self.frame[20] != 1 or self.frame[22] != 0 or self.frame[7] != 1
                or self.frame[8] != 0 or self.frame[9] != 0
                or self.clock() - self.frame_time > FRAME_TIMEOUT):
            raise PanelError("末段采样需要正在运行的单电机/四轮会话；没有重新启动电机")
        self.capture_motor_and_stop("运行中末段采样")

    def capture_motor_and_stop(self, context):
        before = {"elapsed_s": self.clock() - self.run_started,
                  "age_s": self.clock() - self.frame_time, "values": list(self.frame)}
        self.smooth_view_requested = False
        self.motor_view_requested = True
        self.send("VIEW=MOTOR")
        frame = self.wait_for(lambda f: f[24] in (0, 1) and f[17] == 3, 0.45,
                              "未及时收到电机采样页，已停止并取消采样")
        sample = motor_diagnostic(frame)
        sample.update(context=context, local_before=before,
                      captured_elapsed_s=self.clock() - self.run_started)
        if self.trace is not None:
            self.trace["motor_sample"] = sample
        self.events.put(("motor", sample))
        self.events.put(("log", "电机回读：" + json.dumps(sample, ensure_ascii=False)))
        self.halt(context + "完成，已发送 STOP；目标/四轮实测转速及选中轮电流已保存")
        self.wait_for(lambda f: f[24] == 8, 2, "已停止，但 LOCAL 页面尚未恢复")

    def run(self):
        try:
            self.serial = self.serial_factory(self.port, 9600)
            self.events.put(("connected", f"已连接 {self.port}；请快速准备设零或明确选择重新校准"))
            if self.auto_prepare:
                self.requests.put(("prepare", None))
            else:
                self.send('STOP', 'VIEW=SETUP')
            while not self.closing.is_set():
                try:
                    self.pump()
                    if (self.active and self.firmware in (1046, 1047, 1048) and not self.busy
                            and not self.motor_view_requested and not self.smooth_view_requested
                            and self.clock()-self.last_smooth_request >= 1.0):
                        self.smooth_view_requested = True
                        self.last_smooth_request = self.clock()
                        self.send('VIEW=SMOOTH')
                    try:
                        action, value = self.requests.get_nowait()
                    except queue.Empty:
                        self.stopping.wait(0.005)
                        continue
                    self.busy = True
                    self.events.put(("busy", action))
                    try:
                        if action == "prepare":
                            self.prepare()
                        elif action == 'prepare_fast':
                            self.prepare(recalibrate=False)
                        elif action == 'tolerances':
                            self.send('VIEW=SETUP')
                            f = self.wait_for(lambda f:f[24] == 3 and f[10] == 1, 3, '容差未回读')
                            self.events.put(('tolerance_inputs', pair_from_frame(f)))
                            self.send('VIEW=LOCAL' if self.ready else 'VIEW=ANGLE')
                            if self.ready:
                                self.wait_for(lambda f:f[24] == 8, 3, '容差已读取，LOCAL页未恢复')
                        elif action == 'smooth_parameters':
                            self.send('STOP')
                            values=self.read_smooth_parameters(inspection=True)
                            self.events.put(('smooth_parameter_inputs',values))
                            self.events.put(('smooth_parameters',smooth_parameter_text(values)))
                            self.send('VIEW=LOCAL' if self.ready else 'VIEW=ANGLE')
                            if self.ready:
                                self.wait_for(lambda f:f[24]==8 and f[7]==1 and f[10]==0,
                                              3,'参数已读取，LOCAL页尚未恢复；零点未重设')
                        elif action == "run":
                            self.start_run(value)
                        elif action == "probe":
                            self.direction_probe(value)
                        elif action == "sample":
                            self.sample_running_motor()
                        else:
                            raise PanelError("未知操作")
                    finally:
                        self.busy = False
                        self.events.put(("idle", None))
                except Cancelled:
                    self.halt("已停止；角度零点保留，运行需要再次点击" if self.ready
                              else "已停止；准备未完成时，请点击重新校准并设零")
                    self.stopping.clear()
                    self.busy = False
                except PanelError as exc:
                    self.halt(str(exc))
                    self.busy = False
                    self.events.put(("error", str(exc)))
        except Exception as exc:
            self.events.put(("error", "串口连接失败/中断：" + str(exc)))
        finally:
            self.ready = self.active = self.arming = False
            self.busy = False
            if self.serial is not None:
                try:
                    self.send("STOP", emergency=True)
                except Exception:
                    pass
                self.finish_trace("连接关闭/串口中断")
                self.serial.close()
                self.serial = None
            self.events.put(("disconnected", "连接已关闭；重新连接不会自动运行电机"))


def wrap(value):
    return (value + 180) % 360 - 180


def format_readback(frame, age=0.0):
    """Keep last values visible; stale/faulted angles are never labelled live."""
    prefix = (f"遥测已过期（{age:.1f} 秒未更新）；以下为最后数据，不代表当前状态：\n"
              if age > FRAME_TIMEOUT else "")
    if len(frame) != 25 or frame[24] != 8:
        page = f"{frame[24]:.0f}" if len(frame) == 25 else "无"
        return prefix + f"正在准备：固件 {frame[16]:.0f}，页面 I24={page}"
    f = frame
    state = {0: "停止", 3: "会话有效", 4: "故障"}.get(f[10], "准备中")
    if f[10] == 3 and f[20] == 1 and not f[22] and all(abs(v) < 0.001 for v in f[12:16]):
        state = "轮速指令已归零，仍在监测" if f[18] != 0 else "DRY计算归零，仍在监测"
    stage = {0: "DRY", 1: "单电机", 2: "四轮"}.get(f[18], "?")
    actual = "实际角（IMU故障冻结值）" if f[20] == 2 else "实际角"
    return prefix + (
        f"目标 {f[0]:.3f}°    {actual} {f[1]:.3f}°    误差 {f[2]:.3f}°\n"
        + (f"累计目标 {f[0]/360:.6f}圈    累计实际 {f[1]/360:.6f}圈（相对设零）\n" if f[16] in (1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048) else "") +
        f"状态 {state}（I10={f[10]:.0f}）    阶段 {stage}    电调 ID {f[6]:.0f}\n"
        f"计算轮速：{f[12]:.1f} / {f[13]:.1f} / {f[14]:.1f} / {f[15]:.1f} RPM\n"
        f"KEEP {f[21]:.0f} ms    会话最长剩余 {f[23]/1000:.1f} s    "
        f"电机故障 I8={f[8]:.0f}    控制故障 I9={f[9]:.0f}\n"
        f"IMU I20={f[20]:.0f} / I22={f[22]:.0f}    零点有效 {f[7]:.0f}")


def main(settings_path=None):
    import tkinter as tk
    from tkinter import messagebox, ttk
    from serial.tools import list_ports

    limit = source_speed_limit()
    settings_path = Path(settings_path) if settings_path is not None else TRACE_DIR.parent/'local_position_settings.json'
    defaults = {'angle':'30','speed':'300','ap':'7','friction':'0','seconds':'70',
                'tolerance':'','exit_tolerance':'','smooth':SMOOTH_LABELS[0]}
    defaults.update({k:'' for k in SMOOTH_PARAMETER_KEYS})
    remembered = dict(defaults)
    preference_warning = ''
    try:
        if settings_path.exists():
            if settings_path.stat().st_size > 8192:
                raise ValueError('LOCAL参数文件过大')
            document = json.loads(settings_path.read_text(encoding='utf-8'))
            values = document['inputs']
            if (type(document.get('schema')) is not int or document['schema'] != 1
                    or set(document) != {'schema','inputs'}
                    or not set(defaults)-{'smooth',*SMOOTH_PARAMETER_KEYS} <= set(values) <= set(defaults)):
                raise ValueError('LOCAL参数文件格式不匹配')
            run_request(values['angle'],values['speed'],0,1,limit,values['ap'],values['friction'],
                        values['seconds'],values['tolerance'],values['exit_tolerance'],values.get('smooth'),
                        [values.get(k,'') for k in SMOOTH_PARAMETER_KEYS])
            remembered.update({k:str(v) for k,v in values.items()})
            choice = smooth_choice(values.get('smooth'))
            remembered['smooth'] = SMOOTH_LABELS[0] if choice is None else SMOOTH_LABELS[1 if choice else 2]
    except (OSError, ValueError, TypeError, KeyError) as exc:
        preference_warning = '参数记忆未载入，输入使用初始值：'+str(exc)
    root = tk.Tk()
    root.title(f"LOCAL定位 · 面板{PANEL_REVISION}（兼容1034～1048；±5圈/70秒按固件）")
    root.geometry("1120x930")
    root.minsize(760, 600)
    root.columnconfigure(0, weight=1)
    worker = None
    closing = False
    switch_target = None
    port = tk.StringVar(value="COM6")
    angle, speed = tk.StringVar(value=remembered['angle']), tk.StringVar(value=remembered['speed'])
    turns, seconds = tk.StringVar(value=f"{float(remembered['angle'])/360:.6f}"), tk.StringVar(value=remembered['seconds'])
    syncing = False
    def sync_target(unit):
        nonlocal syncing
        if syncing:
            return
        syncing = True
        try:
            value = target_degrees(angle.get() if unit == "degrees" else turns.get(), unit)
            if unit == "degrees":
                turns.set(f"{value/360:.6f}".rstrip("0").rstrip("."))
            else:
                angle.set(f"{value:.3f}".rstrip("0").rstrip("."))
        except ValueError:
            (turns if unit == "degrees" else angle).set("")
        finally:
            syncing = False
    angle.trace_add("write", lambda *_: sync_target("degrees"))
    turns.trace_add("write", lambda *_: sync_target("turns"))
    ap, friction = tk.StringVar(value=remembered['ap']), tk.StringVar(value=remembered['friction'])
    tol, exit_tol = tk.StringVar(value=remembered['tolerance']), tk.StringVar(value=remembered['exit_tolerance'])
    smooth = tk.StringVar(value=remembered['smooth'])
    smooth_parameter_vars=[tk.StringVar(value=remembered[k]) for k in SMOOTH_PARAMETER_KEYS]
    smooth_status = tk.StringVar(value='平滑定位默认沿用；运行前停车设置并回读')
    result_status = tk.StringVar(value='容差留空沿用板上值；停车后自动汇总末段结果')
    stage, wheel = tk.StringVar(value="DRY（只计算）"), tk.StringVar(value="1")
    status = tk.StringVar(value=preference_warning or '先连接，再快速准备设零；输入参数会记忆，不记忆运行状态')
    readback = tk.StringVar(value="等待遥测")
    motor_readback = tk.StringVar(value="短时方向诊断尚未采集电机回读")

    box = ttk.Frame(root, padding=14)
    box.grid(sticky="nsew")
    box.columnconfigure(1, weight=1)
    ttk.Label(box, text="蓝牙串口").grid(row=0, column=0, sticky="w")
    ports = ttk.Combobox(box, textvariable=port, width=12)
    ports.grid(row=0, column=1, sticky="w", padx=8)
    def refresh():
        ports["values"] = [p.device for p in list_ports.comports()]
    ttk.Button(box, text="刷新串口", command=refresh).grid(row=0, column=2, padx=4)

    def connect():
        nonlocal worker
        if worker is not None and worker.is_alive():
            return
        if not re.fullmatch(r"COM\d+", port.get().strip(), re.IGNORECASE):
            messagebox.showerror("串口", "请选择 COM6 这样的串口名称")
            return
        worker = LocalWorker(port.get().strip().upper(), auto_prepare=False)
        worker.start()
        connect_button.configure(state="disabled")
        run_button.configure(state="disabled")
        probe_button.configure(state="disabled")
        sample_button.configure(state="disabled")
        prepare_button.configure(state="disabled")
        status.set("连接中，不自动校准；连接后快速准备设零")

    connect_button = ttk.Button(box, text="连接（不校准）", command=connect)
    connect_button.grid(row=0, column=3, padx=4)
    def disconnect():
        if worker is not None:
            worker.close()
    ttk.Button(box, text="断开", command=disconnect).grid(row=0, column=4)

    ttk.Label(box, text="ANGLE（度）").grid(row=1, column=0, pady=(20, 8), sticky="w")
    ttk.Entry(box, textvariable=angle, width=12).grid(row=1, column=1, padx=8, pady=(20, 8), sticky="w")
    target_buttons = ttk.Frame(box)
    target_buttons.grid(row=1, column=4)
    for value in ('+10','0','-10'):
        ttk.Button(target_buttons, text=value+'°', width=4,
                   command=lambda v=value:angle.set(v)).pack(side='left')
    ttk.Label(box, text="SPEED（RPM 上限）").grid(row=1, column=2, pady=(20, 8))
    ttk.Entry(box, textvariable=speed, width=12).grid(row=1, column=3, padx=8, pady=(20, 8), sticky="w")
    ttk.Label(box, text="运行阶段").grid(row=2, column=0, pady=6, sticky="w")
    ttk.Combobox(box, textvariable=stage, values=list(STAGES), state="readonly", width=18).grid(
        row=2, column=1, padx=8, sticky="w")
    ttk.Label(box, text="电调 ID（单电机）").grid(row=2, column=2)
    ttk.Combobox(box, textvariable=wheel, values=(1, 2, 3, 4), state="readonly", width=10).grid(
        row=2, column=3, padx=8, sticky="w")
    ttk.Label(box, text="AP（角度外环）").grid(row=3, column=0, pady=6, sticky="w")
    ttk.Entry(box, textvariable=ap, width=12).grid(row=3, column=1, padx=8, sticky="w")
    ttk.Label(box, text="FRIC（低速电流raw，0关闭）").grid(row=3, column=2)
    ttk.Entry(box, textvariable=friction, width=12).grid(row=3, column=3, padx=8, sticky="w")
    ttk.Label(box, text="圈数（与ANGLE双向换算）").grid(row=4, column=0, pady=6, sticky="w")
    ttk.Entry(box, textvariable=turns, width=12).grid(row=4, column=1, padx=8, sticky="w")
    ttk.Label(box, text="单次时限1～70秒").grid(row=4, column=2)
    ttk.Entry(box, textvariable=seconds, width=12).grid(row=4, column=3, padx=8, sticky="w")
    tolerance_row = ttk.Frame(box)
    tolerance_row.grid(row=5, column=0, columnspan=5, sticky='w', pady=8)
    ttk.Label(tolerance_row, text='到位/退出容差°').pack(side='left')
    ttk.Entry(tolerance_row, textvariable=tol, width=6).pack(side='left', padx=4)
    ttk.Entry(tolerance_row, textvariable=exit_tol, width=6).pack(side='left', padx=4)
    def fill_tolerance(a,b):
        if worker is not None and (worker.active or worker.arming or worker.busy):
            status.set('先停车，再选择容差输入')
            return
        tol.set(a);exit_tol.set(b)
        status.set('仅填容差输入，运行前停车下发并回读；未启动')
    ttk.Button(tolerance_row, text='标准2/4', command=lambda:fill_tolerance('2','4')).pack(side='left')
    ttk.Button(tolerance_row, text='候选0.5/0.8', command=lambda:fill_tolerance('.5','.8')).pack(side='left', padx=4)
    def read_tolerance():
        if worker is not None and not worker.active and not worker.busy:
            worker.submit('tolerances')
    ttk.Button(tolerance_row, text='读取容差', command=read_tolerance).pack(side='left')
    ttk.Label(tolerance_row, text='留空沿用；不自动调参').pack(side='left', padx=8)
    smooth_row = ttk.Frame(box)
    smooth_row.grid(row=6, column=0, columnspan=5, sticky='w', pady=4)
    ttk.Label(smooth_row, text='平滑定位').pack(side='left')
    ttk.Combobox(smooth_row, textvariable=smooth, values=SMOOTH_LABELS,
                 state='readonly', width=15).pack(side='left', padx=6)
    ttk.Label(smooth_row, textvariable=smooth_status, wraplength=650).pack(side='left')
    parameter_box=ttk.Frame(box)
    parameter_box.grid(row=7,column=0,columnspan=5,sticky='w',pady=3)
    def read_parameters():
        if worker is not None and not worker.active and not worker.arming and not worker.busy:
            worker.submit('smooth_parameters')
    smooth_parameter_controls(parameter_box,smooth_parameter_vars,read_parameters)

    buttons = ttk.Frame(box)
    buttons.grid(row=8, column=0, columnspan=5, sticky="ew", pady=8)
    def remember_inputs():
        values = dict(zip(defaults, (angle.get(),speed.get(),ap.get(),friction.get(),seconds.get(),tol.get(),exit_tol.get(),smooth.get())))
        values.update({k:v.get() for k,v in zip(SMOOTH_PARAMETER_KEYS,smooth_parameter_vars)})
        run_request(values['angle'],values['speed'],0,1,limit,values['ap'],values['friction'],
                    values['seconds'],values['tolerance'],values['exit_tolerance'],values['smooth'],
                    [values[k] for k in SMOOTH_PARAMETER_KEYS])
        settings_path.parent.mkdir(parents=True, exist_ok=True)
        atomic_json(settings_path, {'schema':1,'inputs':values})
    def run_clicked(action="run"):
        if worker is None or not worker.is_alive():
            return
        try:
            req = run_request(angle.get(), speed.get(), STAGES[stage.get()], int(wheel.get()), limit,
                              ap.get(), friction.get(), seconds.get(), tol.get(), exit_tol.get(), smooth.get(),
                              [v.get() for v in smooth_parameter_vars])
        except ValueError as exc:
            messagebox.showerror("输入", str(exc))
            return
        try:
            remember_inputs()
        except (OSError, ValueError) as exc:
            messagebox.showerror('参数未保存', str(exc))
            return
        run_button.configure(state="disabled")
        probe_button.configure(state="disabled")
        sample_button.configure(state="disabled")
        prepare_button.configure(state="disabled")
        motor_readback.set("正在采集新的短时电机回读" if action == "probe"
                           else "正常运行；末段卡住时可点击“末段采样并停车”，保留实测转速和电流")
        worker.submit(action, req)
        status.set("正在停车并设置新目标；零点保持原来的朝向")
    run_button = ttk.Button(buttons, text="运行 / 更新目标", command=run_clicked, state="disabled")
    run_button.grid(row=0, column=0, padx=(0, 12), sticky='w')
    def stop_clicked(event=None):
        if worker is not None:
            worker.stop()
        status.set("正在停止")
    tk.Button(buttons, text="停止（Esc）", command=stop_clicked, bg="#c62828", fg="white",
              font=("Microsoft YaHei UI", 12, "bold"), padx=20, pady=6).grid(row=0, column=1, padx=8)
    probe_button = ttk.Button(buttons, text="0.8秒方向诊断", command=lambda: run_clicked("probe"), state="disabled")
    probe_button.grid(row=0, column=2, padx=8)
    def sample_clicked():
        if worker is not None and worker.is_alive() and worker.active and not worker.busy:
            run_button.configure(state="disabled")
            probe_button.configure(state="disabled")
            sample_button.configure(state="disabled")
            prepare_button.configure(state="disabled")
            worker.submit("sample")
            status.set("采集当前电机读数，随后发送STOP；不会重新启动或修改目标")
    sample_button = ttk.Button(buttons, text="末段采样并停车", command=sample_clicked, state="disabled")
    sample_button.grid(row=0, column=3, padx=8)
    def prepare_clicked():
        if worker is not None and worker.is_alive():
            run_button.configure(state="disabled")
            probe_button.configure(state="disabled")
            sample_button.configure(state="disabled")
            prepare_button.configure(state="disabled")
            worker.submit("prepare")
            status.set("准备中：重新校准，并把当前位置设为 0°")
    prepare_button = ttk.Button(buttons, text="重新校准并设零", command=prepare_clicked, state="disabled")
    prepare_button.grid(row=1, column=1, padx=8, pady=(8,0))
    def prepare_fast():
        if worker is not None and not worker.busy and not worker.active:
            worker.submit('prepare_fast')
    fast_button = ttk.Button(buttons, text='快速准备设零', command=prepare_fast, state='disabled')
    fast_button.grid(row=1, column=0, pady=(8,0), sticky='w')
    def switch_panel():
        nonlocal switch_target
        if worker is not None and (worker.active or worker.arming or worker.busy):
            status.set('先停止并等记录保存后，再转FOLLOW')
            return
        switch_target = 'dual_follow_panel.py'
        close_window()
    ttk.Button(box, text='转FOLLOW', command=switch_panel).grid(row=2, column=4)
    root.bind("<Escape>", stop_clicked)

    ttk.Label(box, textvariable=status, wraplength=730, foreground="#174a7e").grid(
        row=9, column=0, columnspan=5, sticky="w", pady=12)
    ttk.Label(box, textvariable=readback, wraplength=730, justify="left", font=("Microsoft YaHei UI", 11)).grid(
        row=10, column=0, columnspan=5, sticky="w", pady=8)
    ttk.Label(box, textvariable=motor_readback, wraplength=800, justify="left", foreground="#174a7e").grid(
        row=11, column=0, columnspan=5, sticky="w", pady=5)
    ttk.Label(box, text="连接不校准；快速准备沿用已有校准并设置当前0°；重新校准需点对应按钮。\n"
              "四轮测得反向偏离超过3°会发送STOP；电脑监控有通信延迟，不保证实物只偏离3°。"
              "达到目标轮速归零，但会话继续监测至设定时限；不保证70秒内一定完成5圈。记录在D盘。",
              wraplength=900).grid(row=12, column=0, columnspan=5, sticky="w", pady=10)
    ttk.Label(box, textvariable=result_status, wraplength=900, foreground='#14532d').grid(row=14, column=0, columnspan=5, sticky='w')
    log = tk.Text(box, height=10, width=90, state="disabled", font=("Consolas", 9))
    log.grid(row=13, column=0, columnspan=5, sticky="nsew")
    box.rowconfigure(13, weight=1)
    root.rowconfigure(0, weight=1)

    def append_log(message):
        log.configure(state="normal")
        log.insert("end", time.strftime("%H:%M:%S ") + message + "\n")
        if int(log.index("end-1c").split(".")[0]) > 120:
            log.delete("1.0", "2.0")
        log.see("end")
        log.configure(state="disabled")

    def poll():
        if worker is not None:
            for _ in range(200):
                try:
                    kind, value = worker.events.get_nowait()
                except queue.Empty:
                    break
                if kind == "telemetry":
                    if value[24] != 18:
                        readback.set(format_readback(value))
                elif kind == 'smooth':
                    smooth_status.set(value)
                elif kind == 'smooth_parameters':
                    smooth_status.set(value)
                elif kind == 'smooth_parameter_inputs':
                    for var,key in zip(smooth_parameter_vars,SMOOTH_PARAMETER_KEYS):var.set(f'{value[key]:g}')
                    status.set('已读取平滑参数，仅回填输入；运行前停车下发并核对')
                elif kind == "motor":
                    rpm = " / ".join(f"{v:.1f}" for v in value["raw_measured_rpm"])
                    context = value.get("context", "电机采样")
                    motor_readback.set(f"{context}：原始目标 {value['raw_target_rpm']:.1f} RPM；"
                                       f"四轮原始实测 {rpm} RPM；"
                                       f"ID{value['wheel']} 电流指令 {value['selected_current_raw']:.0f} raw（非安培）")
                elif kind == "settings":
                    append_log(f"参数已确认：AP={value['ap']:.3f}；FRIC={value['friction']:.0f}；容差{value['tolerance']:g}/{value['exit_tolerance']:g}°")
                elif kind == 'tolerance_inputs':
                    tol.set(f'{value[0]:g}');exit_tol.set(f'{value[1]:g}')
                    status.set('已读取板上容差；未修改参数')
                elif kind == 'position_summary':
                    result_status.set(value)
                    append_log(value)
                elif kind in ("busy", "idle"):
                    run_button.configure(state="normal" if worker.ready and not worker.busy else "disabled")
                    probe_button.configure(state="normal" if worker.ready and not worker.busy else "disabled")
                    prepare_button.configure(state="normal" if worker.serial is not None and not worker.busy
                                             else "disabled")
                else:
                    append_log(value)
                    if kind != "log":
                        status.set(value)
                    if kind in ("ready", "running", "stopped", "error"):
                        run_button.configure(state="normal" if worker.ready and not worker.busy else "disabled")
                        probe_button.configure(state="normal" if worker.ready and not worker.busy else "disabled")
                        prepare_button.configure(state="normal" if worker.serial is not None and not worker.busy
                                                 else "disabled")
                    elif kind == "disconnected":
                        connect_button.configure(state="normal")
                        run_button.configure(state="disabled")
                        probe_button.configure(state="disabled")
                        prepare_button.configure(state="disabled")
            if worker.frame is not None and time.monotonic() - worker.frame_time > FRAME_TIMEOUT:
                readback.set(format_readback(worker.frame, time.monotonic() - worker.frame_time))
            sample_button.configure(state="normal" if worker.active and not worker.busy
                                    and worker.expected is not None and worker.expected.stage in (1, 2)
                                    else "disabled")
            fast_button.configure(state='normal' if worker.serial is not None and not worker.busy
                                  and not worker.active and not worker.arming else 'disabled')
            prepare_button.configure(state='normal' if worker.serial is not None and not worker.busy
                                     and not worker.active and not worker.arming else 'disabled')
        if closing and (worker is None or not worker.is_alive()):
            if switch_target is not None:
                launch_other_panel(__file__, switch_target)
            root.destroy()
            return
        root.after(50, poll)

    def close_window():
        nonlocal closing
        closing = True
        if worker is not None:
            worker.close()
        try:
            remember_inputs()
        except (OSError, ValueError):
            pass
        status.set("正在发送 STOP 并关闭串口")
    root.protocol("WM_DELETE_WINDOW", close_window)
    refresh()
    poll()
    root.mainloop()


if __name__ == "__main__":
    main()
