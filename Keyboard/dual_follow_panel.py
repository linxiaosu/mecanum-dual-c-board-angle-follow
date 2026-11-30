"""1038..1048 dual-board DRY / SINGLE / ALL panel. Import opens no hardware.

Only the worker owns COM. No automatic calibration, rearm or tuning.
Uses this panel's decoder with explicit legacy compatibility.
"""
from dataclasses import asdict, dataclass, replace
from imu_capture import TrialStore, TraceCollector, BulkCollector, export_trial, wall_now, atomic_json
from pathlib import Path
import importlib.util
import hashlib
import platform
import sys
import json
import math
import os
import queue
import re
import threading
import tempfile
import time
from position_test_support import (tolerance_pair, pair_from_frame, tolerance_commands,
                                   position_summary, summary_text, launch_other_panel,
                                   smooth_choice, smooth_fields, smooth_text, SMOOTH_LABELS,
                                   track_fields, track_text,
                                   smooth_parameters, merge_smooth_parameters, smooth_parameter_command,
                                   smooth_parameter_fields, smooth_parameter_match, smooth_parameter_text,
                                   smooth_parameter_controls, SMOOTH_PARAMETER_KEYS,
                                   SMOOTH_CAPABILITIES, require_smooth_capability,
                                   LEGACY_SPEED_LIMIT, EXTENDED_SPEED_LIMIT)

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
_decoder_source = HERE / "keyboard_bridge.py"
_spec = importlib.util.spec_from_file_location("_dual_panel_bridge", _decoder_source)
_bridge = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_bridge)
# Private decoder namespace; historical firmware packages stay unchanged.
_bridge.FRAME_FLOATS[1039] = 25
_bridge.FRAME_FLOATS[1040] = 25
_bridge.FRAME_FLOATS[1041] = 25
_bridge.FRAME_FLOATS[1042] = 25
_bridge.FRAME_FLOATS[1043] = 25
_bridge.FRAME_FLOATS[1044] = 25
_bridge.FRAME_FLOATS[1045] = 25
_bridge.FRAME_FLOATS[1046] = 25
_bridge.FRAME_FLOATS[1047] = 25
_bridge.FRAME_FLOATS[1048] = 25
TelemetryDecoder, open_serial = _bridge.TelemetryDecoder, _bridge.open_serial
LOG_DIR = PROJECT / "data/dual_runs"
SETTINGS_PATH = LOG_DIR.parent / "dual_follow_settings.json"
FRAME_TIMEOUT = 0.8
# A page20 braking observation may justify ONE direction-anchor rebase only.
# PC receive times are not board timestamps, so keep this narrower than the
# generic frame timeout and never extend it from intervening ANGLE frames.
BRAKE_GUARD_OBSERVATION_SECONDS = 0.3
READY_WAIT_SECONDS = 15.0
VIEW_RETRY_SECONDS = 0.9
VIEW_RETRIES = 2
PAGES = {0: "MOTOR", 1: "MOTOR", 2: "ANGLE", 3: "SETUP", 7: "车板故障",
         10: "CAN状态", 11: "FOLLOWSETUP", 12: "手板状态", 13: "手板故障", 14: "车板原始样本", 15: "手板原始样本", 16: "采样基线", 17: "诊断传输状态", 18: "平滑定位状态", 19: "平滑参数", 20: "跟随控制"}
VIEW_PAGES = {"VIEW=" + name: page for name, page in
              (("SETUP", 3), ("FOLLOWSETUP", 11), ("REMOTE", 12), ("ANGLE", 2),
               ("TRACEINFO", 16), ("TRACESTATUS", 17), ("REMOTEFAULT", 13),
               ("FAULT", 7), ("CAN", 10), ("MOTOR", 0), ("SMOOTH", 18), ("SMOOTHSETUP",19), ("TRACK",20))}


def parking_wait(f):
    """Temporary readiness only; never used to relax running guards."""
    page = int(f[24])
    if page == 12:
        if f[20] != 1 or not 0 <= f[11] <= 1000 or not f[5]:
            return "等待新鲜手板诊断；保持两板连接、放平静止"
        if f[0] == 0 and f[1] == 0:
            return "手板正在校准；保持放平静止，不必反复Reset"
    if page in (2, 11) and f[20] == 0 and f[22] == 0:
        return "车板正在校准；保持放平静止"
    return ""


def parking_blocker(f):
    page = int(f[24])
    if f[8]:
        return f"车板电机故障{f[8]:g}；请查看故障记录"
    if page == 12:
        if f[7] != 1:
            return "接入板角色不是车板1"
        if f[5] and f[5] not in (1038, 1039, 1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048):
            return f"手板版本{f[5]:g}不支持"
        if f[5] and (f[16] in (1043, 1044, 1045, 1046, 1047, 1048) or f[5] in (1044, 1045, 1046, 1047, 1048)) and f[5] != f[16]:
            return f"本轮要求{f[16]:g}，手板版本{f[5]:g}；两板版本不一致"
        if f[20] == 1 and 0 <= f[11] <= 1000 and (f[0] == 2 or f[1]):
            return "；".join(remote_failures(f))
    elif page in (2, 11) and (f[20] == 2 or f[22]):
        return f"车板IMU故障{IMU_ERRORS.get(int(f[22]), str(f[22]))}({f[22]:g})"
    if page in (2, 11, 12) and f[9]:
        return f"车板跟随故障{AF_ERRORS.get(int(f[9]), '未知')}({f[9]:g})"
    return ""


def save_preparation_check(record):
    folder = LOG_DIR / "preparation_checks"
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / (time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns()}.json")
    atomic_json(path, record)
    return str(path)


@dataclass(frozen=True)
class Settings:
    stage: int = 0
    wheel: int = 1
    speed: int = 100
    ap: float = 7.0
    friction: int = 0
    seconds: int = 60
    ground: bool = False
    tolerance: float | None = None
    exit_tolerance: float | None = None
    smooth: bool | None = None
    smooth_params: tuple | None = None


def settings(stage=0, wheel="1", speed="100", ap="7", friction="0", seconds="60", ground=False,
             tolerance=None, exit_tolerance=None, smooth=None, smooth_params=None):
    def integer(value, low, high, name):
        value = str(value).strip()
        if not re.fullmatch(r"\d{1,4}", value) or not low <= int(value) <= high:
            raise ValueError(f"{name}范围 {low}～{high}（整数）")
        return int(value)
    if type(stage) is not int or stage not in (0, 1, 2) or not isinstance(ground, bool) or (ground and stage != 2):
        raise ValueError("阶段必须为DRY/SINGLE/ALL；落地只能使用ALL")
    ap = str(ap).strip()
    if not re.fullmatch(r"\d{1,2}(?:\.\d{1,3})?", ap) or not 0 <= float(ap) <= 30:
        raise ValueError("AP范围0～30，最多3位小数")
    atol, aexit = tolerance_pair(tolerance, exit_tolerance)
    return Settings(stage, integer(wheel, 1, 4, "电机ID"),
                    integer(speed, 1, EXTENDED_SPEED_LIMIT, "RPM上限"), float(ap),
                    integer(friction, 0, 600, "FRIC raw"),
                    integer(seconds, 1, 60, "单次秒数"), ground, atol, aexit, smooth_choice(smooth), smooth_parameters(smooth_params))


DEFAULT_USER_SETTINGS = Settings(speed=300, ap=7., friction=550, seconds=50)


def profile_settings(current, ground=False):
    """Only change the physical profile; never replace the operator's numbers."""
    return settings(**asdict(replace(current, stage=2, ground=ground)))


def load_preferences(path=SETTINGS_PATH):
    """Input values only. A file can never restore a connection or an armed run."""
    path = Path(path)
    try:
        if path.stat().st_size > 8192:
            raise ValueError("参数文件过大")
        document = json.loads(path.read_text(encoding="utf-8"))
        if (not isinstance(document, dict) or set(document) != {"schema", "settings"}
                or type(document["schema"]) is not int or document["schema"] != 1
                or not isinstance(document["settings"], dict)
                or not (set(asdict(Settings()))-{"tolerance", "exit_tolerance", "smooth", "smooth_params"}
                        <= set(document["settings"]) <= set(asdict(Settings())))):
            raise ValueError("参数文件格式不匹配")
        return settings(**document["settings"]), ""
    except FileNotFoundError:
        return DEFAULT_USER_SETTINGS, ""
    except (OSError, ValueError, TypeError, RecursionError) as exc:
        return DEFAULT_USER_SETTINGS, "参数记忆未载入，使用初始输入值（未连接）：" + str(exc)


def save_preferences(req, path=SETTINGS_PATH):
    req = settings(**asdict(req))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    # Same-directory replacement keeps an interrupted save from truncating the old file.
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                         prefix=path.stem + "_", suffix=".tmp", delete=False) as stream:
            temporary = Path(stream.name)
            json.dump({"schema": 1, "settings": asdict(req)}, stream,
                      ensure_ascii=False, indent=2, allow_nan=False)
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return path


def stage_name(req):
    return "落地低速ALL" if req.ground else {0: "DRY", 1: "单电机SINGLE", 2: "四轮架空ALL"}[req.stage]


def member_mask(req):
    return 15 if req.stage == 2 else (1 << (req.wheel - 1))


def check_start_confirmation(req, prepared, confirmed, ground_confirmed):
    if prepared != req:
        raise ValueError("请先一键准备；更改输入后也需要重新准备")
    if req.stage and not confirmed:
        raise ValueError("启动前请勾选本阶段安全确认")
    if req.ground and not ground_confirmed:
        raise ValueError("先完成架空检查，再勾选落地额外确认；不自动跳过")


def wrap(value):
    return (value + 180.) % 360. - 180.


class PanelError(Exception):
    pass


class Cancelled(Exception):
    pass


def valid_frame(f):
    return len(f) == 25 and all(math.isfinite(v) for v in f) and f[16] in (1038, 1039, 1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048)


IMU_ERRORS = {0: "OK", 1: "IO读取", 2: "TIMING采样时序", 3: "TILT倾角", 4: "RANGE范围", 5: "TEMPERATURE温度"}
AF_ERRORS = {0: "无", 1: "IMU/有效角标志", 2: "LINK控制链路超时", 3: "SESSION会话", 4: "对齐超时", 5: "启动时移动", 6: "BUS通信", 7: "MOTOR电机", 8: "STOP停止", 12: "运行硬时限", 13: "角度上限", 14: "角度跳变"}

def remote_failures(f, expected_version=None, expected_boot=None, idle=False, active=False):
    """Describe the same gate used by preflight and running checks; no retries/recovery."""
    if not valid_frame(f):
        return ["未取得支持的完整25通道遥测"]
    if f[24] != 12:
        return [f"收到页面{f[24]:g}，需要手板状态页12"]
    errors = []
    if f[17] != 3: errors.append(f"车板模式{f[17]:g}，需要FOLLOW=3")
    if f[7] != 1: errors.append(f"接入板角色{f[7]:g}，需要车板=1")
    if f[5] not in (1038,1039,1040,1041,1042,1043,1044,1045, 1046, 1047, 1048): errors.append(f"手板版本{f[5]:g}不支持/未收到")
    if (f[5] in (1046, 1047, 1048) or f[16] in (1046, 1047, 1048)) and f[5] != f[16]:
        errors.append(f"{max(f[16],f[5]):g}要求两板同版，车板/手板为{f[16]:g}/{f[5]:g}")
    if (f[5] == 1045 or f[16] == 1045) and f[5] != f[16]:
        errors.append(f"1045要求两板同版，车板/手板为{f[16]:g}/{f[5]:g}")
    if f[5] == 1044 and f[16] != 1044:
        errors.append(f"1044要求两板同版，车板/手板为{f[16]:g}/{f[5]:g}")
    if expected_version is not None and f[5] != expected_version:
        errors.append(f"手板版本{f[5]:g}，本轮要求{expected_version}")
    if (f[0],f[1],f[2]) != (1.,0.,1.):
        state = {0:"校准中",1:"READY",2:"ERROR"}.get(f[0],str(f[0]))
        text = f"手板IMU {state}/{IMU_ERRORS.get(int(f[1]),str(f[1]))}({f[1]:g})/健康{f[2]:g}"
        if f[3] and f[12] >= 0: text += f"，首错模长{f[12]:.3f}m/s²、原始倾角{f[13]:.2f}°"
        errors.append(text)
    if f[20] != 1: errors.append(f"手板诊断新鲜度{f[20]:g}（0未收到/2过期）")
    if not 0 <= f[11] <= 1000: errors.append(f"手板诊断年龄{f[11]:g}ms，要求0～1000ms")
    if not 0 <= f[21] < 150: errors.append(f"控制链路年龄{f[21]:g}ms，要求小于150ms")
    if expected_boot is not None and (f[18],f[19]) != expected_boot:
        errors.append("手板启动标识变化，不能沿用本轮基线")
    if f[8]: errors.append(f"车板电机故障{f[8]:g}")
    if f[9]: errors.append(f"车板跟随故障{AF_ERRORS.get(int(f[9]),'未知')}({f[9]:g})")
    if idle and f[10] != 0: errors.append(f"跟随状态{f[10]:g}，准备要求IDLE=0")
    if active and f[10] != 3: errors.append(f"跟随状态{f[10]:g}，运行要求ACTIVE=3")
    return errors


def save_trace(record):
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    if record.get("sample_folder"):
        kind = "diagnostics" if "stop_diagnostics" in record["tool"] else "run"
        path = Path(record["sample_folder"]) / f'{record["sample_id"]}_{kind}.json'
    else:
        path = LOG_DIR / (time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns()}.json")
    if path.exists():
        raise FileExistsError(str(path))
    atomic_json(path, record)
    return str(path)


def can_status_fields(f):
    """Page10 follows FA_Telemetry(view9), with transport counters filled by main."""
    if not valid_frame(f) or f[24] != 10 or f[7] not in (1, 2):
        raise ValueError("需要支持版本的完整CAN状态页10及有效板角色")
    fields = {name: int(f[index]) for index, name in (
        (0, "control_rx_low16"), (1, "control_tx_low16"), (2, "busy_low16"),
        (3, "arbitration_low16"), (4, "tx_error_low16"), (5, "overflow_low16"),
        (6, "selected_wheel"), (7, "role"), (8, "motor_fault"),
        (9, "af_fault"), (10, "af_state"), (11, "control_peer_age_ms"),
        (12, "peer_flags_raw"), (13, "peer_sequence"), (18, "queue_depth"),
        (19, "queue_peak"), (20, "failed_latch"), (21, "control_tx_age_ms"),
        (22, "stale_low16"), (23, "invalid_low16"))}
    fields["session"] = int(f[14]) | (int(f[15]) << 16)
    return fields


def save_can_status(record):
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    path = LOG_DIR / ("can_status_" + time.strftime("%Y%m%d_%H%M%S") + f"_{time.time_ns()}.json")
    if path.exists():
        raise FileExistsError(str(path))
    atomic_json(path, record)
    return str(path)


class FollowWorker(threading.Thread):
    def __init__(self, port, serial_factory=open_serial, clock=time.monotonic,
                 trace_sink=save_trace, trial_store=None, check_sink=None):
        super().__init__(daemon=True)
        self.port, self.serial_factory, self.clock = port, serial_factory, clock
        self.trace_sink = trace_sink
        self.check_sink, self.check_record = check_sink, None
        self.preparation_failed = False
        self.quick_requested = False
        self.settings_readback = {}
        self.events, self.requests = queue.Queue(), queue.Queue()
        self.stopping, self.closing = threading.Event(), threading.Event()
        self.serial = None
        self.decoder = TelemetryDecoder()
        self.frame = None
        self.frame_time = float("-inf")
        self.frame_number = 0
        self.prepared = None
        self.active = self.arming = self.busy = False
        self.run_started = 0.0
        self.page_switch = 0.0
        self.page_index = 0
        self.smooth_restore_pending = False
        self.track_restore_pending = False
        self.track_page_next = True
        self.track_guard_evidence = None
        self.peer_boot = None
        self.firmware = None
        self.peer_firmware = None
        self.trace = None
        self.direction_anchor = None
        self.last_trace_path = None
        self.trial_store = trial_store if trial_store is not None else TrialStore(LOG_DIR / "samples")
        self.trial = None
        self.trial_finalized = True
        self.run_saved = False
        self.trace_baseline = {}
        self.raw_collector = None
        self.bulk_collector = None
        self.pc_quality = {"read_calls": 0, "bytes": 0, "telemetry_frames": 0,
                           "max_read_gap_s": 0.0, "last_read_s": None, "bulk_sessions": []}

    def submit(self, action, value=None):
        if action not in ("prepare", "recheck", "start", "tolerances", "remote", "fault", "car_fault", "pipeline", "can_status", "smooth_parameters"):
            raise ValueError("Unknown panel action")
        # Repeated clicks cannot queue another future run or configuration.
        if self.busy or self.active or self.arming or self.closing.is_set() or self.stopping.is_set():
            return False
        self.busy = True
        self.requests.put((action, value))
        return True

    def stop(self):
        self.quick_requested = False
        self.stopping.set()  # Priority cancellation, not a queued command.

    def quick_finish(self):
        if not self.active or self.arming or self.busy:
            return False
        self.quick_requested = True
        self.stopping.set()
        return True

    def close(self):
        self.quick_requested = False
        self.closing.set()
        self.stopping.set()

    def clear_requests(self):
        while True:
            try:
                self.requests.get_nowait()
            except queue.Empty:
                return

    def send(self, line, emergency=False):
        if not emergency and (self.stopping.is_set() or self.closing.is_set()):
            raise Cancelled()
        if not line or "\n" in line or "\r" in line:
            raise ValueError("One ASCII line per write")
        packet = (line + "\n").encode("ascii")
        if self.serial.write(packet) != len(packet):
            raise OSError("串口命令未完整写入；请人工断电")
        self.events.put(("log", "发送 " + line))
        if self.check_record is not None:
            self.check_record["commands"].append({"s": self.clock()-self.check_record["started_s"], "line": line})
        if self.trace is not None:
            self.trace["commands"].append({"s": self.clock() - self.run_started, "line": line})

    def halt(self, reason, invalidate=False):
        self.active = self.arming = False
        self.direction_anchor = None
        self.smooth_restore_pending = self.track_restore_pending = False
        self.track_guard_evidence = None
        self.clear_requests()
        if invalidate:
            self.prepared = None
        sent = False
        try:
            if self.serial is not None:
                self.send("STOP", emergency=True)
                sent = True
        finally:
            self.finish_trace(reason)
            self.events.put(("stopped", reason + ("；已发送STOP，实际停转须观察"
                               if sent else "；STOP未确认送达，请人工断电")))

    def begin_check(self, action, request):
        self.preparation_failed = False
        self.check_record = {"tool": "dual_follow_panel_9_preparation", "action": action,
                             "wall_time": wall_now(), "started_s": self.clock(),
                             "port": self.port, "settings": asdict(request),
                             "commands": [], "frames": [], "gates": []}

    def finish_check(self, outcome, error=""):
        record, self.check_record = self.check_record, None
        if record is None:
            return
        record.update(outcome=outcome, error=error, duration_s=self.clock()-record["started_s"])
        if self.check_sink is not None:
            try:
                path = self.check_sink(record)
                self.events.put(("log", "准备核查记录已保存 " + str(path)))
            except Exception as exc:
                self.events.put(("log", "准备核查记录保存失败：" + str(exc)))

    def sample_message(self, text):
        if self.trial:
            self.events.put(("sample", f'第 {self.trial["sample_number"]} 次采样｜{text}\n'
                             + self.trial["sample_id"]))

    def trial_fields(self):
        return ({"sample_number": self.trial["sample_number"], "sample_id": self.trial["sample_id"],
                 "sample_folder": self.trial.get("folder")} if self.trial else {})

    def finish_trace(self, reason):
        if self.trace is None:
            return None
        record, self.trace = self.trace, None
        record.update(self.trial_fields())
        record["reason"] = reason
        record["duration_s"] = max(0.0, self.clock() - self.run_started)
        record["saved_at"] = wall_now()
        record["pc_quality"] = dict(self.pc_quality)
        is_diagnostic = "stop_diagnostics" in record["tool"]
        if not is_diagnostic:
            record['position_summary'] = position_summary(record)
            self.events.put(('position_summary', summary_text(record['position_summary'])))
        try:
            self.last_trace_path = self.trace_sink(record)
            if not is_diagnostic:
                self.run_saved = bool(self.last_trace_path)
            self.events.put(("log", "记录已保存 " + str(self.last_trace_path)))
            self.sample_message("运行记录已保存，等待原始样本导出" if not is_diagnostic else "诊断记录已保存")
            return self.last_trace_path
        except Exception as exc:
            self.last_trace_path = None
            if not is_diagnostic:
                self.run_saved = False
            self.sample_message("保存失败：" + str(exc))
            self.events.put(("log", "保存失败：" + str(exc)))
            return None

    def finalize_trial(self, reason, diagnostic=None):
        if self.trial is None or self.trial_finalized:
            return
        diagnostic = diagnostic if diagnostic is not None else {"raw_traces": {}, "run_outcome": reason}
        diagnostic["run_saved"] = self.run_saved
        complete = (self.run_saved and diagnostic.get("diagnostic_saved", False)
                    and all(diagnostic.get("raw_traces", {}).get(k, {}).get("complete")
                            for k in ("chassis", "handheld")))
        try:
            manifest = export_trial(self.trial, diagnostic)
            complete = bool(manifest and manifest.get("complete"))
            self.trial_finalized = True
            if manifest and manifest.get('quick_complete'):
                self.sample_message('快速记录已保存：运行/末段汇总齐全；未导出两板原始样本；本轮结束：' + reason)
                return
            self.sample_message(("保存成功：两板原始样本齐全" if complete else "采样不完整，请查看保存结果/失败原因")
                                + "；本轮结束：" + reason)
        except Exception as exc:
            self.trial_finalized = True
            self.sample_message("导出/保存失败：" + str(exc))
            self.events.put(("log", "采样导出失败：" + str(exc)))

    def capture_raw_trace(self, board, command, page, role):
        baseline = self.trace_baseline
        if self.firmware not in (1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048) or (role == 2 and self.peer_firmware != self.firmware) or not baseline:
            return {"complete": False, "reason": "需要两板同版1041/1042/1043/1044及有效启动前基线，未取得高频原始样本"}
        if self.firmware in (1042, 1043, 1044, 1045, 1046, 1047, 1048):
            return self.capture_bulk_trace(board, role)
        collector = TraceCollector(page, role, baseline[board + "_generation"], baseline[board + "_boot"],
                                   baseline.get("handheld_uptime") if role == 2 else None)
        self.raw_collector = collector
        self.send(command)
        end = self.clock() + 13.0
        try:
            while self.clock() < end:
                self.pump()
                if collector.result is not None:
                    return {**collector.status(), "data": collector.result}
                self.stopping.wait(.005)
            return {**collector.status(), "reason": "限时导出未收全；不能用旧运行缓冲代替"}
        finally:
            if self.trace is not None:
                self.trace.setdefault("raw_traces", {})[board] = {**collector.status(),
                    **({"data": collector.result} if collector.result is not None else {})}
            self.raw_collector = None

    def capture_bulk_trace(self, board, role):
        baseline = self.trace_baseline
        collector = BulkCollector(role=role, boot=baseline[board + "_boot"],
                                  baseline_generation=baseline[board + "_generation"],
                                  minimum_tick=baseline.get("handheld_uptime") if role == 2 else None)
        self.bulk_collector = collector
        self.decoder = TelemetryDecoder()
        self.send("DUMP=REMOTE" if role == 2 else "DUMP=LOCAL")
        started = self.clock()
        end, next_progress = started + 85.0, started
        try:
            while self.clock() < end:
                self.pump()
                if collector.result is not None:
                    return {**collector.status(), "duration_s": self.clock()-started, "data": collector.result}
                if self.clock() >= next_progress:
                    status = collector.status()
                    progress = status.get("receiver_assembly_progress", {})
                    if role == 2 and not status.get("received_bytes"):
                        message = "等待车板组齐手板数据"
                        if progress:
                            message += f"：{progress.get('received_bytes',0)}/{progress.get('required_bytes',0)}字节"
                    else:
                        message = ("手板" if role == 2 else "车板") + "→电脑：" + str(status.get("received_bytes",0)) + "字节"
                    self.sample_message(message + "；再次STOP可取消")
                    next_progress = self.clock() + 2.0
                self.stopping.wait(.005)
            return {**collector.status(), "reason": "限时导出未收全；不能用旧运行缓冲代替"}
        finally:
            status = {**collector.status(), "duration_s": self.clock()-started}
            self.pc_quality["bulk_sessions"].append({"board": board, **status})
            if self.trace is not None:
                self.trace.setdefault("raw_traces", {})[board] = {**status,
                    **({"data": collector.result} if collector.result is not None else {})}
            self.bulk_collector = None
            self.decoder = TelemetryDecoder()
            # STOP/close cancellation is handled by the worker's priority halt.
            if not self.stopping.is_set() and not self.closing.is_set():
                self.send("VIEW=ANGLE")

    def capture_stop_diagnostics(self, reason, request):
        """STOP has already been written. Only read snapshots, never clear/rearm."""
        if self.active or self.arming or self.stopping.is_set() or self.closing.is_set():
            return
        self.run_started = self.clock()
        self.trace = {"tool": "dual_follow_panel_8_stop_diagnostics", "reason": reason,
                      "settings": asdict(request), "firmware": self.firmware,
                      "peer_firmware": self.peer_firmware, "related_run": self.last_trace_path,
                      "wall_time": wall_now(), "frames": [], "commands": [],
                      "note": "STOP之后的只读故障页，非故障瞬间同步采样；valid=0不能当作无故障。",
                      "snapshot_status": {}, "raw_traces": {}, "run_outcome": reason,
                      "baseline": dict(self.trace_baseline), "run_saved": self.run_saved}
        diagnostic_record = self.trace
        self.sample_message("已请求STOP，正在保存两板诊断；再次STOP可取消导出")
        self.events.put(("log", "已先请求STOP；限时读取两板首故障快照，不复位或重新启动。"))
        try:
            for command, page in (("VIEW=REMOTEFAULT", 13), ("VIEW=FAULT", 7)):
                try:
                    self.read_page(command, lambda f, p=page: int(f[24]) == p, timeout=1.5)
                    self.trace["snapshot_status"][command] = "已回读；需检查快照有效/来源/新鲜度"
                except PanelError as exc:
                    self.trace["snapshot_status"][command] = str(exc)
            if self.firmware in (1043, 1044, 1045, 1046, 1047, 1048):
                try:
                    self.read_page("VIEW=TRACESTATUS", lambda f: int(f[24]) == 17, timeout=1.5)
                    self.trace["snapshot_status"]["VIEW=TRACESTATUS"] = "已记录传输状态，见page17帧"
                except PanelError as exc:
                    self.trace["snapshot_status"]["VIEW=TRACESTATUS"] = str(exc)
            if self.firmware in (1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048):
                boards = [("handheld", "VIEW=REMOTETRACE", 15, 2), ("chassis", "VIEW=TRACE", 14, 1)]
                if self.firmware in (1043, 1044, 1045, 1046, 1047, 1048): boards.reverse()
                for board, command, page, role in boards:
                    self.sample_message("正在导出" + ("手板" if role == 2 else "车板") + "原始样本")
                    self.trace["raw_traces"][board] = self.capture_raw_trace(board, command, page, role)
        except Cancelled:
            self.trace["snapshot_status"]["cancelled"] = "人工STOP/断开优先，故障采集已取消"
            raise
        except Exception as exc:
            self.trace["snapshot_status"]["error"] = str(exc)
            raise
        finally:
            diagnostic_record["pc_quality"] = dict(self.pc_quality)
            diagnostic_record["diagnostic_saved"] = True
            saved = self.finish_trace("停止后诊断：" + reason)
            diagnostic_record["diagnostic_saved"] = bool(saved)
            self.finalize_trial(reason, diagnostic_record)

    def capture_quick_record(self, reason, request):
        """Explicit operator choice after STOP; never claims raw completeness."""
        self.run_started = self.clock()
        self.trace = {"tool":"dual_follow_panel_8_stop_diagnostics", "settings":asdict(request),
                      "related_run":self.last_trace_path, "firmware":self.firmware,
                      "peer_firmware":self.peer_firmware, "wall_time":wall_now(),
                      "frames":[], "commands":[], "raw_traces":{}, "snapshot_status":{},
                      "capture_scope":"pc_quick", "raw_export_skipped":True,
                      "run_outcome":reason, "run_saved":self.run_saved, "diagnostic_saved":True,
                      **self.trial_fields()}
        record = self.trace
        saved = self.finish_trace('人工快速结束：' + reason)
        record['diagnostic_saved'] = bool(saved)
        self.finalize_trial(reason, record)

    def check_running_frame(self, f):
        if (not valid_frame(f) or f[16] != self.firmware
                or f[17] != 3 or f[6] != self.prepared.wheel):
            raise PanelError("固件/模式/选轮发生变化")
        p = int(f[24])
        if p not in (0, 1, 2, 12, 18, 20) or f[8] != 0:
            raise PanelError("页面异常或电机故障")
        if p == 20:
            try:
                track_fields(f)
            except ValueError as exc:
                raise PanelError(str(exc)) from exc
            if (f[7] != 1 or f[9] or f[20] != 1 or f[22]
                    or f[18] != self.prepared.stage or f[19] != self.prepared.speed
                    or not 0 <= f[21] < 150):
                raise PanelError('跟随控制观测/保护/设置发生变化，已停止')
            if self.active and f[10] != 3:
                raise PanelError('固件已退出ACTIVE，不会自动重启')
            self.track_guard_evidence = (
                (self.clock(), f[11], f[18], f[19], f[6])
                if (self.active and f[5] == 1 and self.prepared.ground
                    and self.prepared.stage == 2
                    and self.settings_readback.get('smooth') is True) else None)
            return
        if p == 18:
            try:
                observed = smooth_fields(f)
            except ValueError as exc:
                raise PanelError(str(exc)) from exc
            if (f[7] != 1 or f[9] or f[20] != 1 or f[22]
                    or f[18] != self.prepared.stage or f[19] != self.prepared.speed
                    or not 0 <= f[21] < 150
                    or observed['enabled'] != self.settings_readback.get('smooth')):
                raise PanelError('平滑状态/保护/设置发生变化，已停止')
            if self.active and f[10] != 3:
                raise PanelError('固件已退出ACTIVE，不会自动重启')
            return
        if p == 2:
            if (f[7] != 1 or f[9] or f[20] != 1 or f[22] or f[18] != self.prepared.stage
                    or f[19] != self.prepared.speed or abs(f[23] - self.prepared.ap) > .002):
                raise PanelError(f"ANGLE保护/参数异常：电机{f[8]:g}，跟随{f[9]:g}，IMU{f[22]:g}")
            if self.active and f[10] != 3:
                raise PanelError("固件已退出ACTIVE，不会自动重启")
            if self.arming and f[10] not in (0, 1, 2, 3, 5):
                raise PanelError(f"启动失败，跟随故障{f[9]:g}")
            if self.active and self.prepared.ground:
                self.check_ground_direction(f)
        elif p == 12:
            failures = remote_failures(f, expected_version=self.peer_firmware,
                                       expected_boot=self.peer_boot, active=self.active)
            if failures:
                raise PanelError("运行状态异常：" + "；".join(failures))
        elif self.prepared.stage in (1, 2):
            members = member_mask(self.prepared)
            if (f[19] != self.prepared.speed
                    or (int(f[9]) & members) != members):
                raise PanelError("四轮反馈丢失或速度配置变化" if self.prepared.stage == 2
                                 else "所选电机反馈丢失或速度配置变化")

    def check_ground_direction(self, f):
        # Coarse host-side extra check, NOT a replacement for physical cutoff.
        # Only compare within a recent ANGLE observation window. Across page
        # gaps the target can reverse and return without being observed (144).
        # Similar endpoints alone do not establish that it was held throughout.
        now = self.clock()
        if abs(f[2]) <= 4:
            self.direction_anchor = None
            return
        anchor = self.direction_anchor
        if (anchor is None or now - anchor[3] > FRAME_TIMEOUT
                or abs(wrap(f[0] - anchor[0])) > 2
                or f[2] * anchor[2] <= 0):
            self.direction_anchor = (f[0], f[1], f[2], now)
            return
        progress = wrap(f[1] - anchor[1])
        if abs(progress) > 3 and progress * anchor[2] < 0 and abs(f[2]) > abs(anchor[2]) + 3:
            evidence = self.track_guard_evidence
            # Fresh, validated mode evidence can explain residual old-direction
            # motion while actively braking. Do not infer braking from RPM sign:
            # page2 exposes the planner, which an execution brake may override.
            if (self.firmware == 1048 and evidence is not None
                    and 0 <= now-evidence[0] <= min(FRAME_TIMEOUT, BRAKE_GUARD_OBSERVATION_SECONDS)
                    and abs(wrap(f[0]-evidence[1])) <= 2
                    and (f[18],f[19],f[6]) == evidence[2:]):
                self.track_guard_evidence = None  # Cannot mask another reverse check.
                self.direction_anchor = (f[0], f[1], f[2], now)
                return
            raise PanelError("落地反向偏离超过3°且误差扩大；请检查方向，不自动反转修正")

    def pump(self):
        if self.stopping.is_set() or self.closing.is_set():
            raise Cancelled()
        available = self.serial.in_waiting
        if available:
            data = self.serial.read(min(4096, available))
            sampled = self.clock()
            previous = self.pc_quality["last_read_s"]
            if previous is not None:
                self.pc_quality["max_read_gap_s"] = max(self.pc_quality["max_read_gap_s"], sampled-previous)
            self.pc_quality["last_read_s"] = sampled
            self.pc_quality["read_calls"] += 1
            self.pc_quality["bytes"] += len(data)
            if self.bulk_collector is not None:
                self.bulk_collector.feed(data)
                return
            for f in self.decoder.feed(data):
                self.pc_quality["telemetry_frames"] += 1
                self.frame, self.frame_time = f, self.clock()
                self.frame_number += 1
                self.events.put(("telemetry", (self.frame_time, f)))
                if self.check_record is not None:
                    self.check_record["frames"].append({"s": self.clock()-self.check_record["started_s"],
                                                       "page": int(f[24]), "values": list(f)})
                    self.check_record["frames"] = self.check_record["frames"][-256:]
                if self.preparation_failed and not self.busy and valid_frame(f):
                    page = int(f[24])
                    recovered = ((page == 12 and not remote_failures(f, idle=True)) or
                                 (page in (2, 11) and f[20] == 1 and not f[22] and
                                  not f[8] and not f[9] and f[10] == 0 and f[17] == 3))
                    if recovered:
                        self.preparation_failed = False
                        board = "手板" if page == 12 else "车板"
                        self.events.put(("standby", board + "现已READY，上一轮准备未完成；可点一键准备或停车重查（未启动）"))
                if self.raw_collector is not None:
                    self.raw_collector.feed(f)
                if self.trace is not None and len(self.trace["frames"]) < 4096:
                    self.trace["frames"].append({"s": self.clock() - self.run_started,
                                                 "page": int(f[24]), "values": list(f)})
                if self.active or self.arming:
                    self.check_running_frame(f)
                    if int(f[24]) == 18 and self.smooth_restore_pending:
                        self.smooth_restore_pending = False
                        self.send('VIEW=ANGLE')
                    if int(f[24]) == 20 and self.track_restore_pending:
                        self.track_restore_pending = False
                        self.send('VIEW=ANGLE')
        if self.active or self.arming:
            if self.clock() - self.frame_time > FRAME_TIMEOUT:
                raise PanelError("超过0.8秒没有有效遥测；请准备人工断电")
            if self.clock() - self.run_started >= self.prepared.seconds:
                raise PanelError("本次短测时限已到")

    def pause(self, duration):
        end = self.clock() + duration
        while self.clock() < end:
            self.pump()
            self.stopping.wait(.005)

    def read_page(self, command, predicate, timeout=3.0, explain=None, waiting=None):
        if waiting is not None:
            self.events.put(("readback_progress", "正在核对 " + command + "；STOP可取消"))
        self.send(command)
        baseline = self.frame_number
        consecutive = 0
        last_new_frame = None
        started = self.clock()
        end = started + timeout
        expected_page = VIEW_PAGES.get(command)
        view_seen, retries = False, 0
        next_retry, next_progress = started + VIEW_RETRY_SECONDS, started
        last_progress = ""
        while self.clock() < end:
            old = self.frame_number
            self.pump()
            if self.frame_number != old and self.frame_number > baseline:
                last_new_frame = tuple(self.frame)
                matching = valid_frame(self.frame) and int(self.frame[24]) == expected_page
                if matching:
                    view_seen = True
                    if waiting is not None:
                        blocker = parking_blocker(self.frame)
                        if blocker:
                            raise PanelError("状态未通过：" + command + "；" + blocker)
                        progress = waiting(self.frame)
                        if progress:
                            end = max(end, started + READY_WAIT_SECONDS)
                            if progress != last_progress or self.clock() >= next_progress:
                                last_progress, next_progress = progress, self.clock()+1.0
                                self.events.put(("readback_progress", progress +
                                                 f"（已等{self.clock()-started:.1f}s，最多{READY_WAIT_SECONDS:g}s；STOP可取消）"))
                if valid_frame(self.frame) and predicate(self.frame):
                    consecutive += 1
                    if consecutive >= 2:
                        if self.check_record is not None:
                            self.check_record["gates"].append({"command": command, "seconds": self.clock()-started,
                                                               "view_retries": retries, "passed": True})
                        return self.frame
                else:
                    consecutive = 0
            # Reissue only a missing read-only page selection, never settings,
            # calibration/recovery, DUMP or FOLLOW=ON. Active guards stay unchanged.
            if ((waiting is not None or self.check_record is not None)
                    and expected_page is not None and not view_seen and retries < VIEW_RETRIES
                    and not self.active and not self.arming and self.clock() >= next_retry):
                self.send(command)
                retries += 1
                next_retry = self.clock() + VIEW_RETRY_SECONDS
                self.events.put(("log", f"尚未收到{command}对应页面，仅重发只读切页 {retries}/{VIEW_RETRIES}"))
            self.stopping.wait(.005)
        if last_new_frame is None:
            detail = f"{self.clock()-started:.1f}秒内没有新的有效遥测帧；可点停止并重连"
        elif explain is not None:
            detail = "；".join(explain(last_new_frame)) or "合格帧未连续达到2帧"
        else:
            detail = f"最近页面{last_new_frame[24]:g}、固件{last_new_frame[16]:g}、模式{last_new_frame[17]:g}，未连续满足回读条件"
        self.events.put(("log", "回读核查 " + command + "：" + detail))
        if self.check_record is not None:
            self.check_record["gates"].append({"command": command, "seconds": self.clock()-started,
                                               "view_retries": retries, "passed": False, "detail": detail})
        if last_progress:
            raise PanelError("等待就绪超时：" + command + "；" + detail + "；可停车重查，未启动")
        raise PanelError("回读未通过：" + command + "；" + detail)

    def capture_can_status(self):
        # One operator request, one read-only view command. No trial reservation,
        # recovery, calibration, configuration or run command is sent here.
        f = self.read_page("VIEW=CAN", lambda f: f[24] == 10 and f[7] in (1, 2), timeout=1.5)
        if self.stopping.is_set() or self.closing.is_set():
            raise Cancelled()
        observed = self.clock()
        record = {"tool": "dual_follow_panel_8_can_status", "schema": 1,
                  "captured_at": wall_now(), "monotonic_s": observed,
                  "telemetry_monotonic_s": self.frame_time,
                  "telemetry_age_s": max(0., observed-self.frame_time),
                  "port": self.port, "baud": 9600, "command": "VIEW=CAN",
                  "firmware": int(f[16]), "role": int(f[7]), "page": 10,
                  "values": list(f), "can": can_status_fields(f),
                  "note": "人工点击后的单次只读快照；计数低16位会回绕。未复位CAN、未校准IMU、未启动。"}
        try:
            path = save_can_status(record)
        except Exception as exc:
            self.events.put(("error", "CAN状态已读取，但保存失败：" + str(exc)))
            return None
        self.events.put(("diagnostic_saved", "CAN状态已保存：" + path))
        return path

    def preflight(self, req, apply_tolerances=False):
        if req.speed > LEGACY_SPEED_LIMIT:
            self.read_smooth_parameters()
            try:
                require_smooth_capability(self.parameter_capability,speed=req.speed)
            except ValueError as exc:
                raise PanelError(str(exc)) from exc
        prior_parameters = self.settings_readback.get('smooth_parameters') if self.settings_readback else None
        profile = self.read_page("VIEW=FOLLOWSETUP", lambda f:
                       f[24] == 11 and f[17] == 3 and f[11] == 1 and f[6] == req.wheel
                       and f[8] == 0 and f[9] == 0 and f[10] == 0 and f[20] == 1 and f[22] == 0
                       and f[18] == req.stage and f[19] == req.speed
                       and abs(f[0] - req.ap) < .002 and f[12] == req.friction,
                       waiting=parking_wait)
        try:
            current = pair_from_frame(profile)
            wanted = tolerance_pair(req.tolerance, req.exit_tolerance)
        except ValueError as exc:
            raise PanelError('容差回读无效：' + str(exc)) from exc
        if apply_tolerances and wanted != (None, None):
            for command in tolerance_commands(current, wanted):
                self.send(command)
                self.pause(.08)
            profile = self.read_page('VIEW=FOLLOWSETUP', lambda f:
                f[24] == 11 and abs(f[2]-wanted[0]) < .002 and abs(f[7]-wanted[1]) < .002
                and f[10] == 0 and f[8] == 0 and f[9] == 0)
            current = pair_from_frame(profile)
        if wanted != (None, None) and any(abs(a-b) >= .002 for a,b in zip(current, wanted)):
            raise PanelError('容差与输入不一致；请一键准备，未启动')
        self.settings_readback = {'ap':profile[0], 'friction':profile[12],
                                  'tolerance':current[0], 'exit_tolerance':current[1]}
        self.events.put(('tolerances', f'板上已核对：到位{current[0]:g}° / 退出{current[1]:g}°'))
        if self.firmware not in (1046, 1047, 1048) and (req.smooth is not None or req.smooth_params is not None):
            raise PanelError('平滑开关需要1046/1047/1048车板与手板；旧版未发送SMOOTH，未启动')
        if self.firmware in (1046, 1047, 1048):
            if apply_tolerances and req.smooth is not None:
                self.send(f'SMOOTH={int(req.smooth)}')
                self.pause(.08)
            observed = self.read_page('VIEW=SMOOTH', lambda f:
                f[24] == 18 and f[16] == self.firmware and f[17] == 3 and f[10] == 0
                and not f[8] and not f[9] and f[20] == 1 and not f[22])
            try:
                smooth = smooth_fields(observed)
            except ValueError as exc:
                raise PanelError(str(exc)) from exc
            if req.smooth is not None and smooth['enabled'] != req.smooth:
                raise PanelError('平滑开关与输入不一致；请重新准备，未启动')
            self.settings_readback.update(smooth=smooth['enabled'], smooth_limits={
                key:smooth[key] for key in ('accel_limit_rpm_s','decel_limit_rpm_s','jerk_limit_rpm_s2')})
            self.events.put(('smooth', smooth_text(observed)))
            if req.smooth_params is not None:
                observed_parameters = self.read_smooth_parameters()
                try:
                    wanted_parameters = (merge_smooth_parameters(observed_parameters, req.smooth_params)
                                         if apply_tolerances else prior_parameters)
                except ValueError as exc:
                    raise PanelError(str(exc)) from exc
                if wanted_parameters is None:
                    raise PanelError('平滑参数尚未准备回读，未启动')
                try:
                    require_smooth_capability(self.parameter_capability,wanted_parameters,req.speed)
                except ValueError as exc:
                    raise PanelError(str(exc)) from exc
                if apply_tolerances:
                    self.send(smooth_parameter_command(wanted_parameters))
                    observed_parameters = self.read_smooth_parameters()
                if not smooth_parameter_match(observed_parameters,wanted_parameters):
                    raise PanelError('平滑参数回读与准备值不一致，未启动')
                self.settings_readback['smooth_parameters'] = observed_parameters
                self.settings_readback['parameter_capability'] = self.parameter_capability
                self.settings_readback['smooth_limits'] = {
                    'accel_limit_rpm_s':observed_parameters['accel_rpm_s'],
                    'decel_limit_rpm_s':observed_parameters['decel_rpm_s'],
                    'jerk_limit_rpm_s2':observed_parameters['jerk_rpm_s2']}
                self.events.put(('smooth_parameters',smooth_parameter_text(observed_parameters)))
        expected_peer = self.firmware if self.firmware in (1043, 1044, 1045, 1046, 1047, 1048) else None
        remote_gate = lambda f: remote_failures(f, expected_version=expected_peer, idle=True)
        peer = self.read_page("VIEW=REMOTE", lambda f: not remote_gate(f), explain=remote_gate,
                              waiting=parking_wait)
        self.peer_boot = (peer[18], peer[19])
        self.peer_firmware = int(peer[5])
        self.trace_baseline = {}
        if self.firmware in (1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048):
            info = self.read_page("VIEW=TRACEINFO", lambda f:
                                  f[24] == 16 and f[11] == 1 and f[17] == 3
                                  and f[8] == 0 and f[9] == 0 and f[10] == 0
                                  and f[20] == 1 and f[21] == 0
                                  and (f[14], f[15]) == self.peer_boot)
            pair = lambda lo, hi: int(lo) | (int(hi) << 16)
            self.trace_baseline = {"chassis_generation": pair(info[0], info[1]),
                                   "handheld_generation": pair(info[4], info[5]),
                                   "chassis_boot": pair(info[18], info[19]),
                                   "handheld_boot": pair(info[14], info[15]),
                                   "handheld_uptime": pair(info[12], info[13])}
        if req.seconds > 30 and (self.firmware not in (1039, 1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048) or self.peer_firmware not in (1039, 1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048)):
            raise PanelError("连续60秒需两板均为1039/1040；当前车板/手板为"
                             f"{self.firmware}/{self.peer_firmware}。1038只支持最多30秒，不自动重启拼接。")
        if req.stage in (1, 2):
            members = member_mask(req)
            self.read_page("VIEW=MOTOR", lambda f:
                           f[24] in (0, 1) and f[17] == 3 and f[6] == req.wheel and f[8] == 0
                           and f[0] == 0 and f[2] == 0 and f[19] == req.speed
                           and (int(f[9]) & members) == members
                           and (req.stage != 2 or max(abs(v) for v in f[12:16]) <= 10))
        self.read_page("VIEW=ANGLE", lambda f:
                       f[24] == 2 and f[17] == 3 and f[7] == 1 and f[6] == req.wheel
                       and f[8] == 0 and f[9] == 0 and f[10] == 0 and abs(f[11]) <= 3
                       and f[18] == req.stage and f[19] == req.speed and f[20] == 1 and f[22] == 0
                       and 0 <= f[21] < 150, waiting=parking_wait)

    def read_smooth_parameters(self, inspection=False):
        version=self.firmware or (int(self.frame[16]) if self.frame is not None else None)
        if version not in (1046, 1047, 1048):
            raise PanelError('平滑参数需可调参数版1046/1047/1048，未修改参数')
        try:
            f=self.read_page('VIEW=SMOOTHSETUP',lambda f:
                f[24]==19 and f[16]==version and f[15] in SMOOTH_CAPABILITIES and f[13]==1
                and f[11]==1 and (inspection or
                (f[17]==3 and f[10]==0 and not f[8] and not f[9] and f[20]==1 and not f[22])))
            values = smooth_parameter_fields(f)
            self.parameter_capability = int(f[15])
            return values
        except (ValueError,PanelError) as exc:
            raise PanelError('平滑参数未回读；请确认烧录可调参数版1046：'+str(exc)) from exc

    def recheck(self, req):
        self.halt("停车重查", invalidate=True)
        self.decoder = TelemetryDecoder()
        self.preflight(req)
        self.prepared = req
        self.events.put(("ready", "停车重查通过，当前输入已回读确认（未启动）"))

    def prepare(self, req):
        try:
            normalized = settings(**req.__dict__)
        except ValueError as exc:
            raise PanelError("配置不合法：" + str(exc)) from exc
        if req != normalized:
            raise PanelError("配置不合法")
        self.halt("停车并准备", invalidate=True)
        car = self.read_page("VIEW=SETUP", lambda f: f[24] == 3 and f[10] == 1)
        self.firmware = int(car[16])
        if req.speed > LEGACY_SPEED_LIMIT:
            self.read_smooth_parameters(inspection=True)
            try:
                require_smooth_capability(self.parameter_capability,speed=req.speed)
            except ValueError as exc:
                raise PanelError(str(exc)) from exc
        lines = ("MODE=FOLLOW", f"WHEEL={req.wheel}", f"AP={req.ap:g}",
                 f"FRIC={req.friction}", f"SPEED={req.speed}",
                 "STAGE=" + {0: "DRY", 1: "SINGLE", 2: "ALL"}[req.stage])
        for line in lines:
            self.send(line)
            self.pause(.08)
        self.preflight(req, apply_tolerances=True)
        self.prepared = req
        self.events.put(("ready", stage_name(req) + "准备完成（未启动）。两板保持静止；启动需另点按钮。"))

    def start_run(self, req):
        if self.prepared != req:
            raise PanelError("尚未准备，或输入已改变；请点一键准备")
        self.preflight(req)  # Never trust an old ready badge or motor feedback.
        # Persist readiness while still parked; no filesystem work between
        # FOLLOW=ON and the running telemetry/STOP checks.
        self.finish_check("preflight_passed")
        self.direction_anchor = None
        self.smooth_restore_pending = self.track_restore_pending = False
        self.track_page_next = True
        self.track_guard_evidence = None
        self.trial = self.trial_store.reserve(asdict(req))
        self.trial_finalized = False
        self.run_saved = False
        self.pc_quality = {"read_calls": 0, "bytes": 0, "telemetry_frames": 0,
                           "max_read_gap_s": 0.0, "last_read_s": None, "bulk_sessions": []}
        self.sample_message("采样进行中；即将发送一次启动命令")
        self.run_started = self.clock()
        self.trace = {"tool": "dual_follow_panel_8", "profile": stage_name(req), "firmware": self.firmware,
                      "peer_firmware": self.peer_firmware,
                      "settings": req.__dict__, "wall_time": wall_now(),
                      "settings_readback":dict(self.settings_readback),
                      "peer_boot": self.peer_boot, "commands": [], "frames": [],
                      **self.trial_fields(), "baseline": dict(self.trace_baseline),
                      "pc_environment": {"python": sys.version, "platform": platform.platform(),
                                         "panel_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                                         "port": self.port, "baud": 9600},
                      "note": "不同页是不同采样时刻；电流为指令，非实测电流。"}
        self.arming = True
        self.read_page("FOLLOW=ON", lambda f: f[24] == 2 and f[10] == 3, timeout=2.5)
        self.arming = False
        self.active = True
        self.page_index = 0
        self.page_switch = self.clock()
        self.events.put(("running", f"ACTIVE：请水平平转手板；计时从启动指令前开始，共{req.seconds}秒"))

    def run(self):
        try:
            self.serial = self.serial_factory(self.port, 9600)
            self.send("STOP")
            self.send("VIEW=ANGLE")
            self.events.put(("connected", "已连接，已发STOP；点击一键准备，不自动启动。"))
            while not self.closing.is_set():
                try:
                    if self.stopping.is_set():
                        request, had_run = self.prepared, self.trace is not None
                        quick, self.quick_requested = self.quick_requested, False
                        self.busy = True
                        self.halt("人工快速结束" if quick else "用户停止")
                        self.stopping.clear()
                        try:
                            if quick and had_run and not self.closing.is_set():
                                self.capture_quick_record('人工快速结束', request)
                            elif had_run and self.firmware in (1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048) and not self.closing.is_set():
                                self.capture_stop_diagnostics("用户停止", request)
                            elif had_run:
                                self.finalize_trial("用户停止")
                        finally:
                            self.busy = False
                    self.pump()
                    if self.active:
                        if self.clock() - self.page_switch >= .7:
                            pages = (("VIEW=MOTOR", "VIEW=REMOTE", "VIEW=SMOOTH")
                                     if self.firmware in (1046, 1047, 1048) else ("VIEW=MOTOR", "VIEW=REMOTE", "VIEW=ANGLE"))
                            command = pages[self.page_index]
                            if self.firmware == 1048 and command == 'VIEW=SMOOTH':
                                command = 'VIEW=TRACK' if self.track_page_next else 'VIEW=SMOOTH'
                                self.track_page_next = not self.track_page_next
                            self.smooth_restore_pending = command == 'VIEW=SMOOTH'
                            self.track_restore_pending = command == 'VIEW=TRACK'
                            self.send(command)
                            self.page_index = (self.page_index + 1) % len(pages)
                            self.page_switch = self.clock()
                    else:
                        try:
                            action, value = self.requests.get_nowait()
                        except queue.Empty:
                            action = None
                        if action:
                            completed = False
                            try:
                                if action in ("prepare", "recheck", "start"):
                                    self.begin_check(action, value)
                                if action == "prepare":
                                    self.prepare(value)
                                elif action == "recheck":
                                    self.recheck(value)
                                elif action == "start":
                                    self.start_run(value)
                                elif action == 'tolerances':
                                    f = self.read_page('VIEW=SETUP', lambda f:f[24] == 3 and f[10] == 1)
                                    self.events.put(('tolerance_inputs', pair_from_frame(f)))
                                elif action == 'smooth_parameters':
                                    self.send('STOP')
                                    self.prepared=None
                                    values=self.read_smooth_parameters(inspection=True)
                                    self.events.put(('smooth_parameter_inputs',values))
                                    self.events.put(('smooth_parameters',smooth_parameter_text(values)))
                                    self.send('VIEW=ANGLE')
                                elif action == "can_status":
                                    version = self.firmware or (int(self.frame[16]) if self.frame else None)
                                    if version not in (1038, 1039, 1040, 1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048):
                                        self.events.put(("error", "CAN状态需要1038～1048完整回读；未发送切页命令"))
                                    else:
                                        try:
                                            self.capture_can_status()
                                        except PanelError as exc:
                                            self.events.put(("error", "CAN状态读取失败：" + str(exc)))
                                else:
                                    command = {"remote": "VIEW=REMOTE", "fault": "VIEW=REMOTEFAULT",
                                               "car_fault": "VIEW=FAULT", "pipeline": "VIEW=TRACESTATUS"}[action]
                                    version = self.firmware or (int(self.frame[16]) if self.frame else None)
                                    if action == "pipeline" and version not in (1043, 1044, 1045, 1046, 1047, 1048):
                                        self.events.put(("log", "传输状态页需要1043/1044/1045车板；未发送切页命令"))
                                    else:
                                        self.send(command)
                                self.finish_check("passed")
                                completed = True
                            finally:
                                if completed:
                                    self.busy = False
                    self.stopping.wait(.005)
                except Cancelled:
                    self.finish_check("cancelled", "人工STOP或断开")
                    continue
                except PanelError as exc:
                    request = self.prepared
                    had_run = self.trace is not None
                    diagnose = had_run and (self.firmware in (1041, 1042, 1043, 1044, 1045, 1046, 1047, 1048) or "时限已到" not in str(exc))
                    self.busy = True
                    self.halt(str(exc), invalidate=True)
                    self.preparation_failed = not had_run
                    self.finish_check("failed", str(exc))
                    try:
                        if diagnose and request is not None:
                            self.capture_stop_diagnostics(str(exc), request)
                        elif had_run:
                            self.finalize_trial(str(exc))
                    except Cancelled:
                        pass  # STOP/close is always higher priority than diagnosis.
                    except Exception as diagnostic_error:
                        self.events.put(("log", "停止后故障快照未读全：" + str(diagnostic_error)))
                    finally:
                        self.busy = False
        except Exception as exc:
            self.finish_check("failed", "串口异常：" + str(exc))
            self.events.put(("error", "串口异常：" + str(exc) + "；请确认电机停转，必要时人工断电"))
        finally:
            self.finish_check("connection_closed", "串口异常或关闭")
            try:
                self.halt("连接关闭", invalidate=True)
            except Exception as exc:
                self.events.put(("error", "STOP发送失败：" + str(exc) + "；请人工断电"))
            self.finalize_trial("连接关闭或采样被中断")
            if self.serial is not None:
                try:
                    self.serial.close()
                except Exception as exc:
                    self.events.put(("log", "串口关闭异常：" + str(exc)))
                finally:
                    self.serial = None
            self.busy = False
            self.events.put(("disconnected", "串口已关闭；断线不保证停车，不自动重连/启动"))


def frame_text(f):
    p = int(f[24])
    label = PAGES.get(p, f"页{p}")
    if p == 19:
        return smooth_parameter_text(smooth_parameter_fields(f))
    if p == 18:
        return smooth_text(f)
    if p == 20:
        return track_text(f)
    if p in (0, 1):
        raw = "/".join(f"{v * f[11]:.1f}" for v in f[12:16])
        return (f"{label} | 目标 {f[0]:.1f} RPM（幅值）  实测 {f[1]:.1f} RPM（方向归一）  "
                f"选中M{f[6]:g}电流指令 {f[2]:.0f} raw  电机故障 {f[8]:g} 反馈掩码 {f[9]:g}  "
                f"原始轮速M1～4 {raw} RPM")
    if p == 2:
        return (f"ANGLE | 目标 {f[0]:.2f}°  车板 {f[1]:.2f}°  误差 {f[2]:.2f}°  "
                f"计算RPM {f[12]:.1f}/{f[13]:.1f}/{f[14]:.1f}/{f[15]:.1f}  "
                f"状态 {f[10]:g} 跟随故障 {f[9]:g} 车板IMU {f[20]:g}/{f[22]:g} 阶段 {f[18]:g}")
    if p == 12:
        return (f"手板 | IMU {f[0]:g}/{f[1]:g}/{f[2]:g} 版本 {f[5]:g}  "
                f"诊断新鲜度 {f[20]:g} 年龄 {f[11]:.0f}ms  首次错 {f[4]:g}  "
                f"故障幅值 {f[12]:.3f} 倾角 {f[13]:.2f}°（-1为无快照）")
    if p in (7, 13):
        return (f"{label} | 快照有效 {f[9]:g} 首次错 {f[10]:g} 幅值 {f[7]:.3f}m/s²  "
                f"原始倾角 {f[11]:.3f}° 三轴 {f[12]:.3f}/{f[13]:.3f}/{f[14]:.3f}")
    if p == 10:
        c = can_status_fields(f)
        return (f"CAN状态 | 角色{c['role']} 控制RX/TX（低16位）{c['control_rx_low16']}/{c['control_tx_low16']} "
                f"busy {c['busy_low16']} 仲裁{c['arbitration_low16']} TX错误{c['tx_error_low16']} 溢出{c['overflow_low16']} "
                f"failed锁存{c['failed_latch']} TX年龄{c['control_tx_age_ms']}ms "
                f"对端年龄{c['control_peer_age_ms']}ms 序号{c['peer_sequence']} 标志0x{c['peer_flags_raw']:02X} "
                f"队列{c['queue_depth']}/{c['queue_peak']} 过期{c['stale_low16']} 无效{c['invalid_low16']}")
    if p == 17:
        return (f"传输状态 | 车板armed/触发/冻结/就绪 {f[0]:g}/{f[1]:g}/{f[2]:g}/{f[3]:g} "
                f"手板→车板 {f[11]:g}/{f[12]:g}字节 完整{f[9]:g} "
                f"CRC处理中{f[18]:g} 发布中{f[19]:g} 拒收{f[13]:g} 冲突{f[22]:g} CRC错{f[23]:g}")
    return f"{label} | 固件 {f[16]:g}，正在核对回读"


def main(settings_path=SETTINGS_PATH):
    import tkinter as tk
    from tkinter import ttk, messagebox
    from serial.tools import list_ports
    root = tk.Tk()
    remembered, preference_warning = load_preferences(settings_path)
    root.title("双C板跟随定位面板 R13（连续换向 / 前馈观测 / 1038～1048）")
    root.geometry("1180x1000")
    root.minsize(1040, 740)
    box = ttk.Frame(root, padding=12)
    box.pack(fill="both", expand=True)
    worker = None
    reconnect_port = None
    switch_target = None
    trial_store = TrialStore(LOG_DIR / "samples")
    sample_banner = tk.StringVar(value=f"下一次：第 {trial_store.next_number()} 次采样｜尚未开始")
    sample_label = ttk.Label(box, textvariable=sample_banner, wraplength=1100, foreground="#555555",
                             font=("Microsoft YaHei UI", 19, "bold"))
    sample_label.pack(anchor="w", pady=(0, 10))
    port = tk.StringVar(value="COM6")
    stage_labels = ("DRY（不驱动电机）", "SINGLE（单电机）", "ALL（四轮架空）", "ALL（落地低速）")
    stage = tk.StringVar(value=stage_labels[3 if remembered.ground else remembered.stage])
    fields = {k: tk.StringVar(value=v) for k, v in
              {k: str(getattr(remembered, k)) for k in ("wheel", "speed", "ap", "friction", "seconds")}.items()}
    tol = tk.StringVar(value='' if remembered.tolerance is None else str(remembered.tolerance))
    exit_tol = tk.StringVar(value='' if remembered.exit_tolerance is None else str(remembered.exit_tolerance))
    smooth = tk.StringVar(value=SMOOTH_LABELS[0] if remembered.smooth is None else SMOOTH_LABELS[1 if remembered.smooth else 2])
    smooth_parameter_vars = [tk.StringVar(value='' if v is None else f'{v:g}')
                             for v in (remembered.smooth_params or (None,)*6)]
    smooth_status = tk.StringVar(value='平滑开关默认沿用；只在停车准备时设置并回读')
    tolerance_status = tk.StringVar(value='容差留空：沿用板上值；候选按钮只填输入，不下发')
    result_status = tk.StringVar(value='定位结果将在停车后自动汇总；正常STOP/到时保留完整导出')
    confirmed = tk.BooleanVar(value=False)
    ground_confirmed = tk.BooleanVar(value=False)
    status = tk.StringVar(value=preference_warning or "未连接；已载入输入参数，安全确认需重新勾选。先断开VOFA的串口占用。")
    latest = {}
    readbacks = {key: tk.StringVar(value="尚未采样") for key in ("angle", "motor", "remote", "other")}
    top = ttk.Frame(box)
    top.pack(fill="x")
    ttk.Label(top, text="串口 9600/8N1").pack(side="left")
    com = ttk.Combobox(top, textvariable=port, width=15)
    com.pack(side="left", padx=6)

    def refresh():
        com.configure(values=[p.device for p in list_ports.comports()])
    def connect():
        nonlocal worker, reconnect_port
        if worker is not None and worker.is_alive():
            closing_flag = getattr(worker, "closing", None)
            if closing_flag is not None and closing_flag.is_set():
                reconnect_port = port.get().strip()
                status.set("正在释放旧串口，释放后按本次点击重新连接；不会启动")
            else:
                status.set("已连接；可一键准备或停车重查")
            return
        if not port.get().strip():
            return
        confirmed.set(False)
        ground_confirmed.set(False)
        latest.clear()
        for text in readbacks.values():
            text.set("等待本次连接的新数据")
        reconnect_port = None
        worker = FollowWorker(port.get().strip(), trial_store=trial_store,
                              check_sink=save_preparation_check)
        worker.start()
    def reconnect():
        nonlocal reconnect_port
        if not port.get().strip():
            return
        if worker is None or not worker.is_alive():
            connect()
            return
        reconnect_port = port.get().strip()
        worker.close()
        confirmed.set(False)
        ground_confirmed.set(False)
        status.set("已请求STOP并释放串口，完成后重新连接；不校准、不启动")
    def disconnect():
        nonlocal reconnect_port
        reconnect_port = None
        if worker is not None:
            worker.close()
        confirmed.set(False)
        ground_confirmed.set(False)
    def stop(event=None):
        nonlocal reconnect_port
        reconnect_port = None
        if worker is not None:
            worker.stop()
        status.set("正在请求STOP；若电机不停，请切断电调电源")
        return "break"
    ttk.Button(top, text="刷新", command=refresh).pack(side="left")
    ttk.Button(top, text="连接", command=connect).pack(side="left", padx=6)
    ttk.Button(top, text="停止并断开", command=disconnect).pack(side="left")
    ttk.Button(top, text="停止并重连", command=reconnect).pack(side="left", padx=6)
    ttk.Button(top, text="停车重查", command=lambda: request("recheck")).pack(side="left", padx=4)
    def quick_finish():
        if worker is not None and worker.quick_finish():
            status.set('快速结束：正在STOP并保存PC运行/末段；不导出双板原始样本')
    ttk.Button(top, text='快速结束并汇总', command=quick_finish).pack(side='left', padx=4)
    def switch_panel():
        nonlocal switch_target
        if worker is not None and (worker.busy or worker.active or worker.arming):
            status.set('先STOP并等保存结束，再切换LOCAL')
            return
        switch_target = 'local_angle_panel.py'
        closing()
    ttk.Button(top, text='转LOCAL', command=switch_panel).pack(side='left', padx=4)
    ttk.Label(box, text="先在VOFA断开COM6；本面板独占串口，无需VOFA。启动程序不会连接或开电机。",
              foreground="#a04000").pack(anchor="w", pady=8)
    config = ttk.LabelFrame(box, text="手动配置（修改后需重新准备；不会自动调参）", padding=8)
    config.pack(fill="x")
    stage_select = ttk.Combobox(config, textvariable=stage, values=stage_labels, state="readonly", width=24)
    stage_select.grid(row=0, column=0, columnspan=3, padx=4, pady=4)
    def reset_confirmations(event=None):
        confirmed.set(False)
        ground_confirmed.set(False)
        if worker is not None and (worker.active or worker.arming):
            stop()
    stage_select.bind("<<ComboboxSelected>>", reset_confirmations)
    for index, (key, title) in enumerate((("wheel", "电机ID 1～4"), ("speed", "上限RPM 1～1000"),
                                        ("ap", "AP 0～30"), ("friction", "FRIC 0～600 raw"),
                                        ("seconds", "本次秒数 1～60"))):
        col = index * 2
        ttk.Label(config, text=title).grid(row=1, column=col, padx=3)
        ttk.Entry(config, textvariable=fields[key], width=6).grid(row=1, column=col + 1, padx=3)
    def current_settings():
        profile = stage_labels.index(stage.get())
        return settings((0, 1, 2, 2)[profile], ground=(profile == 3),
                        **{k: v.get() for k, v in fields.items()},
                        tolerance=tol.get(), exit_tolerance=exit_tol.get(), smooth=smooth.get(),
                        smooth_params=[v.get() for v in smooth_parameter_vars])
    def remember(req=None, quiet=False, notify_success=True):
        try:
            save_preferences(current_settings() if req is None else req, settings_path)
            if not quiet and notify_success:
                if worker is not None and (worker.active or worker.arming):
                    status.set("输入参数已保存；当前运行未停止，改动仅下次重新准备生效。")
                elif worker is not None and worker.busy:
                    status.set("输入参数已保存；当前准备/诊断操作继续，保存不发送停车命令。")
                else:
                    status.set("输入参数已保存；仅保存输入，未触发准备或启动。")
            return True
        except (OSError, ValueError, TypeError) as exc:
            if not quiet:
                messagebox.showwarning("参数未保存", str(exc) + "；原保存值保留，未发送命令。")
            return False
    ttk.Button(config, text="保存参数", command=remember).grid(row=0, column=3, columnspan=2, padx=6)
    ttk.Label(config, text="准备/启动/退出时自动保存；不记忆安全勾选或运行状态。"
              ).grid(row=0, column=5, columnspan=5, sticky="w")
    ttk.Label(config, text='到位容差°').grid(row=2, column=0, pady=4)
    ttk.Entry(config, textvariable=tol, width=6).grid(row=2, column=1)
    ttk.Label(config, text='退出容差°').grid(row=2, column=2)
    ttk.Entry(config, textvariable=exit_tol, width=6).grid(row=2, column=3)
    def fill_tolerance(a, b):
        if worker is not None and (worker.busy or worker.active or worker.arming):
            status.set('先停车，再选择容差输入')
            return
        tol.set(a);exit_tol.set(b)
        reset_confirmations()
        tolerance_status.set('仅修改输入；一键准备时下发并回读，不自动启动')
    ttk.Button(config, text='标准2/4', command=lambda:fill_tolerance('2','4')).grid(row=2, column=4)
    ttk.Button(config, text='候选0.5/0.8', command=lambda:fill_tolerance('.5','.8')).grid(row=2, column=5)
    ttk.Button(config, text='读取容差', command=lambda:view('tolerances')).grid(row=2, column=6)
    ttk.Label(config, textvariable=tolerance_status, wraplength=350).grid(row=2, column=7, columnspan=3, sticky='w')
    ttk.Label(config, text='平滑定位').grid(row=3, column=0, padx=3)
    ttk.Combobox(config, textvariable=smooth, values=SMOOTH_LABELS, state='readonly', width=15).grid(
        row=3, column=1, columnspan=2, sticky='w')
    ttk.Label(config, textvariable=smooth_status, wraplength=650).grid(row=3, column=3, columnspan=7, sticky='w')
    parameter_box=ttk.Frame(config)
    parameter_box.grid(row=4,column=0,columnspan=10,sticky='w',pady=4)
    smooth_parameter_controls(parameter_box,smooth_parameter_vars,lambda:view('smooth_parameters'))
    ttk.Label(config,text='六项留空沿用；可单独改一项。读取回填后再修改，准备时整组下发并核对。').grid(
        row=5,column=0,columnspan=10,sticky='w')
    ttk.Checkbutton(box, text="已确认：电机/车体按本阶段固定，板和线缆固定，人员远离转动部件，有可达的物理电源切断。",
                    variable=confirmed).pack(anchor="w", pady=8)
    ttk.Checkbutton(box, text="落地额外确认：已完成四轮架空正反向与STOP检查；空旷平地、无载人，CAN/供电线不会缠轮或被拉紧。",
                    variable=ground_confirmed).pack(anchor="w", pady=3)
    buttons = ttk.Frame(box)
    buttons.pack(fill="x")
    def request(action):
        if worker is None or not worker.is_alive() or worker.serial is None:
            messagebox.showwarning("未连接", "请先连接串口")
            return
        try:
            if worker.busy or worker.active or worker.arming or worker.stopping.is_set():
                raise ValueError("操作进行中；请先STOP，不接受排队重复启动")
            req = current_settings()
            if action == "start":
                check_start_confirmation(req, worker.prepared, confirmed.get(), ground_confirmed.get())
                warning = ("\n四轮将同时驱动！先仅水平转手板±10°；人和CAN线必须远离轮子。"
                           if req.stage == 2 else "")
                if not messagebox.askyesno("本次启动确认", f"启动{stage_name(req)}，"
                                           f"ID{req.wheel}，上限{req.speed}RPM，{req.seconds}秒后发送STOP？\n"
                                           "两板先保持静止，出现ACTIVE后再水平平转手板。" + warning):
                    return
            if not remember(req, notify_success=False):
                return
            if not worker.submit(action, req):
                raise ValueError("操作尚在进行；STOP可随时使用，不接受排队重复启动")
        except ValueError as exc:
            messagebox.showwarning("检查输入", str(exc))
    quick = ttk.Frame(box)
    quick.pack(fill="x", before=buttons, pady=4)
    def quick_prepare(ground=False):
        if worker is not None and (worker.busy or worker.active or worker.arming):
            messagebox.showwarning("先停车", "先STOP，禁止运行中切换预设")
            return
        try:
            req = profile_settings(current_settings(), ground)
        except ValueError as exc:
            messagebox.showwarning("检查输入", str(exc))
            return
        stage.set(stage_labels[3 if req.ground else req.stage])
        reset_confirmations()
        request("prepare")
    ttk.Button(quick, text="一键四轮架空准备（保留当前参数）",
               command=lambda: quick_prepare(False)).pack(side="left")
    ttk.Button(quick, text="一键落地低速准备（保留当前参数）",
               command=lambda: quick_prepare(True)).pack(side="left", padx=8)
    ttk.Label(quick, text="只切阶段并准备，不改数值、不启动。").pack(side="left")
    ttk.Button(buttons, text="1. 一键准备（不启动）", command=lambda: request("prepare")).pack(side="left")
    ttk.Button(buttons, text="2. 启动本次短测", command=lambda: request("start")).pack(side="left", padx=8)
    tk.Button(buttons, text="STOP / 空格 / Esc", command=stop, bg="#b91c1c", fg="white",
              font=("Microsoft YaHei UI", 12, "bold")).pack(side="left", padx=8)
    def view(action):
        if worker is not None and not worker.submit(action):
            status.set("运行/准备中不切诊断页；请先STOP")
    for title, action in (("手板状态", "remote"), ("CAN状态", "can_status"), ("手板故障", "fault"), ("车板故障", "car_fault"), ("传输状态", "pipeline")):
        ttk.Button(buttons, text=title, command=lambda a=action: view(a)).pack(side="left", padx=3)
    ttk.Label(box, textvariable=status, wraplength=990, foreground="#174a7e",
              font=("Microsoft YaHei UI", 11)).pack(anchor="w", pady=10)
    ttk.Label(box, textvariable=result_status, wraplength=1100, foreground='#14532d').pack(anchor='w')
    ttk.Label(box, text="1043/1044/1045停车后导出两板原始/趋势/上下文，约1～3分钟；再次STOP可取消，编号仍保留。",
              foreground="#666666").pack(anchor="w")
    ttk.Label(box, text="各页分时采样，显示采样年龄；不能当作同一时刻。MOTOR的I7仅表示非零速度需求。",
              foreground="#666666").pack(anchor="w")
    for key in readbacks:
        ttk.Label(box, textvariable=readbacks[key], wraplength=990, justify="left").pack(anchor="w", pady=4)
    log = tk.Text(box, height=8, wrap="word")
    log.pack(fill="both", expand=True, pady=6)
    ttk.Label(box, text="运行记录自动保存在：" + str(LOG_DIR), wraplength=990).pack(anchor="w")
    ttk.Label(box, text="软件STOP不替代物理断电。1039/1040双板硬期限60秒；1038仍30秒。1045跟随±180°，旧版±90°；IMU保护保持，不自动恢复。",
              foreground="#a04000", wraplength=990).pack(anchor="w")
    def poll():
        nonlocal reconnect_port
        if worker is not None:
            for _ in range(500):
                try:
                    kind, value = worker.events.get_nowait()
                except queue.Empty:
                    break
                if kind == "sample":
                    sample_banner.set(value)
                    sample_label.configure(foreground="#b91c1c" if "失败" in value or "不完整" in value
                                           else "#14532d" if "保存成功" in value else "#174a7e")
                    log.insert("end", time.strftime("%H:%M:%S ") + str(value) + "\n")
                    log.see("end")
                elif kind == "telemetry":
                    tick, f = value
                    p = int(f[24])
                    key = "angle" if p == 2 else "motor" if p in (0, 1) else "remote" if p == 12 else "other"
                    latest[key] = tick, frame_text(f)
                elif kind == 'tolerances':
                    tolerance_status.set(value)
                elif kind == 'smooth':
                    smooth_status.set(value)
                elif kind == 'smooth_parameters':
                    smooth_status.set(value)
                elif kind == 'smooth_parameter_inputs':
                    for var,key in zip(smooth_parameter_vars,SMOOTH_PARAMETER_KEYS):var.set(f'{value[key]:g}')
                    status.set('已读取平滑参数；仅回填输入，未修改板上值，运行前重新准备')
                elif kind == 'tolerance_inputs':
                    tol.set(f'{value[0]:g}');exit_tol.set(f'{value[1]:g}')
                    tolerance_status.set(f'已读取板上值：{value[0]:g}/{value[1]:g}°；未下发')
                elif kind == 'position_summary':
                    result_status.set(value)
                    log.insert('end', time.strftime('%H:%M:%S ') + str(value) + '\n')
                else:
                    if kind != "log":
                        status.set(value)
                    log.insert("end", time.strftime("%H:%M:%S ") + str(value) + "\n")
                    if int(log.index("end-1c").split(".")[0]) > 800:
                        log.delete("1.0", "200.0")
                    log.see("end")
        for key, (tick, text) in latest.items():
            age = time.monotonic() - tick
            readbacks[key].set(f"[{age:.1f}秒前{'，历史值' if age > 1 else ''}] " + text)
        if reconnect_port is not None and (worker is None or not worker.is_alive()):
            port.set(reconnect_port)
            connect()
        root.after(80, poll)
    def closing():
        disconnect()
        remember(quiet=True)  # Request STOP first; invalid inputs never overwrite old values.
        def finish():
            if worker is None or not worker.is_alive():
                if switch_target is not None:
                    launch_other_panel(__file__, switch_target)
                root.destroy()
            else:
                root.after(50, finish)
        finish()
    # Intercept BEFORE Tk Button/Entry class bindings: Space must never invoke
    # a focused Start button on key release or type into an input.
    root.bind_class("DualStopFirst", "<KeyPress-space>", stop)
    root.bind_class("DualStopFirst", "<KeyRelease-space>", lambda event: "break")
    root.bind_class("DualStopFirst", "<KeyPress-Escape>", stop)
    def stop_bindings(widget):
        widget.bindtags(("DualStopFirst",) + tuple(widget.bindtags()))
        for child in widget.winfo_children():
            stop_bindings(child)
    stop_bindings(root)
    root.protocol("WM_DELETE_WINDOW", closing)
    refresh()
    poll()
    root.mainloop()


if __name__ == "__main__":
    main()
