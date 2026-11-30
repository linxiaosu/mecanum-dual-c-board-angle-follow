"""Offline trace decoding and persistent video/run IDs. No serial access."""
from pathlib import Path
from datetime import datetime, timezone, timedelta
import csv
import json
import math
import os
import struct
import threading
import zlib

TRACE_BYTES = 64 + 128 * 30 + 4
CHUNK_BYTES = 54
TRACE_CHUNKS = (TRACE_BYTES + CHUNK_BYTES - 1) // CHUNK_BYTES
PAYLOAD_SLOTS = (3, 4, 5, 7, 8, 9, 10, 11, 12, 13, 14, 15, 18, 19, 20, 21, 22, 23)
CST = timezone(timedelta(hours=8))

def wall_now():
    return datetime.now(CST).isoformat(timespec="milliseconds")

def newer(value, baseline):
    return 0 < ((value - baseline) & 0xffffffff) < 0x80000000

def atomic_json(path, document):
    path = Path(path)
    temporary = path.with_name(path.name + ".tmp")
    try:
        with temporary.open("w", encoding="utf-8") as stream:
            json.dump(document, stream, ensure_ascii=False, indent=2, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()

class TrialStore:
    """Atomic directory reservations survive restarts and competing GUI processes."""
    def __init__(self, directory):
        self.directory = Path(directory)

    def next_number(self):
        if not self.directory.exists():
            return 1
        numbers = [int(p.name[7:]) for p in self.directory.glob("sample_*")
                   if p.is_dir() and p.name[7:].isdigit()]
        return max(numbers, default=0) + 1

    def reserve(self, settings):
        self.directory.mkdir(parents=True, exist_ok=True)
        number = self.next_number()
        while True:
            folder = self.directory / f"sample_{number:06d}"
            try:
                folder.mkdir()
                break
            except FileExistsError:
                number += 1
        stamp = datetime.now(CST).strftime("%Y%m%d_%H%M%S_%f")
        trial = {"sample_number": number, "sample_id": f"S{number:06d}_{stamp}",
                 "folder": str(folder), "reserved_at": wall_now(), "settings": settings,
                 "capture_status": "已编号，尚未发送启动命令"}
        atomic_json(folder / "manifest.json", trial)
        return trial

class MemoryTrialStore:
    def __init__(self):
        self.number = 0
    def reserve(self, settings):
        self.number += 1
        return {"sample_number": self.number, "sample_id": f"TEST_S{self.number:06d}",
                "folder": None, "reserved_at": wall_now(), "settings": settings}

def _decode_trace41(blob):
    if len(blob) != TRACE_BYTES or blob[:4] != b"IT41" or blob[4] != 1:
        raise ValueError("原始样本格式/长度不匹配")
    crc = struct.unpack_from("<I", blob, TRACE_BYTES - 4)[0]
    if zlib.crc32(blob[:-4]) != crc:
        raise ValueError("原始样本CRC32校验失败")
    role, count = blob[5], struct.unpack_from("<H", blob, 6)[0]
    trigger_index = struct.unpack_from("<H", blob, 22)[0]
    if role not in (1, 2) or count > 128 or (trigger_index != 65535 and trigger_index >= count):
        raise ValueError("原始样本角色/数量/触发索引异常")
    values = struct.unpack_from("<III", blob, 8)
    summary = {"schema": 1, "role": role, "sample_count": count, "generation": values[0],
               "boot": values[1], "trigger_tick_ms": values[2], "trigger_kind": blob[20],
               "trigger_reason": blob[21], "trigger_index": None if trigger_index == 65535 else trigger_index,
               "first_tick_ms": struct.unpack_from("<I", blob, 24)[0],
               "frozen_tick_ms": struct.unpack_from("<I", blob, 28)[0], "crc32": f"{crc:08x}"}
    for index, name in enumerate(("attempts", "accepted", "duplicates", "io_errors", "config_errors",
                                  "max_read_us", "max_accepted_gap_ms", "last_drdy_count")):
        summary[name] = struct.unpack_from("<I", blob, 32 + index * 4)[0]
    if summary["trigger_kind"] not in (1, 2, 3):
        raise ValueError("未知触发来源")
    rows = []
    for index in range(count):
        record = blob[64 + index * 30:64 + (index + 1) * 30]
        tick, events, read_us, flags = struct.unpack_from("<IIHB", record)
        gyro, accel, temp = record[11:19], record[19:28], record[28:30]
        row = {"index": index, "trigger_sample": index == trigger_index, "tick_ms": tick,
               "relative_to_trigger_ms": ((tick-summary["trigger_tick_ms"]+2**31) % 2**32)-2**31,
               "drdy_count": events, "read_us": read_us, "flags": flags,
               "accepted": bool(flags & 32), "duplicate": bool(flags & 64), "io_error": bool(flags & 128),
               "gyro_complete": bool(flags & 1), "accel_complete": bool(flags & 2), "temperature_complete": bool(flags & 4),
               "config_checked": bool(flags & 8), "config_ok": bool(flags & 16), "raw_record_hex": record.hex(),
               "gyro_chip_id": gyro[0], "sensor_time_24": int.from_bytes(accel[6:9], "little")}
        for axis, raw in zip("xyz", struct.unpack_from("<3h", gyro, 2)):
            row["gyro_raw_"+axis] = raw
            row["gyro_dps_"+axis] = raw * 500 / 32768 if flags & 1 else None
        for axis, raw in zip("xyz", struct.unpack_from("<3h", accel)):
            row["accel_raw_"+axis] = raw
            row["accel_ms2_"+axis] = raw * (3 * 9.80665 / 32768) if flags & 2 else None
        raw_temp = (temp[0] << 3) | (temp[1] >> 5)
        if raw_temp > 1023:
            raw_temp -= 2048
        row["temperature_raw"] = raw_temp
        row["temperature_c"] = raw_temp * .125 + 23 if flags & 4 else None
        norm = math.sqrt(sum(row["accel_ms2_"+a]**2 for a in "xyz")) if flags & 2 else None
        row["accel_norm_ms2"] = norm
        row["raw_tilt_deg"] = math.degrees(math.acos(max(-1., min(1., row["accel_ms2_z"]/norm)))) if norm else None
        rows.append(row)
    summary["samples"] = rows
    return summary

class TraceCollector:
    def __init__(self, page, role, baseline_generation, boot, minimum_tick=None):
        self.page, self.role, self.baseline_generation = page, role, baseline_generation
        self.boot, self.minimum_tick = boot, minimum_tick
        self.identity = None
        self.chunks = {}
        self.result = None
        self.rejected = 0
        self.last_error = ""

    def feed(self, frame):
        if frame[24] != self.page or frame[16] != 1041 or frame[0] == -1:
            return False
        try:
            index = int(frame[0])
            if frame[0] != index or not 0 <= index < TRACE_CHUNKS:
                raise ValueError("分片索引异常")
            if any(frame[i] != int(frame[i]) or not 0 <= frame[i] <= 65535 for i in (1, 2)):
                raise ValueError("分片标识异常")
            identity = int(frame[1]) | (int(frame[2]) << 16)
            payload = bytearray()
            for slot in PAYLOAD_SLOTS:
                value = int(frame[slot])
                if value != frame[slot] or not 0 <= value <= 0xffffff:
                    raise ValueError("分片字节异常")
                payload.extend(value.to_bytes(3, "little"))
            if self.identity != identity:
                self.identity, self.chunks = identity, {}
            previous = self.chunks.get(index)
            if previous is not None and previous != bytes(payload):
                self.chunks.clear()
                raise ValueError("同编号分片内容不一致")
            self.chunks[index] = bytes(payload)
            if len(self.chunks) != TRACE_CHUNKS:
                return False
            blob = b"".join(self.chunks[i] for i in range(TRACE_CHUNKS))[:TRACE_BYTES]
            result = decode_trace(blob)
            if int(result["crc32"], 16) != identity or result["role"] != self.role or result["boot"] != self.boot:
                raise ValueError("CRC/板角色/启动标识不匹配")
            if not newer(result["generation"], self.baseline_generation):
                raise ValueError("旧运行缓冲，不能关联本次采样")
            if self.minimum_tick is not None and not newer(result["trigger_tick_ms"], self.minimum_tick):
                raise ValueError("触发时间早于本次启动基线")
            if not result["sample_count"]:
                raise ValueError("缓冲为空，未取得原始样本")
            self.result = result
            return True
        except (ValueError, OverflowError, struct.error) as exc:
            self.rejected += 1
            self.last_error = str(exc)
            return False

    def status(self):
        return {"complete": self.result is not None, "received_chunks": len(self.chunks),
                "required_chunks": TRACE_CHUNKS, "rejected": self.rejected, "last_error": self.last_error}


# IT41 constants above remain fixed for the legacy 1041 telemetry collector.
TRACE42_HEADER_BYTES = 1536
TRACE42_CAN_BYTES = 1536
TRACE42_BASE = TRACE42_HEADER_BYTES + TRACE42_CAN_BYTES
TRACE42_MAX_SAMPLES = 448
TRACE42_SAMPLE_BYTES = 48
TRACE42_MAX_TRENDS = 144
TRACE42_TREND_BYTES = 32
TRACE42_MAX_BYTES = TRACE42_BASE + TRACE42_MAX_SAMPLES * 48 + TRACE42_MAX_TRENDS * 32 + 4
TRACE43_HEADER_BYTES = 1664
TRACE43_CAN_BYTES = 1536
TRACE43_BASE = TRACE43_HEADER_BYTES + TRACE43_CAN_BYTES
TRACE43_MAX_BYTES = TRACE43_BASE + TRACE42_MAX_SAMPLES * 48 + TRACE42_MAX_TRENDS * 32 + 4
BULK_SYNC = bytes((73, 77, 85, 50, 218, 122, 66, 165))
BULK_HEADER = struct.Struct("<8sBBBBIIHHIII")
BULK_MAX_PAYLOAD = 256
BULK_MAX_FRAME = BULK_HEADER.size + BULK_MAX_PAYLOAD + 4

HEADING_BRANCHES = {
    0: "none", 1: "io", 2: "timing_fresh", 3: "timing_sample_gap",
    4: "tilt_chassis_raw", 5: "tilt_predicted", 6: "tilt_raw_hard",
    7: "tilt_raw_hold", 8: "tilt_corrected", 9: "gyro_nonfinite",
    10: "accel_nonfinite", 11: "gyro_x_range", 12: "gyro_y_range",
    13: "gyro_z_range", 14: "accel_norm_low", 15: "accel_norm_high",
    16: "est_gravity", 17: "est_tilt", 18: "est_bias", 19: "est_rate",
    20: "est_predict_normalize", 21: "est_correct_normalize",
    22: "est_correct_tilt", 23: "est_seed", 24: "temp_nonfinite",
    25: "temp_low", 26: "temp_high", 27: "temp_drift", 28: "range_other",
    29: "temp_other", 30: "timing_other",
    31: "tilt_chassis_hold", 32: "tilt_chassis_hard",
    33: "gyro_x_hold", 34: "gyro_y_hold", 35: "gyro_z_hold",
}
HEADING_FLAGS = (
    "sample", "norm_valid", "raw_tilt_valid", "predicted_valid",
    "corrected_valid", "innovation_valid", "correction_allowed",
    "correction_used", "norm_rejected", "innovation_rejected",
    "raw_pending", "gravity_valid", "cached_source", "no_sample_source",
    "dt_zero", "first_valid",
)
CONTEXT_BLOCKS = (
    ("heading", 64, 256), ("boot", 320, 128), ("spi", 448, 128),
    ("control_pre", 576, 128), ("control_post", 704, 128),
    ("motor_end", 832, 128), ("loop_uart", 960, 128),
    ("whole_imu", 1088, 128), ("angle_follow", 1216, 64),
    ("control_start", 1280, 128), ("motor_start", 1408, 128),
)


def _floats(blob, offset, names, target):
    """JSON-safe floats; raw_hex always retains the original IEEE-754 bits."""
    for index, name in enumerate(names):
        value = struct.unpack_from("<f", blob, offset + 4 * index)[0]
        target[name] = value if math.isfinite(value) else None
        if not math.isfinite(value):
            target.setdefault("nonfinite_fields", {})[name] = (
                "nan" if math.isnan(value) else "+inf" if value > 0 else "-inf")


def decode_heading_diagnostic(blob):
    if (len(blob) != 256 or blob[:4] != b"HD42" or blob[4] != 1
            or blob[5] not in (1, 2) or blob[6] not in (0, 1, 2)
            or blob[7] != 112 or struct.unpack_from("<H", blob, 8)[0] != 256):
        raise ValueError("Heading diagnostic format/role/length mismatch")
    result = {"schema": 1, "role": blob[5], "first_valid": blob[6],
              "capabilities": struct.unpack_from("<I", blob, 12)[0],
              "raw_hex": blob.hex()}
    for name, offset in (("live", 16), ("first", 128)):
        record = blob[offset:offset + 112]
        out = dict(zip(("tick_ms", "sample_tick_ms", "sample_number", "dt_ms",
                        "raw_pending_ms", "flags"), struct.unpack_from("<6I", record)))
        branch, error, source, state, axis = struct.unpack_from("<HBBBB", record, 24)
        out.update(branch=branch, branch_name=HEADING_BRANCHES.get(branch, "unknown"),
                   error=error, source=source, state=state, axis=axis, raw_hex=record.hex(),
                   flag_bits={key: bool(out["flags"] & (1 << bit))
                              for bit, key in enumerate(HEADING_FLAGS)})
        _floats(record, 32, (
            "accel_norm_squared_ms4", "raw_tilt_deg", "predicted_tilt_deg",
            "corrected_tilt_deg", "innovation_deg", "gravity_x", "gravity_y",
            "gravity_z", "bias_x_dps", "bias_y_dps", "bias_z_dps",
            "temperature_c", "cal_temperature_c", "yaw_deg", "rate_dps"), out)
        out.update(zip(("raw_tilt_since_ms", "last_good_tick_ms", "cal_ms", "total_samples"),
                       struct.unpack_from("<4I", record, 92)))
        result[name] = out
    result["thresholds"] = {}
    _floats(blob, 240, ("norm_squared_min", "norm_squared_max", "gyro_abs_dps",
                       "temperature_drift_c"), result["thresholds"])
    return result


def decode_spi_diagnostic(blob):
    if len(blob) != 128 or blob[:4] != b"SI42" or blob[4] != 1:
        raise ValueError("SPI diagnostic format/length mismatch")
    out = {"schema": 1, "ok": bool(blob[5]), "sensor_seen": bool(blob[6]),
           "first_valid": bool(blob[7]), "raw_hex": blob.hex()}
    out.update(zip((
        "capture_tick_ms", "observed_tick_ms", "read_attempts", "accepted",
        "duplicates", "io_errors", "drdy_events_delta", "last_drdy_cycles",
        "last_read_start_cycles", "last_read_end_cycles", "max_read_cycles",
        "max_drdy_gap_cycles", "max_drdy_to_read_cycles", "no_sample_returns"),
        struct.unpack_from("<14I", blob, 8)))
    out["first"] = {
        "phase": blob[64], "phase_name": {
            0: "none", 1: "txe_timeout", 2: "rxne_timeout", 3: "bsy_timeout",
            4: "id_mismatch", 5: "config_mismatch"}.get(blob[64], "unknown"),
        "accel": bool(blob[65]), "register": blob[66], "read": bool(blob[67]),
        "byte_index": struct.unpack_from("<H", blob, 68)[0],
        "expected": blob[70], "observed": blob[71], "mask": blob[72],
        "value_valid": bool(blob[73])}
    out["config_seen_mask"] = struct.unpack_from("<H", blob, 74)[0]
    out["first"].update(zip(("spi_sr", "spi_cr1", "tick_ms", "cycles",
                             "transaction_start_cycles", "read_start_cycles", "drdy_count"),
                            struct.unpack_from("<7I", blob, 76)))
    out["last_config_observed_tick_ms"] = struct.unpack_from("<I", blob, 104)[0]
    registers = (("accel", x) for x in (0x00, 0x40, 0x41, 0x7d, 0x02))
    registers = list(registers) + [("gyro", x) for x in (0x0f, 0x10, 0x11, 0x15, 0x16, 0x18)]
    out["config_values"] = [
        {"sensor": sensor, "register": reg, "value": blob[108 + index],
         "seen": bool(out["config_seen_mask"] & (1 << index))}
        for index, (sensor, reg) in enumerate(registers)]
    out["flags"] = blob[119]
    out["gyro_range_metadata_valid"] = bool(blob[119] & 4)
    out["configured_gyro_range_register"] = (blob[119] >> 3) & 7 if blob[119] & 4 else None
    scales = {0:2000, 1:1000, 2:500, 3:250, 4:125}
    if out["gyro_range_metadata_valid"]:
        code = out["configured_gyro_range_register"]
        if code not in scales:
            raise ValueError("SPI explicit gyro range metadata is unsupported")
        out["gyro_full_scale_dps"] = scales[code]
        out["gyro_scale_source"] = "SI42_configured_range_metadata"
        out["configured_accel_range_register"] = (blob[119] >> 6) & 3
        out["accel_full_scale_g"] = (3,6,12,24)[out["configured_accel_range_register"]]
        out["accel_scale_source"] = "SI42_configured_range_metadata"
    else:
        out["gyro_full_scale_dps"] = 500
        out["gyro_scale_source"] = "legacy_fixed_500dps"
        out["configured_accel_range_register"] = None
        out["accel_full_scale_g"] = 3
        out["accel_scale_source"] = "legacy_fixed_3g"
    out["drdy_seen"] = bool(blob[119] & 1)
    out["drdy_read_pairing_uncertain"] = bool(blob[119] & 2)
    out["consumed_drdy"], out["core_clock_hz"] = struct.unpack_from("<2I", blob, 120)
    clock = out["core_clock_hz"]
    for key in ("max_read_cycles", "max_drdy_gap_cycles", "max_drdy_to_read_cycles"):
        out[key[:-7] + "_us"] = out[key] * 1e6 / clock if clock else None
    return out



def _section_header(blob, magic, length):
    if (len(blob) != length or blob[:4] != magic or blob[4] != 1
            or blob[5] not in (1, 2)):
        raise ValueError(magic.decode("ascii") + " diagnostic format/schema/role/length mismatch")
    return {"schema": 1, "role": blob[5], "raw_hex": blob.hex()}


def decode_boot_diagnostic(blob):
    out = _section_header(blob, b"BT42", 128)
    out.update(reset_flags_saved_then_cleared=bool(blob[6]), uid_available=bool(blob[7]))
    out.update(zip((
        "reset_csr_at_boot", "boot", "uid_word0", "uid_word1", "uid_word2",
        "dbgmcu_idcode", "core_clock_hz", "hclk_hz", "pclk1_hz", "pclk2_hz",
        "rcc_cr", "rcc_cfgr", "rcc_pllcfgr", "rcc_csr_observed", "hse_value_hz",
        "rcc_apb1enr", "scb_cpuid", "scb_vtor", "firmware_version",
        "scb_cpacr", "rcc_cir", "iwdg_prescaler_config", "iwdg_reload_config",
        "reset_flags_mask", "uart_baud"), struct.unpack_from("<25I", blob, 8)))
    out["reset_flag_bits"] = {
        name: bool(out["reset_csr_at_boot"] & (1 << bit))
        for bit, name in ((25, "brown_out"), (26, "pin"), (27, "power_on"),
                          (28, "software"), (29, "independent_watchdog"),
                          (30, "window_watchdog"), (31, "low_power"))}
    out["note"] = ("Reset flags can coexist; recorded before clearing at boot. "
                   "They do not provide a voltage measurement or a waveform.")
    return out


def decode_control_diagnostic(blob):
    out = _section_header(blob, b"CP42", 128)
    out.update(marker=blob[6], valid=bool(blob[7]),
               marker_name={1: "loop_entry", 2: "trigger_observer", 3: "run_arm"}.get(blob[6], "unknown"),
               observed_tick_ms=struct.unpack_from("<I", blob, 8)[0],
               af_state=blob[12], af_fault=blob[13], af_stage=blob[14], settled=bool(blob[15]))
    out.update(zip(("session", "peer_session", "peer_tick_ms", "peer_age_ms_raw",
                    "start_tick_ms", "run_tick_ms", "rejected", "duplicates", "stale",
                    "session_rejected"), struct.unpack_from("<10I", blob, 16)))
    _floats(blob, 56, ("target_deg", "actual_deg", "error_deg", "calculated_rpm",
                      "zero_deg", "heading_yaw_deg", "heading_rate_dps"), out)
    out["output_current_command_raw"] = list(struct.unpack_from("<4h", blob, 84))
    out["feedback_rpm"] = list(struct.unpack_from("<4h", blob, 92))
    out["setting"], out["speed"] = struct.unpack_from("<2H", blob, 100)
    out["flags"] = struct.unpack_from("<I", blob, 104)[0]
    out["flag_bits"] = {name: bool(out["flags"] & (1 << index))
                        for index, name in enumerate(("zero_valid", "peer_seen", "command_seen",
                                                       "follow_armed", "local_enabled", "saturated"))}
    out["peer_age_ms"] = out["peer_age_ms_raw"] if out["flag_bits"]["peer_seen"] else None
    out.update(zip(("control_mode", "motion", "control_fault", "feedback_fresh_mask",
                    "heading_state", "heading_error", "peer_flags", "command_phase"),
                   blob[108:116]))
    _floats(blob, 116, ("follow_target_rpm", "follow_bias_current_command_raw"), out)
    out.update(selected_wheel_zero_based=blob[124], estimator=blob[125],
               peer_sequence=blob[126], tx_sequence=blob[127])
    out["note"] = ("Software observation at the stated marker; loop-entry and trigger-observer "
                   "snapshots are not exact hardware fault instants. Currents are commands.")
    return out


def decode_loop_diagnostic(blob):
    out = _section_header(blob, b"LP42", 128)
    out["uart_counters_cumulative_since_boot"] = bool(blob[6])
    out.update(zip((
        "observed_tick_ms", "run_loops", "run_control_steps", "run_imu_polls",
        "max_loop_entry_gap_cycles", "max_loop_duration_cycles", "max_control_gap_ms",
        "max_imu_poll_gap_ms", "uart_rx_bytes", "uart_ring_overflow", "uart_error_callbacks",
        "uart_rearm_failures", "uart_recoveries", "uart_line_timeouts", "uart_line_invalid",
        "uart_tx_failed", "uart_tx_packets", "uart_dump_packets", "uart_legacy_packets",
        "uart_ring_depth", "uart_max_ring_depth", "dump_offset", "dump_mode",
        "uart_hal_error_code", "uart_gstate", "uart_rxstate", "core_clock_hz",
        "observed_cycles", "generation"), struct.unpack_from("<29I", blob, 8)))
    clock = out["core_clock_hz"]
    for key in ("max_loop_entry_gap_cycles", "max_loop_duration_cycles"):
        out[key[:-7] + "_us"] = out[key] * 1e6 / clock if clock else None
    out["note"] = ("Loop statistics cover this arm; UART counters cover the entire boot. "
                   "32-bit DWT durations cannot detect a stall longer than one counter period.")
    return out


def decode_whole_imu_diagnostic(blob):
    out = _section_header(blob, b"WS42", 128)
    out["seen_new_raw_sample"] = bool(blob[6])
    out.update(zip(("polls", "new_samples", "no_sample", "io_fail", "max_sample_gap_ms",
                    "last_sample_tick_ms", "first_sample_tick_ms"),
                   struct.unpack_from("<7I", blob, 8)))
    _floats(blob, 36, (
        "accel_norm_squared_min_ms4", "accel_norm_squared_max_ms4",
        "temperature_min_c", "temperature_max_c",
        "accel_min_x_ms2", "accel_min_y_ms2", "accel_min_z_ms2",
        "accel_max_x_ms2", "accel_max_y_ms2", "accel_max_z_ms2",
        "gyro_min_x_dps", "gyro_min_y_dps", "gyro_min_z_dps",
        "gyro_max_x_dps", "gyro_max_y_dps", "gyro_max_z_dps",
        "last_gyro_x_dps", "last_gyro_y_dps", "last_gyro_z_dps",
        "last_accel_x_ms2", "last_accel_y_ms2", "last_accel_z_ms2", "last_temperature_c"), out)
    out["note"] = ("Raw BHI-returned samples for this arm, independent of Heading health. "
                   "With seen_new_raw_sample=false, zero range fields are unavailable evidence.")
    return out


def decode_af_receive_diagnostic(blob):
    out = _section_header(blob, b"AR42", 64)
    out.update(pre_af_state=blob[6], post_af_state=blob[7],
               observed_tick_ms=struct.unpack_from("<I", blob, 8)[0],
               received_tick_ms=struct.unpack_from("<I", blob, 12)[0],
               control_packet_hex=blob[16:24].hex())
    out.update(zip(("pre_fault", "pre_command_phase", "pre_peer_flags", "pre_peer_sequence",
                    "post_fault", "post_command_phase", "post_peer_flags", "post_peer_sequence"),
                   blob[24:32]))
    out.update(zip(("pre_peer_tick_ms", "post_peer_tick_ms", "pre_session", "post_session",
                    "verdict", "pre_peer_session", "post_peer_session", "valid"),
                   struct.unpack_from("<8I", blob, 32)))
    out["available"] = bool(out["valid"])
    out["verdict_bits"] = {name: bool(out["verdict"] & (1 << index))
                           for index, name in enumerate((
                               "rejected_increased", "stale_increased", "duplicates_increased",
                               "session_rejected_increased", "state_changed", "fault_changed",
                               "peer_observation_advanced"))}
    out["note"] = ("Most recent AF_ReceiveAt observation, frozen on a new AF fault or first trigger. "
                   "available=false means no packet was observed; this is not a missing section.")
    return out

def _decode_sample42(record, index, trigger_tick, trigger_index, core_clock, gyro_full_scale=500, accel_full_scale_g=3):
    # Reuse the exact IT41 raw-byte conversion, including failed-transaction flags.
    legacy = bytearray(TRACE_BYTES)
    legacy[:6] = b"IT41" + bytes((1, 1))
    struct.pack_into("<HIII", legacy, 6, 1, 1, 1, trigger_tick)
    legacy[20] = 1
    struct.pack_into("<H", legacy, 22, 0 if index == trigger_index else 65535)
    legacy[64:94] = record[:30]
    struct.pack_into("<I", legacy, TRACE_BYTES - 4, zlib.crc32(legacy[:-4]))
    row = _decode_trace41(bytes(legacy))["samples"][0]
    # IT41 and old IT42/IT43 used +/-500. New SI42 metadata is explicit and
    # independent of firmware version or the latest possibly bad register read.
    for axis in "xyz":
        row["gyro_dps_"+axis] = row["gyro_raw_"+axis] * gyro_full_scale / 32768 if row["gyro_complete"] else None
    row["gyro_full_scale_dps"] = gyro_full_scale
    for axis in "xyz":
        row["accel_ms2_"+axis] = row["accel_raw_"+axis] * (accel_full_scale_g * 9.80665 / 32768) if row["accel_complete"] else None
    norm = math.sqrt(sum(row["accel_ms2_"+axis]**2 for axis in "xyz")) if row["accel_complete"] else None
    row["accel_norm_ms2"] = norm
    row["raw_tilt_deg"] = math.degrees(math.acos(max(-1.,min(1.,row["accel_ms2_z"]/norm)))) if norm else None
    row["accel_full_scale_g"] = accel_full_scale_g
    row.update(index=index, trigger_sample=index == trigger_index, raw_record_hex=record.hex())
    drdy, read_start, yaw = struct.unpack_from("<IIi", record, 30)
    estimated = struct.unpack_from("<H", record, 42)[0]
    packed = record[47]
    row.update(drdy_cycles=drdy, read_start_cycles=read_start,
               drdy_cycle_valid=bool(drdy),
               drdy_to_read_cycles=((read_start - drdy) & 0xffffffff) if drdy else None,
               yaw_mdeg=None if yaw == -2147483648 else yaw,
               yaw_deg=None if yaw == -2147483648 else yaw / 1000.0,
               estimated_tilt_cdeg=None if estimated == 65535 else estimated,
               estimated_tilt_deg=None if estimated == 65535 else estimated / 100.0,
               heading_state=record[44], heading_error=record[45],
               heading_branch=record[46],
               heading_branch_name=HEADING_BRANCHES.get(record[46], "unknown"),
               heading_flags_packed=packed)
    row["heading_flag_bits"] = dict(zip((
        "correction_allowed", "correction_used", "norm_rejected", "innovation_rejected",
        "raw_pending", "gravity_valid", "sample", "dt_zero"),
        (bool(packed & (1 << bit)) for bit in range(8))))
    row["drdy_to_read_us"] = (row["drdy_to_read_cycles"] * 1e6 / core_clock
                              if core_clock and drdy else None)
    return row



PROGRESS_REASON_BITS = {
    1: "heading_state_not_ready", 2: "heading_unseen",
    4: "yaw_nonfinite", 8: "rate_nonfinite", 16: "heading_age_exceeds_limit",
    32: "zero_unavailable", 64: "af_state_not_align_or_active",
    128: "relative_nonfinite", 256: "relative_exceeds_limit",
    512: "observer_packet_flags_mismatch",
}


def decode_progress_diagnostic(blob):
    """PG43 observes the actual emitted health flags; it changes no decision."""
    out = _section_header(blob, b"PG43", 128)
    if any(blob[index] not in (0, 1) for index in (6, 22, 23, 25, 26, 27, 28, 29, 30, 122)):
        raise ValueError("PG43 boolean field must be 0 or 1")
    if blob[120] not in (0, 1, 2):
        raise ValueError("PG43 observation kind invalid")
    out.update(valid=bool(blob[6]), actual_flags=blob[7])
    out.update(zip(("observed_tick_ms", "heading_tick_ms", "heading_age_ms"),
                   struct.unpack_from("<3I", blob, 8)))
    out.update(
        heading_state=blob[20], heading_error=blob[21], heading_seen=bool(blob[22]),
        heading_healthy=bool(blob[23]), af_state=blob[24], zero_valid=bool(blob[25]),
        finite_yaw=bool(blob[26]), finite_rate=bool(blob[27]),
        relative_evaluated=bool(blob[28]), relative_finite=bool(blob[29]),
        relative_over_limit=bool(blob[30]), expected_flags=blob[31])
    out.update(zip(("session", "boot", "generation", "reason_bits"),
                   struct.unpack_from("<4I", blob, 32)))
    out["reason_bits_decoded"] = {
        name: bool(out["reason_bits"] & bit) for bit, name in PROGRESS_REASON_BITS.items()}
    out["reasons"] = [name for name, value in out["reason_bits_decoded"].items() if value]
    out["unknown_reason_bits"] = out["reason_bits"] & ~sum(PROGRESS_REASON_BITS)
    _floats(blob, 48, ("yaw_deg", "rate_dps", "zero_deg", "relative_deg", "relative_limit_deg"), out)
    out["relative_deg_raw"] = out["relative_deg"]
    if not out["relative_evaluated"]:
        out["relative_deg"] = None
    out["heading_max_gap_ms"] = struct.unpack_from("<I", blob, 68)[0]
    out.update(tx_sequence_before=blob[72], tx_sequence_after=blob[73],
               command_phase=blob[74], peer_flags=blob[75],
               actual_packet_hex=blob[76:84].hex(), fault_valid=blob[84],
               fault_error=blob[85], fault_source=blob[86], live_branch=blob[87],
               live_branch_name=HEADING_BRANCHES.get(blob[87], "unknown"))
    _floats(blob, 88, ("raw_tilt_deg", "estimated_tilt_deg", "af_actual_deg", "af_target_deg"), out)
    out.update(zip(("peer_age_ms", "diagnostic_dt_ms", "diagnostic_flags", "run_tick_ms"),
                   struct.unpack_from("<4I", blob, 104)))
    out.update(kind=blob[120], kind_name={
        0: "none", 1: "active_flags_anomaly",
        2: "business_fault_withdrawal"}[blob[120]],
        af_fault=blob[121], prior_active=bool(blob[122]),
        is_active_flags_observation=blob[120] == 1,
        is_business_fault_withdrawal=blob[120] == 2)
    if out["kind"] == 2:
        out["note"] = (
            "First withdrawal after a business AF fault following same-session ACTIVE; manual "
            "STOP is excluded. Reason bits describe the withdrawn packet and do not identify "
            "the initiating fault; compare af_fault and earlier snapshots. No physical cause is proved.")
    else:
        out["note"] = (
            "First observed emitted flags != 7 while handheld AF_ACTIVE with a nonzero session. "
            "valid=false means no qualifying event was observed; reason bits describe software "
            "conditions, not a proven physical IMU cause. Relative zero is unavailable unless evaluated.")
    return out

def _decode_trace42(blob):
    is43 = blob[:4] == b"IT43"
    trace_schema = 3 if is43 else 2
    trace_header_bytes = TRACE43_HEADER_BYTES if is43 else TRACE42_HEADER_BYTES
    trace_base = TRACE43_BASE if is43 else TRACE42_BASE
    if (len(blob) < trace_base + 4
            or blob[:5] != (b"IT43" if is43 else b"IT42") + bytes((trace_schema,))):
        raise ValueError("IT42/IT43原始样本格式/长度不匹配")
    role, count = blob[5], struct.unpack_from("<H", blob, 6)[0]
    trends = struct.unpack_from("<H", blob, 60)[0]
    expected_length = trace_base + count * 48 + trends * 32 + 4
    trigger_index = struct.unpack_from("<H", blob, 22)[0]
    if (role not in (1, 2) or count > TRACE42_MAX_SAMPLES
            or trends > TRACE42_MAX_TRENDS or len(blob) != expected_length
            or (trigger_index != 65535 and trigger_index >= count)
            or blob[20] not in (1, 2, 3) or blob[62] not in (1, 2, 3, 4)
            or blob[63] not in (0, 1)
            or (blob[62] != 1 and trigger_index != 65535)
            or (blob[20] != 1 and blob[62] != 4)):
        raise ValueError("IT42角色/数量/触发标识/长度异常")
    crc = struct.unpack_from("<I", blob, len(blob) - 4)[0]
    if zlib.crc32(blob[:-4]) != crc:
        raise ValueError("IT42原始样本CRC32校验失败")
    result = {
        "schema": trace_schema, "format": "IT43" if is43 else "IT42", "role": role, "sample_count": count,
        "trend_count": trends, "generation": struct.unpack_from("<I", blob, 8)[0],
        "boot": struct.unpack_from("<I", blob, 12)[0],
        "trigger_tick_ms": struct.unpack_from("<I", blob, 16)[0],
        "trigger_kind": blob[20], "trigger_reason": blob[21],
        "trigger_index": None if trigger_index == 65535 else trigger_index,
        "first_tick_ms": struct.unpack_from("<I", blob, 24)[0],
        "frozen_tick_ms": struct.unpack_from("<I", blob, 28)[0],
        "trigger_source": blob[62],
        "trigger_source_name": {1: "current_sample", 2: "cached_sample",
                                3: "no_sample", 4: "non_imu_event"}[blob[62]],
        "post_complete": bool(blob[63]), "crc32": f"{crc:08x}",
        "wire_bytes": len(blob), "context": {},
    }
    result.update(zip(("attempts", "accepted", "duplicates", "io_errors",
                       "config_errors", "max_read_us", "max_accepted_gap_ms"),
                      struct.unpack_from("<7I", blob, 32)))
    from can_capture_decode import decode_can_capture, decode_motor_raw
    result["missing_sections"] = []
    result["section_errors"] = {}
    decoders = {
        "heading": decode_heading_diagnostic, "boot": decode_boot_diagnostic,
        "spi": decode_spi_diagnostic, "control_pre": decode_control_diagnostic,
        "control_post": decode_control_diagnostic, "control_start": decode_control_diagnostic,
        "motor_end": decode_motor_raw, "motor_start": decode_motor_raw,
        "loop_uart": decode_loop_diagnostic, "whole_imu": decode_whole_imu_diagnostic,
        "angle_follow": decode_af_receive_diagnostic,
    }
    for name, offset, length in CONTEXT_BLOCKS:
        block = blob[offset:offset + length]
        context = {"offset": offset, "length": length, "raw_hex": block.hex(), "decoded": False}
        try:
            decoded = decoders[name](block)
            if "role" in decoded and decoded["role"] != role:
                raise ValueError("context板角色不匹配")
            if name.startswith("control_"):
                expected_marker = {"control_pre": 1, "control_post": 2, "control_start": 3}[name]
                if not decoded["valid"] or decoded["marker"] != expected_marker:
                    raise ValueError("控制上下文valid/marker不匹配")
            context.update(decoded, decoded=True)
        except (ValueError, struct.error) as exc:
            context["decode_error"] = str(exc)
            result["missing_sections"].append(name)
            result["section_errors"][name] = str(exc)
        result["context"][name] = context
    can_blob = blob[trace_header_bytes:trace_base]
    can_context = {"offset": trace_header_bytes, "length": TRACE42_CAN_BYTES,
                   "raw_hex": can_blob.hex(), "decoded": False}
    try:
        can = decode_can_capture(can_blob)
        if can["role"] != role:
            raise ValueError("CAN板角色不匹配")
        can_context.update(can, decoded=True)
    except (ValueError, struct.error) as exc:
        can_context["decode_error"] = str(exc)
        result["missing_sections"].append("can")
        result["section_errors"]["can"] = str(exc)
    result["context"]["can"] = can_context
    if is43:
        block = blob[1536:1664]
        progress = {"offset": 1536, "length": 128, "raw_hex": block.hex(), "decoded": False}
        try:
            decoded = decode_progress_diagnostic(block)
            if decoded["role"] != role:
                raise ValueError("PG43板角色不匹配")
            progress.update(decoded, decoded=True)
        except (ValueError, struct.error) as exc:
            progress["decode_error"] = str(exc)
            result["missing_sections"].append("pipeline_progress")
            result["section_errors"]["pipeline_progress"] = str(exc)
        result["context"]["pipeline_progress"] = progress
    result["diagnostic_sections_complete"] = not result["missing_sections"]
    spi = result["context"]["spi"]
    spi_raw = blob[448:576]
    # Never silently fall back to500 when an explicit new range marker exists
    # but the SPI metadata failed validation (including unknown range codes).
    if spi_raw[119] & 4 and not spi.get("decoded"):
        raise ValueError("Cannot decode explicit gyro range: invalid SPI metadata")
    gyro_scale = spi.get("gyro_full_scale_dps",500)
    result["gyro_full_scale_dps"] = gyro_scale
    result["gyro_scale_source"] = spi.get("gyro_scale_source","legacy_fixed_500dps")
    accel_scale = spi.get("accel_full_scale_g",3)
    result["accel_full_scale_g"] = accel_scale
    result["accel_scale_source"] = spi.get("accel_scale_source","legacy_fixed_3g")
    clock = spi.get("core_clock_hz", 0)
    result["samples"] = [
        _decode_sample42(blob[trace_base + index * 48:trace_base + (index + 1) * 48],
                         index, result["trigger_tick_ms"], trigger_index, clock, gyro_scale, accel_scale)
        for index in range(count)]
    trend_start = trace_base + count * 48
    result["trends"] = []
    for index in range(trends):
        record = blob[trend_start + index * 32:trend_start + (index + 1) * 32]
        tick = struct.unpack_from("<I", record)[0]
        out = {"index": index, "tick_ms": tick,
               "relative_to_trigger_ms": ((tick - result["trigger_tick_ms"] + 2**31) % 2**32) - 2**31,
               "flags": struct.unpack_from("<I", record, 28)[0], "raw_record_hex": record.hex()}
        _floats(record, 4, ("yaw_deg", "raw_tilt_deg", "estimated_tilt_deg",
                           "accel_norm_ms2", "target_deg", "calculated_rpm"), out)
        out["trigger_marker"] = bool(out["flags"] & 0x80000000)
        if not out["trigger_marker"]:
            out.update(heading_state=out["flags"] & 255, heading_error=(out["flags"] >> 8) & 255,
                       af_state=(out["flags"] >> 16) & 255, af_fault=(out["flags"] >> 24) & 255)
        result["trends"].append(out)
    return result


def decode_trace(blob):
    """Decode IT41, IT42 or IT43 without accessing a device."""
    blob = bytes(blob)
    result = _decode_trace42(blob) if blob[:4] in (b"IT42", b"IT43") else _decode_trace41(blob)
    result["raw_blob_hex"] = blob.hex()
    return result


class BulkCollector:
    """Incremental bounded IMU2 stream parser; no reads, waits or serial access."""

    def __init__(self, role, boot, baseline_generation, minimum_tick=None):
        if role not in (1, 2):
            raise ValueError("板角色必须为1或2")
        self.role, self.boot = role, boot
        self.baseline_generation, self.minimum_tick = baseline_generation, minimum_tick
        self.buffer = bytearray()
        self.identity = None
        self.payload = bytearray()
        self.seen = bytearray()
        self.received = 0
        self.result = None
        self.wire_bytes = self.frames = self.data_frames = self.waiting_frames = 0
        self.bad_crc = self.trace_errors = self.resync = self.discarded_bytes = 0
        self.duplicate_frames = self.restarts = self.rejected = 0
        self.last_error = ""
        self.cancelled = False
        self.reboot_detected = False
        self.receiver_assembly_progress = None
        self.receiver_progress_updates = self.receiver_progress_rejected = 0

    def _reset(self):
        self.identity = None
        self.payload = bytearray()
        self.seen = bytearray()
        self.received = 0
        self.result = None

    def _reject(self, message):
        self.rejected += 1
        self.last_error = message

    def _discard(self, count):
        if count:
            del self.buffer[:count]
            self.discarded_bytes += count
            self.resync += 1

    def cancel(self):
        self.cancelled = True
        self.buffer.clear()
        self._reset()

    def _accept_receiver_progress(self, role, total, received, identity, generation, boot):
        # Firmware reports CAN-side reception. These bytes are never copied into
        # the PC payload and cannot advance its CRC/identity/completeness.
        message = None
        if role not in (0, self.role):
            message = "接收端等待进度的板角色不匹配"
        elif boot not in (0, self.boot):
            message = "接收端等待进度的启动标识不匹配"
        elif (boot or generation) and not newer(generation, self.baseline_generation):
            message = "旧运行接收进度，不能关联本次采样"
        if message is not None:
            self.receiver_progress_rejected += 1
            self._reject(message)
            return
        self.receiver_progress_updates += 1
        self.receiver_assembly_progress = {
            "source": "firmware_reported_receiver_assembly",
            "role": role, "received_bytes": received, "required_bytes": total,
            "fraction": received / total if total else None,
            "generation": generation, "boot": boot, "trace_identity": f"{identity:08x}",
            "identity_verified": (role == self.role and boot == self.boot
                                  and newer(generation, self.baseline_generation)),
            "note": "Receiver assembly progress only; not PC receipt or CRC-verified completion.",
        }

    def _accept(self, header, payload):
        _, _, role, status, _, total, offset, length, _, identity, generation, boot = header
        if status == 0:
            self.waiting_frames += 1
            self._accept_receiver_progress(role, total, offset, identity, generation, boot)
            return
        self.data_frames += 1
        if role != self.role:
            self._reject("Bulk板角色不匹配")
            return
        if boot != self.boot:
            self.reboot_detected = True
            self._reset()
            self._reject("Bulk启动标识不匹配，可能已重启")
            return
        if self.reboot_detected:
            self._reject("Bulk已观察到启动变化，必须重新确认本次采样身份")
            return
        if not newer(generation, self.baseline_generation):
            self._reject("旧运行缓冲，不能关联本次采样")
            return
        key = (total, identity, generation, boot, role)
        if self.identity != key:
            if self.identity is not None:
                self.restarts += 1
            self._reset()
            self.identity = key
            self.payload = bytearray(total)
            self.seen = bytearray(total)
        for index, value in enumerate(payload, offset):
            if self.seen[index] and self.payload[index] != value:
                self._reset()
                self._reject("Bulk同一位置内容冲突，已清空当前组包")
                return
        duplicate = all(self.seen[offset:offset + length])
        if duplicate:
            self.duplicate_frames += 1
        for index, value in enumerate(payload, offset):
            if not self.seen[index]:
                self.received += 1
                self.seen[index] = 1
            self.payload[index] = value
        if self.received != total:
            return
        try:
            result = decode_trace(bytes(self.payload))
            if (result.get("format") not in ("IT42", "IT43") or result["role"] != role
                    or result["boot"] != boot or result["generation"] != generation
                    or int(result["crc32"], 16) != identity):
                raise ValueError("Bulk与原始缓冲的CRC/角色/启动/代数身份不匹配")
            if self.minimum_tick is not None and not newer(result["trigger_tick_ms"], self.minimum_tick):
                raise ValueError("触发时间早于本次启动基线")
            if not result["sample_count"]:
                raise ValueError("缓冲为空，未取得原始样本")
        except (ValueError, OverflowError, struct.error) as exc:
            self.trace_errors += 1
            self._reject(str(exc))
            self._reset()
            return
        self.result = result

    def _parse(self):
        while not self.result:
            offset = self.buffer.find(BULK_SYNC)
            if offset < 0:
                self._discard(max(0, len(self.buffer) - len(BULK_SYNC) + 1))
                return
            self._discard(offset)
            if len(self.buffer) < BULK_HEADER.size:
                return
            header = BULK_HEADER.unpack_from(self.buffer)
            _, version, role, status, reserved, total, offset, length, reserved16, _, _, _ = header
            if (version != 1 or status not in (0, 1) or reserved or reserved16
                    or length > BULK_MAX_PAYLOAD
                    or (status == 0 and (length != 0 or role not in (0, 1, 2)
                        or total > TRACE43_MAX_BYTES or offset > total
                        or (total == 0 and offset != 0)))
                    or (status == 1 and (role not in (1, 2)
                        or not TRACE42_BASE + 4 <= total <= TRACE43_MAX_BYTES
                        or (total - 4) % 16 != 0
                        or length == 0 or offset + length > total))):
                self._reject("Bulk分片头格式/长度异常")
                self._discard(1)
                continue
            frame_length = BULK_HEADER.size + length + 4
            if len(self.buffer) < frame_length:
                return
            frame = bytes(self.buffer[:frame_length])
            crc = struct.unpack_from("<I", frame, frame_length - 4)[0]
            if zlib.crc32(frame[:-4]) != crc:
                self.bad_crc += 1
                self._reject("Bulk分片CRC32校验失败")
                self._discard(1)
                continue
            del self.buffer[:frame_length]
            self.frames += 1
            self._accept(header, frame[BULK_HEADER.size:-4])

    def feed(self, data):
        if not isinstance(data, (bytes, bytearray, memoryview)):
            raise TypeError("BulkCollector.feed只接受字节流")
        if self.cancelled:
            return False
        if self.result is not None:
            return bool(self.result.get("diagnostic_sections_complete"))
        self.wire_bytes += len(data)
        # Even a huge corrupt input cannot grow the parsing buffer without bound.
        for start in range(0, len(data), 4096):
            self.buffer.extend(data[start:start + 4096])
            self._parse()
            if self.result is not None:
                self.buffer.clear()
                break
        return bool(self.result and self.result.get("diagnostic_sections_complete"))

    def status(self):
        missing = []
        if self.identity is not None:
            index = 0
            while index < len(self.seen) and len(missing) < 64:
                if self.seen[index]:
                    index += 1
                    continue
                start = index
                while index < len(self.seen) and not self.seen[index]:
                    index += 1
                missing.append({"offset": start, "length": index - start})
        total = len(self.payload)
        state = ("cancelled" if self.cancelled else ("complete" if self.result.get("diagnostic_sections_complete")
                       else "incomplete_sections") if self.result is not None
                 else "reboot_detected" if self.reboot_detected else "receiving" if self.identity
                 else "waiting")
        return {"complete": bool(self.result and self.result.get("diagnostic_sections_complete")),
                "trace_received": self.result is not None, "status": state,
                "diagnostic_sections_complete": bool(self.result and self.result.get("diagnostic_sections_complete")),
                "missing_sections": self.result.get("missing_sections", []) if self.result else [],
                "received_bytes": self.received, "required_bytes": total,
                "missing_bytes": total - self.received, "missing": missing,
                "wire_bytes": self.wire_bytes, "frames": self.frames,
                 "data_frames": self.data_frames, "waiting_frames": self.waiting_frames,
                "receiver_assembly_progress": (dict(self.receiver_assembly_progress)
                                               if self.receiver_assembly_progress else None),
                "receiver_progress_updates": self.receiver_progress_updates,
                "receiver_progress_rejected": self.receiver_progress_rejected,
                "bad_crc": self.bad_crc, "trace_errors": self.trace_errors,
                "resync": self.resync, "discarded_bytes": self.discarded_bytes,
                "duplicate_frames": self.duplicate_frames, "restarts": self.restarts,
                "rejected": self.rejected, "last_error": self.last_error,
                "buffer_bytes": len(self.buffer), "reboot_detected": self.reboot_detected}


from capture_storage import ExportError, export_trial as _export_trial


def export_trial(trial, diagnostic):
    """Compatibility entry point for the reliable capture storage implementation."""
    return _export_trial(trial, diagnostic)
