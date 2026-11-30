"""Stopped-trial exports with atomic files and explicit completeness evidence.

This module uses only the standard library. It has no serial or hardware access.
CSV rows describe raw observations, including unsuccessful sensor transactions;
"valid" below checks the record structure, not whether the sensor was healthy.
"""
from collections.abc import Mapping
from datetime import datetime, timedelta, timezone
from pathlib import Path
import csv
import hashlib
import json
import os
import re
import tempfile

BOARDS = ("chassis", "handheld")
IDENTITY_COLUMNS = ("sample_number", "sample_id")
CST = timezone(timedelta(hours=8))
NOTE = "保存成功只指数据落盘；不代表实车通过或IMU故障已修复。"


class ExportError(RuntimeError):
    """An export failed; manifest contains the best available failure evidence."""

    def __init__(self, message, manifest):
        super().__init__(message)
        self.manifest = manifest


def _now():
    return datetime.now(CST).isoformat(timespec="milliseconds")


def _safe_target(folder, filename):
    target = folder / filename
    # Existing symlinks must not redirect reads/writes outside the trial.
    if target.resolve().parent != folder:
        raise ValueError("导出目标不在本次采样目录内: " + filename)
    return target


def _atomic_write(path, write):
    """Flush and fsync a sibling temporary file before replacing its target."""
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8-sig" if path.suffix == ".csv" else "utf-8",
                newline="", dir=path.parent, prefix=".capture-" + path.name + ".",
                suffix=".tmp", delete=False) as stream:
            temporary = Path(stream.name)
            write(stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def _atomic_binary(path, data):
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode="wb", dir=path.parent,
                prefix=".capture-" + path.name + ".", suffix=".tmp", delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()


def _atomic_json(path, document):
    _atomic_write(path, lambda stream: json.dump(
        document, stream, ensure_ascii=False, indent=2, allow_nan=False))


def _record_value(value):
    if isinstance(value, (dict, list, tuple)):
        return json.dumps(value, ensure_ascii=False, allow_nan=False,
                          separators=(",", ":"))
    return value


def _write_csv(path, trial, rows):
    # Preserve the union of fields, including optional fields on later records.
    columns = list(IDENTITY_COLUMNS)
    for row in rows:
        for key in row:
            if key not in columns:
                columns.append(key)

    def write(stream):
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            result = {key: _record_value(value) for key, value in row.items()
                      if key not in IDENTITY_COLUMNS}
            result.update({key: trial[key] for key in IDENTITY_COLUMNS})
            writer.writerow(result)
    _atomic_write(path, write)


def _finite_json(value):
    """Reject unserializable/nonfinite values without discarding their evidence."""
    try:
        json.dumps(value, ensure_ascii=False, allow_nan=False)
        return True
    except (TypeError, ValueError, OverflowError):
        return False


def _validate_rows(value, label, issues):
    if not isinstance(value, list):
        issues.append(label + "必须是记录列表")
        return [], False
    rows = []
    valid = bool(value)
    for index, row in enumerate(value):
        if (not isinstance(row, Mapping) or not row
                or not any(key not in IDENTITY_COLUMNS for key in row)
                or any(not isinstance(key, str) for key in row)):
            issues.append(f"{label}[{index}]不是非空字段记录")
            valid = False
            continue
        row = dict(row)
        if not _finite_json(row):
            issues.append(f"{label}[{index}]包含非有限值或不可序列化字段")
            valid = False
        rows.append(row)
    if not value:
        issues.append(label + "为空")
    return rows, valid


def _inventory(folder):
    """Hash regular files immediately inside this trial, never follow symlinks."""
    result, issues = {}, []
    for path in sorted(folder.iterdir(), key=lambda item: item.name):
        if path.name == "manifest.json" or path.name.startswith(".capture-"):
            continue
        if path.is_symlink():
            issues.append({"file": path.name, "exception": "跳过符号链接，未读取目标"})
            continue
        if not path.is_file():
            continue
        try:
            digest = hashlib.sha256()
            size = 0
            with path.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    size += len(block)
                    digest.update(block)
            result[path.name] = {"size": size, "sha256": digest.hexdigest()}
        except OSError as exc:
            issues.append({"file": path.name, "exception": f"{type(exc).__name__}: {exc}"})
    return result, issues


def _invalid_json_constant(token):
    raise ValueError("非JSON有限数值: " + token)


def _required_log(folder, filename, identity, number, kind):
    """A save boolean alone cannot establish that this trial's log exists."""
    status = {"kind": kind, "exists": False, "valid_json": False,
              "identity_matches": False, "valid": False, "error": ""}
    try:
        path = _safe_target(folder, filename)
        if not path.is_file() or path.is_symlink():
            status["error"] = "缺少本次日志文件或不是常规文件"
            return status
        status["exists"] = True
        with path.open("r", encoding="utf-8-sig") as stream:
            document = json.load(stream, parse_constant=_invalid_json_constant)
        status["valid_json"] = True
        if (not isinstance(document, Mapping)
                or isinstance(document.get("sample_number"), bool)
                or not isinstance(document.get("sample_number"), int)
                or document.get("sample_number") != number
                or document.get("sample_id") != identity):
            status["error"] = "日志采样编号或sample_id与本次不匹配"
            return status
        status["identity_matches"] = status["valid"] = True
    except (OSError, ValueError, UnicodeError) as exc:
        status["error"] = type(exc).__name__ + ": " + str(exc)
    return status


def _base_manifest(trial, diagnostic):
    result = dict(trial) if isinstance(trial, Mapping) else {}
    result.update({
        "storage_schema": 1, "complete": False, "export_state": "exporting",
        "export_stage": "validate", "export_started_at": _now(),
        "capture_status": "正在导出采样数据", "files": {}, "required_files": {}, "validation_errors": [],
        "export_errors": [], "raw_trace_status": {},
        "run_saved": diagnostic.get("run_saved") is True,
        "diagnostic_saved": diagnostic.get("diagnostic_saved") is True,
        "run_outcome": diagnostic.get("run_outcome"), "note": NOTE,
    })
    return result


def export_trial(trial, diagnostic):
    """Write raw/trend CSVs, board context JSONs and an integrity manifest.

    Missing/incomplete diagnostic data returns an incomplete manifest. A physical
    write/hash failure raises ExportError carrying its failure manifest, after a
    best-effort manifest update. A fault run outcome is not a storage failure.

    The caller owns acquisition identity/CRC verification and sets each board's
    complete flag only after that verification. This exporter additionally checks
    nonempty record lists, finite fields, board roles and declared record counts.
    Both actual JSON logs must match this trial identity. Schema2 additionally
    requires the decoder's explicit confirmation of every mandatory section;
    incomplete context is exported as evidence but cannot report complete.
    """
    diagnostic = diagnostic if isinstance(diagnostic, Mapping) else {}
    manifest = _base_manifest(trial, diagnostic)
    if not isinstance(trial, Mapping) or not trial.get("folder"):
        manifest.update(export_state="skipped", export_stage="no_trial_folder",
                        capture_status="数据未保存：缺少本次采样目录")
        manifest["validation_errors"].append("缺少本次采样目录")
        return manifest

    folder = None
    manifest_path = None
    try:
        manifest["export_stage"] = "validate_trial"
        folder = Path(trial["folder"]).resolve()
        if not folder.is_dir():
            raise ValueError("本次采样目录不存在")
        manifest_path = _safe_target(folder, "manifest.json")
        number = trial.get("sample_number")
        identity = trial.get("sample_id", trial.get("id"))
        if isinstance(number, bool) or not isinstance(number, int) or number < 1:
            raise ValueError("采样序号必须为正整数")
        if (not isinstance(identity, str)
                or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,199}", identity)):
            raise ValueError("采样编号含非法字符或长度")
        identity_trial = {"sample_number": number, "sample_id": identity}
        manifest.update(identity_trial, folder=str(folder))
        # Replace the reservation status before any data-file operation.
        manifest["export_stage"] = "started"
        _atomic_json(manifest_path, manifest)
        required_logs_valid = True
        for kind, suffix in (("run", "run"), ("diagnostic", "diagnostics")):
            filename = identity + "_" + suffix + ".json"
            log_status = _required_log(folder, filename, identity, number, kind)
            manifest["required_files"][filename] = log_status
            if not log_status["valid"]:
                required_logs_valid = False
                manifest["validation_errors"].append(filename + ": " + log_status["error"])
        if diagnostic.get('capture_scope') == 'pc_quick' and diagnostic.get('raw_export_skipped') is True:
            # Explicit manual quick-finish records never claim raw completeness.
            manifest['files'], errors = _inventory(folder)
            if errors:
                raise OSError('快速记录文件无法安全核验SHA256')
            quick_ok = bool(required_logs_valid and manifest['run_saved'] and manifest['diagnostic_saved'])
            manifest.update(capture_scope='pc_quick', raw_export_skipped=True, complete=False,
                            quick_complete=quick_ok, export_state='quick_saved' if quick_ok else 'incomplete',
                            export_stage='complete', saved_at=_now(),
                            capture_status='快速运行记录已保存，未导出两板原始样本' if quick_ok else '快速运行记录未保存完整')
            manifest['raw_trace_status'] = {b:{'complete':False, 'status':'not_requested'} for b in BOARDS}
            _atomic_json(manifest_path, manifest)
            return manifest
        raw_traces = diagnostic.get("raw_traces")
        if not isinstance(raw_traces, Mapping):
            raw_traces = {}
            manifest["validation_errors"].append("缺少双板原始数据")
        board_complete = []
        for board in BOARDS:
            manifest["export_stage"] = board + ".validate"
            item = raw_traces.get(board)
            item = item if isinstance(item, Mapping) else {}
            status = {key: value for key, value in item.items() if key != "data"}
            trace = item.get("data")
            issues = []
            if not isinstance(trace, Mapping):
                trace = {}
                issues.append("缺少原始数据摘要")
            samples, valid = _validate_rows(trace.get("samples"), "samples", issues)
            if trace.get("schema") in (2, 3):
                sections_complete = trace.get("diagnostic_sections_complete") is True
                missing_sections = trace.get("missing_sections", [])
                status["diagnostic_sections_complete"] = sections_complete
                status["missing_sections"] = missing_sections
                if not sections_complete or missing_sections:
                    issues.append("本版必需诊断section不完整或尚未确认")
                    if isinstance(missing_sections, (list, tuple)):
                        issues.extend("缺少诊断section: " + str(section) for section in missing_sections)
                    elif missing_sections:
                        issues.append("missing_sections格式异常: " + str(missing_sections))
                    valid = False
            if "sample_count" in trace:
                count = trace["sample_count"]
                if isinstance(count, bool) or not isinstance(count, int) or count != len(samples):
                    issues.append("sample_count与实际记录数不匹配")
                    valid = False
            if "role" in trace and (isinstance(trace["role"], bool)
                                    or trace["role"] != (1 if board == "chassis" else 2)):
                issues.append("板角色与导出目标不匹配")
                valid = False
            trends = []
            if "trends" in trace:
                trends, trend_valid = _validate_rows(trace["trends"], "trends", issues)
                # An optional empty trend list needs no CSV and is not required.
                if trace["trends"] != [] and not trend_valid:
                    valid = False
                elif trace["trends"] == []:
                    issues = [issue for issue in issues if issue != "trends为空"]
                if "trend_count" in trace:
                    trend_count = trace["trend_count"]
                    if (isinstance(trend_count, bool) or not isinstance(trend_count, int)
                            or trend_count != len(trends)):
                        issues.append("trend_count与实际记录数不匹配")
                        valid = False
            status.update(export_sample_count=len(samples), export_trend_count=len(trends),
                          samples_valid=valid, validation_errors=issues)
            manifest["raw_trace_status"][board] = status
            manifest["validation_errors"].extend(board + ": " + issue for issue in issues)
            board_complete.append(item.get("complete") is True and valid)
            if samples:
                manifest["export_stage"] = board + ".imu_csv"
                _write_csv(_safe_target(folder, identity + "_" + board + "_imu.csv"),
                           identity_trial, samples)
            if trends:
                manifest["export_stage"] = board + ".trend_csv"
                _write_csv(_safe_target(folder, identity + "_" + board + "_trend.csv"),
                           identity_trial, trends)
            if "raw_blob_hex" in trace:
                manifest["export_stage"] = board + ".binary"
                raw_blob = bytes.fromhex(trace["raw_blob_hex"])
                if not raw_blob:
                    raise ValueError("原始二进制包为空")
                _atomic_binary(_safe_target(folder, identity + "_" + board + "_imu.bin"), raw_blob)
            if trace or item:
                manifest["export_stage"] = board + ".context_json"
                context = {**identity_trial, "board": board, "collector": status,
                           "summary": {key: value for key, value in trace.items()
                                       if key not in ("samples", "trends", "raw_blob_hex")}}
                _atomic_json(_safe_target(folder, identity + "_" + board + "_context.json"),
                             context)
        manifest["export_stage"] = "inventory"
        manifest["files"], inventory_errors = _inventory(folder)
        if inventory_errors:
            manifest["inventory_errors"] = inventory_errors
            raise OSError("部分采样文件无法安全读取或计算SHA256")
        complete = (manifest["run_saved"] and manifest["diagnostic_saved"]
                    and required_logs_valid and all(board_complete))
        manifest.update(complete=complete, export_state="complete" if complete else "incomplete",
                        export_stage="manifest", saved_at=_now(),
                        capture_status="采样数据完整保存" if complete else "数据已保存，原始样本不完整")
        if not manifest["run_saved"]:
            manifest["validation_errors"].append("运行日志未确认保存")
        if not manifest["diagnostic_saved"]:
            manifest["validation_errors"].append("诊断日志未确认保存")
        final_manifest = {**manifest, "export_stage": "complete"}
        _atomic_json(manifest_path, final_manifest)
        return final_manifest
    except Exception as exc:
        stage = manifest.get("export_stage", "unknown")
        manifest.update(complete=False, export_state="failed", export_stage=stage,
                        capture_status="采样数据保存失败", saved_at=_now())
        manifest["export_errors"].append({
            "stage": stage, "type": type(exc).__name__, "message": str(exc)})
        if folder is not None and folder.is_dir():
            try:
                manifest["files"], inventory_errors = _inventory(folder)
                if inventory_errors:
                    manifest["inventory_errors"] = inventory_errors
            except Exception as inventory_exc:
                manifest["inventory_errors"] = [{
                    "exception": f"{type(inventory_exc).__name__}: {inventory_exc}"}]
        if manifest_path is not None:
            manifest["failure_manifest_saved"] = True
            try:
                _atomic_json(manifest_path, manifest)
            except Exception as manifest_exc:
                manifest["failure_manifest_saved"] = False
                manifest["export_errors"].append({
                    "stage": "failure_manifest", "type": type(manifest_exc).__name__,
                    "message": str(manifest_exc)})
            else:
                manifest["failure_manifest_saved"] = True
        raise ExportError("采样导出失败（" + stage + "）: " + str(exc), manifest) from exc
