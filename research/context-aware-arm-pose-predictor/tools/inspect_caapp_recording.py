#!/usr/bin/env python3
"""Read CAAPP telemetry recordings and export tracking/input data for analysis."""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
from pathlib import Path
from typing import Any, Iterator


MAGIC = b"CAAPPTLM"
FORMAT_VERSION = 2
SUPPORTED_FORMAT_VERSIONS = (1, 2)
ENDIAN_MARKER = 0x01020304
PVR_SUCCESS = 0
PVR_STATUS_ORIENTATION_TRACKED = 0x0001
PVR_STATUS_POSITION_TRACKED = 0x0002

FILE_HEADER = struct.Struct("<8sHHIIIQQqqQB7xQQQ")
RECORD_HEADER = struct.Struct("<IIQq")
TRACKING_PREFIX = struct.Struct("<QqQdqqqqqqiI")
PVR_POSE = struct.Struct("<3f4f3f3f3f3fdI")
STEAM_POSE = struct.Struct("<3d4d3d3d3d3dd4d3d4d3di4B")
DEVICE_TAIL = struct.Struct("<ii4B")
INPUT_SAMPLE_V1 = struct.Struct("<qQdii4fII")
INPUT_SAMPLE_V2 = struct.Struct("<qQdii4fIIi")
INPUT_SAMPLE = INPUT_SAMPLE_V2
LIFECYCLE_SAMPLE = struct.Struct("<IiiiIId")
FOOTER = struct.Struct("<QQQ")
TRACKING_PAYLOAD_SIZE = TRACKING_PREFIX.size + 3 * (PVR_POSE.size + STEAM_POSE.size + DEVICE_TAIL.size)
MAXIMUM_RECORD_SIZE = RECORD_HEADER.size + TRACKING_PAYLOAD_SIZE

RECORD_TRACKING = 1
RECORD_INPUT = 2
RECORD_LIFECYCLE = 3
RECORD_FOOTER = 0xFFFF

LIFECYCLE_EVENTS = {
    1: "recorder_started",
    2: "recorder_stopped",
    3: "pvr_session_created",
    4: "pvr_session_terminated",
    5: "controller_registered",
    6: "controller_connected",
    7: "controller_disconnected",
    8: "controller_reconnected",
    9: "controller_tracking_acquired",
    10: "hmd_tracking_lost",
    11: "hmd_tracking_regained",
    12: "tracking_recentered",
}

TRACKING_CSV_FIELDS = [
    "record_sequence", "sample_id", "device", "role", "steam_device_index",
    "registered", "driver_connected", "pvr_device_connected", "steam_device_connected", "pose_is_valid",
    "tracking_result", "pvr_query_result", "pvr_query_succeeded", "pvr_position_tracked",
    "pvr_orientation_tracked", "position_comparison_eligible", "orientation_comparison_eligible",
    "qpc_timestamp", "qpc_frequency", "qpc_seconds", "update_interval_ms",
    "pvr_time_at_query", "pvr_pose_timestamp", "pvr_timestamp_offset_ms",
    "pvr_status_flags_hex", "pvr_x", "pvr_y", "pvr_z", "pvr_q_x", "pvr_q_y",
    "pvr_q_z", "pvr_q_w", "pvr_vx", "pvr_vy", "pvr_vz", "pvr_angular_vx",
    "pvr_angular_vy", "pvr_angular_vz", "steam_x", "steam_y", "steam_z",
    "steam_q_w", "steam_q_x", "steam_q_y", "steam_q_z", "steam_vx", "steam_vy",
    "steam_vz", "steam_angular_vx", "steam_angular_vy", "steam_angular_vz",
    "steam_pose_time_offset", "steam_pose_time_offset_ms", "position_delta_x", "position_delta_y", "position_delta_z",
    "position_delta_m", "rotation_delta_degrees", "lock_wait_ms", "query_duration_ms",
    "recorder_submit_us",
]

INPUT_CSV_FIELDS = [
    "record_sequence", "qpc_timestamp", "qpc_seconds", "pvr_timestamp", "role",
    "steam_device_index", "trigger", "grip", "joystick_x", "joystick_y",
    "buttons_hex", "touches_hex", "pvr_query_result", "pvr_query_succeeded",
]


class RecordingError(ValueError):
    """Raised when a recording is malformed or has an unsupported format."""


def _read_exact(stream: Any, size: int, description: str) -> bytes:
    data = stream.read(size)
    if len(data) != size:
        raise RecordingError(f"truncated {description}: expected {size} bytes, got {len(data)}")
    return data


def _decode_pvr_pose(data: bytes, offset: int) -> tuple[dict[str, Any], int]:
    values = PVR_POSE.unpack_from(data, offset)
    pose = {
        "position": values[0:3],
        "orientation_xyzw": values[3:7],
        "linear_velocity": values[7:10],
        "angular_velocity": values[10:13],
        "linear_acceleration": values[13:16],
        "angular_acceleration": values[16:19],
        "timestamp": values[19],
        "status_flags": values[20],
    }
    return pose, offset + PVR_POSE.size


def _decode_steam_pose(data: bytes, offset: int) -> tuple[dict[str, Any], int]:
    values = STEAM_POSE.unpack_from(data, offset)
    pose = {
        "position": values[0:3],
        "orientation_wxyz": values[3:7],
        "linear_velocity": values[7:10],
        "angular_velocity": values[10:13],
        "linear_acceleration": values[13:16],
        "angular_acceleration": values[16:19],
        "pose_time_offset": values[19],
        "world_from_driver_rotation_wxyz": values[20:24],
        "world_from_driver_translation": values[24:27],
        "driver_from_head_rotation_wxyz": values[27:31],
        "driver_from_head_translation": values[31:34],
        "result": values[34],
        "pose_is_valid": bool(values[35]),
        "will_drift_in_yaw": bool(values[36]),
        "should_apply_head_model": bool(values[37]),
        "device_is_connected": bool(values[38]),
    }
    return pose, offset + STEAM_POSE.size


def _decode_tracking(payload: bytes) -> dict[str, Any]:
    expected_size = TRACKING_PREFIX.size + 3 * (PVR_POSE.size + STEAM_POSE.size + DEVICE_TAIL.size)
    if len(payload) != expected_size:
        raise RecordingError(f"invalid tracking record size: expected {expected_size}, got {len(payload)}")

    values = TRACKING_PREFIX.unpack_from(payload)
    sample = {
        "sample_id": values[0],
        "qpc_timestamp": values[1],
        "qpc_frequency": values[2],
        "pvr_time_at_query": values[3],
        "query_start_qpc": values[4],
        "query_complete_qpc": values[5],
        "lock_wait_ticks": values[6],
        "query_duration_ticks": values[7],
        "update_interval_ticks": values[8],
        "recorder_submit_ticks": values[9],
        "pvr_query_result": values[10],
        "devices": [],
    }
    offset = TRACKING_PREFIX.size
    for label in ("hmd", "left", "right"):
        pvr_pose, offset = _decode_pvr_pose(payload, offset)
        steam_pose, offset = _decode_steam_pose(payload, offset)
        device_index, role, is_registered, driver_connected, pvr_connected, _ = DEVICE_TAIL.unpack_from(payload, offset)
        offset += DEVICE_TAIL.size
        sample["devices"].append({
            "label": label,
            "pvr": pvr_pose,
            "steam": steam_pose,
            "steam_device_index": device_index,
            "role": role,
            "is_registered": bool(is_registered),
            "driver_connected": bool(driver_connected),
            "pvr_device_connected": bool(pvr_connected),
        })
    return sample


class RecordingReader:
    """Streaming reader for CAAPP recording versions 1 and 2."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.stream = self.path.open("rb")
        try:
            raw_header = _read_exact(self.stream, FILE_HEADER.size, "file header")
            values = FILE_HEADER.unpack(raw_header)
            magic, version, header_size, endian, record_header_size, maximum_record_size = values[:6]
            if magic != MAGIC:
                raise RecordingError("not a CAAPP telemetry recording")
            if version not in SUPPORTED_FORMAT_VERSIONS:
                raise RecordingError(f"unsupported recording version {version}")
            if header_size != FILE_HEADER.size or record_header_size != RECORD_HEADER.size:
                raise RecordingError(f"recording header sizes do not match format version {version}")
            if endian != ENDIAN_MARKER:
                raise RecordingError("unsupported byte order marker")
            if maximum_record_size != MAXIMUM_RECORD_SIZE:
                raise RecordingError("advertised maximum record size does not match the format")
            if values[11] not in (0, 1):
                raise RecordingError("recording completion flag must be 0 or 1")

            self.header = {
                "version": version,
                "header_size": header_size,
                "maximum_record_size": maximum_record_size,
                "session_id_high": values[6],
                "session_id_low": values[7],
                "qpc_frequency": values[8],
                "start_qpc": values[9],
                "start_utc_filetime": values[10],
                "complete": values[11] == 1,
                "records_written": values[12],
                "dropped_tracking_samples": values[13],
                "dropped_other_records": values[14],
            }
            if self.header["qpc_frequency"] <= 0:
                raise RecordingError("recording has an invalid QPC frequency")
        except (RecordingError, struct.error) as error:
            self.close()
            if isinstance(error, RecordingError):
                raise
            raise RecordingError("malformed recording header") from error

        input_struct = INPUT_SAMPLE_V1 if version == 1 else INPUT_SAMPLE_V2
        self.expected_record_sizes = {
            RECORD_TRACKING: RECORD_HEADER.size + TRACKING_PAYLOAD_SIZE,
            RECORD_INPUT: RECORD_HEADER.size + input_struct.size,
            RECORD_LIFECYCLE: RECORD_HEADER.size + LIFECYCLE_SAMPLE.size,
            RECORD_FOOTER: RECORD_HEADER.size + FOOTER.size,
        }
        self.input_struct = input_struct
        self.footer: dict[str, int] | None = None
        self.records_read = 0
        self._iterated = False
        self.truncated = False

    def close(self) -> None:
        if not self.stream.closed:
            self.stream.close()

    def __enter__(self) -> RecordingReader:
        return self

    def __exit__(self, exc_type: Any, exc_value: Any, traceback: Any) -> None:
        self.close()

    def __iter__(self) -> Iterator[dict[str, Any]]:
        if self._iterated:
            raise RecordingError("recording streams can only be iterated once")
        self._iterated = True
        while True:
            raw_record_header = self.stream.read(RECORD_HEADER.size)
            if not raw_record_header:
                break
            if len(raw_record_header) != RECORD_HEADER.size:
                if self.header["complete"]:
                    raise RecordingError("truncated record header in a completed recording")
                self.truncated = True
                break
            record_type, record_size, sequence, qpc_timestamp = RECORD_HEADER.unpack(raw_record_header)
            expected_size = self.expected_record_sizes.get(record_type)
            if expected_size is None:
                raise RecordingError(f"unknown record type {record_type}")
            if record_size != expected_size or record_size > self.header["maximum_record_size"]:
                raise RecordingError(f"invalid record size {record_size} for record type {record_type}")
            if sequence != self.records_read:
                raise RecordingError("record sequence is not contiguous from zero")
            if record_type == RECORD_FOOTER and self.footer is not None:
                raise RecordingError("recording contains more than one footer")
            payload = self.stream.read(record_size - RECORD_HEADER.size)
            if len(payload) != record_size - RECORD_HEADER.size:
                if self.header["complete"]:
                    raise RecordingError("truncated record payload in a completed recording")
                self.truncated = True
                break
            if record_type == RECORD_TRACKING:
                try:
                    record = _decode_tracking(payload)
                except struct.error as error:
                    raise RecordingError("malformed tracking record") from error
                if record["qpc_timestamp"] != qpc_timestamp:
                    raise RecordingError("tracking record QPC timestamp does not match its record header")
                if record["qpc_frequency"] <= 0 or record["qpc_frequency"] != self.header["qpc_frequency"]:
                    raise RecordingError("tracking record QPC frequency does not match the file header")
                if record["query_start_qpc"] != qpc_timestamp:
                    raise RecordingError("tracking query start does not match its QPC timestamp")
                if record["query_complete_qpc"] < record["query_start_qpc"]:
                    raise RecordingError("tracking query completion precedes its start")
                if record["query_duration_ticks"] != record["query_complete_qpc"] - record["query_start_qpc"]:
                    raise RecordingError("tracking query duration does not match its QPC endpoints")
                if min(record["lock_wait_ticks"], record["update_interval_ticks"],
                       record["recorder_submit_ticks"]) < 0:
                    raise RecordingError("tracking record contains a negative QPC duration")
                record.update({"type": "tracking", "sequence": sequence})
                self.records_read += 1
                yield record
            elif record_type == RECORD_INPUT:
                try:
                    values = self.input_struct.unpack(payload)
                except struct.error as error:
                    raise RecordingError("malformed input record") from error
                record = {
                    "type": "input",
                    "sequence": sequence,
                    "qpc_timestamp": values[0],
                    "qpc_frequency": values[1],
                    "pvr_timestamp": values[2],
                    "steam_device_index": values[3],
                    "role": values[4],
                    "trigger": values[5],
                    "grip": values[6],
                    "joystick": values[7:9],
                    "buttons": values[9],
                    "touches": values[10],
                    "pvr_query_result": values[11] if self.header["version"] == 2 else None,
                }
                if record["qpc_timestamp"] != qpc_timestamp:
                    raise RecordingError("input record QPC timestamp does not match its record header")
                if record["qpc_frequency"] <= 0 or record["qpc_frequency"] != self.header["qpc_frequency"]:
                    raise RecordingError("input record QPC frequency does not match the file header")
                self.records_read += 1
                yield record
            elif record_type == RECORD_LIFECYCLE:
                try:
                    values = LIFECYCLE_SAMPLE.unpack(payload)
                except struct.error as error:
                    raise RecordingError("malformed lifecycle record") from error
                record = {
                    "type": "lifecycle",
                    "sequence": sequence,
                    "qpc_timestamp": qpc_timestamp,
                    "event_id": values[0],
                    "event": LIFECYCLE_EVENTS.get(values[0], f"unknown_{values[0]}"),
                    "role": values[1],
                    "steam_device_index": values[2],
                    "result": values[3],
                    "pvr_status_flags": values[4],
                    "pvr_time": values[6],
                }
                self.records_read += 1
                yield record
            elif record_type == RECORD_FOOTER:
                try:
                    values = FOOTER.unpack(payload)
                except struct.error as error:
                    raise RecordingError("malformed footer record") from error
                self.footer = {
                    "records_written": values[0],
                    "dropped_tracking_samples": values[1],
                    "dropped_other_records": values[2],
                }
                if self.footer["records_written"] != self.records_read:
                    raise RecordingError("footer record count does not match data records")
                if self.header["complete"] and (
                    self.footer["dropped_tracking_samples"] != self.header["dropped_tracking_samples"] or
                    self.footer["dropped_other_records"] != self.header["dropped_other_records"]
                ):
                    raise RecordingError("header and footer drop counters do not match")
                if self.stream.read(1):
                    raise RecordingError("data follows the recording footer")
                break
        if self.header["complete"] and self.footer is None:
            raise RecordingError("recording is marked complete but has no footer")
        if self.header["complete"]:
            if self.header["records_written"] != self.records_read:
                raise RecordingError("header record count does not match data records")
            if self.footer is None or self.footer["records_written"] != self.header["records_written"]:
                raise RecordingError("header and footer record counts do not match")


class RunningStats:
    def __init__(self) -> None:
        self.count = 0
        self.invalid_value_count = 0
        self.minimum: float | None = None
        self.maximum: float | None = None
        self.mean = 0.0
        self._sum_squares = 0.0

    def add(self, value: float) -> None:
        if not math.isfinite(value):
            self.invalid_value_count += 1
            return
        next_count = self.count + 1
        if not self.count:
            self.count = 1
            self.minimum = self.maximum = self.mean = value
            return

        delta = value - self.mean
        next_mean = self.mean + delta / next_count
        delta_from_next_mean = value - next_mean
        next_sum_squares = self._sum_squares + delta * delta_from_next_mean
        if not all(math.isfinite(result) for result in (delta, next_mean, delta_from_next_mean, next_sum_squares)):
            self.invalid_value_count += 1
            return

        self.count = next_count
        self.minimum = min(self.minimum, value)
        self.maximum = max(self.maximum, value)
        self.mean = next_mean
        self._sum_squares = next_sum_squares

    def as_dict(self) -> dict[str, float | int | None]:
        return {
            "count": self.count,
            "invalid_value_count": self.invalid_value_count,
            "mean": self.mean if self.count else None,
            "min": self.minimum,
            "max": self.maximum,
            "stddev": math.sqrt(max(0.0, self._sum_squares / self.count)) if self.count else None,
        }


def _rotation_difference_degrees(pvr_xyzw: tuple[float, ...], steam_wxyz: tuple[float, ...]) -> float | None:
    pvr_wxyz = (pvr_xyzw[3], pvr_xyzw[0], pvr_xyzw[1], pvr_xyzw[2])
    if not all(math.isfinite(value) for value in pvr_wxyz + steam_wxyz):
        return None
    pvr_norm = math.hypot(*pvr_wxyz)
    steam_norm = math.hypot(*steam_wxyz)
    if pvr_norm == 0.0 or steam_norm == 0.0 or not math.isfinite(pvr_norm) or not math.isfinite(steam_norm):
        return None
    dot = abs(sum((pvr_wxyz[i] / pvr_norm) * (steam_wxyz[i] / steam_norm) for i in range(4)))
    difference = math.degrees(2.0 * math.acos(min(1.0, dot)))
    return difference if math.isfinite(difference) else None


def _position_difference(pvr_position: tuple[float, ...], steam_position: tuple[float, ...]) -> tuple[tuple[float, ...], float] | None:
    if len(pvr_position) != 3 or len(steam_position) != 3 or not all(
        math.isfinite(value) for value in pvr_position + steam_position
    ):
        return None
    delta = tuple(steam_position[i] - pvr_position[i] for i in range(3))
    if not all(math.isfinite(value) for value in delta):
        return None
    magnitude = math.hypot(*delta)
    if not math.isfinite(magnitude):
        return None
    return delta, magnitude


def _pvr_timestamp_offset_ms(record: dict[str, Any], pvr: dict[str, Any]) -> float | None:
    if record["pvr_query_result"] != PVR_SUCCESS:
        return None
    pose_timestamp = pvr["timestamp"]
    query_time = record["pvr_time_at_query"]
    if not math.isfinite(pose_timestamp) or not math.isfinite(query_time):
        return None
    offset = (pose_timestamp - query_time) * 1000.0
    return offset if math.isfinite(offset) else None


def _steam_pose_offset_ms(record: dict[str, Any], steam: dict[str, Any]) -> float | None:
    if record["pvr_query_result"] != PVR_SUCCESS or not steam["pose_is_valid"]:
        return None
    pose_time_offset = steam["pose_time_offset"]
    if not math.isfinite(pose_time_offset):
        return None
    offset = pose_time_offset * 1000.0
    return offset if math.isfinite(offset) else None


def tracking_csv_rows(record: dict[str, Any]) -> Iterator[dict[str, Any]]:
    frequency = record["qpc_frequency"]
    interval_ms = record["update_interval_ticks"] * 1000.0 / frequency
    lock_wait_ms = record["lock_wait_ticks"] * 1000.0 / frequency
    query_duration_ms = record["query_duration_ticks"] * 1000.0 / frequency
    recorder_submit_us = record["recorder_submit_ticks"] * 1_000_000.0 / frequency

    for device in record["devices"]:
        pvr = device["pvr"]
        steam = device["steam"]
        query_succeeded = record["pvr_query_result"] == PVR_SUCCESS
        position_tracked = bool(pvr["status_flags"] & PVR_STATUS_POSITION_TRACKED)
        orientation_tracked = bool(pvr["status_flags"] & PVR_STATUS_ORIENTATION_TRACKED)
        position_eligible = query_succeeded and position_tracked and steam["pose_is_valid"]
        orientation_eligible = query_succeeded and orientation_tracked and steam["pose_is_valid"]
        position_difference = (
            _position_difference(pvr["position"], steam["position"]) if position_eligible else None
        )
        rotation_delta = (
            _rotation_difference_degrees(pvr["orientation_xyzw"], steam["orientation_wxyz"])
            if orientation_eligible else None
        )
        position_delta = position_difference[0] if position_difference is not None else (None, None, None)
        delta_magnitude = position_difference[1] if position_difference is not None else None
        row = {
            "record_sequence": record["sequence"],
            "sample_id": record["sample_id"],
            "device": device["label"],
            "role": device["role"],
            "steam_device_index": device["steam_device_index"],
            "registered": device["is_registered"],
            "driver_connected": device["driver_connected"],
            "pvr_device_connected": device["pvr_device_connected"],
            "steam_device_connected": device["steam"]["device_is_connected"],
            "pose_is_valid": steam["pose_is_valid"],
            "tracking_result": steam["result"],
            "pvr_query_result": record["pvr_query_result"],
            "pvr_query_succeeded": query_succeeded,
            "pvr_position_tracked": position_tracked,
            "pvr_orientation_tracked": orientation_tracked,
            "position_comparison_eligible": position_eligible,
            "orientation_comparison_eligible": orientation_eligible,
            "qpc_timestamp": record["qpc_timestamp"],
            "qpc_frequency": frequency,
            "qpc_seconds": record["qpc_timestamp"] / frequency,
            "update_interval_ms": interval_ms,
            "pvr_time_at_query": record["pvr_time_at_query"],
            "pvr_pose_timestamp": pvr["timestamp"],
            "pvr_timestamp_offset_ms": _pvr_timestamp_offset_ms(record, pvr),
            "pvr_status_flags_hex": f"0x{pvr['status_flags']:08X}",
            "steam_pose_time_offset": steam["pose_time_offset"],
            "steam_pose_time_offset_ms": _steam_pose_offset_ms(record, steam),
            "position_delta_x": position_delta[0],
            "position_delta_y": position_delta[1],
            "position_delta_z": position_delta[2],
            "position_delta_m": delta_magnitude,
            "rotation_delta_degrees": rotation_delta,
            "lock_wait_ms": lock_wait_ms,
            "query_duration_ms": query_duration_ms,
            "recorder_submit_us": recorder_submit_us,
        }
        for axis, value in zip(("x", "y", "z"), pvr["position"]):
            row[f"pvr_{axis}"] = value
        for axis, value in zip(("x", "y", "z", "w"), pvr["orientation_xyzw"]):
            row[f"pvr_q_{axis}"] = value
        for axis, value in zip(("x", "y", "z"), pvr["linear_velocity"]):
            row[f"pvr_v{axis}"] = value
        for axis, value in zip(("x", "y", "z"), pvr["angular_velocity"]):
            row[f"pvr_angular_v{axis}"] = value
        for axis, value in zip(("x", "y", "z"), steam["position"]):
            row[f"steam_{axis}"] = value
        for axis, value in zip(("w", "x", "y", "z"), steam["orientation_wxyz"]):
            row[f"steam_q_{axis}"] = value
        for axis, value in zip(("x", "y", "z"), steam["linear_velocity"]):
            row[f"steam_v{axis}"] = value
        for axis, value in zip(("x", "y", "z"), steam["angular_velocity"]):
            row[f"steam_angular_v{axis}"] = value
        yield row


def input_csv_row(record: dict[str, Any]) -> dict[str, Any]:
    frequency = record["qpc_frequency"]
    return {
        "record_sequence": record["sequence"],
        "qpc_timestamp": record["qpc_timestamp"],
        "qpc_seconds": record["qpc_timestamp"] / frequency,
        "pvr_timestamp": record["pvr_timestamp"],
        "role": record["role"],
        "steam_device_index": record["steam_device_index"],
        "trigger": record["trigger"],
        "grip": record["grip"],
        "joystick_x": record["joystick"][0],
        "joystick_y": record["joystick"][1],
        "buttons_hex": f"0x{record['buttons']:08X}",
        "touches_hex": f"0x{record['touches']:08X}",
        "pvr_query_result": record["pvr_query_result"],
        "pvr_query_succeeded": (
            None if record["pvr_query_result"] is None else record["pvr_query_result"] == PVR_SUCCESS
        ),
    }


class RecordingAnalyzer:
    def __init__(self, qpc_frequency: int):
        self.qpc_frequency = qpc_frequency
        self.tracking_samples = 0
        self.input_samples = 0
        self.successful_tracking_queries = 0
        self.failed_tracking_queries = 0
        self.input_query_results = {"success": 0, "failed": 0, "unknown": 0}
        self.lifecycle_counts: dict[str, int] = {}
        self.update_intervals_ms = RunningStats()
        self.query_duration_ms = RunningStats()
        self.lock_wait_ms = RunningStats()
        self.recorder_submit_us = RunningStats()
        self.previous_qpc: dict[str, int] = {}
        self.previous_connected_qpc: dict[str, int] = {}
        self.device_intervals_ms = {"hmd": RunningStats(), "left": RunningStats(), "right": RunningStats()}
        self.connected_intervals_ms = {"hmd": RunningStats(), "left": RunningStats(), "right": RunningStats()}
        self.pvr_timestamp_offsets_ms = {"hmd": RunningStats(), "left": RunningStats(), "right": RunningStats()}
        self.steam_pose_offsets_ms = {"hmd": RunningStats(), "left": RunningStats(), "right": RunningStats()}
        self.position_deltas_m = {"hmd": RunningStats(), "left": RunningStats(), "right": RunningStats()}
        self.rotation_deltas_degrees = {"hmd": RunningStats(), "left": RunningStats(), "right": RunningStats()}
        self.status_changes = {"hmd": 0, "left": 0, "right": 0}
        self.previous_status: dict[str, int] = {}
        self.invalid_steam_poses = {"hmd": 0, "left": 0, "right": 0}
        self.exclusions = {
            label: {
                "failed_pvr_query": 0,
                "missing_pvr_position_tracking": 0,
                "missing_pvr_orientation_tracking": 0,
                "invalid_steamvr_pose": 0,
                "pvr_device_disconnected": 0,
                "driver_disconnected": 0,
                "steamvr_device_disconnected": 0,
                "position_comparisons": 0,
                "orientation_comparisons": 0,
            }
            for label in ("hmd", "left", "right")
        }

    def add(self, record: dict[str, Any]) -> None:
        if record["type"] == "input":
            self.input_samples += 1
            query_result = record["pvr_query_result"]
            outcome = "unknown" if query_result is None else (
                "success" if query_result == PVR_SUCCESS else "failed"
            )
            self.input_query_results[outcome] += 1
            return
        if record["type"] == "lifecycle":
            event = record["event"]
            self.lifecycle_counts[event] = self.lifecycle_counts.get(event, 0) + 1
            return
        if record["type"] != "tracking":
            return

        self.tracking_samples += 1
        frequency = record["qpc_frequency"]
        query_succeeded = record["pvr_query_result"] == PVR_SUCCESS
        if query_succeeded:
            self.successful_tracking_queries += 1
        else:
            self.failed_tracking_queries += 1
        self.update_intervals_ms.add(record["update_interval_ticks"] * 1000.0 / frequency) if record["update_interval_ticks"] > 0 else None
        self.query_duration_ms.add(record["query_duration_ticks"] * 1000.0 / frequency)
        self.lock_wait_ms.add(record["lock_wait_ticks"] * 1000.0 / frequency)
        self.recorder_submit_us.add(record["recorder_submit_ticks"] * 1_000_000.0 / frequency)

        for device in record["devices"]:
            label = device["label"]
            pvr = device["pvr"]
            steam = device["steam"]
            previous_qpc = self.previous_qpc.get(label)
            if previous_qpc is not None:
                self.device_intervals_ms[label].add((record["qpc_timestamp"] - previous_qpc) * 1000.0 / frequency)
            self.previous_qpc[label] = record["qpc_timestamp"]

            if device["driver_connected"]:
                previous_connected_qpc = self.previous_connected_qpc.get(label)
                if previous_connected_qpc is not None:
                    self.connected_intervals_ms[label].add((record["qpc_timestamp"] - previous_connected_qpc) * 1000.0 / frequency)
                self.previous_connected_qpc[label] = record["qpc_timestamp"]
            else:
                self.previous_connected_qpc.pop(label, None)

            exclusion = self.exclusions[label]
            position_tracked = bool(pvr["status_flags"] & PVR_STATUS_POSITION_TRACKED)
            orientation_tracked = bool(pvr["status_flags"] & PVR_STATUS_ORIENTATION_TRACKED)
            if not query_succeeded:
                exclusion["failed_pvr_query"] += 1
            if not position_tracked:
                exclusion["missing_pvr_position_tracking"] += 1
            if not orientation_tracked:
                exclusion["missing_pvr_orientation_tracking"] += 1
            if not steam["pose_is_valid"]:
                self.invalid_steam_poses[label] += 1
                exclusion["invalid_steamvr_pose"] += 1
            if not device["pvr_device_connected"]:
                exclusion["pvr_device_disconnected"] += 1
            if not device["driver_connected"]:
                exclusion["driver_disconnected"] += 1
            if not steam["device_is_connected"]:
                exclusion["steamvr_device_disconnected"] += 1

            if query_succeeded:
                timestamp_offset = _pvr_timestamp_offset_ms(record, pvr)
                self.pvr_timestamp_offsets_ms[label].add(
                    timestamp_offset if timestamp_offset is not None else math.nan
                )
                previous_flags = self.previous_status.get(label)
                if previous_flags is not None and previous_flags != pvr["status_flags"]:
                    self.status_changes[label] += 1
                self.previous_status[label] = pvr["status_flags"]

            if query_succeeded and steam["pose_is_valid"]:
                offset = _steam_pose_offset_ms(record, steam)
                self.steam_pose_offsets_ms[label].add(offset if offset is not None else math.nan)

            if query_succeeded and position_tracked and steam["pose_is_valid"]:
                difference = _position_difference(pvr["position"], steam["position"])
                if difference is not None:
                    self.position_deltas_m[label].add(difference[1])
                    exclusion["position_comparisons"] += 1
                else:
                    self.position_deltas_m[label].add(math.nan)
            if query_succeeded and orientation_tracked and steam["pose_is_valid"]:
                rotation = _rotation_difference_degrees(pvr["orientation_xyzw"], steam["orientation_wxyz"])
                if rotation is not None:
                    self.rotation_deltas_degrees[label].add(rotation)
                    exclusion["orientation_comparisons"] += 1
                else:
                    self.rotation_deltas_degrees[label].add(math.nan)

    def summary(self, header: dict[str, Any], footer: dict[str, int] | None) -> dict[str, Any]:
        mean_interval = self.update_intervals_ms.mean if self.update_intervals_ms.count else None
        tracking_frequency_hz = 1000.0 / mean_interval if mean_interval else None
        if footer is None:
            dropped_tracking = header["dropped_tracking_samples"]
            dropped_other = header["dropped_other_records"]
        else:
            dropped_tracking = footer["dropped_tracking_samples"]
            dropped_other = footer["dropped_other_records"]
        return {
            "format_version": header["version"],
            "complete": header["complete"] and footer is not None,
            "session_id": f"{header['session_id_high']:016x}{header['session_id_low']:016x}",
            "qpc_frequency_hz": header["qpc_frequency"],
            "tracking_samples": self.tracking_samples,
            "input_samples": self.input_samples,
            "successful_tracking_queries": self.successful_tracking_queries,
            "failed_tracking_queries": self.failed_tracking_queries,
            "input_query_results": self.input_query_results,
            "tracking_update_frequency_hz": tracking_frequency_hz,
            "tracking_update_intervals_ms": self.update_intervals_ms.as_dict(),
            "query_duration_ms": self.query_duration_ms.as_dict(),
            "pvr_lock_wait_ms": self.lock_wait_ms.as_dict(),
            "recorder_queue_submission_us": self.recorder_submit_us.as_dict(),
            "devices": {
                label: {
                    "sample_intervals_ms": self.device_intervals_ms[label].as_dict(),
                    "connected_sample_intervals_ms": self.connected_intervals_ms[label].as_dict(),
                    "pvr_pose_timestamp_minus_query_ms": self.pvr_timestamp_offsets_ms[label].as_dict(),
                    "steam_pose_time_offset_ms": self.steam_pose_offsets_ms[label].as_dict(),
                    "pvr_to_steam_position_difference_m": self.position_deltas_m[label].as_dict(),
                    "pvr_to_steam_rotation_difference_degrees": self.rotation_deltas_degrees[label].as_dict(),
                    "pvr_status_flag_changes": self.status_changes[label],
                    "invalid_steam_poses": self.invalid_steam_poses[label],
                    "exclusions_and_eligible_comparisons": self.exclusions[label],
                }
                for label in ("hmd", "left", "right")
            },
            "lifecycle_events": self.lifecycle_counts,
            "dropped_tracking_samples": dropped_tracking,
            "dropped_other_records": dropped_other,
            "footer": footer,
        }


def inspect_recording(path: str | Path, csv_path: str | Path | None = None,
                      inputs_csv_path: str | Path | None = None) -> dict[str, Any]:
    with RecordingReader(path) as reader:
        analyzer = RecordingAnalyzer(reader.header["qpc_frequency"])
        tracking_file = Path(csv_path).open("w", newline="", encoding="utf-8") if csv_path else None
        inputs_file = Path(inputs_csv_path).open("w", newline="", encoding="utf-8") if inputs_csv_path else None
        try:
            tracking_writer = csv.DictWriter(tracking_file, fieldnames=TRACKING_CSV_FIELDS) if tracking_file else None
            inputs_writer = csv.DictWriter(inputs_file, fieldnames=INPUT_CSV_FIELDS) if inputs_file else None
            if tracking_writer:
                tracking_writer.writeheader()
            if inputs_writer:
                inputs_writer.writeheader()
            for record in reader:
                analyzer.add(record)
                if record["type"] == "tracking" and tracking_writer:
                    tracking_writer.writerows(tracking_csv_rows(record))
                elif record["type"] == "input" and inputs_writer:
                    inputs_writer.writerow(input_csv_row(record))
            summary = analyzer.summary(reader.header, reader.footer)
            summary["truncated_tail"] = reader.truncated
            return summary
        finally:
            if tracking_file:
                tracking_file.close()
            if inputs_file:
                inputs_file.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="input .caapp recording")
    parser.add_argument("--csv", type=Path, help="write HMD/controller pose series to this CSV")
    parser.add_argument("--inputs-csv", type=Path, help="write separately timestamped inputs to this CSV")
    args = parser.parse_args()
    try:
        summary = inspect_recording(args.recording, args.csv, args.inputs_csv)
    except (OSError, RecordingError) as error:
        parser.error(str(error))
    print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())