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
FORMAT_VERSION = 1
ENDIAN_MARKER = 0x01020304

FILE_HEADER = struct.Struct("<8sHHIIIQQqqQB7xQQQ")
RECORD_HEADER = struct.Struct("<IIQq")
TRACKING_PREFIX = struct.Struct("<QqQdqqqqqqiI")
PVR_POSE = struct.Struct("<3f4f3f3f3f3fdI")
STEAM_POSE = struct.Struct("<3d4d3d3d3d3dd4d3d4d3di4B")
DEVICE_TAIL = struct.Struct("<ii4B")
INPUT_SAMPLE = struct.Struct("<qQdii4fII")
LIFECYCLE_SAMPLE = struct.Struct("<IiiiIId")
FOOTER = struct.Struct("<QQQ")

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
    "registered", "pvr_device_connected", "steam_device_connected", "pose_is_valid",
    "tracking_result", "pvr_query_result", "qpc_timestamp", "qpc_frequency", "qpc_seconds", "update_interval_ms",
    "pvr_time_at_query", "pvr_pose_timestamp", "pvr_timestamp_offset_ms",
    "pvr_status_flags_hex", "pvr_x", "pvr_y", "pvr_z", "pvr_q_x", "pvr_q_y",
    "pvr_q_z", "pvr_q_w", "pvr_vx", "pvr_vy", "pvr_vz", "pvr_angular_vx",
    "pvr_angular_vy", "pvr_angular_vz", "steam_x", "steam_y", "steam_z",
    "steam_q_w", "steam_q_x", "steam_q_y", "steam_q_z", "steam_vx", "steam_vy",
    "steam_vz", "steam_angular_vx", "steam_angular_vy", "steam_angular_vz",
    "steam_pose_time_offset", "position_delta_x", "position_delta_y", "position_delta_z",
    "position_delta_m", "rotation_delta_degrees", "lock_wait_ms", "query_duration_ms",
    "recorder_submit_us",
]

INPUT_CSV_FIELDS = [
    "record_sequence", "qpc_timestamp", "qpc_seconds", "pvr_timestamp", "role",
    "steam_device_index", "trigger", "grip", "joystick_x", "joystick_y",
    "buttons_hex", "touches_hex",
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
    """Streaming reader for CAAPP format version 1."""

    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.stream = self.path.open("rb")
        try:
            raw_header = _read_exact(self.stream, FILE_HEADER.size, "file header")
        except RecordingError:
            self.close()
            raise
        values = FILE_HEADER.unpack(raw_header)
        magic, version, header_size, endian, record_header_size, maximum_record_size = values[:6]
        if magic != MAGIC:
            self.close()
            raise RecordingError("not a CAAPP telemetry recording")
        if version != FORMAT_VERSION:
            self.close()
            raise RecordingError(f"unsupported recording version {version}")
        if header_size != FILE_HEADER.size or record_header_size != RECORD_HEADER.size:
            self.close()
            raise RecordingError("recording header sizes do not match format version 1")
        if endian != ENDIAN_MARKER:
            self.close()
            raise RecordingError("unsupported byte order marker")

        self.header = {
            "version": version,
            "header_size": header_size,
            "maximum_record_size": maximum_record_size,
            "session_id_high": values[6],
            "session_id_low": values[7],
            "qpc_frequency": values[8],
            "start_qpc": values[9],
            "start_utc_filetime": values[10],
            "complete": bool(values[11]),
            "records_written": values[12],
            "dropped_tracking_samples": values[13],
            "dropped_other_records": values[14],
        }
        if self.header["qpc_frequency"] <= 0:
            self.close()
            raise RecordingError("recording has an invalid QPC frequency")
        self.footer: dict[str, int] | None = None
        self.records_read = 0
        self._previous_sequence = -1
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
            if record_size < RECORD_HEADER.size or record_size > self.header["maximum_record_size"]:
                raise RecordingError(f"invalid record size {record_size}")
            if sequence <= self._previous_sequence:
                raise RecordingError("record sequence is not strictly increasing")
            payload = self.stream.read(record_size - RECORD_HEADER.size)
            if len(payload) != record_size - RECORD_HEADER.size:
                if self.header["complete"]:
                    raise RecordingError("truncated record payload in a completed recording")
                self.truncated = True
                break
            self._previous_sequence = sequence

            if record_type == RECORD_TRACKING:
                record = _decode_tracking(payload)
                if record["qpc_timestamp"] != qpc_timestamp:
                    raise RecordingError("tracking record QPC timestamp does not match its record header")
                record.update({"type": "tracking", "sequence": sequence})
                self.records_read += 1
                yield record
            elif record_type == RECORD_INPUT:
                if len(payload) != INPUT_SAMPLE.size:
                    raise RecordingError("invalid input record size")
                values = INPUT_SAMPLE.unpack(payload)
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
                }
                if record["qpc_timestamp"] != qpc_timestamp:
                    raise RecordingError("input record QPC timestamp does not match its record header")
                self.records_read += 1
                yield record
            elif record_type == RECORD_LIFECYCLE:
                if len(payload) != LIFECYCLE_SAMPLE.size:
                    raise RecordingError("invalid lifecycle record size")
                values = LIFECYCLE_SAMPLE.unpack(payload)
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
                if len(payload) != FOOTER.size:
                    raise RecordingError("invalid footer record size")
                if self.footer is not None:
                    raise RecordingError("recording contains more than one footer")
                values = FOOTER.unpack(payload)
                self.footer = {
                    "records_written": values[0],
                    "dropped_tracking_samples": values[1],
                    "dropped_other_records": values[2],
                }
                if self.footer["records_written"] != self.records_read:
                    raise RecordingError("footer record count does not match data records")
                if self.stream.read(1):
                    raise RecordingError("data follows the recording footer")
                break
            else:
                raise RecordingError(f"unknown record type {record_type}")

        if self.header["complete"] and self.footer is None:
            raise RecordingError("recording is marked complete but has no footer")
        if self.header["complete"] and self.header["records_written"] != self.records_read:
            raise RecordingError("header record count does not match data records")


class RunningStats:
    def __init__(self) -> None:
        self.count = 0
        self.total = 0.0
        self.minimum: float | None = None
        self.maximum: float | None = None
        self.mean = 0.0
        self._sum_squares = 0.0

    def add(self, value: float) -> None:
        self.count += 1
        self.total += value
        self.minimum = value if self.minimum is None else min(self.minimum, value)
        self.maximum = value if self.maximum is None else max(self.maximum, value)
        delta = value - self.mean
        self.mean += delta / self.count
        self._sum_squares += delta * (value - self.mean)

    def as_dict(self) -> dict[str, float | int | None]:
        return {
            "count": self.count,
            "mean": self.mean if self.count else None,
            "min": self.minimum,
            "max": self.maximum,
            "stddev": math.sqrt(self._sum_squares / self.count) if self.count else None,
        }


def _rotation_difference_degrees(pvr_xyzw: tuple[float, ...], steam_wxyz: tuple[float, ...]) -> float | None:
    pvr_wxyz = (pvr_xyzw[3], pvr_xyzw[0], pvr_xyzw[1], pvr_xyzw[2])
    pvr_norm = math.sqrt(sum(value * value for value in pvr_wxyz))
    steam_norm = math.sqrt(sum(value * value for value in steam_wxyz))
    if pvr_norm == 0.0 or steam_norm == 0.0:
        return None
    dot = abs(sum((pvr_wxyz[i] / pvr_norm) * (steam_wxyz[i] / steam_norm) for i in range(4)))
    return math.degrees(2.0 * math.acos(min(1.0, dot)))


def tracking_csv_rows(record: dict[str, Any]) -> Iterator[dict[str, Any]]:
    frequency = record["qpc_frequency"]
    interval_ms = record["update_interval_ticks"] * 1000.0 / frequency
    lock_wait_ms = record["lock_wait_ticks"] * 1000.0 / frequency
    query_duration_ms = record["query_duration_ticks"] * 1000.0 / frequency
    recorder_submit_us = record["recorder_submit_ticks"] * 1_000_000.0 / frequency

    for device in record["devices"]:
        pvr = device["pvr"]
        steam = device["steam"]
        position_delta = tuple(steam["position"][i] - pvr["position"][i] for i in range(3))
        delta_magnitude = math.sqrt(sum(value * value for value in position_delta))
        rotation_delta = _rotation_difference_degrees(pvr["orientation_xyzw"], steam["orientation_wxyz"])
        row = {
            "record_sequence": record["sequence"],
            "sample_id": record["sample_id"],
            "device": device["label"],
            "role": device["role"],
            "steam_device_index": device["steam_device_index"],
            "registered": device["is_registered"],
            "pvr_device_connected": device["pvr_device_connected"],
            "steam_device_connected": device["steam"]["device_is_connected"],
            "pose_is_valid": steam["pose_is_valid"],
            "tracking_result": steam["result"],
            "pvr_query_result": record["pvr_query_result"],
            "qpc_timestamp": record["qpc_timestamp"],
            "qpc_frequency": frequency,
            "qpc_seconds": record["qpc_timestamp"] / frequency,
            "update_interval_ms": interval_ms,
            "pvr_time_at_query": record["pvr_time_at_query"],
            "pvr_pose_timestamp": pvr["timestamp"],
            "pvr_timestamp_offset_ms": (pvr["timestamp"] - record["pvr_time_at_query"]) * 1000.0,
            "pvr_status_flags_hex": f"0x{pvr['status_flags']:08X}",
            "steam_pose_time_offset": steam["pose_time_offset"],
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
    }


class RecordingAnalyzer:
    def __init__(self, qpc_frequency: int):
        self.qpc_frequency = qpc_frequency
        self.tracking_samples = 0
        self.input_samples = 0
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

    def add(self, record: dict[str, Any]) -> None:
        if record["type"] == "input":
            self.input_samples += 1
            return
        if record["type"] == "lifecycle":
            event = record["event"]
            self.lifecycle_counts[event] = self.lifecycle_counts.get(event, 0) + 1
            return
        if record["type"] != "tracking":
            return

        self.tracking_samples += 1
        frequency = record["qpc_frequency"]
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

            self.pvr_timestamp_offsets_ms[label].add((pvr["timestamp"] - record["pvr_time_at_query"]) * 1000.0)
            self.steam_pose_offsets_ms[label].add(steam["pose_time_offset"] * 1000.0)
            delta = math.sqrt(sum((steam["position"][i] - pvr["position"][i]) ** 2 for i in range(3)))
            self.position_deltas_m[label].add(delta)
            rotation = _rotation_difference_degrees(pvr["orientation_xyzw"], steam["orientation_wxyz"])
            if rotation is not None:
                self.rotation_deltas_degrees[label].add(rotation)
            if not steam["pose_is_valid"]:
                self.invalid_steam_poses[label] += 1
            previous_flags = self.previous_status.get(label)
            if previous_flags is not None and previous_flags != pvr["status_flags"]:
                self.status_changes[label] += 1
            self.previous_status[label] = pvr["status_flags"]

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