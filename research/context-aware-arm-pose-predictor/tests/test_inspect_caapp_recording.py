import csv
import math
import struct
import sys
import tempfile
import unittest
from pathlib import Path


TOOLS_PATH = Path(__file__).parents[1] / "tools"
sys.path.insert(0, str(TOOLS_PATH))

import inspect_caapp_recording as caapp


def make_pose(position, timestamp, status_flags=3):
    return caapp.PVR_POSE.pack(
        *position,
        0.0, 0.0, 0.0, 1.0,
        1.0, 2.0, 3.0,
        4.0, 5.0, 6.0,
        7.0, 8.0, 9.0,
        10.0, 11.0, 12.0,
        timestamp,
        status_flags,
    )


def make_steam_pose(position, pose_time_offset, result=200, valid=True, connected=True):
    return caapp.STEAM_POSE.pack(
        *position,
        1.0, 0.0, 0.0, 0.0,
        1.0, 2.0, 3.0,
        4.0, 5.0, 6.0,
        7.0, 8.0, 9.0,
        10.0, 11.0, 12.0,
        pose_time_offset,
        1.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0,
        1.0, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0,
        result,
        int(valid), 0, 0, int(connected),
    )


def make_device(label_index, query_time, status_flags=3, steam_valid=True, zero_pvr=False):
    position = (0.25 + label_index, 1.5, -2.0)
    flags = status_flags | (0x80000000 if label_index == 2 else 0)
    return (
        (bytes(caapp.PVR_POSE.size) if zero_pvr else make_pose(position, query_time - 0.001, flags))
        + make_steam_pose(position, -0.001, valid=steam_valid)
        + caapp.DEVICE_TAIL.pack(label_index + 4, label_index, 1, 1, 1, 0)
    )


def make_tracking(sample_id, qpc_timestamp, query_time, query_result=0, status_flags=(3, 3, 3),
                  steam_valid=(True, True, True), zero_pvr=False, qpc_frequency=1_000_000):
    prefix = caapp.TRACKING_PREFIX.pack(
        sample_id,
        qpc_timestamp,
        qpc_frequency,
        query_time,
        qpc_timestamp,
        qpc_timestamp + 100,
        10,
        100,
        0 if sample_id == 1 else 2_000,
        20,
        query_result,
        0,
    )
    return prefix + b"".join(
        make_device(i, query_time, status_flags[i], steam_valid[i], zero_pvr) for i in range(3)
    )


def make_record(record_type, sequence, qpc_timestamp, payload):
    return caapp.RECORD_HEADER.pack(
        record_type,
        caapp.RECORD_HEADER.size + len(payload),
        sequence,
        qpc_timestamp,
    ) + payload


def make_recording(include_footer=True, complete=True, version=2, tracking_options=None, input_result=0):
    tracking_options = tracking_options or ({}, {})
    header = caapp.FILE_HEADER.pack(
        caapp.MAGIC,
        version,
        caapp.FILE_HEADER.size,
        caapp.ENDIAN_MARKER,
        caapp.RECORD_HEADER.size,
        caapp.MAXIMUM_RECORD_SIZE,
        0x0102030405060708,
        0x1112131415161718,
        1_000_000,
        1_000_000,
        134_000_000_000_000_000,
        int(complete),
        4 if include_footer and complete else 0,
        2 if include_footer and complete else 0,
        3 if include_footer and complete else 0,
    )
    tracking1 = make_tracking(1, 1_000_000, 20.0, **tracking_options[0])
    tracking2 = make_tracking(2, 1_002_000, 20.002, **tracking_options[1])
    input_struct = caapp.INPUT_SAMPLE_V1 if version == 1 else caapp.INPUT_SAMPLE_V2
    input_values = (1_001_000, 1_000_000, 20.001, 4, 1, 0.2, 0.3, 0.4, -0.5, 0x40, 0x20)
    if version == 2:
        input_values += (input_result,)
    input_payload = input_struct.pack(*input_values)
    lifecycle_payload = caapp.LIFECYCLE_SAMPLE.pack(5, 1, 4, 1, 3, 0, 20.001)
    records = (
        make_record(caapp.RECORD_TRACKING, 0, 1_000_000, tracking1)
        + make_record(caapp.RECORD_INPUT, 1, 1_001_000, input_payload)
        + make_record(caapp.RECORD_LIFECYCLE, 2, 1_001_500, lifecycle_payload)
        + make_record(caapp.RECORD_TRACKING, 3, 1_002_000, tracking2)
    )
    if include_footer:
        footer = caapp.FOOTER.pack(4, 2, 3)
        records += make_record(caapp.RECORD_FOOTER, 4, 1_003_000, footer)
    return header + records


def overwrite_tracking_pose(data, tracking_ordinal, device_ordinal, pvr_position=None, steam_position=None,
                            pvr_timestamp=None, pvr_query_time=None, steam_pose_time_offset=None):
    tracking_payload_offset = caapp.FILE_HEADER.size + caapp.RECORD_HEADER.size
    if tracking_ordinal:
        tracking_payload_offset += caapp.RECORD_HEADER.size + caapp.TRACKING_PAYLOAD_SIZE
        tracking_payload_offset += caapp.RECORD_HEADER.size + caapp.INPUT_SAMPLE_V2.size
        tracking_payload_offset += caapp.RECORD_HEADER.size + caapp.LIFECYCLE_SAMPLE.size
    if pvr_query_time is not None:
        struct.pack_into("<d", data, tracking_payload_offset + 24, pvr_query_time)
    device_offset = tracking_payload_offset + caapp.TRACKING_PREFIX.size + device_ordinal * (
        caapp.PVR_POSE.size + caapp.STEAM_POSE.size + caapp.DEVICE_TAIL.size
    )
    if pvr_position is not None:
        struct.pack_into("<3f", data, device_offset, *pvr_position)
    if pvr_timestamp is not None:
        timestamp_offset = struct.calcsize("<3f4f3f3f3f3f")
        struct.pack_into("<d", data, device_offset + timestamp_offset, pvr_timestamp)
    steam_offset = device_offset + caapp.PVR_POSE.size
    if steam_position is not None:
        struct.pack_into("<3d", data, steam_offset, *steam_position)
    if steam_pose_time_offset is not None:
        time_offset = struct.calcsize("<3d4d3d3d3d3d")
        struct.pack_into("<d", data, steam_offset + time_offset, steam_pose_time_offset)


class InspectCaappRecordingTests(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.recording_path = Path(self.temp_dir.name) / "fixture.caapp"

    def tearDown(self):
        self.temp_dir.cleanup()

    def test_reads_records_and_converts_qpc_metrics(self):
        self.recording_path.write_bytes(make_recording())
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            self.assertTrue(reader.header["complete"])
            self.assertEqual(reader.footer["records_written"], 4)

        self.assertEqual([record["type"] for record in records], ["tracking", "input", "lifecycle", "tracking"])
        first_tracking = records[0]
        self.assertEqual(first_tracking["sample_id"], 1)
        self.assertEqual(first_tracking["devices"][2]["pvr"]["status_flags"], 0x80000003)
        self.assertEqual(first_tracking["devices"][1]["steam_device_index"], 5)
        self.assertEqual(records[1]["pvr_timestamp"], 20.001)
        self.assertEqual(records[1]["pvr_query_result"], 0)
        self.assertEqual(records[2]["event"], "controller_registered")

        analyzer = caapp.RecordingAnalyzer(1_000_000)
        for record in records:
            analyzer.add(record)
        summary = analyzer.summary(reader.header, reader.footer)
        self.assertTrue(summary["complete"])
        self.assertEqual(summary["tracking_samples"], 2)
        self.assertEqual(summary["input_samples"], 1)
        self.assertEqual(summary["tracking_update_frequency_hz"], 500.0)
        self.assertEqual(summary["devices"]["left"]["sample_intervals_ms"]["mean"], 2.0)
        self.assertAlmostEqual(summary["devices"]["hmd"]["pvr_pose_timestamp_minus_query_ms"]["mean"], -1.0)
        self.assertEqual(summary["dropped_tracking_samples"], 2)
        self.assertEqual(summary["dropped_other_records"], 3)
        self.assertEqual(summary["devices"]["hmd"]["pvr_to_steam_position_difference_m"]["max"], 0.0)
        self.assertAlmostEqual(summary["devices"]["hmd"]["pvr_to_steam_rotation_difference_degrees"]["max"], 0.0)
        self.assertEqual(summary["successful_tracking_queries"], 2)
        self.assertEqual(summary["failed_tracking_queries"], 0)
        self.assertEqual(summary["input_query_results"]["success"], 1)

    def test_exports_tracking_and_separately_timestamped_input_csv(self):
        self.recording_path.write_bytes(make_recording())
        tracking_csv = Path(self.temp_dir.name) / "tracking.csv"
        input_csv = Path(self.temp_dir.name) / "inputs.csv"
        summary = caapp.inspect_recording(self.recording_path, tracking_csv, input_csv)

        with tracking_csv.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        with input_csv.open(newline="", encoding="utf-8") as file:
            input_rows = list(csv.DictReader(file))
        self.assertEqual(len(rows), 6)
        self.assertEqual(rows[1]["device"], "left")
        self.assertEqual(rows[1]["pvr_status_flags_hex"], "0x00000003")
        self.assertEqual(len(input_rows), 1)
        self.assertEqual(input_rows[0]["role"], "1")
        self.assertEqual(input_rows[0]["pvr_query_succeeded"], "True")
        self.assertEqual(summary["input_samples"], 1)

    def test_accepts_incomplete_file_with_complete_records(self):
        self.recording_path.write_bytes(make_recording(include_footer=False, complete=False))
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            self.assertFalse(reader.header["complete"])
            self.assertIsNone(reader.footer)
        self.assertEqual(len(records), 4)

    def test_rejects_truncated_record_payload(self):
        header = make_recording(include_footer=False, complete=True)[:caapp.FILE_HEADER.size]
        truncated_record = caapp.RECORD_HEADER.pack(
            caapp.RECORD_TRACKING, caapp.MAXIMUM_RECORD_SIZE, 0, 1_000_000
        ) + b"short"
        self.recording_path.write_bytes(header + truncated_record)
        with caapp.RecordingReader(self.recording_path) as reader:
            with self.assertRaisesRegex(caapp.RecordingError, "truncated record payload"):
                list(reader)

    def test_partial_tail_is_accepted_only_for_incomplete_recording(self):
        data = make_recording(include_footer=False, complete=False)
        partial_record = caapp.RECORD_HEADER.pack(
            caapp.RECORD_TRACKING, caapp.MAXIMUM_RECORD_SIZE, 4, 1_004_000
        ) + b"partial"
        self.recording_path.write_bytes(data + partial_record)
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            self.assertTrue(reader.truncated)
        self.assertEqual(len(records), 4)

    def test_zero_quaternion_does_not_report_rotation_delta(self):
        self.assertIsNone(caapp._rotation_difference_degrees((0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)))
        self.assertTrue(math.isfinite(caapp._rotation_difference_degrees((0.0, 0.0, 0.0, 1.0), (1.0, 0.0, 0.0, 0.0))))

    def test_failed_queries_partial_tracking_and_invalid_steam_pose_are_excluded(self):
        options = (
            {"query_result": 123, "zero_pvr": True, "status_flags": (0, 0, 0)},
            {"status_flags": (1, 2, 1), "steam_valid": (True, True, False)},
        )
        self.recording_path.write_bytes(make_recording(tracking_options=options))
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            analyzer = caapp.RecordingAnalyzer(reader.header["qpc_frequency"])
            for record in records:
                analyzer.add(record)
            summary = analyzer.summary(reader.header, reader.footer)

        self.assertEqual(summary["failed_tracking_queries"], 1)
        self.assertEqual(summary["query_duration_ms"]["count"], 2)
        hmd = summary["devices"]["hmd"]
        left = summary["devices"]["left"]
        right = summary["devices"]["right"]
        self.assertEqual(hmd["pvr_to_steam_position_difference_m"]["count"], 0)
        self.assertEqual(hmd["pvr_to_steam_rotation_difference_degrees"]["count"], 1)
        self.assertEqual(left["pvr_to_steam_position_difference_m"]["count"], 1)
        self.assertEqual(left["pvr_to_steam_rotation_difference_degrees"]["count"], 0)
        self.assertEqual(right["pvr_to_steam_position_difference_m"]["count"], 0)
        self.assertEqual(right["pvr_to_steam_rotation_difference_degrees"]["count"], 0)
        self.assertEqual(hmd["exclusions_and_eligible_comparisons"]["failed_pvr_query"], 1)
        self.assertEqual(hmd["exclusions_and_eligible_comparisons"]["invalid_steamvr_pose"], 0)
        self.assertEqual(right["exclusions_and_eligible_comparisons"]["invalid_steamvr_pose"], 1)
        self.assertEqual(left["exclusions_and_eligible_comparisons"]["missing_pvr_orientation_tracking"], 2)
        self.assertEqual(right["exclusions_and_eligible_comparisons"]["missing_pvr_position_tracking"], 2)
        self.assertTrue(records[3]["devices"][1]["driver_connected"])

        rows = list(caapp.tracking_csv_rows(records[0]))
        self.assertEqual(rows[0]["pvr_query_succeeded"], False)
        self.assertIsNone(rows[0]["position_delta_m"])
        self.assertIsNone(rows[0]["rotation_delta_degrees"])
        second_rows = list(caapp.tracking_csv_rows(records[3]))
        self.assertIsNone(second_rows[0]["position_delta_m"])
        self.assertIsNotNone(second_rows[0]["rotation_delta_degrees"])
        self.assertIsNone(second_rows[1]["rotation_delta_degrees"])
        self.assertIsNotNone(second_rows[1]["position_delta_m"])
        self.assertFalse(second_rows[2]["pose_is_valid"])
        self.assertIsNone(second_rows[2]["rotation_delta_degrees"])

    def test_v1_input_result_is_unknown_and_v2_failed_input_is_reported(self):
        self.recording_path.write_bytes(make_recording(version=1))
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            input_record = next(record for record in records if record["type"] == "input")
            self.assertIsNone(input_record["pvr_query_result"])
            analyzer = caapp.RecordingAnalyzer(reader.header["qpc_frequency"])
            for record in records:
                analyzer.add(record)
            self.assertEqual(analyzer.summary(reader.header, reader.footer)["input_query_results"]["unknown"], 1)
            self.assertIsNone(caapp.input_csv_row(input_record)["pvr_query_succeeded"])

        self.recording_path.write_bytes(make_recording(version=2, input_result=123))
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            input_record = next(record for record in records if record["type"] == "input")
            analyzer = caapp.RecordingAnalyzer(reader.header["qpc_frequency"])
            for record in records:
                analyzer.add(record)
            self.assertEqual(input_record["pvr_query_result"], 123)
            self.assertEqual(analyzer.summary(reader.header, reader.footer)["input_query_results"]["failed"], 1)
            self.assertFalse(caapp.input_csv_row(input_record)["pvr_query_succeeded"])

    def test_failed_and_partial_data_exports_blank_derived_csv_values(self):
        options = (
            {"query_result": 123, "zero_pvr": True, "status_flags": (0, 0, 0)},
            {"status_flags": (1, 2, 1), "steam_valid": (True, True, False)},
        )
        self.recording_path.write_bytes(make_recording(tracking_options=options, input_result=123))
        tracking_csv = Path(self.temp_dir.name) / "tracking.csv"
        input_csv = Path(self.temp_dir.name) / "inputs.csv"
        summary = caapp.inspect_recording(self.recording_path, tracking_csv, input_csv)
        with tracking_csv.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))
        with input_csv.open(newline="", encoding="utf-8") as file:
            input_rows = list(csv.DictReader(file))

        self.assertEqual(rows[0]["pvr_query_succeeded"], "False")
        self.assertEqual(rows[0]["pvr_x"], "0.0")
        self.assertEqual(rows[0]["position_delta_m"], "")
        self.assertEqual(rows[0]["rotation_delta_degrees"], "")
        self.assertEqual(rows[3]["position_delta_m"], "")
        self.assertNotEqual(rows[3]["rotation_delta_degrees"], "")
        self.assertNotEqual(rows[4]["position_delta_m"], "")
        self.assertEqual(rows[4]["rotation_delta_degrees"], "")
        self.assertEqual(rows[5]["pose_is_valid"], "False")
        self.assertEqual(rows[5]["rotation_delta_degrees"], "")
        self.assertEqual(input_rows[0]["pvr_query_result"], "123")
        self.assertEqual(input_rows[0]["pvr_query_succeeded"], "False")
        self.assertAlmostEqual(float(input_rows[0]["trigger"]), 0.2)
        self.assertEqual(summary["input_query_results"]["failed"], 1)

    def test_non_finite_timestamps_and_positions_are_excluded_and_reported(self):
        data = bytearray(make_recording())
        overwrite_tracking_pose(
            data, 0, 0, pvr_position=(math.nan, 1.5, -2.0), pvr_timestamp=math.nan,
            steam_pose_time_offset=math.nan,
        )
        overwrite_tracking_pose(
            data, 1, 0, steam_position=(math.inf, 1.5, -2.0), pvr_timestamp=20.001,
            pvr_query_time=math.inf, steam_pose_time_offset=math.inf,
        )
        overwrite_tracking_pose(
            data, 0, 1, pvr_position=(math.inf, 1.5, -2.0), pvr_timestamp=math.inf,
            steam_position=(math.nan, 1.5, -2.0), steam_pose_time_offset=-math.inf,
        )
        overwrite_tracking_pose(
            data, 1, 1, pvr_position=(-math.inf, 1.5, -2.0), pvr_timestamp=-math.inf,
            steam_pose_time_offset=0.25,
        )
        overwrite_tracking_pose(data, 0, 2, steam_position=(1.2e308, 0.0, 0.0))
        overwrite_tracking_pose(data, 1, 2, steam_position=(1.6e308, 1.6e308, 1.6e308))
        self.recording_path.write_bytes(data)

        tracking_csv = Path(self.temp_dir.name) / "non-finite-tracking.csv"
        summary = caapp.inspect_recording(self.recording_path, tracking_csv)
        with tracking_csv.open(newline="", encoding="utf-8") as file:
            rows = list(csv.DictReader(file))

        hmd = summary["devices"]["hmd"]
        left = summary["devices"]["left"]
        right = summary["devices"]["right"]
        self.assertEqual(hmd["pvr_pose_timestamp_minus_query_ms"]["count"], 0)
        self.assertEqual(hmd["pvr_pose_timestamp_minus_query_ms"]["invalid_value_count"], 2)
        self.assertEqual(hmd["steam_pose_time_offset_ms"]["count"], 0)
        self.assertEqual(hmd["steam_pose_time_offset_ms"]["invalid_value_count"], 2)
        self.assertEqual(hmd["pvr_to_steam_position_difference_m"]["count"], 0)
        self.assertEqual(hmd["pvr_to_steam_position_difference_m"]["invalid_value_count"], 2)
        self.assertEqual(left["pvr_pose_timestamp_minus_query_ms"]["invalid_value_count"], 2)
        self.assertEqual(left["steam_pose_time_offset_ms"]["invalid_value_count"], 1)
        self.assertEqual(left["pvr_to_steam_position_difference_m"]["invalid_value_count"], 2)
        self.assertEqual(right["pvr_to_steam_position_difference_m"]["count"], 1)
        self.assertEqual(right["pvr_to_steam_position_difference_m"]["invalid_value_count"], 1)
        self.assertEqual(rows[0]["pvr_timestamp_offset_ms"], "")
        self.assertEqual(rows[0]["steam_pose_time_offset_ms"], "")
        self.assertEqual(rows[0]["pvr_pose_timestamp"], "nan")
        self.assertEqual(rows[3]["pvr_timestamp_offset_ms"], "")
        self.assertEqual(rows[3]["steam_pose_time_offset_ms"], "")
        self.assertEqual(rows[3]["steam_pose_time_offset"], "inf")
        self.assertEqual(rows[1]["position_delta_m"], "")
        self.assertEqual(rows[4]["position_delta_m"], "")
        self.assertNotEqual(rows[2]["position_delta_m"], "")
        self.assertEqual(rows[5]["position_delta_m"], "")

    def test_position_difference_handles_non_finite_and_extreme_coordinates(self):
        for value in (math.nan, math.inf, -math.inf):
            with self.subTest(value=value):
                self.assertIsNone(caapp._position_difference((value, 0.0, 0.0), (0.0, 0.0, 0.0)))
                self.assertIsNone(caapp._position_difference((0.0, 0.0, 0.0), (value, 0.0, 0.0)))

        large_difference = caapp._position_difference((0.0, 0.0, 0.0), (1.2e308, 0.0, 0.0))
        self.assertIsNotNone(large_difference)
        self.assertEqual(large_difference[1], 1.2e308)
        self.assertIsNone(caapp._position_difference(
            (0.0, 0.0, 0.0), (1.6e308, 1.6e308, 1.6e308)
        ))

        stats = caapp.RunningStats()
        for value in (math.nan, math.inf, -math.inf):
            stats.add(value)
        self.assertEqual(stats.as_dict()["count"], 0)
        self.assertEqual(stats.as_dict()["invalid_value_count"], 3)

    def test_accepts_incomplete_file_with_unfinalized_header_and_footer(self):
        self.recording_path.write_bytes(make_recording(complete=False, include_footer=True))
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            self.assertFalse(reader.header["complete"])
            self.assertEqual(reader.header["records_written"], 0)
            self.assertEqual(reader.footer["records_written"], 4)
        self.assertEqual(len(records), 4)

    def test_rejects_corrupt_headers_and_record_sizes_before_payload_read(self):
        cases = []
        data = bytearray(make_recording())
        struct.pack_into("<I", data, 20, 0xFFFFFFFF)
        cases.append((bytes(data), "maximum record size"))
        data = bytearray(make_recording())
        struct.pack_into("<B", data, 64, 2)
        cases.append((bytes(data), "completion flag"))
        data = bytearray(make_recording())
        struct.pack_into("<q", data, 40, 0)
        cases.append((bytes(data), "QPC frequency"))
        data = bytearray(make_recording())
        struct.pack_into("<I", data, caapp.FILE_HEADER.size + 4, 0xFFFFFFFF)
        cases.append((bytes(data), "invalid record size"))
        unknown = make_recording(include_footer=False, complete=False)[:caapp.FILE_HEADER.size]
        cases.append((unknown + make_record(99, 0, 1_000_000, b"payload"), "unknown record type"))
        data = bytearray(make_recording())
        struct.pack_into("<Q", data, caapp.FILE_HEADER.size + 8, 1)
        cases.append((bytes(data), "contiguous from zero"))

        for data, message in cases:
            with self.subTest(message=message):
                self.recording_path.write_bytes(data)
                with self.assertRaisesRegex(caapp.RecordingError, message):
                    with caapp.RecordingReader(self.recording_path) as reader:
                        list(reader)

    def test_rejects_invalid_per_record_frequencies_and_timing(self):
        tracking_record_offset = caapp.FILE_HEADER.size + caapp.RECORD_HEADER.size
        cases = []
        data = bytearray(make_recording())
        struct.pack_into("<Q", data, tracking_record_offset + 16, 0)
        cases.append((bytes(data), "tracking record QPC frequency"))
        data = bytearray(make_recording())
        struct.pack_into("<Q", data, tracking_record_offset + 16, 2_000_000)
        cases.append((bytes(data), "tracking record QPC frequency"))
        data = bytearray(make_recording())
        struct.pack_into("<q", data, tracking_record_offset + 56, 99)
        cases.append((bytes(data), "query duration"))
        input_record_offset = caapp.FILE_HEADER.size + caapp.RECORD_HEADER.size + caapp.TRACKING_PAYLOAD_SIZE
        data = bytearray(make_recording())
        struct.pack_into("<Q", data, input_record_offset + caapp.RECORD_HEADER.size + 8, 0)
        cases.append((bytes(data), "input record QPC frequency"))

        for data, message in cases:
            with self.subTest(message=message):
                self.recording_path.write_bytes(data)
                with self.assertRaisesRegex(caapp.RecordingError, message):
                    with caapp.RecordingReader(self.recording_path) as reader:
                        list(reader)

    def test_rejects_footer_and_finalized_header_counter_mismatches(self):
        cases = []
        data = bytearray(make_recording())
        struct.pack_into("<Q", data, len(data) - caapp.FOOTER.size, 99)
        cases.append((bytes(data), "footer record count"))
        data = bytearray(make_recording())
        struct.pack_into("<Q", data, 72, 3)
        cases.append((bytes(data), "header record count"))
        data = bytearray(make_recording())
        footer_header_offset = len(data) - caapp.FOOTER.size - caapp.RECORD_HEADER.size
        struct.pack_into("<Q", data, footer_header_offset + 8, 99)
        cases.append((bytes(data), "contiguous from zero"))
        data = bytearray(make_recording())
        struct.pack_into("<Q", data, 80, 99)
        cases.append((bytes(data), "drop counters"))

        for data, message in cases:
            with self.subTest(message=message):
                self.recording_path.write_bytes(data)
                with self.assertRaisesRegex(caapp.RecordingError, message):
                    with caapp.RecordingReader(self.recording_path) as reader:
                        list(reader)


if __name__ == "__main__":
    unittest.main()