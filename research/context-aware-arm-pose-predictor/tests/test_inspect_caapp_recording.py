import csv
import math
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


def make_device(label_index, query_time):
    position = (0.25 + label_index, 1.5, -2.0)
    flags = 0x80000003 if label_index == 2 else 3
    return (
        make_pose(position, query_time - 0.001, flags)
        + make_steam_pose(position, -0.001)
        + caapp.DEVICE_TAIL.pack(label_index + 4, label_index, 1, 1, 1, 0)
    )


def make_tracking(sample_id, qpc_timestamp, query_time):
    prefix = caapp.TRACKING_PREFIX.pack(
        sample_id,
        qpc_timestamp,
        1_000_000,
        query_time,
        qpc_timestamp,
        qpc_timestamp + 100,
        10,
        100,
        0 if sample_id == 1 else 2_000,
        20,
        0,
        0,
    )
    return prefix + b"".join(make_device(i, query_time) for i in range(3))


def make_record(record_type, sequence, qpc_timestamp, payload):
    return caapp.RECORD_HEADER.pack(
        record_type,
        caapp.RECORD_HEADER.size + len(payload),
        sequence,
        qpc_timestamp,
    ) + payload


def make_recording(include_footer=True, complete=True):
    header = caapp.FILE_HEADER.pack(
        caapp.MAGIC,
        caapp.FORMAT_VERSION,
        caapp.FILE_HEADER.size,
        caapp.ENDIAN_MARKER,
        caapp.RECORD_HEADER.size,
        caapp.RECORD_HEADER.size + caapp.TRACKING_PREFIX.size + 3 * (
            caapp.PVR_POSE.size + caapp.STEAM_POSE.size + caapp.DEVICE_TAIL.size
        ),
        0x0102030405060708,
        0x1112131415161718,
        1_000_000,
        1_000_000,
        134_000_000_000_000_000,
        int(complete),
        0,
        4 if include_footer else 0,
        2 if include_footer else 0,
        3 if include_footer else 0,
    )
    tracking1 = make_tracking(1, 1_000_000, 20.0)
    tracking2 = make_tracking(2, 1_002_000, 20.002)
    input_payload = caapp.INPUT_SAMPLE.pack(
        1_001_000, 1_000_000, 20.001, 4, 1, 0.2, 0.3, 0.4, -0.5, 0x40, 0x20
    )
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
        truncated_record = caapp.RECORD_HEADER.pack(caapp.RECORD_TRACKING, 200, 0, 1_000_000) + b"short"
        self.recording_path.write_bytes(header + truncated_record)
        with caapp.RecordingReader(self.recording_path) as reader:
            with self.assertRaisesRegex(caapp.RecordingError, "truncated record payload"):
                list(reader)

    def test_partial_tail_is_accepted_only_for_incomplete_recording(self):
        data = make_recording(include_footer=False, complete=False)
        partial_record = caapp.RECORD_HEADER.pack(caapp.RECORD_TRACKING, 200, 4, 1_004_000) + b"partial"
        self.recording_path.write_bytes(data + partial_record)
        with caapp.RecordingReader(self.recording_path) as reader:
            records = list(reader)
            self.assertTrue(reader.truncated)
        self.assertEqual(len(records), 4)

    def test_zero_quaternion_does_not_report_rotation_delta(self):
        self.assertIsNone(caapp._rotation_difference_degrees((0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)))
        self.assertTrue(math.isfinite(caapp._rotation_difference_degrees((0.0, 0.0, 0.0, 1.0), (1.0, 0.0, 0.0, 0.0))))


if __name__ == "__main__":
    unittest.main()