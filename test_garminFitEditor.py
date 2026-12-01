import contextlib
import io
import math
import tempfile
import unittest
from bisect import bisect_left
from datetime import datetime, timedelta, timezone
from pathlib import Path

from garminFitEditor import LAP_GROUPS, SOURCE, classify_laps, decode, fastest_effort, repair


def gps_distance(first, second):
    degrees = 180 / 2**31
    latitude = (first["position_lat"] + second["position_lat"]) * degrees / 2
    lat_diff = first["position_lat"] - second["position_lat"]
    lon_diff = (first["position_long"] - second["position_long"]) * math.cos(math.radians(latitude))
    return 111195 * degrees * math.hypot(lat_diff, lon_diff)


class RepairActivityTest(unittest.TestCase):
    def test_repairs_jumps_and_classification_without_losing_activity_data(self):
        original = decode(SOURCE)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "repaired.fit"
            with contextlib.redirect_stdout(io.StringIO()):
                repair(SOURCE, output)
            repaired = decode(output)

            for name in original:
                if name not in {
                    "record_mesgs", "lap_mesgs", "session_mesgs",
                    "split_mesgs", "split_summary_mesgs", "113",
                }:
                    self.assertEqual(original[name], repaired[name], name)

            records = repaired["record_mesgs"]
            self.assertEqual(len(records), len(original["record_mesgs"]))
            laps = repaired["lap_mesgs"]
            for old, new in zip(original["record_mesgs"], records):
                is_recovery = any(
                    laps[i]["start_time"] <= old["timestamp"] < laps[i + 1]["start_time"]
                    for i in (3, 7, 11)
                )
                if not is_recovery:
                    self.assertEqual(old["position_lat"], new["position_lat"])
                    self.assertEqual(old["position_long"], new["position_long"])
                self.assertEqual(
                    {k: v for k, v in old.items() if k not in ("position_lat", "position_long", "distance")},
                    {k: v for k, v in new.items() if k not in ("position_lat", "position_long", "distance")},
                )
            for previous, current in zip(records, records[1:]):
                if (current["timestamp"] - previous["timestamp"]).total_seconds() == 1:
                    self.assertLess(current["distance"] - previous["distance"], 12)
                    self.assertLess(gps_distance(previous, current), 9)

            self.assertEqual(len(laps), 16)
            for index, lap in enumerate(laps):
                expected = "recovery" if index in {3, 7, 11} else "cooldown" if index == 15 else "interval"
                self.assertEqual(lap["intensity"], expected)
                self.assertEqual(lap["total_timer_time"], original["lap_mesgs"][index]["total_timer_time"])
                self.assertEqual(lap["total_elapsed_time"], original["lap_mesgs"][index]["total_elapsed_time"])
            for index in (3, 7, 11):
                self.assertLess(laps[index]["total_distance"], 150)
                walking = [
                    record for record in records
                    if laps[index]["start_time"] <= record["timestamp"] < laps[index + 1]["start_time"]
                ]
                distance = sum(gps_distance(a, b) for a, b in zip(walking, walking[1:]))
                self.assertAlmostEqual(distance, gps_distance(walking[0], walking[-1]), delta=0.1)
                for previous, current in zip(walking, walking[1:]):
                    if (current["timestamp"] - previous["timestamp"]).total_seconds() > 1:
                        self.assertEqual(previous["position_lat"], current["position_lat"])
                        self.assertEqual(previous["position_long"], current["position_long"])
                    else:
                        self.assertLess(gps_distance(previous, current), 4)
            self.assertGreater(laps[7]["total_elapsed_time"], laps[7]["total_timer_time"])
            self.assertGreater(laps[11]["total_elapsed_time"], laps[11]["total_timer_time"])

            gps_distances = [0.0]
            for previous, current in zip(records, records[1:]):
                gps_distances.append(gps_distances[-1] + gps_distance(previous, current))
            for target, minimum_seconds in ((1000, 240), (1609.344, 480)):
                for i, record in enumerate(records):
                    j = bisect_left(gps_distances, gps_distances[i] + target, lo=i + 1)
                    if j < len(records):
                        seconds = (records[j]["timestamp"] - record["timestamp"]).total_seconds()
                        self.assertGreater(seconds, minimum_seconds)

            for name in ("split_mesgs", "split_summary_mesgs"):
                self.assertFalse(any(x["split_type"].startswith("interval_") for x in repaired[name]))
            self.assertAlmostEqual(repaired["session_mesgs"][0]["total_distance"], 4426.6, places=1)
            self.assertEqual(
                [(effort[2], effort[3], effort[4]) for effort in repaired["113"]],
                [(100000, 252763, 1161421792), (160900, 561327, 1161421794)],
            )

            with self.assertRaises(FileExistsError):
                repair(SOURCE, output)

    def test_best_effort_interpolates_and_handles_distance_regression(self):
        start = datetime(2026, 1, 1, tzinfo=timezone.utc)
        records = [{"timestamp": start + timedelta(seconds=i)} for i in range(5)]
        self.assertEqual(fastest_effort(records[:3], [0, 4, 8], 7), (1.75, start))
        self.assertEqual(fastest_effort(records, [0, 4, 3, 7, 10], 7), (2.0, records[2]["timestamp"]))
        self.assertIsNone(fastest_effort(records, [0, 4, 3, 7, 10], 11))
        with self.assertRaisesRegex(ValueError, "recording gap"):
            fastest_effort([records[0], records[2]], [0, 4], 3)

    def test_custom_lap_groups_preserve_other_repairs(self):
        groups = {kind: numbers.copy() for kind, numbers in LAP_GROUPS.items()}
        groups["interval"].remove(1)
        groups["cooldown"].remove(16)
        groups["recovery"].remove(4)
        groups["cooldown"].add(1)
        groups["interval"].add(16)
        groups["rest"].add(4)
        with tempfile.TemporaryDirectory() as directory:
            baseline_path = Path(directory) / "baseline.fit"
            custom_path = Path(directory) / "custom.fit"
            with contextlib.redirect_stdout(io.StringIO()):
                repair(SOURCE, baseline_path)
                repair(SOURCE, custom_path, groups)
            baseline = decode(baseline_path)
            custom = decode(custom_path)
            self.assertEqual(custom["lap_mesgs"][0]["intensity"], "cooldown")
            self.assertEqual(custom["lap_mesgs"][3]["intensity"], "rest")
            self.assertEqual(custom["lap_mesgs"][15]["intensity"], "interval")
            for name in ("record_mesgs", "event_mesgs", "split_mesgs", "split_summary_mesgs", "113"):
                self.assertEqual(baseline[name], custom[name], name)
            for old, new in zip(baseline["lap_mesgs"], custom["lap_mesgs"]):
                self.assertEqual(
                    {k: v for k, v in old.items() if k != "intensity"},
                    {k: v for k, v in new.items() if k != "intensity"},
                )

    def test_lap_groups_require_complete_unique_valid_numbers(self):
        laps = [None] * 16
        groups = {kind: numbers.copy() for kind, numbers in LAP_GROUPS.items()}
        groups["rest"].add(1)
        with self.assertRaisesRegex(ValueError, "重複"):
            classify_laps(bytearray(), [], laps, groups)
        groups["rest"].clear()
        groups["interval"].remove(1)
        with self.assertRaisesRegex(ValueError, "尚未分類"):
            classify_laps(bytearray(), [], laps, groups)
        groups["interval"].add(17)
        with self.assertRaisesRegex(ValueError, "無效"):
            classify_laps(bytearray(), [], laps, groups)


if __name__ == "__main__":
    unittest.main()
