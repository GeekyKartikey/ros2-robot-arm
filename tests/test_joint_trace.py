"""Offline regression tests for measured joint telemetry analysis."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts" / "analyze_joint_trace.py"
SPEC = importlib.util.spec_from_file_location("analyze_joint_trace", SCRIPT)
ANALYSIS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ANALYSIS)
FIXTURE = ROOT / "docs" / "media" / "stm32-joint-feedback.json"


class JointTraceTests(unittest.TestCase):
    def setUp(self):
        self.trace = {
            "columns": ["time_s", "shoulder_rad", "wrist_rad"],
            "samples": [[0, 0, 1], [0.5, 1, 1], [1.5, -1, 1]],
        }

    def test_nonuniform_sampling_and_reversal(self):
        report = ANALYSIS.summarize(self.trace)
        self.assertEqual(report["sample_count"], 3)
        self.assertEqual(report["duration_s"], 1.5)
        self.assertAlmostEqual(report["mean_sample_rate_hz"], 4 / 3)
        self.assertEqual(report["median_interval_s"], 0.75)
        self.assertEqual(report["max_interval_s"], 1.0)
        joint = report["joints"]["shoulder"]
        self.assertEqual(joint["initial_rad"], 0)
        self.assertEqual(joint["final_rad"], -1)
        self.assertEqual(joint["min_rad"], -1)
        self.assertEqual(joint["max_rad"], 1)
        self.assertEqual(joint["range_rad"], 2)
        self.assertEqual(joint["net_change_rad"], -1)
        self.assertEqual(joint["sampled_travel_rad"], 3)
        self.assertEqual(joint["max_sampled_speed_rad_s"], 2)

    def test_stationary_joint(self):
        joint = ANALYSIS.summarize(self.trace)["joints"]["wrist"]
        for key in ("range_rad", "net_change_rad", "sampled_travel_rad", "max_sampled_speed_rad_s"):
            self.assertEqual(joint[key], 0)

    def test_nonzero_time_origin(self):
        self.trace["samples"] = [[10 + row[0], *row[1:]] for row in self.trace["samples"]]
        self.assertEqual(ANALYSIS.summarize(self.trace)["duration_s"], 1.5)

    def test_invalid_columns(self):
        for columns in (None, [], ["time_s"], ["timestamp", "joint_rad"],
                        ["time_s", "joint_deg"], ["time_s", "joint_rad", "joint_rad"],
                        ["time_s", []], ["time_s", ""]):
            with self.subTest(columns=columns):
                self.trace["columns"] = columns
                with self.assertRaises(ValueError):
                    ANALYSIS.summarize(self.trace)

    def test_missing_or_short_samples(self):
        for samples in (None, [], [[0, 1, 2]], {}):
            with self.subTest(samples=samples):
                self.trace["samples"] = samples
                with self.assertRaises(ValueError):
                    ANALYSIS.summarize(self.trace)

    def test_wrong_row_shape(self):
        self.trace["samples"][1] = [0.5, 1]
        with self.assertRaisesRegex(ValueError, "sample 1"):
            ANALYSIS.summarize(self.trace)

    def test_invalid_timestamps(self):
        for stamp in (0, -1, 2, math.inf, math.nan, True, "0.5"):
            with self.subTest(stamp=stamp):
                trace = copy.deepcopy(self.trace)
                trace["samples"][1][0] = stamp
                with self.assertRaises(ValueError):
                    ANALYSIS.summarize(trace)

    def test_invalid_positions(self):
        for position in (None, True, "1", math.nan, math.inf, 10**500):
            with self.subTest(position=position):
                trace = copy.deepcopy(self.trace)
                trace["samples"][1][1] = position
                with self.assertRaises(ValueError):
                    ANALYSIS.summarize(trace)

    def test_nonfinite_derived_metric(self):
        self.trace["samples"][0][1] = -1e308
        self.trace["samples"][1][1] = 1e308
        with self.assertRaises(ValueError):
            ANALYSIS.summarize(self.trace)

    def test_committed_measured_fixture(self):
        report = ANALYSIS.summarize(json.loads(FIXTURE.read_text(encoding="utf-8")))
        self.assertEqual(report["sample_count"], 60)
        self.assertAlmostEqual(report["duration_s"], 2.95)
        self.assertAlmostEqual(report["mean_sample_rate_hz"], 20)
        self.assertAlmostEqual(report["joints"]["joint_6"]["range_rad"], 0.249754)
        self.assertEqual(len(report["joints"]), 6)

    def test_cli_json(self):
        result = subprocess.run([sys.executable, str(SCRIPT), str(FIXTURE), "--format", "json"],
                                capture_output=True, text=True, check=True)
        self.assertEqual(json.loads(result.stdout)["sample_count"], 60)

    def test_cli_text(self):
        result = subprocess.run([sys.executable, str(SCRIPT), str(FIXTURE)],
                                capture_output=True, text=True, check=True)
        self.assertIn("Samples: 60", result.stdout)
        self.assertIn("not a controller or safety acceptance test", result.stdout)

    def test_cli_bad_json_and_missing_path(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            path.write_text("{not json", encoding="utf-8")
            for target in (path, path.with_name("missing.json")):
                result = subprocess.run([sys.executable, str(SCRIPT), str(target)],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 1)
                self.assertEqual(result.stdout, "")
                self.assertIn("telemetry:", result.stderr)


if __name__ == "__main__":
    unittest.main()
