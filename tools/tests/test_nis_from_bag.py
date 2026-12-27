"""Regression tests for optional NavSatFix diagnostics in NIS collection."""

import contextlib
import importlib.util
import io
import sys
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


def load_tool():
    root = Path(__file__).resolve().parents[1]
    rosbag2 = types.ModuleType("rosbag2_py")
    rclpy = types.ModuleType("rclpy")
    serialization = types.ModuleType("rclpy.serialization")
    serialization.deserialize_message = lambda *args: None
    rosidl = types.ModuleType("rosidl_runtime_py")
    utilities = types.ModuleType("rosidl_runtime_py.utilities")
    utilities.get_message = lambda *args: object
    with patch.dict(sys.modules, {
        "rosbag2_py": rosbag2,
        "rclpy": rclpy,
        "rclpy.serialization": serialization,
        "rosidl_runtime_py": rosidl,
        "rosidl_runtime_py.utilities": utilities,
    }):
        spec = importlib.util.spec_from_file_location(
            "nis_from_bag_under_test", root / "nis_from_bag.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


tool = load_tool()


class OptionalNavSatFailureTests(unittest.TestCase):
    def test_navsat_reader_error_preserves_primary_nis_metrics(self):
        gnss = [SimpleNamespace(
            mahalanobis_sq=2.5,
            rejection_reason="accepted",
            accepted=True,
            chi2_threshold=7.815,
        )]
        with patch.object(tool, "read", return_value=(gnss, [])), patch.object(
            tool, "read_navsat", side_effect=OSError("corrupt secondary bag stream")
        ):
            result = tool.collect_metrics("/bags/run-a")

        self.assertEqual(result["status"], "ok")
        self.assertEqual(result["fix_count"], 1)
        self.assertEqual(result["nis"]["median"], 2.5)
        self.assertIsNone(result["navsat_covariance"])
        self.assertEqual(result["navsat_covariance_status"], "read_error")
        self.assertIn("corrupt secondary", result["navsat_covariance_error"])

    def test_missing_navsat_data_is_distinct_from_read_error(self):
        gnss = [SimpleNamespace(
            mahalanobis_sq=2.5,
            rejection_reason="accepted",
            accepted=True,
            chi2_threshold=7.815,
        )]
        with patch.object(tool, "read", return_value=(gnss, [])), patch.object(
            tool, "read_navsat", return_value=None
        ):
            result = tool.collect_metrics("/bags/run-b")

        self.assertEqual(result["status"], "ok")
        self.assertEqual(result["navsat_covariance_status"], "unavailable")
        self.assertIsNone(result["navsat_covariance"])
        self.assertNotIn("navsat_covariance_error", result)

    def test_zero_median_nis_reports_underconfidence_without_division_by_zero(self):
        gnss = [SimpleNamespace(
            mahalanobis_sq=0.0,
            rejection_reason="accepted",
            accepted=True,
            chi2_threshold=7.815,
        )]
        with patch.object(tool, "read", return_value=(gnss, [])), patch.object(
            tool, "read_navsat", return_value=None
        ):
            result = tool.collect_metrics("/bags/static-run")

        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            tool.report_text(result)

        self.assertEqual(result["nis"]["median"], 0.0)
        self.assertIn("UNDERCONFIDENT: median NIS is zero", output.getvalue())
        self.assertIn("outlier rejection is INERT", output.getvalue())

    def test_text_report_exposes_secondary_diagnostic_failure(self):
        result = {
            "bag": "run-a",
            "status": "ok",
            "fix_count": 1,
            "accepted_count": 1,
            "rejection_reasons": {"accepted": 1},
            "nis": None,
            "navsat_covariance": None,
            "navsat_covariance_status": "read_error",
            "navsat_covariance_error": "corrupt secondary bag stream",
        }
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            tool.report_text(result)
        self.assertIn("NavSatFix covariance diagnostic unavailable", output.getvalue())
        self.assertIn("corrupt secondary bag stream", output.getvalue())


if __name__ == "__main__":
    unittest.main()
