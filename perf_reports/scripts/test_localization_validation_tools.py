#!/usr/bin/env python3
import importlib.util
import json
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

SCRIPT_DIR = Path(__file__).resolve().parent
COMPARE_BACKENDS_PATH = SCRIPT_DIR / "compare_backends.py"
CONE_GT_ANNOTATOR_PATH = SCRIPT_DIR / "cone_gt_annotator.py"
LOCALIZATION_CI_PATH = (
    SCRIPT_DIR.parent.parent / ".github" / "workflows" / "localization_regression_ci.yaml"
)
FG_MAINLINE_REPLAY_SCRIPT = (
    SCRIPT_DIR.parent.parent
    / "scripts"
    / "validation"
    / "validate_localization_fg_mainline_replay.sh"
)


def _load_module_with_stubbed_ros(path: Path, module_name: str):
    fake_rospy = types.ModuleType("rospy")
    fake_rospy.Subscriber = lambda *args, **kwargs: None
    fake_rospy.init_node = lambda *args, **kwargs: None
    fake_rospy.spin = lambda: None
    fake_rospy.sleep = lambda *_args, **_kwargs: None
    fake_rospy.is_shutdown = lambda: False

    fake_time = types.SimpleNamespace(to_sec=lambda: 0.0)
    fake_rospy.Time = types.SimpleNamespace(now=lambda: fake_time)

    fake_autodrive_msgs = types.ModuleType("autodrive_msgs")
    fake_autodrive_msgs_msg = types.ModuleType("autodrive_msgs.msg")
    fake_autodrive_msgs_msg.HUAT_CarState = object
    fake_autodrive_msgs.msg = fake_autodrive_msgs_msg

    fake_matplotlib = types.ModuleType("matplotlib")
    fake_pyplot = types.ModuleType("matplotlib.pyplot")
    fake_matplotlib.pyplot = fake_pyplot

    spec = importlib.util.spec_from_file_location(module_name, path)
    module = importlib.util.module_from_spec(spec)
    with mock.patch.dict(
        sys.modules,
        {
            "rospy": fake_rospy,
            "autodrive_msgs": fake_autodrive_msgs,
            "autodrive_msgs.msg": fake_autodrive_msgs_msg,
            "matplotlib": fake_matplotlib,
            "matplotlib.pyplot": fake_pyplot,
        },
        clear=False,
    ):
        spec.loader.exec_module(module)
    return module


class LocalizationValidationToolsTest(unittest.TestCase):
    _compare_module = None

    @classmethod
    def _load_compare_module(cls):
        if cls._compare_module is None:
            cls._compare_module = _load_module_with_stubbed_ros(
                COMPARE_BACKENDS_PATH, "compare_backends"
            )
        return cls._compare_module

    def test_compare_backends_cli_accepts_duration_and_output(self):
        module = self._load_compare_module()
        args = module.parse_args(
            [
                "--duration",
                "60",
                "--output",
                "fg_validation_results.csv",
                "--mapper-topic",
                "/localization/mapper/car_state",
                "--fg-topic",
                "/localization/fg/car_state",
                "--max-sync-diff",
                "0.2",
            ]
        )
        self.assertEqual(60.0, args.duration)
        self.assertEqual("fg_validation_results.csv", args.output)
        self.assertEqual("/localization/mapper/car_state", args.mapper_topic)
        self.assertEqual("/localization/fg/car_state", args.fg_topic)
        self.assertAlmostEqual(0.2, args.max_sync_diff)

    def test_compare_backends_csv_header_is_unit_safe(self):
        module = self._load_compare_module()
        self.assertEqual(
            "timestamp,pos_error_m,heading_error_deg,velocity_error_mps,time_diff_s",
            module.build_csv_header(),
        )

    def test_cone_gt_annotator_script_exists_and_parses_args(self):
        self.assertTrue(CONE_GT_ANNOTATOR_PATH.exists())
        module = _load_module_with_stubbed_ros(CONE_GT_ANNOTATOR_PATH, "cone_gt_annotator")
        bag_path = str(Path(tempfile.gettempdir()) / "track.bag")
        output_path = str(Path(tempfile.gettempdir()) / "track_gt.csv")
        args = module.parse_args(
            [
                "--bag",
                bag_path,
                "--output",
                output_path,
            ]
        )
        self.assertEqual(bag_path, args.bag)
        self.assertEqual(output_path, args.output)

    def test_localization_ci_workflow_exists_and_references_tooling(self):
        self.assertTrue(LOCALIZATION_CI_PATH.exists())
        content = LOCALIZATION_CI_PATH.read_text(encoding="utf-8")
        self.assertIn("compare_backends.py", content)
        self.assertIn("inject_scenario.py", content)
        self.assertIn("localization_health_check.sh", content)
        self.assertIn("localization_log_check.sh", content)
        self.assertIn('      - "perf_reports/requirements.txt"', content)

    def test_fg_mainline_replay_script_exists_and_has_core_checks(self):
        self.assertTrue(FG_MAINLINE_REPLAY_SCRIPT.exists())
        content = FG_MAINLINE_REPLAY_SCRIPT.read_text(encoding="utf-8")
        self.assertIn("backend:=factor_graph", content)
        self.assertIn("publish_dual_backends:=true", content)
        self.assertIn("fg_shadow_mode:=false", content)
        self.assertIn("/localization/fg/car_state", content)
        self.assertIn("/localization/mapper/car_state", content)
        self.assertIn("active_backend_source", content)


class RollbackGateTest(unittest.TestCase):
    # Synthetic scalar summaries in the same units as the checked-in M4 rules.
    baseline = {
        "position_rms_m": 0.5,
        "heading_rms_deg": 2.0,
        "cumulative_drift_m": 1.0,
        "recovery_time_mean_s": 1.0,
        "map_consistency": 0.95,
        "association_accuracy": 0.82,
        "opt_time_ms": 7.5,
        "preintegration_time_ms": 0.05,
        "association_time_ms": 1.0,
        "pruning_time_ms": 1.0,
    }

    def run_gate(self, **changes):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "base.json").write_text(json.dumps({"metrics": self.baseline}))
            (root / "next.json").write_text(json.dumps({"metrics": {**self.baseline, **changes}}))
            rc = self.cli(root, "--baseline", "base.json", "--candidate", "next.json")
            report = self.report(root)
            self.assertEqual(rc, 0 if report["overall_status"] == "pass" else 2)
            self.assertEqual(len(report["results"]), len(self.baseline))
            return report

    def cli(self, root, *args):
        result = subprocess.run(
            [
                sys.executable,
                str(SCRIPT_DIR / "check_regression_gate.py"),
                "--output-json",
                "result.json",
                "--output-md",
                "result.md",
                *args,
            ],
            cwd=root,
            capture_output=True,
            text=True,
        )
        self.assertIn(result.returncode, (0, 2), result.stderr)
        self.assertNotIn("Traceback", result.stderr)
        return result.returncode

    def report(self, root):
        def invalid(value):
            self.fail(f"non-standard JSON number: {value}")

        report = json.loads((root / "result.json").read_text(), parse_constant=invalid)
        self.assertIn(report["overall_status"], (root / "result.md").read_text())
        return report

    def test_repository_rules_check_all_metrics_and_inclusive_limits(self):
        report = self.run_gate(position_rms_m=0.55, association_accuracy=0.8, opt_time_ms=8.0)
        self.assertEqual(report["summary"]["pass_count"], 10)
        self.assertEqual(report["overall_status"], "pass")

    def test_absolute_bounds_and_direction_of_relative_regression(self):
        report = self.run_gate(
            opt_time_ms={"mean": 4.0, "p99": 8.1},
            association_accuracy=0.79,
            map_consistency=0.85,
            position_rms_m=0.56,
        )
        failed = {r["metric"]: r["reason"] for r in report["results"] if r["status"] == "fail"}
        self.assertEqual(
            failed,
            {
                "opt_time_ms": "above_absolute_max",
                "association_accuracy": "below_absolute_min",
                "map_consistency": "threshold_exceeded",
                "position_rms_m": "threshold_exceeded",
            },
        )
        self.assertEqual(self.run_gate(association_accuracy=0.99)["overall_status"], "pass")

    def test_invalid_or_incomplete_metrics_cannot_pass(self):
        report = self.run_gate(
            opt_time_ms={"mean": 0.5},
            heading_rms_deg=True,
            map_consistency=float("nan"),
            association_accuracy=95,
            position_rms_m=-1,
            recovery_time_mean_s=None,
            pruning_time_ms=float("inf"),
        )
        self.assertEqual(report["overall_status"], "fail")
        self.assertEqual(report["summary"]["fail_count"], 7)

    def test_legacy_node_metrics_and_zero_baseline_stay_machine_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "rules.yml").write_text("gate: {perf: {metrics: [t_total_ms]}}")
            (root / "base.json").write_text('{"baseline_metrics":{"t_total_ms":{"mean":0}}}')
            args = (
                "--gate-config",
                "rules.yml",
                "--perf-baseline",
                "base.json",
                "--perf-candidate",
                "next.json",
            )
            for metric, expected_rc in [({"mean": 0}, 0), ({"mean": 1}, 2), (None, 2)]:
                rows = [{"metrics": {"t_total_ms": metric}}]
                (root / "next.json").write_text(json.dumps({"nodes": {"lidar_cluster": rows}}))
                self.assertEqual(self.cli(root, *args), expected_rc)
                self.assertEqual(
                    self.report(root)["overall_status"], "fail" if expected_rc else "pass"
                )

    def test_incomplete_localization_snapshot_and_invalid_shapes_are_not_green(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "base.json").write_text(json.dumps({"metrics": self.baseline}))
            args = ("--loc-baseline", "base.json", "--loc-candidate", "next.json")
            (root / "next.json").write_text('{"metrics":{"position_rms_m":0.5}}')
            self.assertEqual(self.cli(root, *args), 2)
            self.assertEqual(self.report(root)["summary"]["fail_count"], 9)
            for data in ("[]", '{"metrics":[]}', "invalid json"):
                (root / "next.json").write_text(data)
                self.assertEqual(self.cli(root, *args), 2)

    def test_empty_or_unknown_config_is_an_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "data.json").write_text('{"metrics": {}}')
            for config in (
                "gates: {}",
                "gate: {}",
                "other: {}",
                "gates: {x: {regression_pct: .nan}}",
                "gates: {x: {regression_pct: 10, abslute_min: 0.8}}",
            ):
                (root / "rules.yml").write_text(config)
                rc = self.cli(
                    root,
                    "--gate-config",
                    "rules.yml",
                    "--perf-baseline",
                    "data.json",
                    "--perf-candidate",
                    "data.json",
                    "--loc-baseline",
                    "data.json",
                    "--loc-candidate",
                    "data.json",
                )
                self.assertEqual(rc, 2, config)
                self.assertFalse((root / "result.json").exists())


if __name__ == "__main__":
    unittest.main()
