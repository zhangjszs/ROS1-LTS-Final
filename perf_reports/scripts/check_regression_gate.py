#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import json
import math
from dataclasses import dataclass
from datetime import datetime
from decimal import Decimal
from pathlib import Path
from typing import Dict, List, Optional

import yaml


def _load_yaml(path: Path) -> Dict:
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return data or {}


def _read_metrics(path: Path, source: str, node_name: str) -> Dict:
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a JSON object")
    if source == "localization":
        metrics = data.get("metrics", {})
    elif "baseline_metrics" in data:
        metrics = data["baseline_metrics"]
    else:
        nodes = data.get("nodes", {})
        if not isinstance(nodes, dict):
            raise ValueError(f"{path}: nodes must be an object")
        entries = nodes.get(node_name, [])
        if not isinstance(entries, list) or (entries and not isinstance(entries[-1], dict)):
            raise ValueError(f"{path}: invalid samples for {node_name}")
        metrics = entries[-1].get("metrics", {}) if entries else {}
    if not isinstance(metrics, dict):
        raise ValueError(f"{path}: metrics must be an object")
    return metrics


@dataclass(frozen=True)
class Rule:
    name: str
    source: str
    threshold_pct: float
    absolute_min: Optional[float] = None
    absolute_max: Optional[float] = None


def _number(value) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        return None
    try:
        number = float(value)
    except OverflowError:
        return None
    return number if math.isfinite(number) and number >= 0 else None


def _limit(value, field: str) -> float:
    number = _number(value)
    if number is None:
        raise ValueError(f"{field} must be a finite non-negative number")
    return number


def _rules(config: Dict) -> List[Rule]:
    if not isinstance(config, dict) or ("gate" in config) == ("gates" in config):
        raise ValueError("expected exactly one of 'gates' (M4) or 'gate' (legacy)")
    rules = []
    if "gates" in config:
        gates = config["gates"]
        if not isinstance(gates, dict):
            raise ValueError("gates must map metric names to limits")
        for name, spec in gates.items():
            if not isinstance(name, str) or not name or not isinstance(spec, dict):
                raise ValueError(f"invalid gate for {name!r}")
            if set(spec) - {"regression_pct", "absolute_min", "absolute_max"}:
                raise ValueError(f"unknown limit for {name}")
            if "absolute_min" in spec and "absolute_max" in spec:
                raise ValueError(f"ambiguous regression direction for {name}")
            limits = {k: _limit(v, f"{name}.{k}") for k, v in spec.items()}
            if "regression_pct" not in limits:
                raise ValueError(f"missing regression_pct for {name}")
            rules.append(Rule(name, "localization", limits.pop("regression_pct"), **limits))
    else:
        gate = config["gate"]
        if not isinstance(gate, dict):
            raise ValueError("gate must be a mapping")
        latency = _limit(gate.get("latency_regression_pct", 10), "latency_regression_pct")
        accuracy = _limit(gate.get("accuracy_regression_pct", 5), "accuracy_regression_pct")
        for source in ("perf", "localization"):
            group = gate.get(source, {})
            if not isinstance(group, dict) or not isinstance(group.get("metrics", []), list):
                raise ValueError(f"gate.{source}.metrics must be a list")
            for name in group.get("metrics", []):
                if not isinstance(name, str) or not name:
                    raise ValueError(f"invalid metric name in {source}")
                is_latency = source == "perf" or _is_latency_like_metric(name)
                rules.append(Rule(name, source, latency if is_latency else accuracy))
    if not rules:
        raise ValueError("no metrics configured")
    return rules


def _metric_value(metrics: Dict, rule: Rule) -> Optional[float]:
    raw = metrics.get(rule.name)
    if isinstance(raw, dict):
        # The M4 optimization budget is a p99. A mean cannot establish that limit.
        if rule.name == "opt_time_ms" and rule.source == "localization":
            raw = raw.get("p99")
        else:
            raw = raw.get("mean", raw.get("value"))
    value = _number(raw)
    if rule.name in ("association_accuracy", "map_consistency") and value is not None and value > 1:
        return None
    return value


def _check_metric(rule: Rule, baseline: Dict, candidate: Dict) -> Dict:
    base = _metric_value(baseline, rule)
    current = _metric_value(candidate, rule)
    is_latency = rule.source == "perf" or _is_latency_like_metric(rule.name)
    result = {
        "metric": rule.name,
        "category": "latency" if is_latency else "accuracy",
        "baseline": base,
        "candidate": current,
        "absolute_min": rule.absolute_min,
        "absolute_max": rule.absolute_max,
        "threshold_pct": rule.threshold_pct,
        "regression_pct": None,
        "status": "fail",
        "reason": "",
    }
    if base is None or current is None:
        result["reason"] = (
            "missing_or_invalid_baseline" if base is None else "missing_or_invalid_candidate"
        )
        return result

    # Positive percentages always mean degradation. A floor denotes a score,
    # while an upper bound (or the legacy schema) denotes a cost.
    # Compare decimal inputs at the inclusive boundary (e.g. 0.50 -> 0.55).
    reference = Decimal(str(base))
    delta = Decimal(str(current)) - reference
    if rule.absolute_min is not None:
        delta = -delta
    if base == 0:
        regression = 0.0 if delta == 0 else None
    else:
        regression = float(delta * 100 / reference)
        if not math.isfinite(regression):
            regression = None
    result["regression_pct"] = regression

    if rule.absolute_min is not None and current < rule.absolute_min:
        result["reason"] = "below_absolute_min"
    elif rule.absolute_max is not None and current > rule.absolute_max:
        result["reason"] = "above_absolute_max"
    elif regression is None and delta > 0:
        result["reason"] = "unbounded_regression"
    elif delta * 100 > reference * Decimal(str(rule.threshold_pct)):
        result["reason"] = "threshold_exceeded"
    else:
        result["status"] = "pass"
        result["reason"] = "within_threshold"
    return result


def _is_latency_like_metric(metric_name: str) -> bool:
    key = metric_name.lower()
    return ("time" in key) or ("latency" in key) or key.endswith("_ms")


def _write_markdown(output_md: Path, payload: Dict) -> None:
    output_md.parent.mkdir(parents=True, exist_ok=True)
    lines: List[str] = []
    lines.append("# Regression Gate Result")
    lines.append("")
    lines.append(f"- generated_at: `{payload['generated_at']}`")
    lines.append(f"- overall_status: `{payload['overall_status']}`")
    lines.append(f"- fail_count: `{payload['summary']['fail_count']}`")
    lines.append(f"- pass_count: `{payload['summary']['pass_count']}`")
    lines.append(f"- skipped_count: `{payload['summary']['skipped_count']}`")
    lines.append("")
    lines.append(
        "| metric | category | baseline | candidate | regression(%) | threshold(%) | min | max | status | reason |"
    )
    lines.append("|---|---|---:|---:|---:|---:|---:|---:|---|---|")

    def fmt(value, digits=6):
        return "N/A" if value is None else f"{value:.{digits}f}"

    for item in payload["results"]:
        lines.append(
            f"| {item['metric']} | {item['category']} | {fmt(item['baseline'])} | "
            f"{fmt(item['candidate'])} | {fmt(item['regression_pct'], 3)} | "
            f"{fmt(item['threshold_pct'], 3)} | {fmt(item['absolute_min'])} | "
            f"{fmt(item['absolute_max'])} | {item['status']} | {item['reason']} |"
        )

    output_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Check rollback regression gate.")
    parser.add_argument(
        "--gate-config",
        type=Path,
        default=Path(__file__).resolve().parents[2]
        / "docs/integration/baseline/rollback_gate.yaml",
        help="Rollback gate yaml path.",
    )
    parser.add_argument(
        "--perf-baseline",
        type=Path,
        default=Path("docs/baseline/performance_baseline.json"),
        help="Baseline perf metrics json.",
    )
    parser.add_argument(
        "--perf-candidate",
        type=Path,
        help="Candidate perf metrics JSON for legacy perf gates.",
    )
    parser.add_argument(
        "--loc-baseline",
        "--baseline",
        type=Path,
        default=Path("docs/baseline/localization_baseline.json"),
        help="Baseline localization metrics json.",
    )
    parser.add_argument(
        "--loc-candidate",
        "--candidate",
        type=Path,
        default=None,
        help="Candidate localization metrics json.",
    )
    parser.add_argument("--node", type=str, default="lidar_cluster", help="Perf node name.")
    parser.add_argument(
        "--output-json",
        type=Path,
        default=Path("docs/baseline/regression_gate_result.json"),
        help="Output gate result json.",
    )
    parser.add_argument(
        "--output-md",
        type=Path,
        default=Path("docs/baseline/regression_gate_result.md"),
        help="Output gate result markdown.",
    )
    args = parser.parse_args()

    try:
        rules = _rules(_load_yaml(args.gate_config))
        inputs = {}
        for source, baseline, candidate, flag in (
            ("perf", args.perf_baseline, args.perf_candidate, "--perf-candidate"),
            (
                "localization",
                args.loc_baseline,
                args.loc_candidate,
                "--loc-candidate (or --candidate)",
            ),
        ):
            if not any(rule.source == source for rule in rules):
                continue
            if candidate is None:
                parser.error(f"{flag} is required for {source} gates")
            inputs[source] = (
                _read_metrics(baseline, source, args.node),
                _read_metrics(candidate, source, args.node),
            )
        results = [_check_metric(rule, *inputs[rule.source]) for rule in rules]
    except (OSError, ValueError, yaml.YAMLError) as exc:
        parser.error(str(exc))

    fail_count = sum(1 for item in results if item["status"] == "fail")
    pass_count = sum(1 for item in results if item["status"] == "pass")
    skipped_count = sum(1 for item in results if item["status"] == "skipped")
    overall_status = "pass" if results and pass_count == len(results) else "fail"

    payload = {
        "version": 1,
        "generated_at": datetime.now().isoformat(),
        "overall_status": overall_status,
        "summary": {
            "fail_count": fail_count,
            "pass_count": pass_count,
            "skipped_count": skipped_count,
        },
        "results": results,
    }

    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_json.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8"
    )
    _write_markdown(args.output_md, payload)

    print(f"[OK] gate result json: {args.output_json}")
    print(f"[OK] gate result markdown: {args.output_md}")
    print(f"[{overall_status.upper()}] overall_status: {overall_status}")

    return 2 if overall_status == "fail" else 0


if __name__ == "__main__":
    raise SystemExit(main())
