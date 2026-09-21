#!/usr/bin/env python3

import argparse
import json
from pathlib import Path


def load_summary(path: Path) -> dict:
    if path.is_dir():
        path = path / "suite_summary.json"
    if not path.exists():
        raise SystemExit(f"missing suite summary: {path}")
    return json.loads(path.read_text(encoding="utf-8"))


def by_video(summary: dict) -> dict[str, dict]:
    return {entry["video"]: entry for entry in summary.get("videos", [])}


def guardrail_failures(baseline_videos: dict[str, dict], candidate_videos: dict[str, dict]) -> list[str]:
    failures: list[str] = []
    for video in ("test1.avi", "test2.avi"):
        entry = candidate_videos.get(video, {})
        if entry.get("returncode") != 0:
            failures.append(f"{video} returncode={entry.get('returncode')}")
        if entry.get("tracked_rows", 0) != 0:
            failures.append(f"{video} tracked_rows={entry.get('tracked_rows')} expected 0")
        if entry.get("aim_valid_rows", 0) != 0:
            failures.append(f"{video} aim_valid_rows={entry.get('aim_valid_rows')} expected 0")

    test3 = candidate_videos.get("test3.mp4", {})
    if test3.get("returncode") != 0:
        failures.append(f"test3.mp4 returncode={test3.get('returncode')}")
    if test3.get("tracked_rows", 0) > 3:
        failures.append(f"test3.mp4 tracked_rows={test3.get('tracked_rows')} expected <= 3")
    if test3.get("aim_valid_rows", 0) != 0:
        failures.append(f"test3.mp4 aim_valid_rows={test3.get('aim_valid_rows')} expected 0")

    thresholds = {
        "test4.mp4": {"tracking_rows": 170, "aim_valid_ratio": 0.2444},
        "test5.mp4": {"tracking_rows": 124, "aim_valid_ratio": 0.2144},
        "test6.mp4": {"tracking_rows": 170, "aim_valid_ratio": 0.1844},
    }
    for video, limits in thresholds.items():
        entry = candidate_videos.get(video, {})
        baseline_entry = baseline_videos.get(video, {})
        if entry.get("returncode") != 0:
            failures.append(f"{video} returncode={entry.get('returncode')}")
        if entry.get("tracking_rows", 0) < limits["tracking_rows"]:
            failures.append(
                f"{video} tracking_rows={entry.get('tracking_rows')} < {limits['tracking_rows']}"
            )
        if entry.get("aim_valid_ratio", 0.0) < limits["aim_valid_ratio"]:
            failures.append(
                f"{video} aim_valid_ratio={entry.get('aim_valid_ratio'):.4f} < {limits['aim_valid_ratio']:.4f}"
            )
        if entry.get("tracker_confirmed_aim_disagree_count", 0) > baseline_entry.get(
            "tracker_confirmed_aim_disagree_count", 0
        ):
            failures.append(
                f"{video} tracker_confirmed_aim_disagree_count="
                f"{entry.get('tracker_confirmed_aim_disagree_count')} > "
                f"{baseline_entry.get('tracker_confirmed_aim_disagree_count', 0)}"
            )
    return failures


def compare_metric(
    baseline_videos: dict[str, dict], candidate_videos: dict[str, dict], video: str, key: str, direction: str
) -> tuple[str, str] | None:
    baseline_value = baseline_videos[video][key]
    candidate_value = candidate_videos[video][key]
    if direction == "lower":
        if candidate_value < baseline_value:
            return "better", f"{video}.{key} improved: {candidate_value} < {baseline_value}"
        if candidate_value > baseline_value:
            return "worse", f"{video}.{key} regressed: {candidate_value} > {baseline_value}"
    else:
        if candidate_value > baseline_value:
            return "better", f"{video}.{key} improved: {candidate_value} > {baseline_value}"
        if candidate_value < baseline_value:
            return "worse", f"{video}.{key} regressed: {candidate_value} < {baseline_value}"
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare two video-suite auto-aim summaries.")
    parser.add_argument("baseline")
    parser.add_argument("candidate")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    baseline = load_summary(Path(args.baseline))
    candidate = load_summary(Path(args.candidate))
    baseline_videos = by_video(baseline)
    candidate_videos = by_video(candidate)

    missing = sorted(set(baseline_videos) ^ set(candidate_videos))
    if missing:
        raise SystemExit(f"video mismatch between summaries: {missing}")

    failures = guardrail_failures(baseline_videos, candidate_videos)
    if failures:
        verdict = "guardrail_fail"
        reasons = failures
    else:
        comparisons = [
            ("__suite__", "tracker_confirmed_aim_disagree_sum", "lower"),
            ("__suite__", "ready_rows_sum", "higher"),
            ("test6.mp4", "ready_rows", "higher"),
            ("__suite__", "jump_gate_sum", "lower"),
            ("test6.mp4", "jump_gate_count", "lower"),
            ("test6.mp4", "aim_switch_count", "lower"),
        ]
        verdict = "equal"
        reasons = ["ordered suite metrics are unchanged"]
        for video, key, direction in comparisons:
            if video == "__suite__":
                if key == "ready_rows_sum":
                    baseline_value = sum(
                        baseline_videos[name]["ready_rows"] for name in ("test4.mp4", "test5.mp4", "test6.mp4")
                    )
                    candidate_value = sum(
                        candidate_videos[name]["ready_rows"] for name in ("test4.mp4", "test5.mp4", "test6.mp4")
                    )
                elif key == "jump_gate_sum":
                    baseline_value = sum(
                        baseline_videos[name]["jump_gate_count"] for name in ("test4.mp4", "test5.mp4", "test6.mp4")
                    )
                    candidate_value = sum(
                        candidate_videos[name]["jump_gate_count"] for name in ("test4.mp4", "test5.mp4", "test6.mp4")
                    )
                else:
                    baseline_value = sum(
                        baseline_videos[name]["tracker_confirmed_aim_disagree_count"]
                        for name in ("test4.mp4", "test5.mp4", "test6.mp4")
                    )
                    candidate_value = sum(
                        candidate_videos[name]["tracker_confirmed_aim_disagree_count"]
                        for name in ("test4.mp4", "test5.mp4", "test6.mp4")
                    )
                if candidate_value > baseline_value:
                    if direction == "higher":
                        verdict = "better"
                        reasons = [f"{key} improved: {candidate_value} > {baseline_value}"]
                    else:
                        verdict = "worse"
                        reasons = [f"{key} regressed: {candidate_value} > {baseline_value}"]
                    break
                if candidate_value < baseline_value:
                    if direction == "higher":
                        verdict = "worse"
                        reasons = [f"{key} regressed: {candidate_value} < {baseline_value}"]
                    else:
                        verdict = "better"
                        reasons = [f"{key} improved: {candidate_value} < {baseline_value}"]
                    break
                continue
            result = compare_metric(baseline_videos, candidate_videos, video, key, direction)
            if result is not None:
                verdict, reason = result
                reasons = [reason]
                break

    payload = {
        "verdict": verdict,
        "reasons": reasons,
        "baseline": baseline,
        "candidate": candidate,
    }
    print(f"baseline={args.baseline}")
    print(f"candidate={args.candidate}")
    print(f"verdict={verdict}")
    for reason in reasons:
        print(f"reason={reason}")
    if args.json:
        print(json.dumps(payload, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
