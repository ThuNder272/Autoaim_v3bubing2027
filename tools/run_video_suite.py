#!/usr/bin/env python3

import argparse
import copy
import json
import subprocess
import sys
from pathlib import Path

import yaml

from compare_trace_metrics import compute_metrics, load_rows


def resolve_path(base_config: Path, raw_path: str) -> str:
    path = Path(raw_path)
    if path.is_absolute():
        return str(path)
    return str((base_config.parent / path).resolve())


def normalize_detector_paths(config: dict, base_config: Path) -> None:
    camera = config.setdefault("camera", {})
    if camera.get("daheng_config_path"):
        camera["daheng_config_path"] = resolve_path(base_config, camera["daheng_config_path"])

    detector = config.setdefault("detector", {})
    for key in ("model_path", "engine_path"):
        if detector.get(key):
            detector[key] = resolve_path(base_config, detector[key])


def video_frame_count(video_path: Path) -> int:
    try:
        import cv2
    except ImportError:
        return 0

    capture = cv2.VideoCapture(str(video_path))
    if not capture.isOpened():
        return 0
    try:
        frame_count = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    finally:
        capture.release()
    return max(0, frame_count)


def run_one_video(
    repo_root: Path, run_script: Path, base_config: Path, output_dir: Path, video_path: Path
) -> dict:
    config = yaml.safe_load(base_config.read_text(encoding="utf-8"))
    config = copy.deepcopy(config)
    config.setdefault("runtime", {})["show_window"] = False
    frame_count = video_frame_count(video_path)
    if frame_count > 0:
        config["runtime"]["max_frames"] = frame_count
    config.setdefault("camera", {})["source"] = str(video_path.resolve())
    config.setdefault("trace", {})["enabled"] = True
    trace_path = (output_dir / f"{video_path.stem}_trace.csv").resolve()
    config["trace"]["output_path"] = str(trace_path)
    normalize_detector_paths(config, base_config)

    config_dir = output_dir / "configs"
    config_dir.mkdir(parents=True, exist_ok=True)
    config_path = config_dir / f"{video_path.stem}.yaml"
    config_path.write_text(yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8")

    stdout_path = output_dir / f"{video_path.stem}.stdout.log"
    proc = subprocess.run(
        [str(run_script), str(config_path)],
        cwd=repo_root,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    stdout_path.write_text(proc.stdout, encoding="utf-8", errors="replace")

    rows = load_rows(trace_path) if trace_path.exists() else []
    metrics = compute_metrics(rows) if rows else compute_metrics([])
    metrics["video"] = video_path.name
    metrics["returncode"] = proc.returncode
    metrics["trace_path"] = str(trace_path)
    metrics["stdout_path"] = str(stdout_path)
    return metrics


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the auto-aim stack on a suite of local videos.")
    parser.add_argument("--base-config", default="configs/test6_engine_headless.yaml")
    parser.add_argument("--videos-dir", default="test_videos")
    parser.add_argument("--output-dir", default="")
    parser.add_argument("--videos", nargs="*", default=[])
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[1]
    base_config = (repo_root / args.base_config).resolve()
    videos_dir = (repo_root / args.videos_dir).resolve()
    if not base_config.exists():
        raise SystemExit(f"missing base config: {base_config}")
    if not videos_dir.is_dir():
        raise SystemExit(f"missing videos dir: {videos_dir}")

    if args.output_dir:
        output_dir = (repo_root / args.output_dir).resolve()
    else:
        output_dir = (repo_root / "build" / "video_suite_runs" / base_config.stem).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    video_names = set(args.videos)
    video_paths = sorted(
        p for p in videos_dir.iterdir() if p.is_file() and (not video_names or p.name in video_names)
    )
    if not video_paths:
        raise SystemExit("no matching videos found")

    run_script = (repo_root / "run_sf2.sh").resolve()
    results = []
    for video_path in video_paths:
        print(f"[video_suite] running {video_path.name}", file=sys.stderr)
        results.append(run_one_video(repo_root, run_script, base_config, output_dir, video_path))

    summary = {
        "repo_root": str(repo_root),
        "base_config": str(base_config),
        "videos_dir": str(videos_dir),
        "output_dir": str(output_dir),
        "videos": results,
    }
    summary_path = output_dir / "suite_summary.json"
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
