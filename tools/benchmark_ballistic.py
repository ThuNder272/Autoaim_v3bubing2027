#!/usr/bin/env python3
"""Ballistic-model A/B benchmark over the offline video regression set (清单 5.3).

对 test_videos/ 回归集按 `ballistic.model` ∈ {ideal, linear_drag, rk4} 三档各跑一遍
离线链路,汇总各模型的 pitch 指令差异与耗时表,输出 JSON 摘要供
docs/ballistic_model_comparison.md 实测后填表。

组织方式复用 run_video_suite.py / compare_video_suite.py:
- 为每个 (model, video) 组合基于 --base-config 生成临时配置,写入 --output-dir
  (不修改 configs/ 下任何文件);模型覆盖通过 `auto_aim.ballistics.model` 注入,
  由 tracking/bridge_config.cpp 扁平化为扁平键 `ballistic_model`
  (aimer 侧读取见 tasks/auto_aim/aimer.cpp)。
- 经 run_sf2.sh 起子进程运行离线链路,trace CSV 落盘后,再按 frame_id 对齐各模型
  trace 比较 packet_pitch_deg(仅在两模型同帧均有 packet_has_target=1 时计入),
  并统计各模型耗时(wall time + trace 内均值)。

用法示例:
    python3 tools/benchmark_ballistic.py \
        --base-config configs/test6_engine_headless.yaml \
        --videos-dir test_videos \
        --output-dir build/ballistic_benchmarks

    # 只跑部分视频 / 预览将执行的命令(不实际运行):
    python3 tools/benchmark_ballistic.py --videos test4.mp4 test6.mp4 --dry-run
"""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

import yaml

from compare_trace_metrics import as_float, as_int, load_rows, percentile
from run_video_suite import normalize_detector_paths, video_frame_count

MODELS = ("ideal", "linear_drag", "rk4")
REFERENCE_MODEL = "ideal"


def inject_ballistic_model(config: dict, model: str) -> None:
    """命令行/生成配置注入模型覆盖,等价于手改 auto_aim.ballistics.model。"""
    ballistics = config.setdefault("auto_aim", {}).setdefault("ballistics", {})
    ballistics["model"] = model


def mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def pitch_series(rows: list[dict]) -> dict[int, float]:
    """packet_pitch_deg by frame_id, counting only rows with a target command."""
    series: dict[int, float] = {}
    for row in rows:
        if as_int(row, "packet_has_target") != 1:
            continue
        frame_id = as_int(row, "frame_id", -1)
        if frame_id < 0:
            continue
        series[frame_id] = as_float(row, "packet_pitch_deg")
    return series


def pitch_diff_stats(reference: dict[int, float], candidate: dict[int, float]) -> dict:
    common = sorted(set(reference) & set(candidate))
    deltas = [candidate[frame] - reference[frame] for frame in common]
    abs_deltas = [abs(delta) for delta in deltas]
    return {
        "frames_compared": len(common),
        "frames_missing": len(set(reference) ^ set(candidate)),
        "mean_abs_deg": mean(abs_deltas),
        "p50_abs_deg": percentile(abs_deltas, 0.50),
        "p95_abs_deg": percentile(abs_deltas, 0.95),
        "max_abs_deg": max(abs_deltas) if abs_deltas else 0.0,
        "mean_signed_deg": mean(deltas),
    }


def timing_stats(rows: list[dict]) -> dict:
    def column(key: str) -> list[float]:
        return [as_float(row, key) for row in rows if row.get(key) not in (None, "")]

    return {
        "mean_loop_ms": mean(column("loop_ms")),
        "mean_track_ms": mean(column("track_ms")),
        "mean_detector_total_ms": mean(column("detector_total_ms")),
    }


def run_one_video(
    repo_root: Path,
    run_script: Path,
    base_config: Path,
    model_output_dir: Path,
    video_path: Path,
    model: str,
) -> dict:
    # yaml.safe_load 每次返回新对象,无需再 deepcopy
    config = yaml.safe_load(base_config.read_text(encoding="utf-8"))
    config.setdefault("runtime", {})["show_window"] = False
    frame_count = video_frame_count(video_path)
    if frame_count > 0:
        config["runtime"]["max_frames"] = frame_count
    config.setdefault("camera", {})["source"] = str(video_path.resolve())
    config.setdefault("trace", {})["enabled"] = True
    trace_path = (model_output_dir / f"{video_path.stem}_trace.csv").resolve()
    config["trace"]["output_path"] = str(trace_path)
    inject_ballistic_model(config, model)
    normalize_detector_paths(config, base_config)

    config_dir = model_output_dir / "configs"
    config_dir.mkdir(parents=True, exist_ok=True)
    config_path = config_dir / f"{video_path.stem}.yaml"
    config_path.write_text(
        yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8"
    )

    stdout_path = model_output_dir / f"{video_path.stem}.stdout.log"
    start = time.perf_counter()
    proc = subprocess.run(
        [str(run_script), str(config_path)],
        cwd=repo_root,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    wall_time_s = time.perf_counter() - start
    stdout_path.write_text(proc.stdout, encoding="utf-8", errors="replace")

    rows = load_rows(trace_path) if trace_path.exists() else []
    entry = {
        "video": video_path.name,
        "model": model,
        "returncode": proc.returncode,
        "wall_time_s": round(wall_time_s, 3),
        "rows": len(rows),
        "trace_path": str(trace_path),
        "stdout_path": str(stdout_path),
    }
    entry.update(timing_stats(rows))
    if proc.returncode != 0:
        print(
            f"[benchmark_ballistic] WARNING: {video_path.name} ({model}) returncode="
            f"{proc.returncode}, see {stdout_path}",
            file=sys.stderr,
        )
    return entry


def plan_one_video(
    base_config: Path, output_dir: Path, video_path: Path, model: str, run_script: Path
) -> str:
    model_output_dir = output_dir / model
    trace_path = (model_output_dir / f"{video_path.stem}_trace.csv").resolve()
    config_path = (model_output_dir / "configs" / f"{video_path.stem}.yaml").resolve()
    return (
        f"model={model} video={video_path.name}\n"
        f"  config: {config_path}  (auto_aim.ballistics.model: {model})\n"
        f"  trace:  {trace_path}\n"
        f"  cmd:    {run_script} {config_path}"
    )


def print_timing_table(runs: list[dict]) -> None:
    print("\n=== 耗时表(每视频 × 每模型)===")
    header = (
        f"{'video':<14}{'model':<12}{'wall_s':>9}{'rows':>8}"
        f"{'loop_ms':>10}{'track_ms':>10}{'det_ms':>10}"
    )
    print(header)
    for entry in runs:
        print(
            f"{entry['video']:<14}{entry['model']:<12}{entry['wall_time_s']:>9.2f}"
            f"{entry['rows']:>8}{entry['mean_loop_ms']:>10.2f}{entry['mean_track_ms']:>10.2f}"
            f"{entry['mean_detector_total_ms']:>10.2f}"
        )
    print("\n=== 耗时汇总(每模型)===")
    print(f"{'model':<12}{'wall_s_sum':>12}{'loop_ms_avg':>13}{'track_ms_avg':>14}")
    for model in MODELS:
        entries = [entry for entry in runs if entry["model"] == model]
        if not entries:
            continue
        print(
            f"{model:<12}{sum(entry['wall_time_s'] for entry in entries):>12.2f}"
            f"{mean([entry['mean_loop_ms'] for entry in entries]):>13.2f}"
            f"{mean([entry['mean_track_ms'] for entry in entries]):>14.2f}"
        )


def print_pitch_table(pitch_diffs: list[dict], reference: str) -> None:
    print(f"\n=== pitch 指令差异(vs {reference},packet_pitch_deg,仅同帧双有效)===")
    print(
        f"{'video':<14}{'model':<12}{'frames':>8}{'mean|d|':>10}{'p50|d|':>10}"
        f"{'p95|d|':>10}{'max|d|':>10}{'mean_d':>10}"
    )
    for entry in pitch_diffs:
        print(
            f"{entry['video']:<14}{entry['model']:<12}{entry['frames_compared']:>8}"
            f"{entry['mean_abs_deg']:>10.4f}{entry['p50_abs_deg']:>10.4f}"
            f"{entry['p95_abs_deg']:>10.4f}{entry['max_abs_deg']:>10.4f}"
            f"{entry['mean_signed_deg']:>10.4f}"
        )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Benchmark ballistic models (ideal/linear_drag/rk4) over the video suite."
    )
    parser.add_argument("--base-config", default="configs/test6_engine_headless.yaml")
    parser.add_argument("--videos-dir", default="test_videos")
    parser.add_argument("--output-dir", default="build/ballistic_benchmarks")
    parser.add_argument("--videos", nargs="*", default=[], help="限制参与的视频文件名(默认全部)")
    parser.add_argument(
        "--models",
        nargs="*",
        default=list(MODELS),
        choices=MODELS,
        help="参与对比的弹道模型(默认三档全跑)",
    )
    parser.add_argument(
        "--reference", default=REFERENCE_MODEL, choices=MODELS, help="pitch 差异的参考模型"
    )
    parser.add_argument(
        "--runner",
        default="",
        help="覆盖运行脚本(默认 repo 根目录 run_sf2.sh;供测试/实验注入)",
    )
    parser.add_argument(
        "--dry-run", action="store_true", help="只打印将要执行的运行计划,不实际跑"
    )
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[1]
    base_config = (repo_root / args.base_config).resolve()
    videos_dir = (repo_root / args.videos_dir).resolve()
    output_dir = (repo_root / args.output_dir).resolve()
    run_script = (
        (repo_root / args.runner).resolve()
        if args.runner
        else (repo_root / "run_sf2.sh").resolve()
    )
    if not base_config.exists():
        raise SystemExit(f"missing base config: {base_config}")
    if not videos_dir.is_dir():
        raise SystemExit(f"missing videos dir: {videos_dir}")
    if args.reference not in args.models:
        raise SystemExit(
            f"reference model '{args.reference}' is not among --models {args.models}"
        )

    video_suffixes = {".mp4", ".avi"}
    video_names = set(args.videos)
    video_paths = sorted(
        p
        for p in videos_dir.iterdir()
        if p.is_file()
        and p.suffix.lower() in video_suffixes
        and (not video_names or p.name in video_names)
    )
    if not video_paths:
        raise SystemExit("no matching videos found")

    models_to_run = [model for model in MODELS if model in args.models]
    if args.dry_run:
        print(f"[benchmark_ballistic] dry run: base_config={base_config} videos_dir={videos_dir}")
        for model in models_to_run:
            for video_path in video_paths:
                print(plan_one_video(base_config, output_dir, video_path, model, run_script))
        print(f"[benchmark_ballistic] dry run: {len(models_to_run) * len(video_paths)} runs planned")
        return 0

    output_dir.mkdir(parents=True, exist_ok=True)
    runs: list[dict] = []
    for model in models_to_run:
        model_output_dir = output_dir / model
        model_output_dir.mkdir(parents=True, exist_ok=True)
        for video_path in video_paths:
            print(f"[benchmark_ballistic] running model={model} video={video_path.name}", file=sys.stderr)
            runs.append(
                run_one_video(repo_root, run_script, base_config, model_output_dir, video_path, model)
            )

    traces: dict[tuple[str, str], list[dict]] = {}
    for entry in runs:
        trace_path = Path(entry["trace_path"])
        traces[(entry["model"], entry["video"])] = load_rows(trace_path) if trace_path.exists() else []

    # 键统一用 video.name(str):traces 以 (model, video.name) 为键,
    # reference_series 亦以 video.name 为键。此前左侧用 Path 作键、右侧用
    # str 索引,既会 KeyError,也会因键型不一致静默取到空序列(评审 Critical)。
    reference_series: dict[str, dict[int, float]] = {
        video.name: pitch_series(traces.get((args.reference, video.name), []))
        for video in video_paths
    }
    pitch_diffs: list[dict] = []
    for model in models_to_run:
        if model == args.reference:
            continue
        for video_path in video_paths:
            stats = pitch_diff_stats(
                reference_series[video_path.name],
                pitch_series(traces.get((model, video_path.name), [])),
            )
            stats["video"] = video_path.name
            stats["model"] = model
            stats["reference_model"] = args.reference
            pitch_diffs.append(stats)

    print_timing_table(runs)
    print_pitch_table(pitch_diffs, args.reference)

    summary = {
        "repo_root": str(repo_root),
        "base_config": str(base_config),
        "videos_dir": str(videos_dir),
        "output_dir": str(output_dir),
        "models": models_to_run,
        "reference_model": args.reference,
        "runs": runs,
        "pitch_diffs": pitch_diffs,
    }
    summary_path = output_dir / "benchmark_summary.json"
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\nsummary: {summary_path}")

    failed = [entry for entry in runs if entry["returncode"] != 0]
    if failed:
        print(f"[benchmark_ballistic] {len(failed)} run(s) failed", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
