#!/usr/bin/env python3

import argparse
import datetime as dt
import json
import subprocess
import sys
from pathlib import Path

import yaml


def load_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path} does not contain a YAML mapping")
    return data


def ensure_mapping(root: dict, key: str) -> dict:
    value = root.get(key)
    if not isinstance(value, dict):
        value = {}
        root[key] = value
    return value


def choose_frame_stride(config: dict, requested: int | None) -> int:
    if requested is not None:
        return max(1, requested)
    camera_cfg = config.get("camera", {})
    frame_rate = camera_cfg.get("frame_rate", 0) if isinstance(camera_cfg, dict) else 0
    return 2 if frame_rate and frame_rate > 120 else 1


def resolve_relative_path(config_path: Path, raw_path: str) -> str:
    path = Path(raw_path)
    if path.is_absolute():
        return str(path)
    return str((config_path.parent / path).resolve())


def normalize_resource_paths(config: dict, config_path: Path) -> None:
    camera_cfg = config.get("camera")
    if isinstance(camera_cfg, dict):
        raw = camera_cfg.get("daheng_config_path")
        if isinstance(raw, str) and raw:
            camera_cfg["daheng_config_path"] = resolve_relative_path(config_path, raw)

    detector_cfg = config.get("detector")
    if isinstance(detector_cfg, dict):
        for key in ("model_path", "engine_path"):
            raw = detector_cfg.get(key)
            if isinstance(raw, str) and raw:
                detector_cfg[key] = resolve_relative_path(config_path, raw)


def git_value(repo_root: Path, *args: str) -> str:
    try:
        return subprocess.check_output(
            args, cwd=repo_root, text=True, stderr=subprocess.DEVNULL
        ).strip()
    except subprocess.CalledProcessError:
        return ""


def write_manifest(path: Path, payload: dict) -> None:
    with path.open("w", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=2, ensure_ascii=False)
        stream.write("\n")


def tee_process(command: list[str], cwd: Path, log_path: Path) -> int:
    with log_path.open("w", encoding="utf-8") as log_stream:
        process = subprocess.Popen(
            command,
            cwd=cwd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        assert process.stdout is not None
        try:
            for line in process.stdout:
                sys.stdout.write(line)
                log_stream.write(line)
        except KeyboardInterrupt:
            process.terminate()
            raise
        finally:
            process.stdout.close()
        return process.wait()


def main() -> int:
    parser = argparse.ArgumentParser(description="Launch a live debug session with recording, trace, and UART dumps.")
    parser.add_argument("config", help="Base live config path, for example configs/live_mer131.yaml")
    parser.add_argument("--enemy-color", choices=("red", "blue"), default="", help="Override enemy color")
    parser.add_argument(
        "--binary",
        default="build/sf2_main",
        help="Path to the sf2_main binary relative to the repo root",
    )
    parser.add_argument(
        "--session-root",
        default="build/live_sessions",
        help="Directory where debug sessions are created",
    )
    parser.add_argument(
        "--max-duration",
        type=float,
        default=20.0,
        help="Maximum recorded video duration in seconds",
    )
    parser.add_argument(
        "--frame-stride",
        type=int,
        default=None,
        help="Record every Nth frame; default is auto based on camera.frame_rate",
    )
    parser.add_argument(
        "--show-window",
        action="store_true",
        help="Force runtime.show_window=true in the generated session config",
    )
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[1]
    config_path = (repo_root / args.config).resolve() if not Path(args.config).is_absolute() else Path(args.config)
    if not config_path.exists():
        raise SystemExit(f"base config does not exist: {config_path}")

    build_binary = (repo_root / args.binary).resolve() if not Path(args.binary).is_absolute() else Path(args.binary)
    if not build_binary.exists():
        raise SystemExit(f"missing binary: {build_binary}")

    config = load_yaml(config_path)
    normalize_resource_paths(config, config_path)
    frame_stride = choose_frame_stride(config, args.frame_stride)
    session_root = (repo_root / args.session_root).resolve()
    session_name = f"{dt.datetime.now():%Y%m%d_%H%M%S}_{config_path.stem}"
    session_dir = session_root / session_name
    session_dir.mkdir(parents=True, exist_ok=False)

    trace_cfg = ensure_mapping(config, "trace")
    trace_cfg["enabled"] = True
    trace_cfg["output_path"] = str(session_dir / "frame_trace.csv")
    trace_cfg["flush_interval"] = trace_cfg.get("flush_interval", 30)

    recording_cfg = ensure_mapping(config, "recording")
    recording_cfg["enabled"] = True
    recording_cfg["output_dir"] = str(session_dir)
    recording_cfg["raw_video_path"] = str(session_dir / "camera_raw.avi")
    recording_cfg["frame_index_path"] = str(session_dir / "frame_index.csv")
    recording_cfg["codec"] = recording_cfg.get("codec", "MJPG")
    recording_cfg["frame_stride"] = frame_stride
    recording_cfg["max_duration_s"] = args.max_duration

    serial_dump_cfg = ensure_mapping(config, "serial_dump")
    serial_dump_cfg["enabled"] = True
    serial_dump_cfg["rx_csv_path"] = str(session_dir / "uart_rx.csv")
    serial_dump_cfg["tx_csv_path"] = str(session_dir / "uart_tx.csv")
    serial_dump_cfg["flush_interval"] = serial_dump_cfg.get("flush_interval", 20)

    runtime_cfg = ensure_mapping(config, "runtime")
    if args.show_window:
        runtime_cfg["show_window"] = True

    generated_config_path = session_dir / "session_config.yaml"
    with generated_config_path.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(config, stream, sort_keys=False, allow_unicode=True)

    manifest_path = session_dir / "session_manifest.json"
    manifest = {
        "session_dir": str(session_dir),
        "base_config": str(config_path),
        "generated_config": str(generated_config_path),
        "start_time_iso": dt.datetime.now().isoformat(timespec="seconds"),
        "enemy_color_override": args.enemy_color,
        "git_commit": git_value(repo_root, "git", "rev-parse", "HEAD"),
        "git_status": git_value(repo_root, "git", "status", "--short"),
        "camera": config.get("camera", {}),
        "serial": config.get("serial", {}),
        "recording": config.get("recording", {}),
        "serial_dump": config.get("serial_dump", {}),
        "trace": config.get("trace", {}),
    }
    write_manifest(manifest_path, manifest)

    print(f"[live_debug] session_dir={session_dir}")
    print(f"[live_debug] config={generated_config_path}")

    command = [str(build_binary), str(generated_config_path)]
    if args.enemy_color:
        command.extend(["--enemy-color", args.enemy_color])

    return_code = 0
    try:
        return_code = tee_process(command, repo_root, session_dir / "run_stdout.log")
    except KeyboardInterrupt:
        print("[live_debug] interrupted", file=sys.stderr)
        return_code = 130

    manifest["end_time_iso"] = dt.datetime.now().isoformat(timespec="seconds")
    manifest["return_code"] = return_code
    write_manifest(manifest_path, manifest)

    print(f"[live_debug] finished return_code={return_code}")
    return return_code


if __name__ == "__main__":
    raise SystemExit(main())
