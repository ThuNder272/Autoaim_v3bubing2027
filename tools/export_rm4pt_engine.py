#!/usr/bin/env python3
from __future__ import annotations

import argparse
import shutil
import subprocess
from pathlib import Path


def export_with_trtexec(trtexec_path: str, onnx_path: Path, output_path: Path, imgsz: int, workspace_mb: int, fp16: bool) -> None:
    command = [
        trtexec_path,
        f"--onnx={onnx_path}",
        f"--saveEngine={output_path}",
        f"--workspace={workspace_mb}",
        f"--shapes=images:1x3:{imgsz}:{imgsz}",
    ]
    if fp16:
        command.append("--fp16")
    print("Running:", " ".join(command))
    subprocess.run(command, check=True)


def export_with_python(onnx_path: Path, output_path: Path, imgsz: int, workspace_mb: int, fp16: bool) -> None:
    import tensorrt as trt

    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    if hasattr(trt.NetworkDefinitionCreationFlag, "EXPLICIT_BATCH"):
        network = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    else:
        network = builder.create_network()
    parser = trt.OnnxParser(network, logger)
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, workspace_mb * 1024 * 1024)
    if fp16 and hasattr(trt.BuilderFlag, "FP16"):
        config.set_flag(trt.BuilderFlag.FP16)

    data = onnx_path.read_bytes()
    if not parser.parse(data):
        errors = [parser.get_error(i) for i in range(parser.num_errors)]
        raise RuntimeError("failed to parse ONNX\n" + "\n".join(str(e) for e in errors))

    input_tensor = network.get_input(0)
    input_tensor.shape = (1, 3, imgsz, imgsz)
    serialized = builder.build_serialized_network(network, config)
    if serialized is None:
        raise RuntimeError("TensorRT failed to build serialized network")
    output_path.write_bytes(bytes(serialized))


def main() -> int:
    parser = argparse.ArgumentParser(description="Export RM4Point ONNX to TensorRT engine")
    parser.add_argument("--onnx", default="assets/rm4pt_best.onnx")
    parser.add_argument("--output", default="assets/rm4pt_best.engine")
    parser.add_argument("--trtexec", default="trtexec")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--workspace-mb", type=int, default=2048)
    parser.add_argument("--fp16", dest="fp16", action="store_true")
    parser.add_argument("--no-fp16", dest="fp16", action="store_false")
    parser.set_defaults(fp16=True)
    args = parser.parse_args()

    onnx_path = Path(args.onnx).resolve()
    output_path = Path(args.output).resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    trtexec_path = shutil.which(args.trtexec) if args.trtexec == "trtexec" else args.trtexec
    if not onnx_path.exists():
        raise SystemExit(f"ONNX model not found: {onnx_path}")

    if trtexec_path:
        export_with_trtexec(trtexec_path, onnx_path, output_path, args.imgsz, args.workspace_mb, args.fp16)
    else:
        print("trtexec not found, falling back to TensorRT Python API")
        export_with_python(onnx_path, output_path, args.imgsz, args.workspace_mb, args.fp16)
    print(f"Exported TensorRT engine to {output_path}")
    print(f"Engine size: {output_path.stat().st_size} bytes")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
