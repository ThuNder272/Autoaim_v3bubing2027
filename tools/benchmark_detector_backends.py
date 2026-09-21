#!/usr/bin/env python3
from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
import cupy as cp
import numpy as np
import tensorrt as trt


def letterbox(frame: np.ndarray, size: int) -> np.ndarray:
    scale = min(size / frame.shape[0], size / frame.shape[1])
    h = int(frame.shape[0] * scale)
    w = int(frame.shape[1] * scale)
    resized = cv2.resize(frame, (w, h))
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    pad_x = max(0, (size - w) // 2)
    pad_y = max(0, (size - h) // 2)
    canvas[pad_y:pad_y + h, pad_x:pad_x + w] = resized
    blob = cv2.dnn.blobFromImage(canvas, 1.0 / 255.0, (size, size), swapRB=True, crop=False)
    return np.ascontiguousarray(blob.astype(np.float32))


class TensorRtEngine:
    def __init__(self, engine_path: Path):
        logger = trt.Logger(trt.Logger.WARNING)
        runtime = trt.Runtime(logger)
        self.engine = runtime.deserialize_cuda_engine(engine_path.read_bytes())
        self.context = self.engine.create_execution_context()
        self.input_name = self.engine.get_tensor_name(0)
        self.output_name = self.engine.get_tensor_name(1)
        self.input_shape = tuple(self.engine.get_tensor_shape(self.input_name))
        self.output_shape = tuple(self.engine.get_tensor_shape(self.output_name))
        self.stream = cp.cuda.Stream(non_blocking=True)
        self.input_dev = cp.empty(self.input_shape, dtype=cp.float32)
        self.output_dev = cp.empty(self.output_shape, dtype=cp.float32)
        self.context.set_tensor_address(self.input_name, int(self.input_dev.data.ptr))
        self.context.set_tensor_address(self.output_name, int(self.output_dev.data.ptr))

    def infer(self, blob: np.ndarray) -> np.ndarray:
        with self.stream:
            self.input_dev.set(blob)
            self.context.execute_async_v3(self.stream.ptr)
        self.stream.synchronize()
        return cp.asnumpy(self.output_dev)


def benchmark_onnx(model_path: Path, frames: list[np.ndarray], size: int) -> float:
    net = cv2.dnn.readNet(str(model_path))
    net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
    net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
    durations = []
    for frame in frames:
        blob = letterbox(frame, size)
        start = time.perf_counter()
        net.setInput(blob)
        net.forward()
        durations.append((time.perf_counter() - start) * 1000.0)
    return sum(durations) / len(durations)


def benchmark_engine(engine_path: Path, frames: list[np.ndarray], size: int) -> float:
    runner = TensorRtEngine(engine_path)
    durations = []
    for frame in frames:
        blob = letterbox(frame, size)
        start = time.perf_counter()
        runner.infer(blob)
        durations.append((time.perf_counter() - start) * 1000.0)
    return sum(durations) / len(durations)


def main() -> int:
    parser = argparse.ArgumentParser(description="Benchmark detector ONNX vs TensorRT engine")
    parser.add_argument("--video", default="../specific_fire_2/test1.avi")
    parser.add_argument("--onnx", default="assets/rm4pt_best.onnx")
    parser.add_argument("--engine", default="assets/rm4pt_best.engine")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--frames", type=int, default=120)
    args = parser.parse_args()

    cap = cv2.VideoCapture(str(Path(args.video)))
    frames = []
    while len(frames) < args.frames:
        ok, frame = cap.read()
        if not ok:
            break
        frames.append(frame)
    if not frames:
        raise SystemExit("no frames loaded for benchmark")

    onnx_ms = benchmark_onnx(Path(args.onnx), frames, args.imgsz)
    engine_ms = benchmark_engine(Path(args.engine), frames, args.imgsz)
    print(f"onnx_avg_ms={onnx_ms:.3f}")
    print(f"engine_avg_ms={engine_ms:.3f}")
    print(f"speedup={onnx_ms / engine_ms:.3f}x")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
