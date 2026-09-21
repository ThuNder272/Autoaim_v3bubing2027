#!/usr/bin/env python3
from __future__ import annotations

import argparse
import importlib.machinery
import os
from pathlib import Path
import sys
import types

import onnx
import torch
import torch.nn as nn


REPO_ROOT = Path(__file__).resolve().parents[2]
SF_ANTI_ROOT = REPO_ROOT / "specific_fire_anti"
if str(SF_ANTI_ROOT) not in sys.path:
    sys.path.insert(0, str(SF_ANTI_ROOT))


def build_stub_module(name: str) -> types.ModuleType:
    module = types.ModuleType(name)
    module.__file__ = f"<stub:{name}>"
    module.__spec__ = importlib.machinery.ModuleSpec(name, loader=None)
    return module


def install_stubs() -> dict[str, types.ModuleType]:
    installed: dict[str, types.ModuleType] = {}
    if "requests" not in sys.modules:
        requests = build_stub_module("requests")
        sys.modules["requests"] = requests
        installed["requests"] = requests
    if "thop" not in sys.modules:
        thop = build_stub_module("thop")
        thop.profile = lambda *args, **kwargs: (0.0, None)
        thop.clever_format = lambda values, fmt=None: values
        sys.modules["thop"] = thop
        installed["thop"] = thop
    return installed


def remove_stubs(installed: dict[str, types.ModuleType]) -> None:
    for name, module in installed.items():
        current = sys.modules.get(name)
        if current is module:
            sys.modules.pop(name, None)


from camera_adaptation.rm4pt_yolov5_adapter import RM4PointYoloV5Adapter  # noqa: E402


class Rm4ptExportWrapper(nn.Module):
    def __init__(self, model: nn.Module):
        super().__init__()
        self.model = model

    def forward(self, images: torch.Tensor) -> torch.Tensor:
        outputs = self.model(images)
        if isinstance(outputs, (tuple, list)):
            return outputs[0]
        return outputs


def build_model(checkpoint_path: Path) -> nn.Module:
    adapter = RM4PointYoloV5Adapter(str(checkpoint_path), device="cpu", half=False)
    model = adapter.model.float().cpu().eval()
    detect_layer = model.model[-1]
    if hasattr(detect_layer, "export_cat"):
        detect_layer.export_cat = True
    if hasattr(detect_layer, "nl"):
        detect_layer.grid = [torch.zeros(1)] * int(detect_layer.nl)
        if hasattr(detect_layer, "_buffers") and "anchor_grid" in detect_layer._buffers:
            detect_layer._buffers.pop("anchor_grid")
        detect_layer.anchor_grid = [torch.zeros(1)] * int(detect_layer.nl)
    return model


def main() -> int:
    parser = argparse.ArgumentParser(description="Export specific_fire_anti RM4Point checkpoint to ONNX")
    parser.add_argument(
        "--checkpoint",
        default=str(SF_ANTI_ROOT / "best.pt"),
        help="Path to RM4Point .pt checkpoint",
    )
    parser.add_argument(
        "--output",
        default=str(REPO_ROOT / "specific_fire_2_cpp" / "assets" / "rm4pt_best.onnx"),
        help="Output ONNX path",
    )
    parser.add_argument("--imgsz", type=int, default=640, help="Square export image size")
    parser.add_argument("--opset", type=int, default=17, help="ONNX opset version")
    args = parser.parse_args()

    os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")
    checkpoint_path = Path(args.checkpoint).resolve()
    output_path = Path(args.output).resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    installed = install_stubs()
    try:
        model = build_model(checkpoint_path)
        wrapper = Rm4ptExportWrapper(model).eval()
        dummy = torch.zeros((1, 3, args.imgsz, args.imgsz), dtype=torch.float32)

        with torch.no_grad():
            sample = wrapper(dummy)
        print(f"Sample output shape: {tuple(sample.shape)}")

        torch.onnx.export(
            wrapper,
            dummy,
            output_path,
            input_names=["images"],
            output_names=["output0"],
            dynamic_axes=None,
            opset_version=args.opset,
            do_constant_folding=True,
            dynamo=False,
            training=torch.onnx.TrainingMode.EVAL,
        )
        model_proto = onnx.load(str(output_path))
        onnx.checker.check_model(model_proto)
        print(f"Exported RM4Point ONNX to {output_path}")
        return 0
    finally:
        remove_stubs(installed)


if __name__ == "__main__":
    raise SystemExit(main())
