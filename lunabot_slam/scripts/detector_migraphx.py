#!/home/luna/.venv/bin/python3
#
# To use with rtabmap:
#   --Vis/FeatureType 15 --Kp/DetectorStrategy 15 --PyDetector/Path "~/SuperPointPretrainedNetwork/rtabmap_superpoint.py"
#

from lightglue.utils import numpy_image_to_torch
import random
import numpy as np
import torch, torch_migraphx
import os
from lightglue import DISK
import cv2
from pathlib import Path

import onnxruntime as ort
import onnxruntime_ep_migraphx as m
from onnxruntime.capi.onnxruntime_pybind11_state import Fail

import sys
import traceback

import time

detector = None


def init(cuda):
    for name, path in zip(m.get_ep_names(), m.get_library_paths()):
        try:
            ort.register_execution_provider_library(name, path)
        except Fail as exc:
            if "already registered" not in str(exc).lower():
                raise

    print(ort.get_available_providers())

    devices = [
        device for device in ort.get_ep_devices()
        if device.ep_name == "MIGraphXExecutionProvider"
    ]
    if not devices:
        raise RuntimeError("ONNX Runtime found no MIGraphX devices")

    print("ONNX Runtime found a MIGraphX device")

    options = ort.SessionOptions()
    cache_dir = Path.home() / ".cache" / "lunabot" / "migraphx" / "disk_480_848_chunked"
    cache_dir.mkdir(parents=True, exist_ok=True)
    options.add_provider_for_devices([devices[0]], {"cache_dir": str(cache_dir)})

    print("starting detector")

    # global use_cuda, detector
    global detector
    detector = ort.InferenceSession(
        os.path.join(Path.home(), "luna_ws", "src", "purdue_lunabotics", "lunabot_slam", "weights", "disk_480_848_chunked.onnx"),
        sess_options=options,
        providers=[],
    )
    print(detector.get_providers())
    print(detector.get_inputs()[0].shape)

def detect(imageBuffer):
    try:
        return _detect(imageBuffer)
    except Exception:
        print(f"RTAB-Map frame H×W: {np.asarray(imageBuffer).shape[:2]}",
              file=sys.stderr, flush=True)
        traceback.print_exc()
        raise

def _detect(imageBuffer):
    if detector is None:
        raise RuntimeError("Call init() before detect()")

    image = np.asarray(imageBuffer)
    if image.ndim == 2:
        image = np.repeat(image[..., None], 3, axis=2)
    elif image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("Expected an H×W grayscale or H×W×3 RGB image")

    model_input = detector.get_inputs()[0]
    expected_hw = tuple(model_input.shape[-2:])
    if image.shape[:2] != expected_hw:
        raise ValueError(f"DISK expects H×W {expected_hw}, got {image.shape[:2]}")

    images = np.ascontiguousarray(image.transpose(2, 0, 1)[None], dtype=np.float32)
    if image.dtype == np.uint8:
        images /= np.float32(255.0)

    keypoints, scores, descriptors = detector.run(
        ["keypoints", "scores", "descriptors"], {model_input.name: images}
    )

    # rtabmap expects format:
    #   pts:         array Nx3 (type=11 or float)
    #   descriptors: array NxDIM 35x256 (type=11 or float)
    points = np.empty((keypoints.shape[1], 3), dtype=np.float32)
    points[:, :2] = keypoints[0]
    points[:, 2] = scores[0]
    return points, np.ascontiguousarray(descriptors[0], dtype=np.float32)

if __name__ == "__main__":
    init(True)
    image = np.random.default_rng().integers(
        0, 256, size=(480, 848, 3), dtype=np.uint8
    )
    while True:
        t0 = time.perf_counter()
        k, d = detect(image)
        print(time.perf_counter() - t0)
        # print(k.shape, d.shape)
