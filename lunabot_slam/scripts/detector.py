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

import time

torch.set_grad_enabled(False)
torch._dynamo.reset()

use_cuda = False
detector = None

def init(cuda):
    # global use_cuda, detector
    global use_cuda
    use_cuda = torch.cuda.is_available() and cuda

    global detector
    detector = DISK(max_num_keypoints=512).eval()
    if use_cuda:
        detector = detector.cuda()

    detector.compile(backend="migraphx")

def detect(imageBuffer):
    global use_cuda, detector
    image = numpy_image_to_torch(np.asarray(imageBuffer)).unsqueeze(0)
    if use_cuda:
        image = image.cuda()

    assert detector
    feats = detector.extract(image)

    points = feats['keypoints'].cpu().numpy()[0]
    scores = feats['keypoint_scores'].cpu().numpy()[0]
    points = np.hstack((points, scores[:, np.newaxis]))

    descs = feats['descriptors'].cpu().numpy()[0]
    
    # rtabmap expects format:
    #   pts:         array Nx3 (type=11 or float)
    #   descriptors: array NxDIM 35x256 (type=11 or float)
    return points, descs

if __name__ == "__main__":
    init(True)
    image = np.random.default_rng().integers(
        0, 256, size=(480, 848, 3), dtype=np.uint8
    )
    while True:
        t0 = time.perf_counter()
        k, d = detect(image)
        print(time.perf_counter() - t0)