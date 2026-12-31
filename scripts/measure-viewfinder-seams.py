#!/usr/bin/env python3
"""Measure nuwa portrait 4:3 preview seams on a stationary, textured plane.

Use OpenCV (SIFT) and NumPy. For each zoom X save screenshot - to PREFIX-X.ppm
and camdbg h16 ch immediately before and after to PREFIX-X.pre and PREFIX-X.log.
X is 05, 1 or 3. Keep position, lighting and content fixed across switches.
Report extension minus primary at the seam center, the relative scale error
and the peak displacement predicted by the similarity fit across the seam.
"""
import argparse
from pathlib import Path
import re

import cv2
import numpy as np


def capture(prefix: str, zoom: str) -> np.ndarray:
    stem = f'{prefix}-{zoom}'
    channel = {'05': 4, '1': 0, '3': 1}[zoom]
    counts = []
    for ext in ('.pre', '.log'):
        log = Path(stem + ext).read_text()
        frame = re.search(rf'^c{channel}: .*? off=0 .*? fs=(\d+)', log, re.M)
        if not frame or not re.search(rf'^mc=1 .*? pri={channel}/', log, re.M):
            raise ValueError(f'{stem}{ext} does not show active primary channel {channel}')
        counts.append(int(frame[1]))
    if counts[1] <= counts[0]:
        raise ValueError(f'{stem} has no new primary frames')
    image = cv2.imread(stem + '.ppm', cv2.IMREAD_GRAYSCALE)
    if image is None or image.shape != (3200, 1440):
        raise ValueError(f'{stem} requires a 1440x3200 portrait screenshot')
    return image


def features(image, top, bottom, scale):
    strip = cv2.resize(image[top:bottom], None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    strip = cv2.createCLAHE(3, (16, 16)).apply(strip)
    points, descriptors = cv2.SIFT_create(contrastThreshold=0.02, edgeThreshold=15).detectAndCompute(strip, None)
    if len(points) < 20:
        raise ValueError(f'insufficient texture in rows {top}..{bottom}')
    return np.array([p.pt for p in points]) / scale + [0, top], descriptors


def fit(reference, target, ratio):
    src, src_desc = reference
    dst, dst_desc = target
    matches = cv2.BFMatcher().knnMatch(dst_desc, src_desc, k=2)
    pairs = [(a.trainIdx, a.queryIdx) for a, b in matches if a.distance < 0.86 * b.distance]
    if len(pairs) < 20:
        raise ValueError('insufficient corresponding features')
    i, j = np.array(pairs).T
    x, y = src[i], dst[j]
    center = [720, 1610]
    near = np.linalg.norm((x - center) * ratio - (y - center), axis=1) < (550 if ratio > 2 else 260)
    if near.sum() < 20:
        raise ValueError('insufficient matches near expected projection')
    matrix, mask = cv2.estimateAffinePartial2D(x[near], y[near], ransacReprojThreshold=10, maxIters=10000)
    if matrix is None:
        raise ValueError('failed to fit similarity')
    inliers = mask.ravel() != 0
    span = np.ptp(y[near][inliers], axis=0)
    scale = np.linalg.norm(matrix[:, 0])
    if (len(np.unique(i[near][inliers])) < 20 or span[0] < 400 or span[1] < 120
            or abs(scale / ratio - 1) > 0.12 or abs(matrix[1, 0]) > 0.08 * ratio):
        raise ValueError(f'unreliable fit, {inliers.sum()} inliers, span {span}, scale {scale:.4f}')
    return np.vstack([matrix, [0, 0, 1]]), int(inliers.sum()), scale


def measure(prefix, zoom):
    wider, ratio = ('05', 1.4312) if zoom == '1' else ('1', 3.1899)
    narrow = capture(prefix, zoom)
    reference = features(capture(prefix, wider), 654, 2566, 0.9)
    primary, count, primary_scale = fit(reference, features(narrow, 654, 2566, 0.9 / ratio), ratio)
    lines = [f'{zoom}x  primary scale {primary_scale:.4f} ({count} inliers)']
    for name, top, bottom, seam in [('upper', 50, 645, 650), ('lower', 2575, 3150, 2570)]:
        band, count, scale = fit(reference, features(narrow, top, bottom, 0.9 / ratio), ratio)
        # Cancel the common wider-camera reference. Positive is right/down.
        delta = (band @ np.linalg.inv(primary) - np.eye(3))[:2]
        dx, dy = delta @ [720, seam, 1]
        # A scale or rotation error can cancel at the center. For an affine
        # displacement field the norm along a line peaks at an endpoint.
        peak = max(np.linalg.norm(delta @ [x, seam, 1]) for x in (0, narrow.shape[1] - 1))
        lines.append(f'{name}  scale {scale:.4f} ({count} inliers)  extension - main ({dx:+.1f}, {dy:+.1f}) px'
                     f'  scale error {scale / primary_scale - 1:+.2%}  fitted peak {peak:.1f} px')
    return '\n'.join(lines)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix')
    parser.add_argument('zoom', choices=('1', '3'))
    args = parser.parse_args()
    cv2.setNumThreads(4)
    try:
        print(measure(args.prefix, args.zoom))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
