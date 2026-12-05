"""Planar scan-to-scan ICP for odometry checking (Phase 4 v2).

Registers the current scan against the scan from about one second earlier
(point-to-point ICP with a KD-tree and outlier trimming). Two initial guesses
are tried, the wheel-odometry motion and zero translation (both with the
rotation from the EKF/IMU yaw, which stays reliable when wheels slip), and
the result with the lower trimmed residual wins, so a wrong wheel guess
cannot pull the solution with it.
"""

import math

import numpy as np
from scipy.spatial import cKDTree


def to_points(ranges, angle_min, angle_increment, range_min, range_max, stride=1):
    ranges = np.asarray(ranges, dtype=float)[::stride]
    angles = angle_min + np.arange(ranges.size) * angle_increment * stride
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    return np.column_stack((ranges[valid] * np.cos(angles[valid]),
                            ranges[valid] * np.sin(angles[valid])))


def transform(points, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]]) + np.array([x, y])


def icp(source, target, guess, iterations=30, trim=0.8, max_pair=0.3):
    """Pose (x, y, yaw) of the source frame in the target frame, and the
    trimmed RMS residual and inlier count of the final alignment."""
    tree = cKDTree(target)
    x, y, yaw = guess
    residual, inliers = math.inf, 0
    for _ in range(iterations):
        moved = transform(source, x, y, yaw)
        distance, index = tree.query(moved)
        keep = distance < max_pair
        if keep.sum() < 20:
            return (x, y, yaw), math.inf, int(keep.sum())
        cut = np.quantile(distance[keep], trim)
        keep &= distance <= cut
        src, dst = moved[keep], target[index[keep]]
        mu_s, mu_d = src.mean(0), dst.mean(0)
        h = (src - mu_s).T @ (dst - mu_d)
        dyaw = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
        c, s = math.cos(dyaw), math.sin(dyaw)
        rot = np.array([[c, -s], [s, c]])
        shift = mu_d - rot @ mu_s
        # Compose the increment with the current estimate.
        new_xy = rot @ np.array([x, y]) + shift
        x, y, yaw = new_xy[0], new_xy[1], yaw + dyaw
        residual = float(np.sqrt(np.mean(np.sum((src - dst) ** 2, axis=1))))
        inliers = int(keep.sum())
        if abs(dyaw) < 1e-4 and np.hypot(*shift) < 1e-4:
            break
    return (float(x), float(y), float(yaw)), residual, inliers


def scan_motion(source, target, wheel_guess, yaw_guess):
    """Best ICP motion of ``source`` relative to ``target`` from two guesses."""
    best = None
    for guess in ((wheel_guess[0], wheel_guess[1], yaw_guess), (0.0, 0.0, yaw_guess)):
        pose, residual, inliers = icp(source, target, guess)
        if best is None or residual < best[1]:
            best = (pose, residual, inliers)
    return best
