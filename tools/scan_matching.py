"""Shared planar scan-to-scan estimator."""

from dataclasses import dataclass

import numpy as np


def rotation(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def scan_points(scan):
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + scan.angle_increment * np.arange(ranges.size)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    return np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))[valid]


def match(previous, current, guess):
    """Estimate the transform from the current scan into the previous scan."""
    tangents = previous[2:] - previous[:-2]
    length = np.linalg.norm(tangents, axis=1)
    left = np.linalg.norm(previous[1:-1] - previous[:-2], axis=1)
    right = np.linalg.norm(previous[2:] - previous[1:-1], axis=1)
    usable = (length > 1e-4) & (left < 0.25) & (right < 0.25)
    reference = previous[1:-1][usable]
    normals = (tangents[usable] / length[usable, None])[:, ::-1].copy()
    normals[:, 0] *= -1

    estimate = guess.copy()
    if len(reference) < 30 or len(current) < 30:
        return None, 0, float("nan")

    reference_squared = np.sum(reference**2, axis=1)
    for _ in range(12):
        rotated = current @ rotation(estimate[2]).T
        points = rotated + estimate[:2]
        distances = (
            np.sum(points**2, axis=1)[:, None]
            + reference_squared
            - 2 * points @ reference.T
        )
        nearest = np.argmin(distances, axis=1)
        accepted = distances[np.arange(len(points)), nearest] < 0.25**2
        targets = reference[nearest[accepted]]
        normal = normals[nearest[accepted]]
        residual = np.sum((points[accepted] - targets) * normal, axis=1)
        if len(residual) < 30:
            return None, len(residual), float("nan")

        angle_derivative = rotated[accepted][:, ::-1].copy()
        angle_derivative[:, 0] *= -1
        jacobian = np.column_stack((normal, np.sum(angle_derivative * normal, axis=1)))
        weights = np.sqrt(1 / np.maximum(1, np.abs(residual) / 0.04))
        step, _, rank, singular = np.linalg.lstsq(
            jacobian * weights[:, None], -residual * weights, rcond=None
        )
        if rank < 3 or singular[-1] < singular[0] / 100:
            return None, len(residual), float("nan")
        estimate += step
        if np.linalg.norm(step) < 1e-4:
            break
    return estimate, len(residual), float(np.median(np.abs(residual)))


@dataclass
class Estimate:
    status: str
    matches: int = 0
    residual: float = float("nan")
    step: np.ndarray | None = None
    elapsed: float = 0.0


class ScanOdometry:
    def __init__(self, max_gap=0.75):
        self.pose = np.zeros(3)
        self.guess = np.zeros(3)
        self.previous = None
        self.previous_stamp = None
        self.last_stamp = None
        self.max_gap = max_gap
        self.lost = False

    def update(self, scan, stamp):
        if self.lost:
            return Estimate("lost")
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return Estimate("out_of_order")
        self.last_stamp = stamp
        points = scan_points(scan)
        if self.previous is None:
            if len(points) < 30:
                return Estimate("waiting")
            self.previous, self.previous_stamp = points, stamp
            return Estimate("initial")

        elapsed = (stamp - self.previous_stamp) / 1e9
        if elapsed > self.max_gap:
            self.lost = True
            return Estimate("lost")

        step, matches, residual = match(self.previous, points, self.guess)
        if step is None or np.linalg.norm(step[:2]) > 2 * elapsed or abs(step[2]) > 3 * elapsed:
            self.guess = np.zeros(3)
            return Estimate("rejected", matches, residual)

        self.pose[:2] += rotation(self.pose[2]) @ step[:2]
        self.pose[2] += step[2]
        self.guess = step
        self.previous, self.previous_stamp = points, stamp
        return Estimate("matched", matches, residual, step, elapsed)
