"""Metric pinhole/IPM geometry and short ordered-polyline operations."""

import math
import cv2
import numpy as np


def arc_length(points):
    p = np.asarray(points, float).reshape(-1, 2)
    return (
        np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))] if len(p) else np.empty(0)
    )


def resample(points, step=10.0):
    p = np.asarray(points, float).reshape(-1, 2)
    if len(p) < 2:
        return p
    s = arc_length(p)
    keep = np.r_[True, np.diff(s) > 1e-5]
    p, s = p[keep], s[keep]
    if len(p) < 2:
        return p
    q = np.r_[np.arange(0.0, s[-1], step), s[-1]]
    return np.c_[np.interp(q, s, p[:, 0]), np.interp(q, s, p[:, 1])]


def smooth(points):
    p = np.asarray(points, float).copy()
    if len(p) >= 3:
        p[1:-1] = (p[:-2] + 2 * p[1:-1] + p[2:]) / 4
    return p


def tangent(points, span=3):
    p = np.asarray(points, float)
    indices = np.arange(len(p))
    d = p[np.minimum(indices + span, len(p) - 1)] - p[np.maximum(0, indices - span)]
    return d / np.maximum(1e-6, np.linalg.norm(d, axis=1))[:, None]


class Projection:
    def __init__(self, config):
        cam, size, grid = config["camera"], config["image"], config["ground"]
        self.w, self.h = size["width"], size["height"]
        scale_x, scale_y = self.w / cam["calibration_width"], self.h / cam["calibration_height"]
        focal = cam["calibration_width"] / 2 / math.tan(math.radians(cam["horizontal_fov_deg"] / 2))
        fx = (cam["fx"] if cam["fx"] is not None else focal) * scale_x
        fy = (cam["fy"] if cam["fy"] is not None else focal) * scale_y
        cx = (cam["cx"] if cam["cx"] is not None else (cam["calibration_width"] - 1) / 2) * scale_x
        cy = (cam["cy"] if cam["cy"] is not None else (cam["calibration_height"] - 1) / 2) * scale_y
        a, height = math.radians(cam["pitch_deg"]), cam["height_mm"]
        s, c = math.sin(a), math.cos(a)
        self.forward_matrix = np.array(
            [
                [fx, cx * c, cx * height * s],
                [0, -fy * s + cy * c, fy * height * c + cy * height * s],
                [0, c, height * s],
            ],
            float,
        )
        self.inverse_matrix = np.linalg.inv(self.forward_matrix)
        self.approximate = any(cam[k] is None for k in ("fx", "fy", "cx", "cy"))
        xx, yy = np.meshgrid(np.arange(self.w), np.arange(self.h))
        self.lookup = self.to_ground(np.stack((xx, yy), axis=-1).reshape(-1, 2)).reshape(
            self.h, self.w, 2
        )
        self.grid = grid["grid_mm"]
        self.xs = np.arange(
            -grid["half_width_mm"], grid["half_width_mm"] + self.grid / 2, self.grid
        )
        self.ys = np.arange(0.0, grid["forward_mm"] + self.grid / 2, self.grid)
        x, y = np.meshgrid(self.xs, self.ys)
        uv = self.to_image(np.c_[x.ravel(), y.ravel()]).reshape(*x.shape, 2)
        self.mx, self.my = uv[..., 0].astype(np.float32), uv[..., 1].astype(np.float32)
        self.known_grid = (
            (self.mx >= 1) & (self.mx < self.w - 1) & (self.my >= 2) & (self.my < self.h - 2)
        )

    @staticmethod
    def apply(points, matrix):
        p = np.asarray(points, float).reshape(-1, 2)
        if not len(p):
            return p
        q = np.c_[p, np.ones(len(p))] @ matrix.T
        return q[:, :2] / np.where(np.abs(q[:, 2:]) > 1e-9, q[:, 2:], np.nan)

    def to_ground(self, points):
        return self.apply(points, self.inverse_matrix)

    def to_image(self, points):
        return self.apply(points, self.forward_matrix)

    def birdseye(self, black):
        observed = cv2.remap(
            black,
            self.mx,
            self.my,
            cv2.INTER_NEAREST,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=255,
        )
        image = np.full((*observed.shape, 3), 75, np.uint8)
        image[self.known_grid & (observed == 0)] = 235
        image[self.known_grid & (observed > 0)] = 0
        return image
