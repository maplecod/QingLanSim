"""随车滚动的水平占据栅格。膨胀只发生在地图 X-Y 平面上。"""
from __future__ import annotations

import math

import cv2
import numpy as np


def _logit(probability):
    return math.log(probability / (1.0 - probability))


class LocalGrid:
    def __init__(self, resolution, width_m, height_m, inflation_radius,
                 hit_probability, miss_probability, occupied_probability, free_probability, odds_clip):
        self.resolution = float(resolution)
        self.cols = int(round(float(width_m) / self.resolution))
        self.rows = int(round(float(height_m) / self.resolution))
        if self.cols < 1 or self.rows < 1:
            raise ValueError("地图格子数无效")
        self.inflation_radius = float(inflation_radius)
        self.hit_odds = _logit(hit_probability)
        self.miss_odds = _logit(miss_probability)
        self.occupied_p = float(occupied_probability)
        self.free_p = float(free_probability)
        self.odds_clip = float(odds_clip)
        self.free_odds = _logit(self.free_p)
        self.occupied_odds = _logit(self.occupied_p)
        self.log_odds = np.zeros((self.rows, self.cols), np.float32)
        self.seen = np.zeros((self.rows, self.cols), np.bool_)
        self.origin_col = 0
        self.origin_row = 0
        self.ready = False
        self._step_limit = int(math.hypot(self.cols, self.rows) * 2) + 2

    @property
    def origin_x(self):
        return self.origin_col * self.resolution

    @property
    def origin_y(self):
        return self.origin_row * self.resolution

    def recenter(self, x, y):
        """把窗口平移到车体附近，重叠区域里的占据保留在原来的世界坐标上。"""
        if not all(map(math.isfinite, (float(x), float(y)))):
            raise ValueError("车体位置无效")
        desired_col = math.floor(float(x) / self.resolution) - self.cols // 2
        desired_row = math.floor(float(y) / self.resolution) - self.rows // 2
        if not self.ready:
            self.origin_col = desired_col
            self.origin_row = desired_row
            self.ready = True
            return
        self._shift(desired_col - self.origin_col, desired_row - self.origin_row)

    def _shift(self, dx, dy):
        if dx == 0 and dy == 0:
            return
        if abs(dx) >= self.cols or abs(dy) >= self.rows:
            self.log_odds.fill(0)
            self.seen.fill(False)
        else:
            odds = np.zeros_like(self.log_odds)
            seen = np.zeros_like(self.seen)
            src_c0, src_c1 = max(dx, 0), min(self.cols, self.cols + dx)
            src_r0, src_r1 = max(dy, 0), min(self.rows, self.rows + dy)
            width, height = src_c1 - src_c0, src_r1 - src_r0
            if width > 0 and height > 0:
                dst_c0, dst_r0 = max(-dx, 0), max(-dy, 0)
                odds[dst_r0:dst_r0 + height, dst_c0:dst_c0 + width] = self.log_odds[src_r0:src_r1, src_c0:src_c1]
                seen[dst_r0:dst_r0 + height, dst_c0:dst_c0 + width] = self.seen[src_r0:src_r1, src_c0:src_c1]
            self.log_odds = odds
            self.seen = seen
        self.origin_col += dx
        self.origin_row += dy

    def cell(self, x, y):
        col = int(math.floor(float(x) / self.resolution)) - self.origin_col
        row = int(math.floor(float(y) / self.resolution)) - self.origin_row
        if 0 <= col < self.cols and 0 <= row < self.rows:
            return row, col
        return None

    def integrate(self, origin_xy, endpoints, hits):
        """沿每条射线把经过的格子记为空闲，命中末端记为占据。同一格先空闲后命中。"""
        if not self.ready:
            raise RuntimeError("窗口还没有对准车体")
        ends = np.asarray(endpoints, dtype=np.float64)
        if ends.size == 0:
            return
        if ends.ndim != 2 or ends.shape[1] != 2:
            raise ValueError("射线端点必须是 N×2")
        occupied = np.asarray(hits, dtype=np.bool_).reshape(-1)
        if occupied.shape[0] != ends.shape[0]:
            raise ValueError("命中标记数量与端点不一致")
        origin = np.asarray(origin_xy, dtype=np.float64).reshape(2)
        if not np.isfinite(origin).all() or not np.isfinite(ends).all():
            raise ValueError("射线坐标无效")
        delta = ends - origin
        length = np.hypot(delta[:, 0], delta[:, 1])
        step = self.resolution * 0.5
        steps = np.maximum(1, np.ceil(length / step).astype(np.int32))
        steps = np.minimum(steps, self._step_limit)
        slots = np.arange(int(steps.max()), dtype=np.float64)
        free_count = np.where(occupied, np.maximum(steps - 1, 0), steps)
        valid = slots[None, :] < free_count[:, None]
        fraction = (slots[None, :] + 0.5) / steps[:, None]
        xs = origin[0] + delta[:, 0:1] * fraction
        ys = origin[1] + delta[:, 1:2] * fraction
        hit_keys = self._keys(ends[occupied, 0], ends[occupied, 1]) if np.any(occupied) else np.empty(0, np.int64)
        self._add(xs[valid], ys[valid], self.miss_odds, hit_keys)
        clear = ~occupied
        if np.any(clear):
            self._add(ends[clear, 0], ends[clear, 1], self.miss_odds, hit_keys)
        self._add_keys(hit_keys, self.hit_odds)

    def _keys(self, xs, ys):
        if len(xs) == 0:
            return np.empty(0, np.int64)
        cols = np.floor(np.asarray(xs, np.float64) / self.resolution).astype(np.int64) - self.origin_col
        rows = np.floor(np.asarray(ys, np.float64) / self.resolution).astype(np.int64) - self.origin_row
        inside = (cols >= 0) & (cols < self.cols) & (rows >= 0) & (rows < self.rows)
        return np.unique(rows[inside] * self.cols + cols[inside])

    def _add(self, xs, ys, delta, blocked):
        self._add_keys(np.setdiff1d(self._keys(xs, ys), blocked, assume_unique=True), delta)

    def _add_keys(self, keys, delta):
        if keys.size == 0:
            return
        rows, cols = np.divmod(keys, self.cols)
        self.log_odds[rows, cols] = np.clip(self.log_odds[rows, cols] + delta, -self.odds_clip, self.odds_clip)
        self.seen[rows, cols] = True

    def costs(self):
        """-1 未知，0 空闲，100 占据，1–99 是水平膨胀代价。"""
        grid = np.full((self.rows, self.cols), -1, np.int16)
        if np.any(self.seen):
            known = self.seen
            grid[known & (self.log_odds <= self.free_odds)] = 0
            grid[known & (self.log_odds >= self.occupied_odds)] = 100
            middle = known & (self.log_odds > self.free_odds) & (self.log_odds < self.occupied_odds)
            probability = 1.0 / (1.0 + np.exp(-self.log_odds[middle]))
            grid[middle] = np.clip(np.rint(probability * 100.0), 1, 99).astype(np.int16)
        if self.inflation_radius <= 0 or not np.any(grid == 100):
            return grid
        surface = np.where(grid == 100, np.uint8(0), np.uint8(255))
        distance = cv2.distanceTransform(surface, cv2.DIST_L2, 5) * self.resolution
        band = (distance > 0.0) & (distance <= self.inflation_radius + 1e-6)
        scale = 1.0 - distance / self.inflation_radius
        inflated = np.clip(np.rint(99.0 * scale), 1, 99).astype(np.int16)
        current = grid[band]
        grid[band] = np.maximum(np.where(current < 0, 0, current), inflated[band])
        return grid
