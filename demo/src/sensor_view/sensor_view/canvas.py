"""把一帧图像和各传感器自己的俯视图拼成一幅 BGR 画面。"""
from __future__ import annotations

import math

import cv2
import numpy as np


BG = (32, 36, 40)
POINT = (40, 210, 230)
STALE = (40, 40, 220)


def colorize(values):
    """按 5% 到 95% 分位把标量画成蓝到红。非有限值用固定点色。"""
    data = np.asarray(values, dtype=np.float32).reshape(-1)
    colors = np.empty((data.shape[0], 3), np.uint8)
    colors[:] = POINT
    finite = np.isfinite(data)
    if not finite.any():
        return colors
    low, high = np.percentile(data[finite], (5, 95))
    span = high - low
    if span < 1e-6:
        span = np.float32(1)
    tone = np.zeros(data.shape, np.float32)
    tone[finite] = np.clip((data[finite] - low) / span, 0, 1)
    colors[:, 0] = (255 * (1 - tone)).astype(np.uint8)
    colors[:, 1] = 48
    colors[:, 2] = (255 * tone).astype(np.uint8)
    return colors


def banner(image, text, stale):
    frame = image.copy()
    cv2.rectangle(frame, (0, 0), (frame.shape[1], 28), (18, 20, 26), -1)
    cv2.putText(frame, text[:96], (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (232, 236, 236), 1, cv2.LINE_AA)
    if stale:
        cv2.rectangle(frame, (0, 0), (frame.shape[1] - 1, frame.shape[0] - 1), STALE, 2)
    return frame


def blank(width, height, text, stale=False):
    image = np.full((height, width, 3), BG, np.uint8)
    return banner(image, text, stale)


def fit(image, width, height):
    """保持比例放进指定尺寸，多出来的边用背景色填充。"""
    if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise ValueError("显示图像必须是 uint8 BGR")
    src_h, src_w = image.shape[:2]
    if src_h <= 0 or src_w <= 0 or width <= 0 or height <= 0:
        raise ValueError("显示尺寸无效")
    scale = min(width / src_w, height / src_h)
    resized = cv2.resize(image, (max(1, int(src_w * scale)), max(1, int(src_h * scale))), interpolation=cv2.INTER_AREA)
    canvas = np.full((height, width, 3), BG, np.uint8)
    x0 = (width - resized.shape[1]) // 2
    y0 = (height - resized.shape[0]) // 2
    canvas[y0:y0 + resized.shape[0], x0:x0 + resized.shape[1]] = resized
    return canvas


def draw_bev(points, values, text, range_m, size=360, stale=False):
    """俯视图：+x 向前为上，+y 向左为左。points 为 None 表示还没有收到数据。"""
    if not math.isfinite(range_m) or range_m <= 0 or size < 64:
        raise ValueError("俯视图尺寸无效")
    image = np.full((size, size, 3), BG, np.uint8)
    center = size // 2
    scale = (center - 36) / range_m
    for fraction in (0.25, 0.5, 0.75, 1.0):
        cv2.circle(image, (center, center), int(fraction * range_m * scale), (58, 66, 72), 1, cv2.LINE_AA)
    cv2.line(image, (center, 36), (center, size - 20), (72, 80, 86), 1, cv2.LINE_AA)
    cv2.line(image, (20, center), (size - 20, center), (72, 80, 86), 1, cv2.LINE_AA)
    cv2.putText(image, "+X", (center + 6, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (170, 180, 180), 1, cv2.LINE_AA)
    if points is not None and len(points):
        xy = np.asarray(points, dtype=np.float64)
        if xy.ndim != 2 or xy.shape[1] != 2:
            raise ValueError("俯视点必须是 N×2")
        if values is not None and len(values) != len(xy):
            raise ValueError("颜色标量数量与点数不一致")
        cols = center - xy[:, 1] * scale
        rows = center - xy[:, 0] * scale
        finite = np.isfinite(cols) & np.isfinite(rows)
        cols = np.rint(cols[finite]).astype(np.int32)
        rows = np.rint(rows[finite]).astype(np.int32)
        inside = (cols >= 2) & (cols < size - 2) & (rows >= 2) & (rows < size - 2)
        cols, rows = cols[inside], rows[inside]
        if values is None:
            colors = None
        else:
            scalars = np.asarray(values, dtype=np.float32).reshape(-1)
            colors = colorize(scalars)[finite][inside]
        if cols.size:
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if colors is None:
                        image[rows + dy, cols + dx] = POINT
                    else:
                        image[rows + dy, cols + dx] = colors
    cv2.drawMarker(image, (center, center), (210, 210, 210), cv2.MARKER_CROSS, 14, 1, cv2.LINE_AA)
    return banner(image, text, stale)


def compose(image, views, image_width=960, image_height=540, view_size=360):
    """左侧是相机，右侧按两列排各个测距俯视图。没有的一侧不占位置。"""
    panels = []
    if image is not None:
        panels.append(image if image.shape[:2] == (image_height, image_width) else fit(image, image_width, image_height))
    if views:
        columns = 1 if len(views) == 1 else 2
        rows = int(math.ceil(len(views) / columns))
        grid = np.full((rows * view_size, columns * view_size, 3), BG, np.uint8)
        for index, view in enumerate(views):
            panel = view if view.shape[0] == view.shape[1] == view_size else cv2.resize(view, (view_size, view_size))
            row, col = divmod(index, columns)
            grid[row * view_size:(row + 1) * view_size, col * view_size:(col + 1) * view_size] = panel
        panels.append(grid)
    if not panels:
        return blank(640, 240, "NO SENSOR")
    height = max(panel.shape[0] for panel in panels)
    aligned = []
    for panel in panels:
        if panel.shape[0] == height:
            aligned.append(panel)
            continue
        pad = np.full((height - panel.shape[0], panel.shape[1], 3), BG, np.uint8)
        aligned.append(np.vstack((panel, pad)))
    return np.hstack(aligned)
