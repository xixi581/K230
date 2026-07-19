# pyright: reportMissingImports=false
# machine 和 media.* 是 K230 CanMV 固件内置模块，不是 Windows Python 包。

"""
K230 矩形边框/中心识别 + UART2 坐标发送（最初可预览版本）

基础来源：04矩形识别与常见的图像处理.py、10_串口通信.py、
          12_PID激光点回中_多次计算防误识别.py。

坐标系：图像左上角为 (0, 0)，向右为 +X，向下为 +Y。
串口帧：AA 55 01 SEQ STATUS CX_H CX_L CY_H CY_L DX_H DX_L
        DY_H DY_L QUALITY CHECKSUM，共 15 字节。
CHECKSUM = 第 3~14 字节之和取低 8 位；STATUS bit0=稳定有效。
"""

import gc
import math
import os
import time

from machine import FPIOA, UART
from media.display import Display
from media.media import MediaManager
from media.sensor import CAM_CHN_ID_0, Sensor


# --------------------------- 硬件与现场参数 ---------------------------
IMAGE_W = 640
IMAGE_H = 640
TARGET_X = IMAGE_W // 2
TARGET_Y = IMAGE_H // 2

UART_ID = UART.UART2
UART_TX_PIN = 11
UART_RX_PIN = 12
UART_BAUD = 115200

# 本项目原代码使用 ST7701；若使用 HDMI 改成 Display.LT9611。
DISPLAY_DEVICE = Display.ST7701
DISPLAY_W = 800
DISPLAY_H = 480

# find_rects 的边缘强度门限。误检多就增大，漏检多就减小。
RECT_THRESHOLD = 12000
# 640x640 图像先缩小 2 倍再检测，检测像素数降为原来的 1/4。
# 所有检测结果会映射回原始 640x640 坐标系。
DETECTION_DOWNSCALE = 2
DETECTION_RECT_THRESHOLD = max(
    1000, RECT_THRESHOLD // DETECTION_DOWNSCALE
)
INNER_RECT_THRESHOLD = max(1000, DETECTION_RECT_THRESHOLD // 2)
INNER_SEARCH_INSET_PX = 4
MAX_PAIR_CANDIDATES = 16
MIN_AREA_RATIO = 0.015
MIN_INNER_AREA_RATIO = 0.003
MAX_AREA_RATIO = 0.90
MAX_RIGHT_ANGLE_COS = 0.28
MIN_SHORT_LONG_RATIO = 0.12

# 多帧稳定判据。
FILTER_WINDOW = 7
MIN_STABLE_SAMPLES = 5
# 镜头移动时允许中心持续变化，但相对恒速轨迹的残差必须足够小。
MAX_TRACK_RESIDUAL_PX = 6
MAX_SINGLE_JUMP_PX = 45
BORDER_CONFIDENCE_MAX = 6
BORDER_CONFIDENCE_REQUIRED = 3
TARGET_ASSOCIATION_RADIUS_PX = 200
SEND_INTERVAL_MS = 80
LOST_SEND_INTERVAL_MS = 250

# 动态 ROI：找到目标后缩小搜索范围，漏检时下一帧立即全图重捕获。
TRACK_ROI_MARGIN_PX = 100
TRACK_ROI_MARGIN_RATIO = 0.50
MAX_ROI_PREDICTION_PX = 120
FULL_SEARCH_INTERVAL_MS = 1500

# 预览不会影响识别频率。降低刷新率可减少 USB 压缩、图像复制和 LCD 传输开销。
IDE_PREVIEW_EVERY_N_FRAMES = 5
LCD_PREVIEW_EVERY_N_FRAMES = 3
# 垃圾回收避开预览帧，防止 GC、IDE 压缩和 LCD 复制叠在同一帧。
GC_INTERVAL_FRAMES = 10

# 每隔一段时间输出各阶段平均耗时，便于在 K230 上定位实际瓶颈。
PERF_ENABLED = True
PERF_REPORT_INTERVAL_MS = 2000


sensor = None
uart = None


def clamp(value, low, high):
    """把数值限制在 low 到 high 之间。"""
    return low if value < low else high if value > high else value


def signed16_bytes(value):
    """把有符号数转换成两个大端字节。"""
    value = int(clamp(round(value), -32768, 32767)) & 0xFFFF
    return (value >> 8) & 0xFF, value & 0xFF


def unsigned16_bytes(value):
    """把无符号数转换成两个大端字节。"""
    value = int(clamp(round(value), 0, 65535))
    return (value >> 8) & 0xFF, value & 0xFF


def send_position(seq, valid, cx=0, cy=0, dx=0, dy=0, quality=0):
    """发送固定 15 字节数据帧。"""
    cx_h, cx_l = unsigned16_bytes(cx)
    cy_h, cy_l = unsigned16_bytes(cy)
    dx_h, dx_l = signed16_bytes(dx)
    dy_h, dy_l = signed16_bytes(dy)
    frame = [
        0xAA, 0x55, 0x01, seq & 0xFF, 0x01 if valid else 0x00,
        cx_h, cx_l, cy_h, cy_l, dx_h, dx_l, dy_h, dy_l,
        int(clamp(quality, 0, 100)), 0,
    ]
    frame[14] = sum(frame[2:14]) & 0xFF
    uart.write(bytes(frame))


def distance_sq(point1, point2):
    """计算两点距离的平方。"""
    dx = point1[0] - point2[0]
    dy = point1[1] - point2[1]
    return dx * dx + dy * dy


def polygon_area(corners):
    """使用鞋带公式计算四边形面积。"""
    total = 0
    for index in range(4):
        x1, y1 = corners[index]
        x2, y2 = corners[(index + 1) & 3]
        total += x1 * y2 - x2 * y1
    return abs(total) * 0.5


def rect_geometry(rect, coordinate_scale=1):
    """计算几何参数，并把检测坐标映射回原始图像坐标系。"""
    corners = [
        (
            point[0] * coordinate_scale,
            point[1] * coordinate_scale,
        )
        for point in rect.corners()
    ]
    center_x = sum(point[0] for point in corners) / 4
    center_y = sum(point[1] for point in corners) / 4
    lengths = []
    max_angle_cos = 0.0

    for index in range(4):
        previous = corners[(index - 1) & 3]
        current = corners[index]
        following = corners[(index + 1) & 3]
        ax = previous[0] - current[0]
        ay = previous[1] - current[1]
        bx = following[0] - current[0]
        by = following[1] - current[1]
        length_a = math.sqrt(ax * ax + ay * ay)
        length_b = math.sqrt(bx * bx + by * by)
        if length_a < 1 or length_b < 1:
            return None
        lengths.append(length_b)
        angle_cos = abs((ax * bx + ay * by) / (length_a * length_b))
        max_angle_cos = max(max_angle_cos, angle_cos)

    area = polygon_area(corners)
    short_side = min(lengths)
    long_side = max(lengths)
    bounds = (
        min(point[0] for point in corners),
        min(point[1] for point in corners),
        max(point[0] for point in corners),
        max(point[1] for point in corners),
    )
    return {
        "corners": corners,
        "bounds": bounds,
        "cx": center_x,
        "cy": center_y,
        "area": area,
        "short_long": short_side / long_side,
        "max_angle_cos": max_angle_cos,
        "magnitude": rect.magnitude(),
    }


def valid_candidate(geometry, min_area_ratio=MIN_AREA_RATIO):
    """排除太小、太大、过细或不是直角的候选区域。"""
    if geometry is None:
        return False
    image_area = IMAGE_W * IMAGE_H
    area_ratio = geometry["area"] / image_area
    return (
        min_area_ratio <= area_ratio <= MAX_AREA_RATIO
        and geometry["short_long"] >= MIN_SHORT_LONG_RATIO
        and geometry["max_angle_cos"] <= MAX_RIGHT_ANGLE_COS
    )


def nested_border_score(outer, inner):
    """检查两个候选是否是一组同心内外边框。"""
    if outer["area"] < inner["area"]:
        outer, inner = inner, outer
    ratio = inner["area"] / outer["area"]
    center_gap = math.sqrt(
        (outer["cx"] - inner["cx"]) ** 2 +
        (outer["cy"] - inner["cy"]) ** 2
    )
    scale = math.sqrt(outer["area"])
    aspect_gap = abs(outer["short_long"] - inner["short_long"])
    outer_left, outer_top, outer_right, outer_bottom = outer["bounds"]
    inner_left, inner_top, inner_right, inner_bottom = inner["bounds"]
    containment_tolerance = max(6, scale * 0.03)
    contained = (
        inner_left >= outer_left - containment_tolerance
        and inner_top >= outer_top - containment_tolerance
        and inner_right <= outer_right + containment_tolerance
        and inner_bottom <= outer_bottom + containment_tolerance
    )
    if (
        0.12 <= ratio <= 0.97
        and center_gap <= max(12, scale * 0.08)
        and aspect_gap < 0.20
        and contained
    ):
        return 1000000 + outer["magnitude"] + inner["magnitude"]
    return 0


def choose_rectangle(
    rects,
    coordinate_scale=1,
    extra_inner_rects=None,
    expected_center=None,
):
    """按几何质量和预测位置选择矩形，优先选择同心内外边框。"""
    candidates = []
    for rect in rects:
        geometry = rect_geometry(rect, coordinate_scale)
        if valid_candidate(geometry):
            candidates.append(geometry)
    if extra_inner_rects:
        for rect in extra_inner_rects:
            geometry = rect_geometry(rect, coordinate_scale)
            if valid_candidate(geometry, MIN_INNER_AREA_RATIO):
                candidates.append(geometry)
    if not candidates:
        return None, None

    if expected_center is not None:
        association_limit_sq = TARGET_ASSOCIATION_RADIUS_PX ** 2
        candidates = [
            item for item in candidates
            if distance_sq(
                (item["cx"], item["cy"]), expected_center
            ) <= association_limit_sq
        ]
        if not candidates:
            return None, None

    candidates.sort(
        key=lambda item: item["magnitude"] + item["area"] * 0.03,
        reverse=True,
    )
    if len(candidates) > MAX_PAIR_CANDIDATES:
        candidates = candidates[:MAX_PAIR_CANDIDATES]

    selected = candidates[0]
    border_pair = None
    best_pair_score = 0
    for first_index in range(len(candidates)):
        for second_index in range(first_index + 1, len(candidates)):
            score = nested_border_score(
                candidates[first_index], candidates[second_index]
            )
            if score > best_pair_score:
                best_pair_score = score
                border_pair = (
                    candidates[first_index], candidates[second_index]
                )

    if border_pair:
        first, second = border_pair
        selected = first if first["area"] >= second["area"] else second
        selected = dict(selected)
        selected["cx"] = (first["cx"] + second["cx"]) / 2
        selected["cy"] = (first["cy"] + second["cy"]) / 2
    return selected, border_pair


def draw_geometry(img, geometry, color, thickness=3):
    """在原图上绘制候选矩形的四条边。"""
    corners = geometry["corners"]
    for index in range(4):
        x1, y1 = corners[index]
        x2, y2 = corners[(index + 1) & 3]
        img.draw_line(
            x1, y1, x2, y2,
            color=color,
            thickness=thickness,
        )


def make_detection_roi(geometry, velocity_x, velocity_y, image_w, image_h):
    """根据上一帧边框和运动速度生成低分辨率检测 ROI。"""
    corners = geometry["corners"]
    left = min(point[0] for point in corners)
    right = max(point[0] for point in corners)
    top = min(point[1] for point in corners)
    bottom = max(point[1] for point in corners)
    target_size = max(right - left, bottom - top)
    margin = max(
        TRACK_ROI_MARGIN_PX,
        int(target_size * TRACK_ROI_MARGIN_RATIO),
    )
    predicted_x = clamp(
        velocity_x, -MAX_ROI_PREDICTION_PX, MAX_ROI_PREDICTION_PX
    )
    predicted_y = clamp(
        velocity_y, -MAX_ROI_PREDICTION_PX, MAX_ROI_PREDICTION_PX
    )

    full_left = max(0, int(left + predicted_x - margin))
    full_top = max(0, int(top + predicted_y - margin))
    full_right = min(IMAGE_W, int(right + predicted_x + margin + 1))
    full_bottom = min(IMAGE_H, int(bottom + predicted_y + margin + 1))
    scale = DETECTION_DOWNSCALE
    roi_x = full_left // scale
    roi_y = full_top // scale
    roi_right = min(image_w, (full_right + scale - 1) // scale)
    roi_bottom = min(image_h, (full_bottom + scale - 1) // scale)
    return (
        roi_x,
        roi_y,
        max(1, roi_right - roi_x),
        max(1, roi_bottom - roi_y),
    )


def make_inner_search_roi(outer, image_w, image_h):
    """在强外框内部生成低阈值内框补充搜索区域。"""
    left, top, right, bottom = outer["bounds"]
    scale = DETECTION_DOWNSCALE
    inset = max(1, INNER_SEARCH_INSET_PX // scale)
    roi_x = max(0, int(left // scale) + inset)
    roi_y = max(0, int(top // scale) + inset)
    roi_right = min(image_w, int((right + scale - 1) // scale) - inset)
    roi_bottom = min(image_h, int((bottom + scale - 1) // scale) - inset)
    if roi_right - roi_x < 8 or roi_bottom - roi_y < 8:
        return None
    return roi_x, roi_y, roi_right - roi_x, roi_bottom - roi_y


def outer_and_inner(border_pair):
    """按面积返回内外框，避免依赖 find_rects 的返回顺序。"""
    first, second = border_pair
    if first["area"] >= second["area"]:
        return first, second
    return second, first


def project_held_inner(border_pair, current_outer):
    """把最近确认的内框按当前外框的平移和缩放短时投影。"""
    previous_outer, previous_inner = outer_and_inner(border_pair)
    if previous_outer["area"] <= 0:
        return None
    scale = math.sqrt(current_outer["area"] / previous_outer["area"])
    corners = [
        (
            current_outer["cx"]
            + (point[0] - previous_outer["cx"]) * scale,
            current_outer["cy"]
            + (point[1] - previous_outer["cy"]) * scale,
        )
        for point in previous_inner["corners"]
    ]
    return {
        "corners": corners,
        "bounds": (
            min(point[0] for point in corners),
            min(point[1] for point in corners),
            max(point[0] for point in corners),
            max(point[1] for point in corners),
        ),
        "cx": current_outer["cx"],
        "cy": current_outer["cy"],
        "area": previous_inner["area"] * scale * scale,
        "short_long": previous_inner["short_long"],
        "max_angle_cos": previous_inner["max_angle_cos"],
        "magnitude": previous_inner["magnitude"],
    }


def update_history(history, center_x, center_y):
    """用恒速轨迹拟合过滤抖动，并允许镜头平滑移动。"""
    if len(history) >= 2:
        previous_x, previous_y = history[-2]
        last_x, last_y = history[-1]
        predicted_x = last_x + (last_x - previous_x)
        predicted_y = last_y + (last_y - previous_y)
        if distance_sq(
            (center_x, center_y), (predicted_x, predicted_y)
        ) > MAX_SINGLE_JUMP_PX ** 2:
            history[:] = []
    history.append((center_x, center_y))
    if len(history) > FILTER_WINDOW:
        history.pop(0)

    if len(history) < MIN_STABLE_SAMPLES:
        return False, center_x, center_y, 0
    count = len(history)
    mean_t = (count - 1) * 0.5
    mean_x = sum(point[0] for point in history) / count
    mean_y = sum(point[1] for point in history) / count
    denominator = sum(
        (index - mean_t) ** 2 for index in range(count)
    )
    slope_x = sum(
        (index - mean_t) * (point[0] - mean_x)
        for index, point in enumerate(history)
    ) / denominator
    slope_y = sum(
        (index - mean_t) * (point[1] - mean_y)
        for index, point in enumerate(history)
    ) / denominator
    filtered_x = mean_x + slope_x * (count - 1 - mean_t)
    filtered_y = mean_y + slope_y * (count - 1 - mean_t)

    max_residual = 0.0
    for index, point in enumerate(history):
        fitted_x = mean_x + slope_x * (index - mean_t)
        fitted_y = mean_y + slope_y * (index - mean_t)
        max_residual = max(
            max_residual,
            abs(point[0] - fitted_x),
            abs(point[1] - fitted_y),
        )
    stable = max_residual <= MAX_TRACK_RESIDUAL_PX
    quality = int(
        clamp(100 - max_residual * 10, 0, 100)
    ) if stable else 0
    return stable, filtered_x, filtered_y, quality


try:
    print("K230 rectangle tracker starting")

    # UART2：IO11 为 TX，IO12 为 RX。
    fpioa = FPIOA()
    fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
    fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
    uart = UART(UART_ID, baudrate=UART_BAUD)

    # 恢复最初使用的 640x640 摄像头配置。
    sensor = Sensor(width=IMAGE_W, height=IMAGE_H)
    sensor.reset()
    sensor.set_framesize(width=IMAGE_W, height=IMAGE_H)
    sensor.set_pixformat(Sensor.RGB565)

    # 最初可预览版本的显示初始化方式。
    Display.init(
        DISPLAY_DEVICE,
        width=DISPLAY_W,
        height=DISPLAY_H,
        to_ide=True,
    )
    MediaManager.init()
    sensor.run()
    clock = time.clock()

    history = []
    sequence = 0
    last_send_ms = time.ticks_ms()
    last_lost_send_ms = last_send_ms
    frame_index = 0
    perf_last_report_ms = last_send_ms
    perf_frame_count = 0
    # capture、preprocess、detect/select、logic/draw、preview、total
    perf_totals_us = [0, 0, 0, 0, 0, 0]
    last_gc_frame = 0
    tracking_geometry = None
    tracking_velocity_x = 0.0
    tracking_velocity_y = 0.0
    last_full_search_ms = time.ticks_ms()
    border_confidence = 0
    confirmed_border_pair = None

    while True:
        clock.tick()
        os.exitpoint()
        frame_start_us = time.ticks_us()
        frame_index += 1
        send_ide_preview = frame_index % IDE_PREVIEW_EVERY_N_FRAMES == 0
        show_lcd_preview = frame_index % LCD_PREVIEW_EVERY_N_FRAMES == 0
        draw_preview = send_ide_preview or show_lcd_preview

        img = sensor.snapshot(chn=CAM_CHN_ID_0)
        capture_done_us = time.ticks_us()

        # 不在灰度堆图上原地 midpoint_pool：部分 K230 固件中，这种组合
        # 会影响摄像头帧缓冲，主循环仍运行但 IDE/LCD 预览变成黑色。
        # midpoint_pooled 返回独立的低分辨率图，原始 img 始终只用于预览。
        gray = img.midpoint_pooled(
            DETECTION_DOWNSCALE, DETECTION_DOWNSCALE
        )
        gray = gray.to_grayscale(copy=False)
        # find_rects 本身基于边缘；取消全图高斯可减少预处理耗时，
        # 同时避免粗边框的内外边缘在 320x320 检测图上进一步融合。
        preprocess_done_us = time.ticks_us()
        # 矩形周长随缩小比例下降，检测强度门限也按比例缩放。
        search_ms = time.ticks_ms()
        full_search = (
            tracking_geometry is None
            or time.ticks_diff(
                search_ms, last_full_search_ms
            ) >= FULL_SEARCH_INTERVAL_MS
        )
        detection_roi = None
        if full_search:
            rects = gray.find_rects(threshold=DETECTION_RECT_THRESHOLD)
            last_full_search_ms = search_ms
        else:
            detection_roi = make_detection_roi(
                tracking_geometry,
                tracking_velocity_x,
                tracking_velocity_y,
                gray.width(),
                gray.height(),
            )
            rects = gray.find_rects(
                roi=detection_roi,
                threshold=DETECTION_RECT_THRESHOLD,
            )
        expected_center = None
        if tracking_geometry is not None:
            expected_center = (
                tracking_geometry["cx"] + clamp(
                    tracking_velocity_x,
                    -MAX_ROI_PREDICTION_PX,
                    MAX_ROI_PREDICTION_PX,
                ),
                tracking_geometry["cy"] + clamp(
                    tracking_velocity_y,
                    -MAX_ROI_PREDICTION_PX,
                    MAX_ROI_PREDICTION_PX,
                ),
            )
        primary_selected, border_pair = choose_rectangle(
            rects,
            DETECTION_DOWNSCALE,
            expected_center=expected_center,
        )
        selected = primary_selected
        inner_search_roi = None
        inner_rects = None
        if selected is not None and border_pair is None:
            inner_search_roi = make_inner_search_roi(
                selected, gray.width(), gray.height()
            )
            if inner_search_roi is not None:
                inner_rects = gray.find_rects(
                    roi=inner_search_roi,
                    threshold=INNER_RECT_THRESHOLD,
                )
                pair_selected, pair = choose_rectangle(
                    rects,
                    DETECTION_DOWNSCALE,
                    inner_rects,
                    expected_center,
                )
                if pair is not None:
                    selected = pair_selected
                    border_pair = pair
        # 几何结果已经复制了角点和强度，不再依赖检测图，尽早释放缓冲。
        if inner_rects is not None:
            del inner_rects
        del rects
        del gray
        detect_done_us = time.ticks_us()

        stable = False
        if selected:
            if tracking_geometry is not None:
                delta_x = selected["cx"] - tracking_geometry["cx"]
                delta_y = selected["cy"] - tracking_geometry["cy"]
                tracking_velocity_x = (
                    tracking_velocity_x * 0.45 + delta_x * 0.55
                )
                tracking_velocity_y = (
                    tracking_velocity_y * 0.45 + delta_y * 0.55
                )
            else:
                tracking_velocity_x = 0.0
                tracking_velocity_y = 0.0
            tracking_geometry = selected

            motion_stable, center_x, center_y, motion_quality = update_history(
                history, selected["cx"], selected["cy"]
            )
            held_inner = None
            if border_pair is not None:
                border_confidence = min(
                    BORDER_CONFIDENCE_MAX, border_confidence + 2
                )
                confirmed_border_pair = border_pair
                border_state = "PAIR"
            else:
                border_confidence = max(0, border_confidence - 1)
                if confirmed_border_pair is not None and border_confidence > 0:
                    held_inner = project_held_inner(
                        confirmed_border_pair, selected
                    )
                    border_state = "HOLD"
                else:
                    confirmed_border_pair = None
                    border_state = "OUTER"
            border_confirmed = (
                border_confidence >= BORDER_CONFIDENCE_REQUIRED
            )
            stable = motion_stable and border_confirmed
            quality = min(
                motion_quality,
                40 + border_confidence * 10,
            ) if stable else 0
            if draw_preview:
                if border_pair:
                    draw_geometry(img, border_pair[0], (255, 255, 0), 2)
                    draw_geometry(img, border_pair[1], (255, 255, 0), 2)
                elif held_inner is not None:
                    draw_geometry(img, selected, (255, 255, 0), 2)
                    draw_geometry(img, held_inner, (80, 200, 255), 2)
                else:
                    draw_geometry(img, selected, (255, 255, 0), 2)

                color = (0, 255, 0) if stable else (255, 165, 0)
                img.draw_cross(
                    int(center_x), int(center_y),
                    color=color, size=18, thickness=3,
                )
                img.draw_string_advanced(
                    8, 8, 24,
                    "center=({}, {}) {} {} C{}".format(
                        int(center_x), int(center_y),
                        "STABLE" if stable else "WAIT",
                        border_state,
                        border_confidence,
                    ),
                    color=color,
                )

            if (
                stable
                and time.ticks_diff(
                    time.ticks_ms(), last_send_ms
                ) >= SEND_INTERVAL_MS
            ):
                dx = center_x - TARGET_X
                dy = center_y - TARGET_Y
                send_position(
                    sequence, True,
                    center_x, center_y, dx, dy, quality,
                )
                sequence = (sequence + 1) & 0xFF
                last_send_ms = time.ticks_ms()
        else:
            history[:] = []
            tracking_geometry = None
            tracking_velocity_x = 0.0
            tracking_velocity_y = 0.0
            border_confidence = 0
            confirmed_border_pair = None
            if draw_preview:
                img.draw_string_advanced(
                    8, 8, 24, "RECT LOST", color=(255, 0, 0)
                )

        # 未稳定时发送无效帧，让接收端停止旧动作。
        if (
            not stable
            and time.ticks_diff(
                time.ticks_ms(), last_lost_send_ms
            ) >= LOST_SEND_INTERVAL_MS
        ):
            send_position(sequence, False)
            sequence = (sequence + 1) & 0xFF
            last_lost_send_ms = time.ticks_ms()

        if draw_preview:
            if inner_search_roi is not None:
                inner_x, inner_y, inner_w, inner_h = inner_search_roi
                img.draw_rectangle(
                    inner_x * DETECTION_DOWNSCALE,
                    inner_y * DETECTION_DOWNSCALE,
                    inner_w * DETECTION_DOWNSCALE,
                    inner_h * DETECTION_DOWNSCALE,
                    color=(255, 80, 200),
                    thickness=1,
                )
            if detection_roi is not None:
                roi_x, roi_y, roi_w, roi_h = detection_roi
                img.draw_rectangle(
                    roi_x * DETECTION_DOWNSCALE,
                    roi_y * DETECTION_DOWNSCALE,
                    roi_w * DETECTION_DOWNSCALE,
                    roi_h * DETECTION_DOWNSCALE,
                    color=(80, 160, 255),
                    thickness=2,
                )
            img.draw_cross(
                TARGET_X, TARGET_Y,
                color=(255, 0, 255), size=12, thickness=2,
            )
            img.draw_string_advanced(
                8, IMAGE_H - 30, 20,
                "fps:{:.1f}".format(clock.fps()),
                color=(0, 255, 255),
            )

        logic_done_us = time.ticks_us()

        # 识别每帧运行，IDE 和 LCD 仅按设定频率刷新并保持上一幅画面。
        if (
            not draw_preview
            and frame_index - last_gc_frame >= GC_INTERVAL_FRAMES
        ):
            # 定期回收检测图，但不与 IDE/LCD 的重负载预览叠加。
            gc.collect()
            last_gc_frame = frame_index
        if send_ide_preview:
            img.compressed_for_ide()
        if show_lcd_preview:
            preview = img.to_rgb565(copy=True)
            preview.midpoint_pool(2, 2)
            Display.show_image(
                preview,
                x=(DISPLAY_W - preview.width()) // 2,
                y=(DISPLAY_H - preview.height()) // 2,
            )

        preview_done_us = time.ticks_us()

        if PERF_ENABLED:
            perf_totals_us[0] += time.ticks_diff(
                capture_done_us, frame_start_us
            )
            perf_totals_us[1] += time.ticks_diff(
                preprocess_done_us, capture_done_us
            )
            perf_totals_us[2] += time.ticks_diff(
                detect_done_us, preprocess_done_us
            )
            perf_totals_us[3] += time.ticks_diff(
                logic_done_us, detect_done_us
            )
            perf_totals_us[4] += time.ticks_diff(
                preview_done_us, logic_done_us
            )
            perf_totals_us[5] += time.ticks_diff(
                preview_done_us, frame_start_us
            )
            perf_frame_count += 1
            now_ms = time.ticks_ms()
            if time.ticks_diff(
                now_ms, perf_last_report_ms
            ) >= PERF_REPORT_INTERVAL_MS:
                averages = [
                    value // perf_frame_count for value in perf_totals_us
                ]
                print(
                    "perf us capture={} preprocess={} detect={} logic={} "
                    "preview={} total={} fps={:.1f}".format(
                        averages[0], averages[1], averages[2],
                        averages[3], averages[4], averages[5],
                        clock.fps(),
                    )
                )
                perf_totals_us[:] = [0, 0, 0, 0, 0, 0]
                perf_frame_count = 0
                perf_last_report_ms = now_ms

except KeyboardInterrupt as error:
    print("user stopped:", error)
except BaseException as error:
    print("tracker error:", error)
finally:
    if uart:
        try:
            send_position(0, False)
            uart.deinit()
        except Exception:
            pass
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
