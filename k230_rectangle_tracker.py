# pyright: reportMissingImports=false
# machine、media.* 是 K230 固件内置模块，Windows 上的 Pylance 找不到它们属于正常现象。

"""
K230 黑白矩形边框快速识别程序
================================

功能：
1. 识别白底黑框或黑底白框矩形；
2. 在画面上绘制矩形边框和中心十字；
3. 只在识别稳定时，通过 UART2 发送矩形中心坐标；
4. 串口数据为可直接阅读的 ASCII 文本，例如：X=318,Y=241\r\n

为什么这个版本更快：
- 摄像头画面保持 640x480，预览仍然清晰；
- 检测图缩小为 320x240，计算量约为原来的 1/4；
- 黑白边框对比度高，不再执行耗时的高斯滤波和二值化；
- 每两帧刷新一次 VS Code Preview/LCD，识别循环不会被显示操作拖慢；
- 只需连续 3 帧稳定即可输出坐标。

坐标系：左上角 (0, 0)，向右 X 增大，向下 Y 增大。
640x480 画面的中心为 (320, 240)。
"""

import math
import os
import time

from machine import FPIOA, UART
from media.display import Display
from media.media import MediaManager
from media.sensor import CAM_CHN_ID_0, Sensor


# =====================================================================
# 1. 用户可以调整的参数
# =====================================================================

# 摄像头和预览分辨率。640x480 比原来的 640x640 处理更快，也正好铺满常用屏幕高度。
IMAGE_W = 640
IMAGE_H = 480

# 检测图缩小倍数：2 表示用 320x240 做识别，最终坐标仍换算回 640x480。
PROCESS_DIV = 2
PROCESS_W = IMAGE_W // PROCESS_DIV
PROCESS_H = IMAGE_H // PROCESS_DIV

# 矩形边缘强度门限。
# 黑白边框推荐从 7000 开始；误识别多就增大，漏识别就减小。
RECT_THRESHOLD = 7000

# 合理矩形占画面的面积范围，用于排除小噪声和画面外框。
MIN_AREA_RATIO = 0.012
MAX_AREA_RATIO = 0.88

# 越接近 0 越要求四个角必须是直角；0.30 对轻微透视变形仍有容忍度。
MAX_RIGHT_ANGLE_COS = 0.30

# 短边/长边的最小值，排除很细的线段，同时允许普通长方形。
MIN_SHORT_LONG_RATIO = 0.12

# 多帧稳定参数：最近 5 次最多保留 5 个中心，至少 3 次接近才发送。
FILTER_WINDOW = 5
MIN_STABLE_SAMPLES = 3
MAX_CENTER_SPREAD_PX = 6
MAX_SINGLE_JUMP_PX = 60

# 串口发送间隔。50ms 即最高约 20 次/秒，足够步进电机闭环使用。
SEND_INTERVAL_MS = 50

# 每隔几帧刷新一次预览。数值越大识别 FPS 越高，但预览看起来越不连续。
DISPLAY_EVERY_N_FRAMES = 2

# UART2 引脚沿用项目原有代码：IO11=TX，IO12=RX。
UART_TX_PIN = 11
UART_RX_PIN = 12
UART_BAUD = 115200

# 本项目原代码使用 ST7701 LCD；如果使用 HDMI，改为 Display.LT9611。
DISPLAY_DEVICE = Display.ST7701
DISPLAY_W = 800
DISPLAY_H = 480


sensor = None
uart = None


# =====================================================================
# 2. 基础数学函数
# =====================================================================

def median(values):
    """求中位数。中位数比平均值更不容易被某一帧误识别拉偏。"""
    data = sorted(values)
    count = len(data)
    middle = count // 2
    if count & 1:
        return data[middle]
    return (data[middle - 1] + data[middle]) / 2


def polygon_area(corners):
    """使用鞋带公式计算四边形面积。"""
    total = 0
    for index in range(4):
        x1, y1 = corners[index]
        x2, y2 = corners[(index + 1) & 3]
        total += x1 * y2 - x2 * y1
    return abs(total) * 0.5


def distance_sq(point1, point2):
    """返回两点距离的平方，避免没有必要的开平方运算。"""
    dx = point1[0] - point2[0]
    dy = point1[1] - point2[1]
    return dx * dx + dy * dy


# =====================================================================
# 3. 矩形几何筛选
# =====================================================================

def get_rect_geometry(rect):
    """
    读取 find_rects 返回的四个角，并计算中心、面积、长宽比和直角误差。
    这里的坐标属于 320x240 检测图，绘制和发送前会放大两倍。
    """
    corners = rect.corners()
    center_x = sum(point[0] for point in corners) / 4
    center_y = sum(point[1] for point in corners) / 4
    side_lengths = []
    max_angle_cos = 0.0

    for index in range(4):
        previous = corners[(index - 1) & 3]
        current = corners[index]
        following = corners[(index + 1) & 3]

        # 从当前角点出发的两条边向量。
        ax = previous[0] - current[0]
        ay = previous[1] - current[1]
        bx = following[0] - current[0]
        by = following[1] - current[1]

        length_a = math.sqrt(ax * ax + ay * ay)
        length_b = math.sqrt(bx * bx + by * by)
        if length_a < 2 or length_b < 2:
            return None

        side_lengths.append(length_b)

        # 两条边垂直时点积为 0，因此余弦绝对值越小越接近直角。
        angle_cos = abs((ax * bx + ay * by) / (length_a * length_b))
        if angle_cos > max_angle_cos:
            max_angle_cos = angle_cos

    area = polygon_area(corners)
    return {
        "corners": corners,
        "cx": center_x,
        "cy": center_y,
        "area": area,
        "short_long_ratio": min(side_lengths) / max(side_lengths),
        "max_angle_cos": max_angle_cos,
        "magnitude": rect.magnitude(),
    }


def is_valid_rectangle(geometry):
    """判断候选区域在面积、形状和直角三个方面是否像真正的矩形。"""
    if geometry is None:
        return False
    area_ratio = geometry["area"] / (PROCESS_W * PROCESS_H)
    return (
        MIN_AREA_RATIO <= area_ratio <= MAX_AREA_RATIO
        and geometry["short_long_ratio"] >= MIN_SHORT_LONG_RATIO
        and geometry["max_angle_cos"] <= MAX_RIGHT_ANGLE_COS
    )


def border_pair_score(first, second):
    """
    黑白矩形边框通常会产生一大一小两个同心矩形。
    若两个候选中心接近、面积比例合理、长宽比相似，就认为它们是同一个边框。
    """
    outer, inner = (first, second) if first["area"] >= second["area"] else (second, first)
    area_ratio = inner["area"] / outer["area"]
    center_distance = math.sqrt(
        (outer["cx"] - inner["cx"]) ** 2 +
        (outer["cy"] - inner["cy"]) ** 2
    )
    aspect_difference = abs(
        outer["short_long_ratio"] - inner["short_long_ratio"]
    )

    if (
        0.40 <= area_ratio <= 0.94
        and center_distance <= max(5, math.sqrt(outer["area"]) * 0.06)
        and aspect_difference < 0.15
    ):
        # 加一个很大的基础分，使可靠的内外边框优先于孤立矩形。
        return 1000000 + outer["magnitude"] + inner["magnitude"]
    return 0


def choose_best_rectangle(rects):
    """从所有 find_rects 结果中选择最可信的矩形或黑白内外边框。"""
    candidates = []
    for rect in rects:
        geometry = get_rect_geometry(rect)
        if is_valid_rectangle(geometry):
            candidates.append(geometry)

    if not candidates:
        return None, None

    # 如果只识别出一条边，优先选择边缘强且面积较大的矩形。
    selected = max(
        candidates,
        key=lambda item: item["magnitude"] + item["area"] * 0.04,
    )

    best_pair = None
    best_pair_score = 0
    for first_index in range(len(candidates)):
        for second_index in range(first_index + 1, len(candidates)):
            score = border_pair_score(candidates[first_index], candidates[second_index])
            if score > best_pair_score:
                best_pair_score = score
                best_pair = (candidates[first_index], candidates[second_index])

    if best_pair:
        first, second = best_pair
        # 内外边框中心取平均，能减小边框厚度、反光造成的单侧位置误差。
        outer = first if first["area"] >= second["area"] else second
        selected = dict(outer)
        selected["cx"] = (first["cx"] + second["cx"]) / 2
        selected["cy"] = (first["cy"] + second["cy"]) / 2

    return selected, best_pair


# =====================================================================
# 4. 多帧滤波、绘图和串口发送
# =====================================================================

def update_center_history(history, center_x, center_y):
    """
    连续多帧中心接近时才返回 stable=True。
    这样可以防止某一帧把背景误认为矩形后立刻发送错误坐标。
    """
    if history:
        if distance_sq((center_x, center_y), history[-1]) > MAX_SINGLE_JUMP_PX ** 2:
            history[:] = []

    history.append((center_x, center_y))
    if len(history) > FILTER_WINDOW:
        history.pop(0)

    if len(history) < MIN_STABLE_SAMPLES:
        return False, center_x, center_y

    x_values = [point[0] for point in history]
    y_values = [point[1] for point in history]
    filtered_x = median(x_values)
    filtered_y = median(y_values)
    spread = max(
        max(x_values) - min(x_values),
        max(y_values) - min(y_values),
    )
    return spread <= MAX_CENTER_SPREAD_PX, filtered_x, filtered_y


def draw_rectangle(img, geometry, color, thickness=2):
    """把检测图上的四个角放大回 640x480，然后画到清晰预览图上。"""
    corners = geometry["corners"]
    for index in range(4):
        x1, y1 = corners[index]
        x2, y2 = corners[(index + 1) & 3]
        img.draw_line(
            int(x1 * PROCESS_DIV),
            int(y1 * PROCESS_DIV),
            int(x2 * PROCESS_DIV),
            int(y2 * PROCESS_DIV),
            color=color,
            thickness=thickness,
        )


def send_center(center_x, center_y):
    """
    只发送可读的中心坐标，例如 X=318,Y=241。
    串口助手应选择“文本/ASCII 显示”，不要选择 HEX 显示。
    """
    message = "X={},Y={}\r\n".format(int(round(center_x)), int(round(center_y)))
    uart.write(message)


# =====================================================================
# 5. 硬件初始化和主循环
# =====================================================================

try:
    print("Fast black-white rectangle tracker starting")
    print("UART output format: X=320,Y=240")

    # 把 IO11/IO12 复用为 UART2，并设置为 115200 波特率。
    fpioa = FPIOA()
    fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
    fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
    uart = UART(UART.UART2, baudrate=UART_BAUD)

    # 初始化摄像头。RGB565 用于彩色预览，检测时再复制成小尺寸灰度图。
    sensor = Sensor(width=IMAGE_W, height=IMAGE_H)
    sensor.reset()
    sensor.set_framesize(width=IMAGE_W, height=IMAGE_H)
    sensor.set_pixformat(Sensor.RGB565)

    # 恢复为最初能够正常预览的兼容写法：
    # 1. Display 开启 to_ide；
    # 2. 主循环调用 compressed_for_ide()；
    # 3. LCD 使用缩小后的副本，避免直接显示大图造成卡顿。
    Display.init(
        DISPLAY_DEVICE,
        width=DISPLAY_W,
        height=DISPLAY_H,
        to_ide=True,
    )
    MediaManager.init()
    sensor.run()

    clock = time.clock()
    center_history = []
    frame_number = 0
    last_send_ms = time.ticks_ms()
    last_fps_print_ms = last_send_ms

    while True:
        clock.tick()
        os.exitpoint()
        frame_number += 1

        # 第一步：取得一张 640x480 彩色图，保留它用于清晰预览。
        img = sensor.snapshot(chn=CAM_CHN_ID_0)

        # 第二步：复制为灰度图并缩小到 320x240。
        # 黑白边框已有很强的灰度跳变，因此不需要 gaussian 或 binary。
        gray = img.to_grayscale(copy=True)
        gray.midpoint_pool(PROCESS_DIV, PROCESS_DIV)

        # 第三步：在小图上检测矩形，计算量约为全尺寸的 1/4。
        rects = gray.find_rects(threshold=RECT_THRESHOLD)
        selected, border_pair = choose_best_rectangle(rects)
        del gray

        stable = False
        center_x = 0
        center_y = 0

        if selected:
            # 检测坐标乘 2，换算回用户看到的 640x480 坐标系。
            measured_x = selected["cx"] * PROCESS_DIV
            measured_y = selected["cy"] * PROCESS_DIV
            stable, center_x, center_y = update_center_history(
                center_history,
                measured_x,
                measured_y,
            )

            # 只在显示帧上绘图，跳过的帧专心用于快速识别。
            if frame_number % DISPLAY_EVERY_N_FRAMES == 0:
                if border_pair:
                    draw_rectangle(img, border_pair[0], (255, 255, 0), 2)
                    draw_rectangle(img, border_pair[1], (255, 255, 0), 2)
                else:
                    draw_rectangle(img, selected, (255, 255, 0), 2)

                # 绿色表示坐标已经稳定，橙色表示仍在累计稳定帧。
                center_color = (0, 255, 0) if stable else (255, 165, 0)
                img.draw_cross(
                    int(center_x),
                    int(center_y),
                    color=center_color,
                    size=16,
                    thickness=3,
                )
        else:
            # 本帧没有矩形就清空历史，且不向串口发送任何无效数据。
            center_history[:] = []

        # 第四步：只有识别稳定且到达发送间隔，才发送一行中心坐标。
        now_ms = time.ticks_ms()
        if stable and time.ticks_diff(now_ms, last_send_ms) >= SEND_INTERVAL_MS:
            send_center(center_x, center_y)
            last_send_ms = now_ms

        # 每秒只在终端打印一次 FPS，避免频繁 print 降低性能。
        if time.ticks_diff(now_ms, last_fps_print_ms) >= 1000:
            print("fps={:.1f}".format(clock.fps()))
            last_fps_print_ms = now_ms

        # 第五步：恢复最初可以正常预览的图像发送顺序。
        if frame_number % DISPLAY_EVERY_N_FRAMES == 0:
            # 把完整图像发送到 CanMV IDE / VS Code Preview。
            img.compressed_for_ide()

            # 单独复制一张小图供板载 LCD 显示，不修改已经发送到 IDE 的原图。
            preview = img.to_rgb565(copy=True)
            preview.midpoint_pool(2, 2)
            Display.show_image(
                preview,
                x=(DISPLAY_W - preview.width()) // 2,
                y=(DISPLAY_H - preview.height()) // 2,
            )

except KeyboardInterrupt as error:
    print("User stopped:", error)
except BaseException as error:
    print("Tracker error:", error)
finally:
    # 无论正常停止还是发生异常，都释放串口、摄像头和显示资源。
    if uart:
        try:
            uart.deinit()
        except Exception:
            pass
    if isinstance(sensor, Sensor):
        sensor.stop()
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    MediaManager.deinit()
