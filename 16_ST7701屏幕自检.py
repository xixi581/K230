# pyright: reportMissingImports=false
"""
立创·庐山派 K230 官方 3.1 寸 ST7701 屏幕自检程序。

用途：不启动摄像头、不运行矩形识别，只测试 MIPI 屏幕显示链路。
正常现象：屏幕出现红、绿、蓝、白四色区域和白色边框。
"""

import os
import time
import image

from media.display import Display
from media.media import MediaManager


display_initialized = False
media_initialized = False

try:
    print("ST7701 screen test starting")

    # 官方 3.1 寸 MIPI 屏幕使用 ST7701，物理分辨率为 800x480。
    # to_ide=True 表示物理屏显示的同时，也允许 IDE Preview 查看画面。
    Display.init(
        Display.ST7701,
        width=800,
        height=480,
        to_ide=True,
    )
    display_initialized = True

    # Display 初始化必须在 MediaManager.init() 之前完成。
    MediaManager.init()
    media_initialized = True

    # 创建一张与屏幕完全同尺寸的 RGB565 测试图。
    img = image.Image(800, 480, image.RGB565)
    img.clear()

    # 四个色块可以直观判断背光、颜色和 MIPI 图像传输是否正常。
    img.draw_rectangle(0, 0, 200, 480, color=(255, 0, 0), fill=True)
    img.draw_rectangle(200, 0, 200, 480, color=(0, 255, 0), fill=True)
    img.draw_rectangle(400, 0, 200, 480, color=(0, 0, 255), fill=True)
    img.draw_rectangle(600, 0, 200, 480, color=(255, 255, 255), fill=True)

    # 白色外框用于检查图像是否完整覆盖屏幕边缘。
    img.draw_rectangle(
        2, 2, 796, 476,
        color=(255, 255, 255),
        thickness=4,
        fill=False,
    )

    Display.show_image(img, x=0, y=0)
    print("ST7701 test image displayed")

    # 保持程序运行，否则 finally 会释放显示模块，屏幕会立即熄灭。
    while True:
        os.exitpoint()
        time.sleep_ms(100)

except KeyboardInterrupt as error:
    print("User stopped:", error)
except BaseException as error:
    print("Screen test error:", error)
finally:
    if display_initialized:
        Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)
    if media_initialized:
        MediaManager.deinit()
