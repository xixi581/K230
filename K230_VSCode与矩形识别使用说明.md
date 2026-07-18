# K230 VS Code 与矩形中心识别使用说明

## 1. 已完成的环境配置

- 已安装官方 `CanMV` VS Code 扩展（`kendryte747.canmv-vscode`）。
- 已安装/启用 Pylance，用于 K230 MicroPython API 补全。
- `.vscode/settings.json` 已配置 UTF-8、115200 波特率和适合 MicroPython 的诊断方式。
- `.vscode/extensions.json` 会在其他电脑打开本目录时自动推荐相同扩展。

第一次连接时：用 USB 数据线连接 K230，关闭占用串口的 CanMV IDE，按 `Ctrl+Shift+P`，执行
`CanMV: 连接开发板`。连接成功后扩展会自动下载与固件匹配的 API stubs，届时代码补全最准确。
打开 `k230_rectangle_tracker.py`，点击编辑器右上角运行按钮即可在板上临时运行；确认无误后，
右键选择 `CanMV: 另存为 main.py` 可设为上电运行。

## 2. 接线

K230 使用项目原示例的 UART2：

| K230 | 接收控制板 | 说明 |
|---|---|---|
| IO11 / UART2_TX | RX | K230 发坐标 |
| IO12 / UART2_RX | TX（可不接） | 预留回传 |
| GND | GND | 必须共地 |

串口为 115200、8N1。必须先确认双方 IO 电平一致；K230 UART 不可接 5V 信号。

## 3. 识别与数据含义

程序直接在灰度边缘上使用 `find_rects`，避免固定二值化阈值随赛场光照漂移；随后依次执行：

1. 面积、长宽比和四个直角的几何筛选；
2. 若同时找到同心内外矩形，则确认它是“边框”并融合两个中心；
3. 7 帧滑动窗口中至少 5 帧有效，且中心极差不超过 4 像素才发送有效坐标；
4. 突然跳变会清空历史；矩形丢失会发送无效帧，电机端在 350ms 超时后停止。

坐标原点在图像左上，`dx = cx - TARGET_X`，`dy = cy - TARGET_Y`。默认目标点为画面中心
`(320, 320)`。有效串口帧固定 15 字节：

`AA 55 01 SEQ STATUS CX_H CX_L CY_H CY_L DX_H DX_L DY_H DY_L QUALITY SUM`

- `STATUS bit0=1`：多帧判定稳定，电机允许动作；为 0 必须停机。
- `CX/CY`：矩形中心，无符号 16 位大端。
- `DX/DY`：相对目标点的偏差，有符号 16 位大端。
- `QUALITY`：0~100，多帧位置越稳定越接近 100。
- `SUM`：从命令字 `01` 到 `QUALITY` 的逐字节累加和低 8 位。

## 4. 现场标定（决定最终精度）

1. 固定相机、矩形平面和导轨，关闭自动移动，只观察 VS Code Preview。
2. 使用 CanMV 扩展的 Threshold Editor/直方图检查曝光；避免反光、过曝和运动模糊。
3. 若误检多，把 `RECT_THRESHOLD` 从 12000 逐步增到 15000、20000；若漏检则逐步减小。
4. 手动令 X 轴移动已知步数（例如 1000 步），记录中心变化像素 `delta_px`，设置
   `STEPS_PER_PIXEL_X = 1000 / delta_px`；Y 轴同理。
5. 若某轴方向相反，将对应 `STEPS_PER_PIXEL_*` 改为负数。
6. 先使用低速、小 `MAX_CORRECTION_STEPS` 调通，再逐步提高速度；最终在实际比赛距离重新标定。

镜头畸变会形成系统误差。高精度要求下，应让目标处于画面中部、相机光轴垂直于目标平面，
固定焦距与物距；若全画面都要高精度，则需要相机标定和畸变校正，不能只靠提高分辨率。

## 5. 电机接收端

`motor_receiver_arduino.ino` 是双轴 STEP/DIR 驱动器参考实现，包含帧同步、校验、多帧失效停机、
像素死区、最大单次位移限制和非阻塞加减速。需安装 `AccelStepper` 库并修改 STEP/DIR/ENABLE
引脚。若使用天猛星/STM32 裸机工程，可原样移植其中的 15 字节状态机和换算公式：

`steps_x = dx * STEPS_PER_PIXEL_X`，`steps_y = dy * STEPS_PER_PIXEL_Y`。

不要在未安装限位开关、未验证方向和未限制速度的情况下直接带机械结构高速测试。
