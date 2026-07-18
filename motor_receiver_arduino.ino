/*
 * 接收 K230 文本坐标并控制双轴 STEP/DIR 步进电机。
 * K230 每行发送：X=318,Y=241\r\n
 * 依赖 Arduino Library Manager 中的 AccelStepper。
 */

#include <AccelStepper.h>

constexpr uint32_t UART_BAUD = 115200;
constexpr uint8_t X_STEP_PIN = 2;
constexpr uint8_t X_DIR_PIN = 3;
constexpr uint8_t Y_STEP_PIN = 4;
constexpr uint8_t Y_DIR_PIN = 5;
constexpr uint8_t ENABLE_PIN = 6;

// K230 当前使用 640x480 图像，因此目标中心是 (320, 240)。
constexpr int16_t TARGET_X = 320;
constexpr int16_t TARGET_Y = 240;

// 必须根据机械结构标定：画面偏差 1 像素对应多少步。
// 如果某一轴方向相反，把该轴数值改成负数。
constexpr float STEPS_PER_PIXEL_X = 2.0f;
constexpr float STEPS_PER_PIXEL_Y = 2.0f;
constexpr int16_t PIXEL_DEADBAND = 2;
constexpr long MAX_CORRECTION_STEPS = 600;
constexpr uint32_t VISION_TIMEOUT_MS = 350;

AccelStepper motorX(AccelStepper::DRIVER, X_STEP_PIN, X_DIR_PIN);
AccelStepper motorY(AccelStepper::DRIVER, Y_STEP_PIN, Y_DIR_PIN);

char receiveLine[32];
uint8_t receiveIndex = 0;
uint32_t lastValidMs = 0;

long clampLong(long value, long low, long high) {
  return value < low ? low : (value > high ? high : value);
}

void stopSafely() {
  motorX.moveTo(motorX.currentPosition());
  motorY.moveTo(motorY.currentPosition());
}

void handleCoordinateLine() {
  int centerX = 0;
  int centerY = 0;

  // 只接受完整的 X=数字,Y=数字 格式，其他串口内容会被忽略。
  if (sscanf(receiveLine, "X=%d,Y=%d", &centerX, &centerY) != 2) return;
  if (centerX < 0 || centerX >= 640 || centerY < 0 || centerY >= 480) return;

  int16_t dx = centerX - TARGET_X;
  int16_t dy = centerY - TARGET_Y;
  if (abs(dx) <= PIXEL_DEADBAND) dx = 0;
  if (abs(dy) <= PIXEL_DEADBAND) dy = 0;

  long xSteps = lroundf(dx * STEPS_PER_PIXEL_X);
  long ySteps = lroundf(dy * STEPS_PER_PIXEL_Y);
  xSteps = clampLong(xSteps, -MAX_CORRECTION_STEPS, MAX_CORRECTION_STEPS);
  ySteps = clampLong(ySteps, -MAX_CORRECTION_STEPS, MAX_CORRECTION_STEPS);

  motorX.moveTo(motorX.currentPosition() + xSteps);
  motorY.moveTo(motorY.currentPosition() + ySteps);
  lastValidMs = millis();
}

void feedByte(char value) {
  if (value == '\r') return;
  if (value == '\n') {
    receiveLine[receiveIndex] = '\0';
    handleCoordinateLine();
    receiveIndex = 0;
    return;
  }

  if (receiveIndex < sizeof(receiveLine) - 1) {
    receiveLine[receiveIndex++] = value;
  } else {
    // 一行过长说明数据格式不正确，丢弃这一行。
    receiveIndex = 0;
  }
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(UART_BAUD);
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);

  motorX.setMaxSpeed(1600);
  motorX.setAcceleration(3000);
  motorY.setMaxSpeed(1600);
  motorY.setAcceleration(3000);
  lastValidMs = millis();
}

void loop() {
  while (Serial1.available()) feedByte(static_cast<char>(Serial1.read()));

  // K230 识别不到矩形时不会发送坐标；超时后停止旧动作。
  if (millis() - lastValidMs > VISION_TIMEOUT_MS) stopSafely();

  motorX.run();
  motorY.run();
}
