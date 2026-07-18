/*
 * K230 rectangle tracker -> 双轴 STEP/DIR 步进电机接收端参考程序。
 * 适用于有 Serial1 的 Arduino/ESP32/部分 STM32 Arduino Core。
 * 依赖 Arduino Library Manager 中的 AccelStepper。
 *
 * 注意：引脚、方向、STEPS_PER_PIXEL_X/Y 必须在自己的机械结构上标定。
 */

#include <AccelStepper.h>

constexpr uint32_t UART_BAUD = 115200;
constexpr uint8_t FRAME_SIZE = 15;
constexpr uint8_t X_STEP_PIN = 2;
constexpr uint8_t X_DIR_PIN = 3;
constexpr uint8_t Y_STEP_PIN = 4;
constexpr uint8_t Y_DIR_PIN = 5;
constexpr uint8_t ENABLE_PIN = 6;

// 标定值：矩形中心偏差 1 像素时，本轴应移动多少脉冲。
// 若运动方向相反，只需把对应值改为负数。
constexpr float STEPS_PER_PIXEL_X = 2.0f;
constexpr float STEPS_PER_PIXEL_Y = 2.0f;
constexpr int16_t PIXEL_DEADBAND = 2;
constexpr long MAX_CORRECTION_STEPS = 600;
constexpr uint32_t VISION_TIMEOUT_MS = 350;

AccelStepper motorX(AccelStepper::DRIVER, X_STEP_PIN, X_DIR_PIN);
AccelStepper motorY(AccelStepper::DRIVER, Y_STEP_PIN, Y_DIR_PIN);

uint8_t frame[FRAME_SIZE];
uint8_t frameIndex = 0;
uint32_t lastValidMs = 0;

int16_t readI16(const uint8_t highByte, const uint8_t lowByte) {
  return static_cast<int16_t>((static_cast<uint16_t>(highByte) << 8) | lowByte);
}

long clampLong(long value, long low, long high) {
  return value < low ? low : (value > high ? high : value);
}

bool checksumOK() {
  uint8_t checksum = 0;
  for (uint8_t i = 2; i < 14; ++i) checksum += frame[i];
  return checksum == frame[14];
}

void stopSafely() {
  motorX.moveTo(motorX.currentPosition());
  motorY.moveTo(motorY.currentPosition());
}

void handleFrame() {
  if (frame[2] != 0x01 || !checksumOK()) return;
  const bool valid = (frame[4] & 0x01) != 0;
  if (!valid) {
    stopSafely();
    return;
  }

  int16_t dx = readI16(frame[9], frame[10]);
  int16_t dy = readI16(frame[11], frame[12]);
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

void feedByte(uint8_t value) {
  if (frameIndex == 0 && value != 0xAA) return;
  if (frameIndex == 1 && value != 0x55) {
    frameIndex = (value == 0xAA) ? 1 : 0;
    frame[0] = 0xAA;
    return;
  }
  frame[frameIndex++] = value;
  if (frameIndex == FRAME_SIZE) {
    handleFrame();
    frameIndex = 0;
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
  while (Serial1.available()) feedByte(static_cast<uint8_t>(Serial1.read()));
  if (millis() - lastValidMs > VISION_TIMEOUT_MS) stopSafely();
  motorX.run();
  motorY.run();
}
