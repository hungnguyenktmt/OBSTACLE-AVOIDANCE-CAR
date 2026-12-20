// Arduino 4WD Rover V3 - Arduino Uno R3, L298N, HC-SR04, servo
#include <Arduino.h>
#include <Servo.h>

constexpr uint8_t SERVO_PIN = 2, TRIG = 3, ECHO = 4;
constexpr uint8_t ENA = 5, ENB = 6, IN1 = 7, IN2 = 8, IN3 = 9, IN4 = 10;
constexpr uint8_t DRIVE_PWM = 150, TURN_PWM = 180;
constexpr uint8_t LEFT_DEG = 30, CENTER_DEG = 90, RIGHT_DEG = 150;
constexpr uint16_t STOP_CM = 35, CLEAR_CM = 40;
constexpr uint32_t PING_MS = 70, ECHO_TIMEOUT_US = 25000;
constexpr uint32_t SETTLE_MS = 450, SWEEP_MS = 750, TURN_MS = 500;
constexpr uint32_t COAST_MS = 300, RETRY_MS = 1000;
// Không có cảm biến sau: mặc định không lùi. Chỉ bật khi có khoảng trống phía sau.
constexpr uint32_t REVERSE_MS = 0;

Servo head;
enum Phase { CENTERING, FRONT, COASTING, REVERSING, SCAN_LEFT, SCAN_RIGHT,
             RECENTER, TURNING, WAIT_RETRY };
Phase phase = CENTERING;
uint32_t sinceMs, lastPingMs;
uint16_t leftCm, rightCm, firstSideCm;
uint8_t clearCount, nearCount, attempts, validCount;
bool driving, chooseLeft, canTurn;

// Giữ chiều động cơ như V2: A trái, B phải. Ngắt PWM trước khi đổi chiều.
void drive(int a, int b) {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, a < 0);
  digitalWrite(IN2, a > 0);
  digitalWrite(IN3, b < 0);
  digitalWrite(IN4, b > 0);
  analogWrite(ENA, abs(a));
  analogWrite(ENB, abs(b));
}

void enterPhase(uint8_t nextPhase) {
  phase = static_cast<Phase>(nextPhase);
  sinceMs = millis();
  attempts = validCount = 0;
}

void checkFrontAgain() {
  drive(0, 0);
  driving = false;
  clearCount = nearCount = 0;
  head.write(CENTER_DEG);
  enterPhase(CENTERING);
}

// 0 = không có dữ liệu đáng tin, KHÔNG phải đường trống.
uint16_t readCm() {
  lastPingMs = millis();
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  const unsigned long echoUs = pulseIn(ECHO, HIGH, ECHO_TIMEOUT_US);
  if (echoUs < 116 || echoUs > 23200) return 0;
  return echoUs / 58UL;
}

void updateFront() {
  const uint16_t cm = readCm();
  if (cm == 0 || cm <= STOP_CM) {
    if (driving) drive(0, 0);
    driving = false;
    clearCount = 0;
    if (cm == 0) {
      nearCount = 0;
      return;
    }
    // Dừng ngay từ lần đầu; chỉ bắt đầu né khi xác nhận lần hai.
    if (++nearCount >= 2) enterPhase(COASTING);
    return;
  }
  nearCount = 0;
  if (driving) return;
  if (cm < CLEAR_CM) {
    clearCount = 0;
    return;
  }
  if (++clearCount >= 2) {
    drive(DRIVE_PWM, DRIVE_PWM);
    driving = true;
  }
}

// Mỗi bên cần hai mẫu hợp lệ trong tối đa ba lần thử. Lấy số nhỏ hơn.
void updateSide() {
  const uint16_t cm = readCm();
  ++attempts;
  if (cm != 0) {
    if (validCount == 0) firstSideCm = cm;
    ++validCount;
  }
  if (validCount < 2 && attempts < 3) return;
  const uint16_t distance = validCount == 2 ? min(firstSideCm, cm) : 0;
  if (phase == SCAN_LEFT) {
    leftCm = distance;
    head.write(RIGHT_DEG);
    enterPhase(SCAN_RIGHT);
  } else {
    rightCm = distance;
    canTurn = leftCm >= CLEAR_CM || rightCm >= CLEAR_CM;
    chooseLeft = leftCm > rightCm;
    head.write(CENTER_DEG);
    enterPhase(RECENTER);
  }
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  drive(0, 0);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  lastPingMs = millis();
  head.attach(SERVO_PIN);
  checkFrontAgain();
}

void loop() {
  const uint32_t now = millis();
  const uint32_t elapsed = now - sinceMs;
  const bool pingReady = uint32_t(now - lastPingMs) >= PING_MS;
  switch (phase) {
    case CENTERING:
      if (elapsed >= SETTLE_MS) enterPhase(FRONT);
      break;
    case FRONT:
      if (pingReady) updateFront();
      break;
    case COASTING:
      if (elapsed < COAST_MS) break;
      if (REVERSE_MS != 0) drive(-DRIVE_PWM, -DRIVE_PWM);
      enterPhase(REVERSING);
      break;
    case REVERSING:
      if (elapsed < REVERSE_MS) break;
      drive(0, 0);
      head.write(LEFT_DEG);
      enterPhase(SCAN_LEFT);
      break;
    case SCAN_LEFT:
      if (elapsed >= SETTLE_MS && pingReady) updateSide();
      break;
    case SCAN_RIGHT:
      if (elapsed >= SWEEP_MS && pingReady) updateSide();
      break;
    case RECENTER:
      if (elapsed < SETTLE_MS) break;
      if (!canTurn) {
        enterPhase(WAIT_RETRY);
        break;
      }
      if (chooseLeft) drive(-TURN_PWM, TURN_PWM);
      else drive(TURN_PWM, -TURN_PWM);
      enterPhase(TURNING);
      break;
    case TURNING:
      if (elapsed >= TURN_MS) checkFrontAgain();
      break;
    case WAIT_RETRY:
      if (elapsed >= RETRY_MS) checkFrontAgain();
      break;
  }
}
