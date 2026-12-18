#include <Arduino.h>
#include <Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ===== OLED12864I2C 配置（默认 7 位地址 0x3C，对应 Proteus 里的 0x78）=====
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ===== Virtual Turtle 底层硬件引脚 =====
const byte L_IN1 = 2, L_IN2 = 4, L_PWM = 3; // 左轮电机
const byte R_IN1 = 6, R_IN2 = 7, R_PWM = 5; // 右轮电机
const byte TRIG_PIN  = 8;                   // 超声波 Trig
const byte ECHO_PIN  = 9;                   // 超声波 Echo
const byte SERVO_PIN = 10;                  // 超声波云台舵机

const bool LEFT_INVERT  = false;
const bool RIGHT_INVERT = false;

// ===== 外设引脚（启停键已从 A4 移至 D0/IO0，腾出 A4/A5 给 OLED）=====
const byte PIN_RUN_BTN   = 0;   // 一键启停按钮（接 IO0 / PD0）
const byte PIN_SPEED_POT = A1;  // RV1 调速电位器
const byte PIN_LEFT_BTN  = A2;  // 左转 90° 按钮
const byte PIN_RIGHT_BTN = A3;  // 右转 90° 按钮
const byte PIN_CLEAN_EN  = 13;  // 滚刷/风机 L293D 使能脚

// ===== 参数配置 =====
const int KNOB_OFF_ADC = 12;                   // 电位器最低死区
const unsigned long TURN_90_MS = 260;          // 90° 转向时间(ms)
const float SAFE_DIST_CM = 11.0f;              // 安全避障距离(cm)
const byte SCAN_ANGLES[4] = {90, 72, 90, 108}; // 中-左-中-右扫描角

Servo headServo;
bool running = false;
long lapCount = 0;

byte scanIdx = 0;
float lastDist[4] = {-1.0f, -1.0f, -1.0f, -1.0f};
byte stuckCount = 0;

bool rawRun = false, stableRun = false;
unsigned long runSince = 0;

byte rawKeys = 0, stableKeys = 0;
bool keyArmed = true;
unsigned long keySince = 0;

// OLED 状态缓存（仅在数值变化时刷新，保证仿真流畅）
int lastDispSpeedPct = -1;
long lastDispLap = -999999L;
bool lastDispRun = false;
bool oledInitialized = false;

void updateOled(int speedPct, int pwmVal, bool force) {
  if (!oledInitialized) return;
  if (!force && speedPct == lastDispSpeedPct && lapCount == lastDispLap && running == lastDispRun) {
    return;
  }
  lastDispSpeedPct = speedPct;
  lastDispLap = lapCount;
  lastDispRun = running;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  // 第 1 行：运行状态
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(F("SWEEPER ROBOT"));
  display.setCursor(86, 0);
  display.print(running ? F("[RUN]") : F("[STOP]"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  // 第 2 行：实时速度（百分比 + PWM）
  display.setTextSize(2);
  display.setCursor(0, 18);
  display.print(F("SPD:"));
  display.print(speedPct);
  display.print(F("%"));

  // 第 3 行：圈数 / 转向计数 N
  display.setCursor(0, 42);
  display.print(F("N  :"));
  display.print(lapCount);

  // 右下角附注 PWM 值
  display.setTextSize(1);
  display.setCursor(82, 54);
  display.print(F("PWM:"));
  display.print(pwmVal);

  display.display();
}

void resetScanMemory() {
  stuckCount = 0;
  for (byte i = 0; i < 4; ++i) lastDist[i] = -1.0f;
}

void setMotor(byte in1, byte in2, byte pwmPin, int speed, bool invert) {
  if (invert) speed = -speed;
  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, constrain(speed, 0, 255));
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, constrain(-speed, 0, 255));
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, 0);
  }
}

void carDrive(int leftSpd, int rightSpd) {
  setMotor(L_IN1, L_IN2, L_PWM, leftSpd, LEFT_INVERT);
  setMotor(R_IN1, R_IN2, R_PWM, rightSpd, RIGHT_INVERT);
}

void carStop() {
  carDrive(0, 0);
}

void carTurn90(bool isLeft, int speedPct, int pwmVal) {
  updateOled(speedPct, pwmVal, false); // 转向瞬间先刷新新的 N 值
  if (isLeft) carDrive(-220, 220);
  else        carDrive(220, -220);
  delay(TURN_90_MS);
  carStop();
  resetScanMemory();
}

void carEscapeBackAndTurn(int speedPct, int pwmVal) {
  carStop();
  carDrive(-180, -180);
  delay(300);
  ++lapCount;
  carTurn90(false, speedPct, pwmVal);
}

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 25000UL);
  return us > 0 ? (us / 58.0f) : -1.0f;
}

void pollRunButton(unsigned long now) {
  bool pressed = (digitalRead(PIN_RUN_BTN) == LOW);
  if (pressed != rawRun) { rawRun = pressed; runSince = now; }
  if (pressed == stableRun || now - runSince < 30) return;
  stableRun = pressed;
  if (!pressed) return;

  running = !running;
  lapCount = 0;
  resetScanMemory();
  carStop();
  digitalWrite(PIN_CLEAN_EN, LOW);
}

byte pollTurnKeys(unsigned long now) {
  byte keys = (digitalRead(PIN_LEFT_BTN) == LOW ? 1 : 0) |
              (digitalRead(PIN_RIGHT_BTN) == LOW ? 2 : 0);
  if (keys != rawKeys) { rawKeys = keys; keySince = now; }
  if (now - keySince < 25 || stableKeys == keys) return 0;
  stableKeys = keys;
  if (!keys) { keyArmed = true; return 0; }

  byte triggered = 0;
  if (keyArmed && keys != 3) triggered = keys;
  keyArmed = false;
  return triggered;
}

void setup() {
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT); pinMode(L_PWM, OUTPUT);
  pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT); pinMode(R_PWM, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(PIN_RUN_BTN, INPUT_PULLUP);
  pinMode(PIN_LEFT_BTN, INPUT_PULLUP);
  pinMode(PIN_RIGHT_BTN, INPUT_PULLUP);
  pinMode(PIN_CLEAN_EN, OUTPUT);

  headServo.attach(SERVO_PIN);
  headServo.write(90);

  digitalWrite(PIN_CLEAN_EN, LOW);
  carStop();

  if (display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    oledInitialized = true;
    updateOled(0, 0, true);
  }
}

void loop() {
  unsigned long now = millis();
  pollRunButton(now);

  // 实时读取 RV1 速度百分比（0~100%）与 PWM（0~255）
  int adc = analogRead(PIN_SPEED_POT);
  int speedPct = (adc <= KNOB_OFF_ADC) ? 0 : map(adc, KNOB_OFF_ADC + 1, 1023, 1, 100);
  int speed    = (adc <= KNOB_OFF_ADC) ? 0 : map(adc, KNOB_OFF_ADC + 1, 1023, 60, 255);

  if (!running) {
    carStop();
    digitalWrite(PIN_CLEAN_EN, LOW);
    updateOled(speedPct, speed, false);
    return;
  }

  byte keyEvent = pollTurnKeys(now);
  bool chordStop = (stableKeys == 3);

  if (speed == 0 || chordStop) {
    carStop();
    digitalWrite(PIN_CLEAN_EN, LOW);
    updateOled(0, 0, false);
    return;
  }

  // 1. 手动左/右键触发 90° 转弯
  if (keyEvent == 1) {
    --lapCount;
    carTurn90(true, speedPct, speed);
    return;
  } else if (keyEvent == 2) {
    ++lapCount;
    carTurn90(false, speedPct, speed);
    return;
  }

  // 2. 三向超声波扫描
  headServo.write(SCAN_ANGLES[scanIdx]);
  delay(45);
  float distCm = readDistanceCm();

  // 3. 卡墙检测
  if (distCm < 0.0f || (lastDist[scanIdx] > 0.0f && fabs(distCm - lastDist[scanIdx]) < 0.4f)) {
    ++stuckCount;
  } else {
    stuckCount = 0;
  }
  lastDist[scanIdx] = distCm;

  if (stuckCount >= 8) {
    carEscapeBackAndTurn(speedPct, speed);
    return;
  }

  // 4. 主动避障
  if (distCm > 0.0f && distCm < SAFE_DIST_CM) {
    if (distCm < 6.0f) {
      carEscapeBackAndTurn(speedPct, speed);
    } else {
      ++lapCount;
      carTurn90(false, speedPct, speed);
    }
    return;
  }

  // 5. 正常直行与清扫 + 刷新 OLED
  scanIdx = (scanIdx + 1) % 4;
  carDrive(speed, speed);
  digitalWrite(PIN_CLEAN_EN, HIGH);
  updateOled(speedPct, speed, false);
}