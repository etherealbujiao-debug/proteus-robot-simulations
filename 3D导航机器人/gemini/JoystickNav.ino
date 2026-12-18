#include <Arduino.h>
#include <stdlib.h>

// ===== 3D 导航机器人 - Proteus 端（坦克式双摇杆 + 红外闭环避障） =====
// 修复点：
//   1. 去掉 AVR 不支持的 sscanf("%f")，改用原生 atof() 解析 Python 串口数据
//   2. 默认上电即运行 (running = true)，不接 D4 启停按钮也能直接工作
//   3. 避障阈值与 Python 端单位统一（厘米，默认 180 cm = 1.8 世界单位）
//   4. 协议增加决策模式回传：M,<heading>,<speed>,<mode>（兼容旧版 2 字段）
//
// 接线：
//   左摇杆前后 POT-HG : 滑臂 -> A1, 两端接 +5V / GND（控制油门）
//   右摇杆左右 POT-HG : 滑臂 -> A2, 两端接 +5V / GND（控制转向）
//   红外发射管 IR     : D13 -> 220Ω -> IR 阳极(A), 阴极(K) -> GND（避障时点亮）
//   启停按钮(可选)    : 一脚 -> D4, 另一脚 -> GND（不接则默认运行）
//   COMPIM 串口       : UNO D1(TX) -> COMPIM TXD(3脚), UNO D0(RX) -> COMPIM RXD(2脚)
//                       Physical/Virtual Baud Rate 均设 9600，Flow Control 均选 None

const byte RUN_BTN_PIN = 4;
const byte IR_LED_PIN  = 13;

const int   JOY_DEAD     = 45;     // 摇杆中位死区（±45 / 512）
const float OBSTACLE_CM  = 180.0f; // 红外触发避障距离（cm，对应 3D 地图 1.8m）
const float CLEAR_CM     = 220.0f; // 滞回解除距离，防止边界反复抖动
const float TURN_MAX     = 8.0f;   // 手动转向每周期最大角速度（度/100ms）
const float AVOID_TURN   = 22.0f;  // 避障单次转向角（度）

float heading     = 45.0f;  // 初始朝向（0=+X，90=+Z）
float goalHeading = 45.0f;  // Python 发来的终点方位角
bool  haveGoal    = false;
bool  goalReached = false;
bool  avoiding    = false;
int   avoidDir    = 1;      // +1=右转，-1=左转（持续锁定方向直到绕开）
int   speedPct    = 0;      // -100 ~ +100
bool  running     = true;   // 默认上电即运行（按 D4 可暂停/恢复）

unsigned long lastSend = 0;

// 启停按钮去抖
bool rawRun = false, stableRun = false;
unsigned long runSince = 0;

float normDeg(float a) {
  while (a < 0.0f)    a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

// AVR 安全的逗号分隔浮点解析（替代不可用的 sscanf "%f"）
int parseFloats(char *str, float *out, int maxCount) {
  int count = 0;
  char *p = str;
  while (count < maxCount && p && *p) {
    while (*p == ',' || *p == ' ') p++;
    if (!*p) break;
    out[count++] = (float)atof(p);
    while (*p && *p != ',') p++;
  }
  return count;
}

void setup() {
  pinMode(RUN_BTN_PIN, INPUT_PULLUP);
  pinMode(IR_LED_PIN, OUTPUT);
  digitalWrite(IR_LED_PIN, LOW);

  Serial.begin(9600);
  // 上电立即发一帧心跳，方便 Proteus 虚拟终端与 Python 确认通信
  Serial.println(F("M,45.0,0,INIT"));
}

void pollRunButton(unsigned long now) {
  bool pressed = (digitalRead(RUN_BTN_PIN) == LOW);
  if (pressed != rawRun) {
    rawRun = pressed;
    runSince = now;
  }
  if (pressed == stableRun || now - runSince < 30) return;
  stableRun = pressed;
  if (!pressed) return; // 按下切换启停
  running = !running;
  if (!running) {
    speedPct = 0;
    avoiding = false;
    digitalWrite(IR_LED_PIN, LOW);
  }
}

void processLine(char *line) {
  if (line[0] == 'O') {
    // 红外扫描回传："O,front_cm,left_cm,right_cm"（-1 表示无障碍）
    float vals[3] = { -1.0f, -1.0f, -1.0f };
    int n = parseFloats(line + 1, vals, 3);
    if (n >= 1) {
      float f = vals[0];
      float l = (n >= 2) ? vals[1] : -1.0f;
      float r = (n >= 3) ? vals[2] : -1.0f;

      bool frontBlocked = (f >= 0.0f && f < OBSTACLE_CM);
      bool frontClear   = (f < 0.0f || f > CLEAR_CM);

      if (frontBlocked) {
        if (!avoiding) {
          // 刚进入避障时决定更空旷的一侧并锁定转向，避免左右摇摆
          float lScore = (l < 0.0f) ? 9999.0f : l;
          float rScore = (r < 0.0f) ? 9999.0f : r;
          avoidDir = (lScore >= rScore) ? -1 : 1;
        }
        avoiding = true;
        heading = normDeg(heading + avoidDir * AVOID_TURN);
      } else if (avoiding && frontClear) {
        avoiding = false;
      }
    }
  } else if (line[0] == 'T') {
    // 终点方位与距离："T,goal_heading" 或 "T,goal_heading,dist_cm"
    float vals[2] = { 0.0f, 999.0f };
    int n = parseFloats(line + 1, vals, 2);
    if (n >= 1) {
      goalHeading = normDeg(vals[0]);
      haveGoal = true;
      goalReached = (n >= 2 && vals[1] >= 0.0f && vals[1] < 60.0f);
    }
  } else if (line[0] == 'R') {
    // Python 请求重置航向
    heading = 45.0f;
    avoiding = false;
    goalReached = false;
  }
}

void handleSerial() {
  static char buf[64];
  static byte idx = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (idx > 0) {
        buf[idx] = '\0';
        processLine(buf);
        idx = 0;
      }
    } else if (idx < sizeof(buf) - 1) {
      buf[idx++] = c;
    }
  }
}

void loop() {
  unsigned long now = millis();
  pollRunButton(now);
  handleSerial();

  if (!running) {
    digitalWrite(IR_LED_PIN, LOW);
    if (now - lastSend >= 150) {
      lastSend = now;
      Serial.print(F("M,"));
      Serial.print(heading, 1);
      Serial.println(F(",0,STOP"));
    }
    return;
  }

  // 每 100ms 采样一次摇杆并输出决策，防止 loop 过快导致转向失控
  if (now - lastSend < 100) return;
  lastSend = now;

  int a1 = analogRead(A1); // 左摇杆前后（油门）
  int a2 = analogRead(A2); // 右摇杆左右（转向）
  int dy = a1 - 512;
  int dx = a2 - 512;

  bool manualSpeed = abs(dy) > JOY_DEAD;
  bool manualTurn  = abs(dx) > JOY_DEAD;
  const char *mode = "AUTO";

  // 优先级：手动摇杆 > 红外避障 > 自动朝终点
  if (manualTurn || manualSpeed) {
    mode = "MANUAL";
    digitalWrite(IR_LED_PIN, avoiding ? HIGH : LOW);
    if (manualTurn) {
      float turn = -(dx / 512.0f) * TURN_MAX;
      heading = normDeg(heading + turn);
    }
    if (manualSpeed) {
      speedPct = (int)((dy / 512.0f) * 100.0f);
    } else {
      speedPct = 0;
    }
  } else if (avoiding) {
    mode = "AVOID";
    digitalWrite(IR_LED_PIN, HIGH); // 避障时点亮 Proteus 红外发射管
    speedPct = 35;
  } else if (goalReached) {
    mode = "GOAL";
    digitalWrite(IR_LED_PIN, LOW);
    speedPct = 0;
  } else {
    mode = "AUTO";
    digitalWrite(IR_LED_PIN, LOW);
    if (haveGoal) {
      float diff = normDeg(goalHeading - heading);
      if (diff > 180.0f) diff -= 360.0f;
      float step = constrain(diff, -8.0f, 8.0f);
      heading = normDeg(heading + step);
    }
    speedPct = 55;
  }

  Serial.print(F("M,"));
  Serial.print(heading, 1);
  Serial.print(',');
  Serial.print(speedPct);
  Serial.print(',');
  Serial.println(mode);
}
