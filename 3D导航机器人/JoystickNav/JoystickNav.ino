#include <Arduino.h>
#include <stdlib.h>

// ===== 智能仓储 AMR 物料搬运机器人 - Proteus 端（D4 启停 + A0 调速 + D2 优先级切换 + 红外避障） =====
// 更新：
//   1. 适度增大红外避障触发距离（前向 130cm / 侧向 80cm / 原地转向 55cm），更好应对动态障碍
//   2. 上电默认停止（running = false），由 Proteus D4 按钮控制启动/停止
//   3. 到达终点后仍允许摇杆接管，支持 R,<heading> 同步小车新起点朝向

const byte RUN_BTN_PIN   = 4;   // 启停按钮（上电默认停止，按一下启动/暂停）
const byte PRI_BTN_PIN   = 2;   // 优先级切换按钮
const byte PRI_LED_PIN   = 3;   // 模式指示灯（亮=红外优先，灭=摇杆优先）
const byte IR_LED_PIN    = 13;  // 红外避障指示灯

const int   JOY_DEAD       = 45;     // 摇杆死区（±45 / 512）
const float TURN_MAX       = 8.5f;   // 手动转向速度（度 / 100ms）

// 适度加大的红外避障距离阈值（单位：cm，车头到障碍表面净距）
const float REVERSE_CM     = 26.0f;  // 极近：微退 + 转向
const float STOP_TURN_CM   = 55.0f;  // 危险：原地转向不前冲
const float AVOID_CM       = 130.0f; // 前向触发避障（1.30m）
const float CLEAR_CM       = 165.0f; // 前向解除避障滞回（1.65m）
const float SIDE_SAFE_CM   = 80.0f;  // 左右斜前防擦碰安全距离（0.80m）
const unsigned long AVOID_HOLD_MS = 400; // 绕障短暂保持时间

// 传感器与目标状态
float irFront     = -1.0f;
float irLeft      = -1.0f;
float irRight     = -1.0f;
float goalHeading = 45.0f;
float goalDistCm  = 9999.0f;
bool  haveGoal    = false;

// 控制状态
float heading    = 45.0f;
int   speedPct   = 0;
bool  running    = false;    // 上电默认停止，按 Proteus D4 按钮启动/暂停
bool  avoiding   = false;
int   avoidDir   = 1;        // +1=右转，-1=左转
bool  irPriority = true;     // true=红外优先，false=摇杆优先
unsigned long avoidHoldUntil = 0;
unsigned long lastTick = 0;

// 按钮去抖
bool rawRun = false, stableRun = false;
unsigned long runSince = 0;
bool rawPri = false, stablePri = false;
unsigned long priSince = 0;

float normDeg(float a) {
  while (a < 0.0f)    a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

float angleDiff(float target, float current) {
  float d = normDeg(target - current);
  if (d > 180.0f) d -= 360.0f;
  return d;
}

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
  pinMode(PRI_BTN_PIN, INPUT_PULLUP);
  pinMode(PRI_LED_PIN, OUTPUT);
  pinMode(IR_LED_PIN, OUTPUT);
  digitalWrite(IR_LED_PIN, LOW);
  digitalWrite(PRI_LED_PIN, irPriority ? HIGH : LOW);

  Serial.begin(9600);
  Serial.println(F("M,45.0,0,INIT,IR"));
}

void pollRunButton(unsigned long now) {
  bool pressed = (digitalRead(RUN_BTN_PIN) == LOW);
  if (pressed != rawRun) {
    rawRun = pressed;
    runSince = now;
  }
  if (pressed == stableRun || now - runSince < 30) return;
  stableRun = pressed;
  if (!pressed) return;
  running = !running;
  if (!running) {
    speedPct = 0;
    avoiding = false;
    digitalWrite(IR_LED_PIN, LOW);
  }
}

void pollPriorityButton(unsigned long now) {
  bool pressed = (digitalRead(PRI_BTN_PIN) == LOW);
  if (pressed != rawPri) {
    rawPri = pressed;
    priSince = now;
  }
  if (pressed == stablePri || now - priSince < 30) return;
  stablePri = pressed;
  if (!pressed) return;
  irPriority = !irPriority;
  digitalWrite(PRI_LED_PIN, irPriority ? HIGH : LOW);
}

void processLine(char *line) {
  if (line[0] == 'O') {
    float vals[3] = { -1.0f, -1.0f, -1.0f };
    int n = parseFloats(line + 1, vals, 3);
    if (n >= 1) irFront = vals[0];
    if (n >= 2) irLeft  = vals[1];
    if (n >= 3) irRight = vals[2];
  } else if (line[0] == 'T') {
    float vals[2] = { 0.0f, 9999.0f };
    int n = parseFloats(line + 1, vals, 2);
    if (n >= 1) {
      goalHeading = normDeg(vals[0]);
      haveGoal = true;
    }
    if (n >= 2) goalDistCm = vals[1];
  } else if (line[0] == 'R') {
    float vals[1] = { 45.0f };
    int n = parseFloats(line + 1, vals, 1);
    heading = (n >= 1) ? normDeg(vals[0]) : 45.0f;
    speedPct = 0;
    avoiding = false;
    avoidHoldUntil = 0;
    irFront = irLeft = irRight = -1.0f;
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

void doManual(int dx, int dy) {
  if (abs(dx) > JOY_DEAD) {
    heading = normDeg(heading - (dx / 512.0f) * TURN_MAX);
  }
  speedPct = (abs(dy) > JOY_DEAD) ? (int)((dy / 512.0f) * 100.0f) : 0;
}

void doAvoidance(unsigned long now) {
  if (!avoiding) {
    float lScore = (irLeft  < 0.0f) ? 9999.0f : irLeft;
    float rScore = (irRight < 0.0f) ? 9999.0f : irRight;
    if (fabs(lScore - rScore) > 25.0f) {
      avoidDir = (lScore > rScore) ? -1 : 1;
    } else {
      avoidDir = (angleDiff(goalHeading, heading) < 0.0f) ? -1 : 1;
    }
    avoiding = true;
  }
  avoidHoldUntil = now + AVOID_HOLD_MS;

  if (irFront >= 0.0f && irFront < REVERSE_CM) {
    heading = normDeg(heading + avoidDir * 18.0f);
    speedPct = -20;
  } else if (irFront >= 0.0f && irFront < STOP_TURN_CM) {
    heading = normDeg(heading + avoidDir * 15.0f);
    speedPct = 0;
  } else {
    heading = normDeg(heading + avoidDir * 12.0f);
    speedPct = 35;
  }
}

void doBypass() {
  if (irLeft >= 0.0f && irLeft < SIDE_SAFE_CM && !(irRight >= 0.0f && irRight < SIDE_SAFE_CM)) {
    heading = normDeg(heading + 7.0f);
  } else if (irRight >= 0.0f && irRight < SIDE_SAFE_CM && !(irLeft >= 0.0f && irLeft < SIDE_SAFE_CM)) {
    heading = normDeg(heading - 7.0f);
  }
  speedPct = 50;
}

void doSideAvoid() {
  bool leftClose  = (irLeft  >= 0.0f && irLeft  < SIDE_SAFE_CM);
  bool rightClose = (irRight >= 0.0f && irRight < SIDE_SAFE_CM);
  if (leftClose && !rightClose) {
    heading = normDeg(heading + 9.0f);
  } else if (rightClose && !leftClose) {
    heading = normDeg(heading - 9.0f);
  } else {
    heading = normDeg(heading + ((irLeft > irRight) ? -4.0f : 4.0f));
  }
  speedPct = 45;
}

void doAutoNav() {
  if (haveGoal) {
    float diff = angleDiff(goalHeading, heading);
    float step = constrain(diff * 0.55f, -15.0f, 15.0f);
    heading = normDeg(heading + step);
    if (fabs(diff) > 45.0f) {
      speedPct = 22;
    } else if (goalDistCm < 160.0f) {
      speedPct = constrain((int)(goalDistCm * 0.45f), 22, 75);
    } else {
      speedPct = 75;
    }
  } else {
    speedPct = 60;
  }
}

void loop() {
  unsigned long now = millis();
  pollRunButton(now);
  pollPriorityButton(now);
  handleSerial();

  if (!running) {
    digitalWrite(IR_LED_PIN, LOW);
    if (now - lastTick >= 150) {
      lastTick = now;
      Serial.print(F("M,"));
      Serial.print(heading, 1);
      Serial.print(F(",0,STOP,"));
      Serial.println(irPriority ? F("IR") : F("JOY"));
    }
    return;
  }

  if (now - lastTick < 100) return;
  lastTick = now;

  int dy = analogRead(A1) - 512;
  int dx = analogRead(A2) - 512;
  int speedFactor = map(analogRead(A0), 0, 1023, 0, 100);

  bool manualSpeed = abs(dy) > JOY_DEAD;
  bool manualTurn  = abs(dx) > JOY_DEAD;
  bool goalReached = (haveGoal && goalDistCm < 55.0f);

  bool frontIsBehindGoal = (haveGoal && irFront >= 0.0f && goalDistCm < 220.0f &&
                            irFront > goalDistCm + 15.0f && fabs(angleDiff(goalHeading, heading)) < 35.0f);
  bool frontBlocked = (!frontIsBehindGoal && irFront >= 0.0f && irFront < AVOID_CM);
  bool frontClear   = (frontIsBehindGoal || irFront < 0.0f || irFront > CLEAR_CM);
  bool leftClose    = (irLeft  >= 0.0f && irLeft  < SIDE_SAFE_CM);
  bool rightClose   = (irRight >= 0.0f && irRight < SIDE_SAFE_CM);
  bool allClear     = (frontClear && !leftClose && !rightClose &&
                       (irFront < 0.0f || irFront > CLEAR_CM) &&
                       (irLeft  < 0.0f || irLeft  > SIDE_SAFE_CM + 25.0f) &&
                       (irRight < 0.0f || irRight > SIDE_SAFE_CM + 25.0f));

  if (allClear) avoidHoldUntil = 0;

  const char *mode = "AUTO";
  bool frontAvoidActive = frontBlocked || (avoiding && !frontClear);
  bool bypassActive     = (now < avoidHoldUntil);
  bool sideAvoidActive  = (leftClose || rightClose);
  bool manualActive     = (manualTurn || manualSpeed);

  if (irPriority) {
    if (frontAvoidActive) {
      mode = "AVOID";
      digitalWrite(IR_LED_PIN, HIGH);
      doAvoidance(now);
    } else if (bypassActive) {
      mode = "BYPASS";
      avoiding = false;
      digitalWrite(IR_LED_PIN, HIGH);
      doBypass();
    } else if (sideAvoidActive) {
      mode = "AVOID";
      avoiding = false;
      digitalWrite(IR_LED_PIN, HIGH);
      doSideAvoid();
    } else if (manualActive) {
      mode = "MANUAL";
      avoiding = false;
      digitalWrite(IR_LED_PIN, LOW);
      doManual(dx, dy);
    } else if (goalReached) {
      mode = "GOAL";
      avoiding = false;
      digitalWrite(IR_LED_PIN, LOW);
      speedPct = 0;
    } else {
      mode = "AUTO";
      avoiding = false;
      digitalWrite(IR_LED_PIN, LOW);
      doAutoNav();
    }
  } else {
    if (manualActive) {
      mode = "MANUAL";
      avoiding = false;
      digitalWrite(IR_LED_PIN, frontBlocked ? HIGH : LOW);
      doManual(dx, dy);
    } else if (goalReached) {
      mode = "GOAL";
      avoiding = false;
      digitalWrite(IR_LED_PIN, LOW);
      speedPct = 0;
    } else if (frontAvoidActive) {
      mode = "AVOID";
      digitalWrite(IR_LED_PIN, HIGH);
      doAvoidance(now);
    } else if (bypassActive) {
      mode = "BYPASS";
      avoiding = false;
      digitalWrite(IR_LED_PIN, HIGH);
      doBypass();
    } else if (sideAvoidActive) {
      mode = "AVOID";
      avoiding = false;
      digitalWrite(IR_LED_PIN, HIGH);
      doSideAvoid();
    } else {
      mode = "AUTO";
      avoiding = false;
      digitalWrite(IR_LED_PIN, LOW);
      doAutoNav();
    }
  }

  int finalSpeed = speedPct * speedFactor / 100;

  Serial.print(F("M,"));
  Serial.print(heading, 1);
  Serial.print(',');
  Serial.print(finalSpeed);
  Serial.print(',');
  Serial.print(mode);
  Serial.print(',');
  Serial.println(irPriority ? F("IR") : F("JOY"));
}
