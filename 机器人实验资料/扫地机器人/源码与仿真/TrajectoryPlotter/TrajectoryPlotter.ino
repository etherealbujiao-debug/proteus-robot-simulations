#include <Arduino.h>
#include <Wire.h>

// Observer Uno (ARD2): D2/D3 receive wheel encoder pulses; D7..D10 mirror the four driver inputs.
// 纯编码器里程计：轨迹完全由真实轮子脉冲积分得到，不做任何虚拟转向。
const float wheelDiameterMm = 60.0f;
const float trackWidthMm = 150.0f;
const float brushWidthMm = 150.0f;   // 实际有效刷宽 (mm)
const unsigned pulsesPerRevolution = 24;
const float mmPerPulse = PI * wheelDiameterMm / pulsesPerRevolution;

const int width = 128, height = 64;
volatile int16_t leftTicks = 0, rightTicks = 0;
volatile int8_t lastLeftSign = 0, lastRightSign = 0;

float xMm = 0, yMm = 0, heading = 0;
float mmPerPixel = 20.0f;
uint8_t pixels[width * height / 8] = {};
uint8_t oled = 0x3C;
bool dirty = true;
unsigned long lastPose = 0, lastPaint = 0;

int8_t wheelSign(byte forward, byte reverse, int8_t previous) {
  bool a = digitalRead(forward), b = digitalRead(reverse);
  if (a == b) return previous;  // 滑行时沿用上一次通电方向
  return a ? 1 : -1;
}

void leftEdge() {
  lastLeftSign = wheelSign(7, 8, lastLeftSign);
  leftTicks += lastLeftSign;
}

void rightEdge() {
  lastRightSign = wheelSign(9, 10, lastRightSign);
  rightTicks += lastRightSign;
}

void plot(int x, int y) {
  if (x < 0 || x >= width || y < 0 || y >= height) return;
  uint8_t &v = pixels[(y / 8) * width + x];
  uint8_t mask = 1 << (y % 8);
  if (!(v & mask)) {
    v |= mask;
    dirty = true;
  }
}

void stampBrush(int cx, int cy, int r) {
  if (r <= 0) {
    plot(cx, cy);
    return;
  }
  int r2 = r * r;
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      if (dx * dx + dy * dy <= r2) {
        plot(cx + dx, cy + dy);
      }
    }
  }
}

void sweepLine(int x, int y, int endX, int endY, int r) {
  int dx = abs(endX - x), dy = -abs(endY - y);
  int stepX = x < endX ? 1 : -1, stepY = y < endY ? 1 : -1;
  int error = dx + dy;
  for (;;) {
    stampBrush(x, y, r);
    if (x == endX && y == endY) break;
    int twice = 2 * error;
    if (twice >= dy) { error += dy; x += stepX; }
    if (twice <= dx) { error += dx; y += stepY; }
  }
}

void zoomOut() {
  uint8_t small[64 * 32 / 8] = {};
  for (int y = 0; y < height; ++y)
    for (int x = 0; x < width; ++x)
      if (pixels[(y / 8) * width + x] & (1 << (y % 8)))
        small[(y / 16) * 64 + x / 2] |= 1 << ((y / 2) % 8);
  memset(pixels, 0, sizeof(pixels));
  for (byte page = 0; page < 4; ++page)
    memcpy(pixels + (page + 2) * width + 32, small + page * 64, 64);
  mmPerPixel *= 2.0f;
  dirty = true;
}

void integrate(int16_t left, int16_t right) {
  float oldX = xMm, oldY = yMm;
  float ds = (float(left) + right) * mmPerPulse * 0.5f;
  float angle = (float(right) - left) * mmPerPulse / trackWidthMm;
  float half = 0.5f * angle;
  float chord = fabs(half) < 0.0001f ? ds : ds * sin(half) / half;

  xMm += chord * cos(heading + half);
  yMm += chord * sin(heading + half);
  heading = fmod(heading + angle, 2.0f * PI);

  float halfBrush = brushWidthMm * 0.5f;
  while ((fabs(xMm) + halfBrush) / mmPerPixel > 62.0f ||
         (fabs(yMm) + halfBrush) / mmPerPixel > 30.0f) {
    zoomOut();
  }

  int r = lround(halfBrush / mmPerPixel);
  sweepLine(64 + lround(oldX / mmPerPixel), 32 - lround(oldY / mmPerPixel),
            64 + lround(xMm / mmPerPixel), 32 - lround(yMm / mmPerPixel), r);
}

bool writeOled(byte control, const byte *data, byte length) {
  Wire.beginTransmission(oled);
  Wire.write(control);
  Wire.write(data, length);
  return Wire.endTransmission() == 0;
}

bool paint() {
  const byte window[] = {0x21, 0, 127, 0x22, 0, 7};
  if (!writeOled(0x00, window, sizeof(window))) return false;
  for (unsigned offset = 0; offset < sizeof(pixels); offset += 16)
    if (!writeOled(0x40, pixels + offset, 16)) return false;
  return true;
}

void setup() {
  for (byte pin = 7; pin <= 10; ++pin) pinMode(pin, INPUT);
  pinMode(2, INPUT);
  pinMode(3, INPUT);

  attachInterrupt(digitalPinToInterrupt(2), leftEdge, RISING);
  attachInterrupt(digitalPinToInterrupt(3), rightEdge, RISING);

  Wire.begin();
  Wire.setClock(400000);
  delay(40);
  Wire.beginTransmission(0x3C);
  if (Wire.endTransmission() != 0) oled = 0x3D;

  const byte init[] = {0xAE, 0xD5, 0x80, 0xA8, 63, 0xD3, 0, 0x40, 0x8D, 0x14,
                       0x20, 0, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0x7F, 0xD9, 0xF1,
                       0xDB, 0x40, 0xA4, 0xA6, 0xAF};
  writeOled(0x00, init, sizeof(init));

  int startR = lround((brushWidthMm * 0.5f) / mmPerPixel);
  stampBrush(64, 32, startR);
}

void loop() {
  unsigned long now = millis();

  if (now - lastPose >= 20) {
    lastPose = now;
    noInterrupts();
    int16_t l = leftTicks, r = rightTicks;
    leftTicks = rightTicks = 0;
    interrupts();
    if (l || r) integrate(l, r);
  }

  if (dirty && now - lastPaint >= 100) {
    lastPaint = now;
    if (paint()) dirty = false;
  }
}
