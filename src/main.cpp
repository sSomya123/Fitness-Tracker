#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include "MAX30105.h"
#include "heartRate.h"
#include "StepDetector.h"

constexpr uint8_t SDA_PIN = 8;
constexpr uint8_t SCL_PIN = 9;
constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t BTN_PIN = 0;  // Onboard BOOT button

// --------------------------------------------------------------------------------
// 1. ANIMATION BITMAPS
// --------------------------------------------------------------------------------
const unsigned char runner_A[] U8X8_PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x00, 0x0C, 0x00, 0xFC, 0x01,
  0xFC, 0x00, 0x0C, 0x00, 0x4C, 0x06, 0xCC, 0x19, 0x80, 0x30, 0x00, 0x30,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};
const unsigned char runner_B[] U8X8_PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x00, 0x18, 0x00, 0x3E, 0x00,
  0x18, 0x00, 0x18, 0x00, 0x18, 0x0C, 0x2C, 0x0C, 0x06, 0x0C, 0x06, 0x06,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

// --------------------------------------------------------------------------------
// 2. HARDWARE & DETECTOR OBJECTS
// --------------------------------------------------------------------------------
// Use SH1106 for 1.3" OLEDs, or uncomment SSD1306 below for 0.96" OLEDs:
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
// U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);

MAX30105 particleSensor;
AdaptiveDetector adaptive;

const float LEVELS[] = {0.10f, 0.15f, 0.25f};  // High, Medium, Low sensitivity (g)
const char* NAMES[] = {"HIGH", "MED", "LOW"};
int level = 1;

// --------------------------------------------------------------------------------
// 3. STATE VARIABLES
// --------------------------------------------------------------------------------
int hours = 23;
int minutes = 37;
int seconds = 0;

bool mpuOk = false;
bool animState = false;
bool screenOn = true;
uint32_t lastActive = 0;

const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
uint32_t lastBeat = 0;
float beatsPerMinute = 0;
int beatAvg = 0;

int waveBuffer[128];
int wavePhase = 0;

// --------------------------------------------------------------------------------
// 4. MPU6050 & DISPLAY HELPERS
// --------------------------------------------------------------------------------
bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readMag(float& mag) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return false;

  float sum = 0.0f;
  for (int i = 0; i < 3; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    float v = (int16_t)((hi << 8) | lo) / 16384.0f;  // +/-2g scale -> units in g
    sum += v * v;
  }
  mag = sqrtf(sum);
  return true;
}

void setScreen(bool on) {
  if (on == screenOn) return;
  screenOn = on;
  u8g2.setPowerSave(on ? 0 : 1);
}

// Short press BOOT (GPIO 0): cycle sensitivity | Hold 1s: reset step count
void handleButton(uint32_t now) {
  static bool was = false, done = false, wake = false;
  static uint32_t t0 = 0;

  bool down = (digitalRead(BTN_PIN) == LOW);
  if (down && !was) {
    t0 = now;
    done = false;
    wake = !screenOn;
    lastActive = now;
  }
  if (down && !done && !wake && (now - t0 > 1000)) {
    adaptive.reset();
    done = true;
  }
  if (!down && was && !done && !wake && (now - t0 > 30)) {
    level = (level + 1) % 3;
    adaptive.minSwing = LEVELS[level];
    lastActive = now;
  }
  was = down;
}

void drawClockScreen() {
  u8g2.clearBuffer();

  if (animState) u8g2.drawXBMP(5, 0, 16, 16, runner_A);
  else u8g2.drawXBMP(5, 0, 16, 16, runner_B);

  u8g2.setFont(u8g2_font_ncenB08_tr);
  char stepStr[20];
  if (mpuOk) snprintf(stepStr, sizeof(stepStr), "%lu Steps", (unsigned long)adaptive.steps);
  else snprintf(stepStr, sizeof(stepStr), "IMU Err");

  int stepWidth = u8g2.getStrWidth(stepStr);
  u8g2.drawStr(125 - stepWidth, 12, stepStr);

  u8g2.drawLine(0, 18, 128, 18);

  int displayHour = hours;
  const char* am_pm = "AM";
  if (hours >= 12) {
    am_pm = "PM";
    if (hours > 12) displayHour -= 12;
  }
  if (displayHour == 0) displayHour = 12;

  u8g2.setFont(u8g2_font_helvB18_tf);
  char timeStr[10];
  snprintf(timeStr, sizeof(timeStr), "%02d:%02d", displayHour, minutes);
  int timeWidth = u8g2.getStrWidth(timeStr);
  u8g2.drawStr((128 - timeWidth) / 2, 45, timeStr);

  u8g2.setFont(u8g2_font_ncenB08_tr);
  char sensStr[16];
  snprintf(sensStr, sizeof(sensStr), "Sens:%s", NAMES[level]);
  u8g2.drawStr(5, 62, sensStr);
  u8g2.drawStr(105, 62, am_pm);

  u8g2.sendBuffer();
}

void drawHeartRateScreen() {
  u8g2.clearBuffer();

  for (int i = 0; i < 127; i++) {
    waveBuffer[i] = waveBuffer[i + 1];
  }

  int baseLine = 45;
  int newY = baseLine;

  if (wavePhase > 0) {
    switch (wavePhase) {
      case 1: newY = baseLine - 5; break;
      case 2: newY = baseLine + 5; break;
      case 3: newY = baseLine - 20; break;
      case 4: newY = baseLine + 15; break;
      case 5: newY = baseLine - 5; break;
      case 6: newY = baseLine; break;
    }
    wavePhase++;
    if (wavePhase > 6) wavePhase = 0;
  } else {
    newY = baseLine + random(-2, 2);
  }

  waveBuffer[127] = newY;

  for (int i = 0; i < 127; i++) {
    u8g2.drawLine(i, waveBuffer[i], i + 1, waveBuffer[i + 1]);
  }

  u8g2.setFont(u8g2_font_ncenB08_tr);
  u8g2.drawStr(0, 12, "Heart Rate");

  char buffer[12];
  if (beatAvg > 0) snprintf(buffer, sizeof(buffer), "%d BPM", beatAvg);
  else snprintf(buffer, sizeof(buffer), "---");

  int w = u8g2.getStrWidth(buffer);
  u8g2.drawStr(128 - w, 12, buffer);

  u8g2.sendBuffer();
}

// --------------------------------------------------------------------------------
// 5. SETUP
// --------------------------------------------------------------------------------
void setup() {
  delay(50);
  neopixelWrite(38, 0, 0, 0);

  Serial.begin(115200);
  pinMode(BTN_PIN, INPUT_PULLUP);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);

  u8g2.begin();

  for (int i = 0; i < 128; i++) {
    waveBuffer[i] = 45;
  }

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found at 0x57.");
  } else {
    particleSensor.setup();
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeGreen(0);
  }

  mpuOk = writeReg(0x6B, 0x00) &&  // Wake MPU6050
          writeReg(0x1A, 0x04) &&  // ~21 Hz low-pass filter
          writeReg(0x1C, 0x00);    // +/-2g full-scale range

  if (!mpuOk) {
    Serial.println("MPU6050 not found at 0x68.");
  } else {
    Serial.println("MPU6050 initialized at 0x68.");
  }

  lastActive = millis();
}

// --------------------------------------------------------------------------------
// 6. MAIN LOOP
// --------------------------------------------------------------------------------
void loop() {
  static uint32_t lastClockTick = 0;
  static uint32_t lastSample = 0;
  static uint32_t lastDisplayTime = 0;
  uint32_t now = millis();

  // --- A. CLOCK COUNTING ---
  if (now - lastClockTick >= 1000) {
    lastClockTick = now;
    seconds++;
    if (seconds > 59) { seconds = 0; minutes++; }
    if (minutes > 59) { minutes = 0; hours++; }
    if (hours > 23) { hours = 0; }
  }

  // --- B. STEP COUNTING AT 50 Hz ---
  if (now - lastSample >= 20) {
    lastSample = now;
    float mag = 0.0f;
    mpuOk = readMag(mag);
    if (mpuOk) {
      uint32_t before = adaptive.steps;
      adaptive.update(mag, now);
      if (adaptive.steps != before) {
        animState = !animState;
        lastActive = now;
      }
    }
  }

  // --- C. BUTTON & OLED POWER MANAGEMENT ---
  handleButton(now);

  // --- D. MAX30102 & SCREEN RENDERING ---
  long irValue = particleSensor.getIR();

  if (irValue < 50000) {
    beatAvg = 0;
    rateSpot = 0;
    memset(rates, 0, sizeof(rates));
    wavePhase = 0;

    setScreen(now - lastActive < 30000);
    if (screenOn && (now - lastDisplayTime > 100)) {
      drawClockScreen();
      lastDisplayTime = now;
    }
  } else {
    lastActive = now;
    setScreen(true);

    if (checkForBeat(irValue)) {
      uint32_t delta = now - lastBeat;
      lastBeat = now;
      beatsPerMinute = 60.0f / (delta / 1000.0f);

      if (beatsPerMinute < 255 && beatsPerMinute > 20) {
        rates[rateSpot++] = (byte)beatsPerMinute;
        rateSpot %= RATE_SIZE;
        beatAvg = 0;
        for (byte x = 0; x < RATE_SIZE; x++) {
          beatAvg += rates[x];
        }
        beatAvg /= RATE_SIZE;
      }

      if (wavePhase == 0) {
        wavePhase = 1;
      }
    }

    if (now - lastDisplayTime > 40) {
      drawHeartRateScreen();
      lastDisplayTime = now;
    }
  }
}
