// CASA0016 Study Environment Monitor + Focus Timer
// Board: Arduino MKR WiFi 1010 (3.3 V logic)
//
// Libraries (Library Manager): Adafruit SSD1306, Adafruit GFX, Adafruit BME280,
//                              Adafruit Unified Sensor, "TM1637" by Avishay Orpaz
//
// Pin table
//   D0  green LED (via 220-330 ohm)      D7  encoder A (CLK)
//   D1  yellow LED (via 220-330 ohm)     A2  encoder B (DT)
//   D2  HC-SR04 TRIG                     D9  encoder switch (to GND)
//   D3  LDR module DO                    D10 TM1637 DIO
//   D4  HC-SR04 ECHO (1k/2k divider)     A1  red LED (via 220-330 ohm)
//   D5  TM1637 CLK
//   D11 SDA (OLED 0x3C, BME280 0x76)     D12 SCL
//
// OLED layout: rows 0-15 are the yellow band (one size-2 header line only),
// rows 16-63 are the blue band. No text crosses the y = 16 boundary.

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_BME280.h>
#include <TM1637Display.h>

// ---------------- pins ----------------
const int TRIG_PIN = 2;
const int LDR_PIN  = 3;
const int ECHO_PIN = 4;
const int TM_CLK   = 5;
const int TM_DIO   = 10;
const int ENC_A    = 7;
const int ENC_B    = A2;
const int ENC_SW   = 9;
const int LED_GREEN  = 0;
const int LED_YELLOW = 1;
const int LED_RED    = A4;

// ---------------- settings ----------------
const unsigned long ABSENT_DELAY_MS = 10000;  // away this long -> pause
const float NEAR_CM = 5.0;                    // closer than this is ignored
const float FAR_CM  = 70.0;                   // farther than this means "not here"
const bool LDR_GOOD_WHEN_LOW = true;          // flip if light status is reversed
const bool ENC_REVERSE = false;               // flip if knob direction is reversed
const int MIN_SET = 1, MAX_SET = 99;          // minutes
const unsigned long ENV_PERIOD_MS = 2000;

// IDLE = environment monitor mode, other states = study (timer) mode
enum State { IDLE, SETTING, RUNNING, PAUSED, DONE };
State state = IDLE;

Adafruit_SSD1306 oled(128, 64, &Wire, -1);
Adafruit_BME280 bme;
TM1637Display seg(TM_CLK, TM_DIO);

// ---------------- encoder (interrupt driven) ----------------
volatile int8_t encDelta = 0;
volatile int8_t encSub = 0;
volatile uint8_t encState = 0;
const int8_t ENC_TABLE[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void encISR() {
  encState = ((encState << 2) | (digitalRead(ENC_A) << 1) | digitalRead(ENC_B)) & 0x0F;
  encSub += ENC_TABLE[encState];
  if (encSub >= 4)       { encDelta++; encSub = 0; }
  else if (encSub <= -4) { encDelta--; encSub = 0; }
}

int readEncoder() {
  noInterrupts();
  int d = encDelta;
  encDelta = 0;
  interrupts();
  return ENC_REVERSE ? -d : d;
}

// ---------------- button ----------------
bool buttonPressed() {
  static bool lastRaw = HIGH;
  static bool stable = HIGH;
  static unsigned long lastChange = 0;
  bool raw = digitalRead(ENC_SW);
  if (raw != lastRaw) { lastChange = millis(); lastRaw = raw; }
  if (millis() - lastChange > 40 && raw != stable) {
    stable = raw;
    if (stable == LOW) return true;
  }
  return false;
}

// ---------------- data ----------------
float temperature = 0, humidity = 0, pressure = 0;
bool lightGood = true;
bool present = true;
unsigned long lastSeen = 0;

int setMinutes = 25;
long remainingMs = 0;
unsigned long lastTick = 0;

// ---------------- sensors ----------------
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 25000);
  if (us == 0) return -1;
  return us * 0.0343f / 2.0f;
}

void updatePresence() {
  static unsigned long lastRead = 0;
  static unsigned long lastPrint = 0;
  if (millis() - lastRead < 100) return;
  lastRead = millis();

  float d = readDistanceCm();
  bool inRange = (d > NEAR_CM && d < FAR_CM);
  if (inRange) {
    lastSeen = millis();
    present = true;
  } else if (millis() - lastSeen > ABSENT_DELAY_MS) {
    present = false;
  }

  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.print("dist_cm=");
    Serial.print(d, 1);
    Serial.print(" present=");
    Serial.println(present ? "YES" : "NO");
  }
}

void updateEnvironment() {
  static unsigned long last = 0;
  if (last != 0 && millis() - last < ENV_PERIOD_MS) return;
  last = millis();
  temperature = bme.readTemperature();
  humidity = bme.readHumidity();
  pressure = bme.readPressure() / 100.0f;
  bool raw = digitalRead(LDR_PIN);
  lightGood = LDR_GOOD_WHEN_LOW ? (raw == LOW) : (raw == HIGH);
  Serial.print("T=");  Serial.print(temperature, 1);
  Serial.print(" H=");  Serial.print(humidity, 1);
  Serial.print(" P=");  Serial.print(pressure, 1);
  Serial.print(" light=");  Serial.println(lightGood ? "GOOD" : "DARK");
}

// ---------------- TM1637 (time) ----------------
void showTime(long totalSeconds, bool colon) {
  int mm = totalSeconds / 60;
  int ss = totalSeconds % 60;
  seg.showNumberDecEx(mm * 100 + ss, colon ? 0b01000000 : 0, true);
}

void updateTimeDisplay() {
  bool blinkFast = (millis() / 500) % 2;
  switch (state) {
    case IDLE: {
      const uint8_t dashes[] = {SEG_G, SEG_G, SEG_G, SEG_G};
      seg.setSegments(dashes);
      break;
    }
    case SETTING:
      showTime((long)setMinutes * 60, true);
      break;
    case RUNNING:
      showTime((remainingMs + 999) / 1000, blinkFast);
      break;
    case PAUSED:
      if (blinkFast) showTime((remainingMs + 999) / 1000, true);
      else seg.clear();
      break;
    case DONE:
      if (blinkFast) showTime(0, true);
      else seg.clear();
      break;
  }
}

// ---------------- LEDs ----------------
void updateLeds() {
  bool blink = (millis() / 500) % 2;
  digitalWrite(LED_GREEN,  state == RUNNING);
  digitalWrite(LED_YELLOW, state == PAUSED || (state == SETTING && blink));
  digitalWrite(LED_RED,    state == DONE && blink);
}

// ---------------- OLED ----------------
// Yellow band header: size 2 text at y = 0 occupies rows 0-15 only.
void drawHeader(const char* text) {
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  oled.print(text);
}

// Blue band: temperature and humidity in size 3, small status text on the right.
void drawEnvBig() {
  oled.setTextSize(3);
  oled.setCursor(0, 17);
  oled.print(temperature, 1);
  oled.print("C");
  oled.setCursor(0, 41);
  oled.print((int)(humidity + 0.5f));
  oled.print("%");

  oled.setTextSize(1);
  oled.setCursor(66, 46);
  oled.print(present ? "Desk:HERE" : "Desk:AWAY");
  oled.setCursor(66, 55);
  oled.print(lightGood ? "Light OK" : "Light DARK");
}

// Environment monitor mode
void drawIdle() {
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  oled.print((int)(pressure + 0.5f));
  oled.print("hPa");
  drawEnvBig();
}

// Study mode screens
void drawSetting() {
  drawHeader("SET TIMER");
  oled.setTextSize(6);
  oled.setCursor(0, 17);
  oled.print(setMinutes);
  oled.setTextSize(1);
  oled.setCursor(80, 20);
  oled.print("Turn:set");
  oled.setCursor(80, 30);
  oled.print("Press:go");
  oled.setTextSize(2);
  oled.setCursor(setMinutes >= 10 ? 80 : 44, 46);
  oled.print("min");
}

void drawRunning() {
  // If the person has just left, the header becomes a countdown to pause
  unsigned long away = millis() - lastSeen;
  if (away > 1500 && away < ABSENT_DELAY_MS) {
    int left = (ABSENT_DELAY_MS - away + 999) / 1000;
    oled.setTextSize(2);
    oled.setCursor(0, 0);
    oled.print("Away ");
    oled.print(left);
    oled.print("s");
  } else {
    drawHeader("FOCUS");
  }
  drawEnvBig();
}

void drawPaused() {
  drawHeader("PAUSED");
  drawEnvBig();
}

void drawDone() {
  drawHeader("TIME UP");
  oled.setTextSize(4);
  oled.setCursor(0, 18);
  oled.print("DONE!");
  oled.setTextSize(2);
  oled.setCursor(0, 48);
  oled.print("Press knob");
}

void updateOled() {
  static unsigned long last = 0;
  if (millis() - last < 100) return;
  last = millis();
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  switch (state) {
    case IDLE:    drawIdle();    break;
    case SETTING: drawSetting(); break;
    case RUNNING: drawRunning(); break;
    case PAUSED:  drawPaused();  break;
    case DONE:    drawDone();    break;
  }
  oled.display();
}

// ---------------- state machine ----------------
void updateState() {
  bool pressed = buttonPressed();
  int turn = readEncoder();

  switch (state) {
    case IDLE:
      if (pressed) state = SETTING;
      break;

    case SETTING:
      if (turn != 0) setMinutes = constrain(setMinutes + turn, MIN_SET, MAX_SET);
      if (pressed) {
        remainingMs = (long)setMinutes * 60000L;
        lastTick = millis();
        state = present ? RUNNING : PAUSED;
      }
      break;

    case RUNNING: {
      unsigned long now = millis();
      remainingMs -= (long)(now - lastTick);
      lastTick = now;
      if (remainingMs <= 0) { remainingMs = 0; state = DONE; }
      else if (pressed) state = IDLE;
      else if (!present) state = PAUSED;
      break;
    }

    case PAUSED:
      lastTick = millis();
      if (pressed) state = IDLE;
      else if (present) state = RUNNING;
      break;

    case DONE:
      if (pressed) state = IDLE;
      break;
  }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LDR_PIN, INPUT);
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), encISR, CHANGE);

  seg.setBrightness(5);
  seg.clear();

  Wire.begin();
  Wire.setClock(400000);   // faster I2C so OLED refresh blocks less
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) Serial.println("OLED not found");
  if (!bme.begin(0x76)) Serial.println("BME280 not found");

  lastSeen = millis();
  updateEnvironment();
}

void loop() {
  updatePresence();
  updateEnvironment();
  updateState();
  updateTimeDisplay();
  updateLeds();
  updateOled();
}