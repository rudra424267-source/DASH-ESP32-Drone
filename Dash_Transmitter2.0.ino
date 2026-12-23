// DASH Dual-Display ESP-NOW Transmitter (Fixed Both Joysticks + Smoothed Throttle + Dual Display UI)
// Supports 1.3" SH1106 OLED (0x3C) + 16x2 I2C LCD (0x27) on SDA=21, SCL=22
// Matches DASH_Receiver.ino ControlPacket & TelemetryPacket structs exactly
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <LiquidCrystal_I2C.h>

// --- Displays (Both on I2C: SDA = 21, SCL = 22) ---
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
LiquidCrystal_I2C lcd(0x27, 16, 2); // Change to 0x3F if your LCD uses that address

// --- Transmitter Hardware Pins ---
#define PIN_THROTTLE   35  // Left Joystick Y (Up/Down)
#define PIN_YAW        34  // Left Joystick X (Left/Right)
#define PIN_PITCH      33  // Right Joystick Y (Up/Down) - Fixed swap
#define PIN_ROLL       32  // Right Joystick X (Left/Right) - Fixed swap
#define PIN_TX_VBAT    36  // TX Battery Voltage Divider (if wired)

#define PIN_ARM_SW     25  // Left Black Arm Switch (to GND, INPUT_PULLUP)
#define PIN_BTN_PAGE   14  // Page Cycle Button (switches OLED pages 0 -> 1 -> 2)
#define PIN_BTN_LASER  26  // Laser Toggle Button
#define PIN_BTN_FIND   27  // Buzzer Finder Button (hold)
#define PIN_BTN_GPS    13  // GPS Hold / Rate Toggle Button

const float TX_DIVIDER_RATIO = 2.0;

uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// --- Exact match with DASH_Receiver.ino structs ---
typedef struct {
  int throttle;
  int roll;
  int pitch;
  int yaw;
  bool armed;
  bool laserOn;
  bool finderOn;
  bool gpsHoldMode;
  bool highRate;
} ControlPacket;

typedef struct {
  float escVoltage;
  int escPercent;
  bool armedState;
  float rollDeg;
  float pitchDeg;
  float yawDeg;
  float altMeters;
  uint8_t gpsSats;
  bool gpsFix;
  float homeDistM;
  float lat;
  float lon;
} TelemetryPacket;

ControlPacket txCtrl = {1000, 0, 0, 0, false, false, false, false, false};
TelemetryPacket rxTelem = {0.0, 0, false, 0.0, 0.0, 0.0, 0.0, 0, false, 0.0, 0.0, 0.0};

unsigned long lastSendTime = 0;
unsigned long lastTelemRx  = 0;
unsigned long lastUiTime   = 0;

// UI Page & Toggle State
int currentPage = 0; // 0 = Main Flight, 1 = Sticks/Raw Debug, 2 = GPS/System
bool lastPageBtn  = HIGH;
bool lastLaserBtn = HIGH;
bool lastGpsBtn   = HIGH;

// Center calibration values recorded at startup
int centerYaw = 2048, centerPitch = 2048, centerRoll = 2048;

// Latest raw ADC values for debugging
int rawThr = 0, rawYaw = 0, rawPitch = 0, rawRoll = 0;

// Smoothed throttle state
float smoothThr = 1000.0;

void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  if (len == sizeof(rxTelem)) {
    memcpy(&rxTelem, incomingData, sizeof(rxTelem));
    lastTelemRx = millis();
  }
}

int readAvgADC(int pin, int samples = 8) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(pin);
  }
  return sum / samples;
}

int readMappedAxis(int pin, int center, int maxOut, bool invert, int &rawOut) {
  rawOut = readAvgADC(pin, 6);
  int diff = rawOut - center;
  if (abs(diff) < 130) return 0; // Clean center deadzone
  int val = map(constrain(diff, -2048, 2048), -2048, 2048, -maxOut, maxOut);
  return invert ? -val : val;
}

float readTxBatteryV() {
  long mvSum = 0;
  for (int i = 0; i < 6; i++) mvSum += analogReadMilliVolts(PIN_TX_VBAT);
  return ((mvSum / 6.0) / 1000.0) * TX_DIVIDER_RATIO;
}

void calibrateSticks() {
  long ySum = 0, pSum = 0, rSum = 0;
  for (int i = 0; i < 40; i++) {
    ySum += analogRead(PIN_YAW);
    pSum += analogRead(PIN_PITCH);
    rSum += analogRead(PIN_ROLL);
    delay(5);
  }
  centerYaw   = ySum / 40;
  centerPitch = pSum / 40;
  centerRoll  = rSum / 40;
}

void drawBatteryBar(int x, int y, int w, int h, int percent) {
  u8g2.drawFrame(x, y, w, h);
  u8g2.drawBox(x + w, y + 2, 2, h - 4);
  int fillW = map(constrain(percent, 0, 100), 0, 100, 0, w - 4);
  if (fillW > 0) u8g2.drawBox(x + 2, y + 2, fillW, h - 4);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(PIN_ARM_SW,    INPUT_PULLUP);
  pinMode(PIN_BTN_PAGE,  INPUT_PULLUP);
  pinMode(PIN_BTN_LASER, INPUT_PULLUP);
  pinMode(PIN_BTN_FIND,  INPUT_PULLUP);
  pinMode(PIN_BTN_GPS,   INPUT_PULLUP);

  Wire.begin(21, 22);
  Wire.setClock(400000);

  // Init 1.3" SH1106 OLED
  u8g2.begin();
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_7x13B_tf);
  u8g2.drawStr(14, 28, "DASH TRANSMITTER");
  u8g2.setFont(u8g2_font_5x8_tf);
  u8g2.drawStr(22, 46, "Calibrating sticks...");
  u8g2.sendBuffer();

  // Init 16x2 I2C LCD
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("DASH TX READY   ");
  lcd.setCursor(0, 1);
  lcd.print("WAIT FOR LINK...");

  calibrateSticks();

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) return;
  esp_now_register_recv_cb(OnDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);
}

void loop() {
  // --- Read Buttons (Edge-triggered for toggles & pages) ---
  bool pageBtn  = digitalRead(PIN_BTN_PAGE);
  bool laserBtn = digitalRead(PIN_BTN_LASER);
  bool gpsBtn   = digitalRead(PIN_BTN_GPS);

  if (pageBtn == LOW && lastPageBtn == HIGH) {
    currentPage = (currentPage + 1) % 3;
    delay(40);
  }
  if (laserBtn == LOW && lastLaserBtn == HIGH) {
    txCtrl.laserOn = !txCtrl.laserOn;
    delay(40);
  }
  if (gpsBtn == LOW && lastGpsBtn == HIGH) {
    txCtrl.gpsHoldMode = !txCtrl.gpsHoldMode;
    delay(40);
  }
  lastPageBtn  = pageBtn;
  lastLaserBtn = laserBtn;
  lastGpsBtn   = gpsBtn;

  // --- Read Throttle (16-sample average + exponential filter + deadband) ---
  rawThr = readAvgADC(PIN_THROTTLE, 16);
  int mappedThr = map(constrain(rawThr, 0, 4095), 0, 4095, 1000, 1850);
  if (mappedThr < 1035) mappedThr = 1000;

  smoothThr = (0.85 * smoothThr) + (0.15 * mappedThr);
  if (abs((int)smoothThr - txCtrl.throttle) >= 8 || mappedThr == 1000) {
    txCtrl.throttle = (mappedThr == 1000) ? 1000 : (int)smoothThr;
  }

  // --- Read Yaw, Pitch, Roll ---
  int rateLimit = txCtrl.highRate ? 35 : 25;
  txCtrl.yaw   = readMappedAxis(PIN_YAW,   centerYaw,   80,        false, rawYaw);
  txCtrl.pitch = readMappedAxis(PIN_PITCH, centerPitch, rateLimit, false, rawPitch);
  txCtrl.roll  = readMappedAxis(PIN_ROLL,  centerRoll,  rateLimit, false, rawRoll);

  txCtrl.armed    = (digitalRead(PIN_ARM_SW) == LOW);
  txCtrl.finderOn = (digitalRead(PIN_BTN_FIND) == LOW);

  // --- Send ESP-NOW Packet at 50 Hz ---
  if (millis() - lastSendTime >= 20) {
    lastSendTime = millis();
    esp_now_send(broadcastAddress, (uint8_t *)&txCtrl, sizeof(txCtrl));
  }

  // --- Update Both Displays & Serial Debug every 120ms ---
  if (millis() - lastUiTime >= 120) {
    lastUiTime = millis();
    bool linkOk = (millis() - lastTelemRx) < 600;

    Serial.print("THR(35):"); Serial.print(rawThr);
    Serial.print(" YAW(34):"); Serial.print(rawYaw);
    Serial.print(" PIT(33):"); Serial.print(rawPitch);
    Serial.print(" ROL(32):"); Serial.println(rawRoll);

    float txV = readTxBatteryV();
    int txPct = constrain(map((int)(txV * 1000), 3300, 4200, 0, 100), 0, 100);

    // ===== 1.3" SH1106 OLED =====
    u8g2.clearBuffer();

    // Top Status Bar
    u8g2.setFont(u8g2_font_5x8_tf);
    u8g2.drawBox(0, 0, 128, 11);
    u8g2.setDrawColor(0);
    u8g2.setCursor(2, 9);
    u8g2.print(txCtrl.armed ? "ARM" : "DIS");
    u8g2.setCursor(30, 9);
    u8g2.print(linkOk ? "LINK" : "NO-L");
    u8g2.setCursor(62, 9);
    u8g2.print("P"); u8g2.print(currentPage + 1); u8g2.print("/3");
    u8g2.setCursor(92, 9);
    u8g2.print(rxTelem.escPercent); u8g2.print("%");
    u8g2.setDrawColor(1);

    if (currentPage == 0) {
      // Page 1: Main Flight & Batteries
      u8g2.setFont(u8g2_font_6x10_tf);
      u8g2.setCursor(0, 24);
      u8g2.print("DRN: "); u8g2.print(rxTelem.escVoltage, 2); u8g2.print("V");
      drawBatteryBar(92, 16, 30, 9, rxTelem.escPercent);

      u8g2.setCursor(0, 37);
      u8g2.print("TX : "); u8g2.print(txV, 2); u8g2.print("V");
      drawBatteryBar(92, 29, 30, 9, txPct);

      u8g2.drawHLine(0, 42, 128);
      u8g2.setCursor(0, 53);
      u8g2.print("T:"); u8g2.print(txCtrl.throttle);
      u8g2.print(" Y:"); u8g2.print(txCtrl.yaw);

      u8g2.setCursor(0, 63);
      u8g2.print("R:"); u8g2.print((int)rxTelem.rollDeg);
      u8g2.print(" P:"); u8g2.print((int)rxTelem.pitchDeg);
      u8g2.print(" H:"); u8g2.print((int)rxTelem.yawDeg);
    }
    else if (currentPage == 1) {
      // Page 2: Sticks, Raw ADC Debug & Options
      u8g2.setFont(u8g2_font_5x8_tf);
      u8g2.setCursor(0, 22);
      u8g2.print("MAP P:"); u8g2.print(txCtrl.pitch);
      u8g2.print(" R:"); u8g2.print(txCtrl.roll);
      u8g2.print(" Y:"); u8g2.print(txCtrl.yaw);

      u8g2.setCursor(0, 33);
      u8g2.print("RAW T35:"); u8g2.print(rawThr);
      u8g2.print(" Y34:"); u8g2.print(rawYaw);

      u8g2.setCursor(0, 44);
      u8g2.print("RAW P33:"); u8g2.print(rawPitch);
      u8g2.print(" R32:"); u8g2.print(rawRoll);

      u8g2.setCursor(0, 57);
      u8g2.print("LAS:"); u8g2.print(txCtrl.laserOn ? "ON " : "OFF");
      u8g2.print(" GPS:"); u8g2.print(txCtrl.gpsHoldMode ? "HLD" : "MAN");
      u8g2.print(" FND:"); u8g2.print(txCtrl.finderOn ? "1" : "0");
    }
    else {
      // Page 3: GPS & Altitude
      u8g2.setFont(u8g2_font_6x10_tf);
      u8g2.setCursor(0, 24);
      u8g2.print("SAT: "); u8g2.print(rxTelem.gpsSats);
      u8g2.print(rxTelem.gpsFix ? " [FIX]" : " [NO ]");

      u8g2.setCursor(0, 37);
      u8g2.print("ALT: "); u8g2.print(rxTelem.altMeters, 1); u8g2.print("m");

      u8g2.setCursor(0, 50);
      u8g2.print("DST: "); u8g2.print(rxTelem.homeDistM, 1); u8g2.print("m");
      u8g2.setCursor(0, 62);
      u8g2.print("RATE:"); u8g2.print(txCtrl.highRate ? "HIGH" : "NORM");
    }
    u8g2.sendBuffer();

    // ===== 16x2 I2C LCD (Always shows live compact status) =====
    lcd.setCursor(0, 0);
    lcd.print(txCtrl.armed ? "ARM " : "DIS ");
    lcd.print(linkOk ? "LK " : "-- ");
    lcd.print("B:"); lcd.print(rxTelem.escPercent); lcd.print("%   ");

    lcd.setCursor(0, 1);
    lcd.print("R"); lcd.print((int)rxTelem.rollDeg);
    lcd.print(" P"); lcd.print((int)rxTelem.pitchDeg);
    lcd.print(" T"); lcd.print(txCtrl.throttle); lcd.print("   ");
  }
}
