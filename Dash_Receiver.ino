// DASH Drone ESP32 — Complete Receiver (Fixed Idle Spin + Verified IMU Signs + 44Hz DLPF + Stick Calibration)
#include <esp_now.h>
#include <WiFi.h>
#include <Wire.h>

// --- DASH Hardware Pins ---
#define PIN_M1_FR  14  // Front-Right (CCW)
#define PIN_M2_RL  26  // Rear-Left   (CCW)
#define PIN_M3_FL  13  // Front-Left  (CW)
#define PIN_M4_RR  27  // Rear-Right  (CW)
#define VBAT_PIN   34  // 10k + 10k Voltage Divider
#define BUZZER_PIN 18  // Broken out for later
#define LASER_PIN  19  // Broken out for later

const float DIVIDER_RATIO = 2.0;
const int PWM_FREQ = 50;
const int PWM_RES  = 16;

// <--- CHANGE THESE TWO LINES FOR MANUAL TRIM --->
const float PITCH_TRIM_DEG = -5.0;  // Backward drift (toward GPS) -> change to -2.0, -3.0, -4.0
const float ROLL_TRIM_DEG  = -2.5;  // Left drift -> +1.0 to +2.0 | Right drift -> -1.0 to -2.0

uint8_t broadcastAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// --- Exact match with Transmitter structs ---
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

ControlPacket rxCtrl = {1000, 0, 0, 0, false, false, false, false, false};
TelemetryPacket txTelem = {0.0, 0, false, 0.0, 0.0, 0.0, 0.0, 0, false, 0.0, 0.0, 0.0};

unsigned long lastPacketTime = 0, lastTelemTime = 0, lastLoopMicros = 0;
unsigned long calHoldStart = 0;
bool calTriggered = false;

// --- MPU6050 Variables ---
const int MPU_ADDR = 0x68;
float gyroX = 0, gyroY = 0, gyroZ = 0;
float gyroXOffset = 0, gyroYOffset = 0, gyroZOffset = 0;
float accRollOffset = 0, accPitchOffset = 0;
float estRoll = 0, estPitch = 0, estYaw = 0;

// Gentler PID Gains tuned for low-inertia ~151g 1S 1503 quadcopter
float Kp_angle = 1.6;
float Ki_angle = 0.45;
float Kd_rate  = 0.25;
float Kp_yaw   = 1.2;

float rollIntegral  = 0.0;
float pitchIntegral = 0.0;

uint32_t usToDuty(int us) {
  return (uint32_t)((us / 20000.0) * 65535.0);
}

void writeMotors(int m1, int m2, int m3, int m4) {
  ledcWrite(PIN_M1_FR, usToDuty(constrain(m1, 1000, 2000)));
  ledcWrite(PIN_M2_RL, usToDuty(constrain(m2, 1000, 2000)));
  ledcWrite(PIN_M3_FL, usToDuty(constrain(m3, 1000, 2000)));
  ledcWrite(PIN_M4_RR, usToDuty(constrain(m4, 1000, 2000)));
}

void stopAllMotors() {
  rollIntegral = 0.0;
  pitchIntegral = 0.0;
  writeMotors(1000, 1000, 1000, 1000);
}

void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  if (len == sizeof(rxCtrl)) {
    memcpy(&rxCtrl, incomingData, sizeof(rxCtrl));
    lastPacketTime = millis();
  }
}

void calibrateIMU() {
  long gxSum = 0, gySum = 0, gzSum = 0;
  double pitchSum = 0, rollSum = 0;

  for (int i = 0; i < 200; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, 14, true);

    int16_t ax = Wire.read() << 8 | Wire.read();
    int16_t ay = Wire.read() << 8 | Wire.read();
    int16_t az = Wire.read() << 8 | Wire.read();
    Wire.read(); Wire.read();
    int16_t gx = Wire.read() << 8 | Wire.read();
    int16_t gy = Wire.read() << 8 | Wire.read();
    int16_t gz = Wire.read() << 8 | Wire.read();

    float accX = ax / 16384.0;
    float accY = ay / 16384.0;
    float accZ = az / 16384.0;

    pitchSum += atan2(-accY, sqrt(accX * accX + accZ * accZ)) * 57.2958;
    rollSum  += atan2( accX, sqrt(accY * accY + accZ * accZ)) * 57.2958;

    gxSum += gx;
    gySum += gy;
    gzSum += gz;
    delay(3);
  }

  gyroXOffset    = (gxSum / 200.0) / 131.0;
  gyroYOffset    = (gySum / 200.0) / 131.0;
  gyroZOffset    = (gzSum / 200.0) / 131.0;
  accPitchOffset = pitchSum / 200.0;
  accRollOffset  = rollSum / 200.0;

  estRoll  = 0.0;
  estPitch = 0.0;
  estYaw   = 0.0;
  rollIntegral  = 0.0;
  pitchIntegral = 0.0;
}

void initMPU6050() {
  Wire.begin(21, 22);
  Wire.setClock(400000);

  // Wake up MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  delay(50);

  // Enable 44Hz Digital Low-Pass Filter (DLPF = 3) to block 1503 motor vibration drift
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission(true);
  delay(50);

  calibrateIMU();
}

void updateIMU(float dt) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);

  int16_t ax = Wire.read() << 8 | Wire.read();
  int16_t ay = Wire.read() << 8 | Wire.read();
  int16_t az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  int16_t gx = Wire.read() << 8 | Wire.read();
  int16_t gy = Wire.read() << 8 | Wire.read();
  int16_t gz = Wire.read() << 8 | Wire.read();

  float accX = ax / 16384.0;
  float accY = ay / 16384.0;
  float accZ = az / 16384.0;

  float accPitch = (atan2(-accY, sqrt(accX * accX + accZ * accZ)) * 57.2958) - accPitchOffset;
  float accRoll  = (atan2( accX, sqrt(accY * accY + accZ * accZ)) * 57.2958) - accRollOffset;

  float rawGyroX = (gx / 131.0) - gyroXOffset;
  float rawGyroY = (gy / 131.0) - gyroYOffset;
  float rawGyroZ = (gz / 131.0) - gyroZOffset;

  gyroX = -rawGyroY; // Roll rate
  gyroY = -rawGyroX; // Pitch rate
  gyroZ = -rawGyroZ; // Yaw rate

  if (abs(gyroZ) < 0.4) gyroZ = 0.0;

  estRoll  = 0.98 * (estRoll + gyroX * dt) + 0.02 * accRoll;
  estPitch = 0.98 * (estPitch + gyroY * dt) + 0.02 * accPitch;
  estYaw  += gyroZ * dt;
  if (estYaw > 180) estYaw -= 360;
  if (estYaw < -180) estYaw += 360;
}

float readBatteryVoltage() {
  long mvSum = 0;
  for (int i = 0; i < 8; i++) mvSum += analogReadMilliVolts(VBAT_PIN);
  return ((mvSum / 8.0) / 1000.0) * DIVIDER_RATIO;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LASER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LASER_PIN, LOW);

  ledcAttach(PIN_M1_FR, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_M2_RL, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_M3_FL, PWM_FREQ, PWM_RES);
  ledcAttach(PIN_M4_RR, PWM_FREQ, PWM_RES);
  stopAllMotors();

  initMPU6050();

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) return;
  esp_now_register_recv_cb(OnDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  esp_now_add_peer(&peerInfo);

  lastLoopMicros = micros();
}

void loop() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastLoopMicros) / 1000000.0;
  if (dt <= 0 || dt > 0.05) dt = 0.004;
  lastLoopMicros = nowMicros;

  updateIMU(dt);

  bool linkAlive = (millis() - lastPacketTime) < 400;
  bool isArmed = linkAlive && rxCtrl.armed;

  // Hold BOTH sticks Down-Left while disarmed for 1 sec to zero R, P, Y
  if (!isArmed && linkAlive && rxCtrl.yaw < -65 && rxCtrl.pitch < -12 && rxCtrl.roll < -12) {
    if (calHoldStart == 0) calHoldStart = millis();
    if (!calTriggered && (millis() - calHoldStart > 1000)) {
      calibrateIMU();
      calTriggered = true;
      lastLoopMicros = micros();
    }
  } else {
    calHoldStart = 0;
    calTriggered = false;
  }

  digitalWrite(LASER_PIN, (linkAlive && rxCtrl.laserOn) ? HIGH : LOW);
  digitalWrite(BUZZER_PIN, (linkAlive && rxCtrl.finderOn) ? HIGH : LOW);

  // FIXED: Strict idle cutoff (1060) and removed yawActiveAtIdle so motors stay OFF at idle
  bool throttleActive = (rxCtrl.throttle >= 1060);

  if (!isArmed || !throttleActive) {
    stopAllMotors();
  } else {
    float targetRoll  = rxCtrl.roll + ROLL_TRIM_DEG;
    float targetPitch = rxCtrl.pitch + PITCH_TRIM_DEG;

    float rollErr  = targetRoll - estRoll;
    float pitchErr = targetPitch - estPitch;

    if (rxCtrl.throttle > 1150) {
      rollIntegral  = constrain(rollIntegral + rollErr * dt, -20.0, 20.0);
      pitchIntegral = constrain(pitchIntegral + pitchErr * dt, -20.0, 20.0);
    } else {
      rollIntegral  = 0.0;
      pitchIntegral = 0.0;
    }

    float rollOut  = (Kp_angle * rollErr)  + (Ki_angle * rollIntegral)  - (Kd_rate * gyroX);
    float pitchOut = (Kp_angle * pitchErr) + (Ki_angle * pitchIntegral) - (Kd_rate * gyroY);
    float yawOut   = Kp_yaw * (rxCtrl.yaw - gyroZ);

    int base = constrain(rxCtrl.throttle, 1060, 1850);

    int m1_FR = base - rollOut + pitchOut + yawOut;
    int m2_RL = base + rollOut - pitchOut + yawOut;
    int m3_FL = base + rollOut + pitchOut - yawOut;
    int m4_RR = base - rollOut - pitchOut - yawOut;

    writeMotors(m1_FR, m2_RL, m3_FL, m4_RR);
  }

  // Send Telemetry to Transmitter every 200ms
  if (millis() - lastTelemTime >= 200) {
    lastTelemTime = millis();
    txTelem.escVoltage = readBatteryVoltage();
    int mv = (int)(txTelem.escVoltage * 1000);
    txTelem.escPercent = constrain(map(mv, 3300, 4200, 0, 100), 0, 100);
    txTelem.armedState = isArmed;
    txTelem.rollDeg    = estRoll;
    txTelem.pitchDeg   = estPitch;
    txTelem.yawDeg     = estYaw;
    txTelem.altMeters  = 0.0;
    txTelem.gpsSats    = 0;
    txTelem.gpsFix     = false;
    txTelem.homeDistM  = 0.0;
    txTelem.lat        = 0.0;
    txTelem.lon        = 0.0;

    esp_now_send(broadcastAddress, (uint8_t *)&txTelem, sizeof(txTelem));
  }

  // Fast CSV telemetry for real-time 3D viewer (every 15ms = ~66 Hz)
  static unsigned long lastPlot = 0;
  if (millis() - lastPlot >= 15) {
    lastPlot = millis();
    Serial.print(estPitch, 1); Serial.print(',');
    Serial.print(estRoll, 1);  Serial.print(',');
    Serial.print(estYaw, 1);   Serial.print(',');
    Serial.print(gyroX, 1);    Serial.print(',');
    Serial.print(gyroY, 1);    Serial.print(',');
    Serial.println(gyroZ, 1);
  }
}
