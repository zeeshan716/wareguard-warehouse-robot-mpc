/*
 * WareGuard CEP - Step 3: ESP32-S3 Wi-Fi UDP Bridge + Closed-Loop Wheel Control
 *
 * Receives: "CMD,<v_mps>,<omega_rps>" from MATLAB over Wi-Fi UDP (port 8888)
 * Returns : "TEL,<encL_avg>,<encR_avg>,<yaw_rad>,<dist_m>" back to MATLAB (10 Hz)
 * Safety  : Watchdog immediately stops all motors if no command arrives for > 500 ms.
 *
 * Hardware (FYP Car + HC-SR04):
 *   L298N   : IN1=4, IN2=5 (Left), IN3=6, IN4=7 (Right) - direct PWM
 *   MPU6050 : SDA=8, SCL=9
 *   HC-SR04 : TRIG=10, ECHO=11 (powered at 3.3V -> direct ECHO, no divider needed)
 *   Encoders: FL(38,39), FR(40,41), RL(42,1), RR(2,3) @ 1200 counts/m
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include "secrets.h"

// =========================================================================
// 1. Hardware Pin Mapping & Robot Geometry
// =========================================================================
// Motor Driver Pins (Verified via Pre-Flight Test: GPIO 6/7 = Left, GPIO 4/5 = Right)
const int IN1 = 6;  // Left Forward PWM
const int IN2 = 7;  // Left Reverse PWM
const int IN3 = 4;  // Right Forward PWM
const int IN4 = 5;  // Right Reverse PWM

const int I2C_SDA  = 8;
const int I2C_SCL  = 9;
const int TRIG_PIN = 10;
const int ECHO_PIN = 11;

const int ENC1_A = 38, ENC1_B = 39; // Front Left
const int ENC2_A = 40, ENC2_B = 41; // Front Right
const int ENC3_A = 42, ENC3_B = 1;  // Rear Left
const int ENC4_A = 2,  ENC4_B = 3;  // Rear Right

const float TRACK_WIDTH      = 0.202f;  // 20.2 cm measured wheel-to-wheel
const float COUNTS_PER_METER = 1200.0f; // From FYP calibration
const unsigned long WATCHDOG_TIMEOUT_MS = 1000; // Test 4: Wi-Fi-loss STOP (tolerant to ZONG jitter)

// =========================================================================
// 2. Globals: Wi-Fi UDP, Encoders, MPU6050, Wheel Speed PI
// =========================================================================
WiFiUDP udp;
IPAddress matlabIP;
uint16_t  matlabPort = 0;
bool      hasMatlabPeer = false;

uint8_t mpuAddr   = 0x68;
bool    mpuOK     = false;
float   gyroZBias = 0.0f; // deg/s bias
float   yawRad    = 0.0f;
unsigned long lastImuUs = 0;

bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t count, uint8_t* dest) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t got = Wire.requestFrom((int)addr, (int)count, (int)true);
  if (got != count) return false;
  for (uint8_t i = 0; i < count; i++) dest[i] = Wire.read();
  return true;
}

bool initUniversalMPU() {
  uint8_t addrs[2] = {0x68, 0x69};
  for (int i = 0; i < 2; i++) {
    uint8_t who = 0xFF;
    if (i2cReadBytes(addrs[i], 0x75, 1, &who) && who != 0x00 && who != 0xFF) {
      mpuAddr = addrs[i];
      i2cWriteReg(mpuAddr, 0x6B, 0x80); // Reset IMU registers cleanly
      delay(100);
      i2cWriteReg(mpuAddr, 0x6B, 0x01); // Wake up, PLL clock
      delay(50);
      i2cWriteReg(mpuAddr, 0x1A, 0x04); // DLPF ~20 Hz
      i2cWriteReg(mpuAddr, 0x1B, 0x00); // Gyro +/-250 deg/s (131.0 LSB/deg/s)
      Serial.printf("IMU detected at 0x%02X (WHO_AM_I = 0x%02X)\n", mpuAddr, who);
      return true;
    }
  }
  Serial.println("WARNING: No IMU detected at 0x68 or 0x69!");
  return false;
}

float lastGoodGzDeg = 0.0f;
unsigned long imuReadErrors = 0;

float readGyroZDegPerSec() {
  uint8_t raw[2];
  if (!i2cReadBytes(mpuAddr, 0x47, 2, raw)) {
    imuReadErrors++;
    return lastGoodGzDeg; // Hold last valid sample on transient I2C glitch
  }
  int16_t gzRaw = (int16_t)((raw[0] << 8) | raw[1]);
  lastGoodGzDeg = (float)gzRaw / 131.0f; // deg/s at +/-250 deg/s
  return lastGoodGzDeg;
}

volatile long count1 = 0, count2 = 0, count3 = 0, count4 = 0;
void IRAM_ATTR isrEnc1() { if (digitalRead(ENC1_A) == digitalRead(ENC1_B)) count1++; else count1--; }
void IRAM_ATTR isrEnc2() { if (digitalRead(ENC2_A) == digitalRead(ENC2_B)) count2++; else count2--; }
void IRAM_ATTR isrEnc3() { if (digitalRead(ENC3_A) == digitalRead(ENC3_B)) count3++; else count3--; }
// RR encoder A/B wiring is inverted relative to FR, so negate count4 to match forward (+)
void IRAM_ATTR isrEnc4() { if (digitalRead(ENC4_A) == digitalRead(ENC4_B)) count4--; else count4++; }

float targetV = 0.0f;
float targetW = 0.0f;
float lastPwmL = 0.0f;
float lastPwmR = 0.0f;
unsigned long lastCmdMs = 0;

// Closed-loop PI variables for Left & Right wheel speeds
long prevEncL = 0, prevEncR = 0;
float intErrL = 0.0f, intErrR = 0.0f;
float lastDistM = 4.00f;

// =========================================================================
// 3. Motor & Sensor Helpers
// =========================================================================
void stopMotors() {
  analogWrite(IN1, 0); analogWrite(IN2, 0);
  analogWrite(IN3, 0); analogWrite(IN4, 0);
  intErrL = 0.0f;
  intErrR = 0.0f;
  lastPwmL = 0.0f;
  lastPwmR = 0.0f;
}

// Helper: safely compute Left/Right wheel counts (ignores an unplugged channel if sibling is active)
void getSideEncoders(long &encL, long &encR) {
  noInterrupts();
  long c1 = count1, c2 = count2, c3 = count3, c4 = count4;
  interrupts();

  if (labs(c1) < 5 && labs(c3) > 15) encL = c3;
  else if (labs(c3) < 5 && labs(c1) > 15) encL = c1;
  else encL = (c1 + c3) / 2;

  if (labs(c2) < 5 && labs(c4) > 15) encR = c4;
  else if (labs(c4) < 5 && labs(c2) > 15) encR = c2;
  else encR = (c2 + c4) / 2;
}

void driveWheelPair(int pinFwd, int pinRev, float pwmSigned) {
  int pwm = (int)round(fabs(pwmSigned));
  if (pwm > 255) pwm = 255;
  if (pwm < 10) {
    analogWrite(pinFwd, 0);
    analogWrite(pinRev, 0);
    return;
  }
  if (pwm < 78) pwm = 78; // Smooth floor-rolling minimum without bang-bang 0-cutouts
  if (pwmSigned >= 0.0f) {
    analogWrite(pinFwd, pwm);
    analogWrite(pinRev, 0);
  } else {
    analogWrite(pinFwd, 0);
    analogWrite(pinRev, pwm);
  }
}

// Single fast ping (12 ms timeout = ~2.06 m max) so loop() & IMU stay responsive
float readUltrasonicMeters() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long dur = pulseIn(ECHO_PIN, HIGH, 12000UL); // 12 ms max (~2.06 m)
  if (dur == 0) return 2.06f;
  float d = (dur * 0.000343f) * 0.5f;
  if (d < 0.02f) d = 0.02f;
  if (d > 2.06f) d = 2.06f;
  return d;
}

void handleIncomingUDP() {
  int pktSize = udp.parsePacket();
  if (pktSize <= 0) return;

  char buf[96];
  int len = udp.read(buf, sizeof(buf) - 1);
  if (len <= 0) return;
  buf[len] = '\0';

  matlabIP      = udp.remoteIP();
  matlabPort    = udp.remotePort();
  hasMatlabPeer = true;

  float vIn = 0.0f, wIn = 0.0f;
  if (sscanf(buf, "CMD,%f,%f", &vIn, &wIn) == 2) {
    targetV   = vIn;
    targetW   = wIn;
    lastCmdMs = millis();
  } else if (strncmp(buf, "PING", 4) == 0) {
    // Telemetry-only keepalive: keeps motors safely stopped while streaming sensors
    targetV = 0.0f;
    targetW = 0.0f;
  } else if (strncmp(buf, "RESET", 5) == 0) {
    noInterrupts();
    count1 = count2 = count3 = count4 = 0;
    interrupts();
    prevEncL = 0; prevEncR = 0;
    yawRad   = 0.0f;
    targetV  = 0.0f; targetW = 0.0f;
    stopMotors();
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(ENC3_A, INPUT_PULLUP); pinMode(ENC3_B, INPUT_PULLUP);
  pinMode(ENC4_A, INPUT_PULLUP); pinMode(ENC4_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), isrEnc1, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isrEnc2, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC3_A), isrEnc3, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC4_A), isrEnc4, RISING);

  // Universal MPU-6050 / MPU-6500 / MPU-9250 Init + Bias Calibration
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  delay(50);
  if (initUniversalMPU()) {
    mpuOK = true;
    delay(200);
    double sumZ = 0.0;
    for (int i = 0; i < 150; i++) {
      sumZ += readGyroZDegPerSec();
      delay(6);
    }
    gyroZBias = (float)(sumZ / 150.0);
    Serial.printf("IMU gyroZBias = %.4f deg/s\n", gyroZBias);
  }
  lastImuUs = micros();

  // Wi-Fi Connection (clean reset + disable modem sleep for low-latency UDP)
  WiFi.persistent(false);
  WiFi.disconnect(true);
  delay(200);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  int wifiTries = 0;
  while (WiFi.status() != WL_CONNECTED) {
    delay(400);
    Serial.print(".");
    wifiTries++;
    if (wifiTries >= 35) { // Retry cleanly every ~14s instead of hanging forever
      Serial.println("\nRetrying Wi-Fi...");
      WiFi.disconnect(true);
      delay(250);
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      wifiTries = 0;
    }
  }
  Serial.println("\nConnected! ESP32-S3 IP: " + WiFi.localIP().toString());
  udp.begin(UDP_PORT_LOCAL);
  Serial.printf("UDP Server listening on port %d\n", UDP_PORT_LOCAL);
}

void loop() {
  // 1. Always check Wi-Fi UDP commands
  handleIncomingUDP();

  // 2. Integrate IMU yaw continuously
  unsigned long nowUs = micros();
  float dtImu = (nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;
  if (mpuOK && dtImu > 0.0f && dtImu < 0.2f) {
    float gzDeg = readGyroZDegPerSec() - gyroZBias;
    if (fabs(gzDeg) < 0.45f) gzDeg = 0.0f; // Deadband against stationary drift
    yawRad += (gzDeg * (PI / 180.0f)) * dtImu;
  }

  // 3. Communication-Loss Safety Watchdog (CEP Test 4)
  if (WiFi.status() != WL_CONNECTED || (millis() - lastCmdMs > WATCHDOG_TIMEOUT_MS)) {
    targetV = 0.0f;
    targetW = 0.0f;
    stopMotors();
  }

  // 4. 20 Hz (50 ms) Wheel Speed PI Control Loop
  static unsigned long lastCtrlMs = 0;
  if (millis() - lastCtrlMs >= 50) {
    float dtCtrl = (millis() - lastCtrlMs) * 0.001f;
    lastCtrlMs = millis();

    long encL = 0, encR = 0;
    getSideEncoders(encL, encR);

    float vL_meas = ((encL - prevEncL) / COUNTS_PER_METER) / dtCtrl;
    float vR_meas = ((encR - prevEncR) / COUNTS_PER_METER) / dtCtrl;
    prevEncL = encL;
    prevEncR = encR;

    if (fabs(targetV) < 0.005f && fabs(targetW) < 0.01f) {
      stopMotors();
    } else {
      float vL_ref = targetV - targetW * (TRACK_WIDTH * 0.5f);
      float vR_ref = targetV + targetW * (TRACK_WIDTH * 0.5f);

      // Smooth Feedforward + Gentle PI (avoids bang-bang motor pulsing)
      const float Kff = 320.0f;
      const float Kp  = 90.0f;
      const float Ki  = 50.0f;

      float errL = vL_ref - vL_meas;
      float errR = vR_ref - vR_meas;
      intErrL = constrain(intErrL + errL * dtCtrl, -0.45f, 0.45f);
      intErrR = constrain(intErrR + errR * dtCtrl, -0.45f, 0.45f);

      float pwmL = Kff * vL_ref + Kp * errL + Ki * intErrL;
      float pwmR = Kff * vR_ref + Kp * errR + Ki * intErrR;

      // Prevent PI overshoot from stalling forward OR reverse wheels during turns
      if (vL_ref > 0.02f && pwmL < 78.0f)   pwmL = 78.0f;
      if (vR_ref > 0.02f && pwmR < 78.0f)   pwmR = 78.0f;
      if (vL_ref < -0.02f && pwmL > -95.0f) pwmL = -95.0f;
      if (vR_ref < -0.02f && pwmR > -95.0f) pwmR = -95.0f;

      lastPwmL = constrain(pwmL, -255.0f, 255.0f);
      lastPwmR = constrain(pwmR, -255.0f, 255.0f);

      driveWheelPair(IN1, IN2, lastPwmL);
      driveWheelPair(IN3, IN4, lastPwmR);
    }
  }

  // 5. 10 Hz (100 ms) Telemetry Packet to MATLAB
  static unsigned long lastTelMs = 0;
  if (hasMatlabPeer && (millis() - lastTelMs >= 100)) {
    lastTelMs = millis();
    lastDistM = readUltrasonicMeters();

    noInterrupts();
    long c1 = count1, c2 = count2, c3 = count3, c4 = count4;
    interrupts();
    long encL = 0, encR = 0;
    getSideEncoders(encL, encR);

    unsigned long cmdAgeMs = millis() - lastCmdMs;
    char txBuf[160];
    snprintf(txBuf, sizeof(txBuf), "TEL,%ld,%ld,%.4f,%.3f,%ld,%ld,%ld,%ld,%d,%d,%d,%lu",
             encL, encR, yawRad, lastDistM, c1, c2, c3, c4, mpuOK ? 1 : 0,
             (int)round(lastPwmL), (int)round(lastPwmR), cmdAgeMs);
    udp.beginPacket(matlabIP, matlabPort);
    udp.println(txBuf);
    udp.endPacket();
  }
}
