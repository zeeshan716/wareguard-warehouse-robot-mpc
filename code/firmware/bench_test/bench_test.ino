/*
 * WareGuard CEP - Step 2: Hardware Bench Test (ESP32-S3)
 * Verifies HC-SR04 Ultrasonic + MPU6050 Yaw + 4 Wheel Encoders BEFORE driving motors.
 *
 * Wiring:
 *   HC-SR04 : TRIG = GPIO 10, ECHO = GPIO 11 (via 1k + 2k voltage divider: 5V -> 3.3V!)
 *   MPU6050 : SDA  = GPIO 8,  SCL  = GPIO 9
 *   Encoders: FL(38,39), FR(40,41), RL(42,1), RR(2,3)
 */

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// HC-SR04 Ultrasonic Pins
const int TRIG_PIN = 10;
const int ECHO_PIN = 11;

// MPU6050 I2C Pins
const int I2C_SDA = 8;
const int I2C_SCL = 9;
Adafruit_MPU6050 mpu;
bool mpuOK = false;

// Encoder Pins (same as FYP)
const int ENC1_A = 38, ENC1_B = 39; // Front Left
const int ENC2_A = 40, ENC2_B = 41; // Front Right
const int ENC3_A = 42, ENC3_B = 1;  // Rear Left
const int ENC4_A = 2,  ENC4_B = 3;  // Rear Right

const float COUNTS_PER_METER = 1200.0f;

volatile long count1 = 0, count2 = 0, count3 = 0, count4 = 0;

void IRAM_ATTR isrEnc1() { if (digitalRead(ENC1_A) == digitalRead(ENC1_B)) count1++; else count1--; }
void IRAM_ATTR isrEnc2() { if (digitalRead(ENC2_A) == digitalRead(ENC2_B)) count2++; else count2--; }
void IRAM_ATTR isrEnc3() { if (digitalRead(ENC3_A) == digitalRead(ENC3_B)) count3++; else count3--; }
void IRAM_ATTR isrEnc4() { if (digitalRead(ENC4_A) == digitalRead(ENC4_B)) count4++; else count4--; }

float gyroZBias = 0.0f;
float yawDeg    = 0.0f;
unsigned long lastImuUs = 0;

float readUltrasonicMeters() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long dur = pulseIn(ECHO_PIN, HIGH, 25000UL); // 25 ms timeout (~4.3 m max)
  if (dur == 0) return 4.00f; // No echo within range
  float distM = (dur * 0.000343f) * 0.5f;
  if (distM < 0.02f) distM = 0.02f;
  if (distM > 4.00f) distM = 4.00f;
  return distM;
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== WareGuard Bench Test: HC-SR04 + MPU6050 + Encoders ===");

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  // Encoders
  pinMode(ENC1_A, INPUT_PULLUP); pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);
  pinMode(ENC3_A, INPUT_PULLUP); pinMode(ENC3_B, INPUT_PULLUP);
  pinMode(ENC4_A, INPUT_PULLUP); pinMode(ENC4_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), isrEnc1, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isrEnc2, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC3_A), isrEnc3, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC4_A), isrEnc4, RISING);

  // MPU6050
  Wire.begin(I2C_SDA, I2C_SCL);
  if (mpu.begin()) {
    mpuOK = true;
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("MPU6050 connected! Keep car still for 1.5s gyro bias calibration...");
    delay(300);
    double sumZ = 0.0;
    const int N = 150;
    for (int i = 0; i < N; i++) {
      sensors_event_t a, g, temp;
      mpu.getEvent(&a, &g, &temp);
      sumZ += g.gyro.z;
      delay(8);
    }
    gyroZBias = (float)(sumZ / N);
    Serial.printf("Calibration done! gyroZBias = %.5f rad/s\n", gyroZBias);
  } else {
    Serial.println("WARNING: MPU6050 not detected on GPIO 8/9!");
  }
  lastImuUs = micros();
}

void loop() {
  // Update MPU6050 yaw continuously
  unsigned long nowUs = micros();
  float dt = (nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;

  if (mpuOK && dt > 0.0f && dt < 0.2f) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    float gz = g.gyro.z - gyroZBias;
    if (fabs(gz) < 0.008f) gz = 0.0f; // Deadband against stationary drift
    yawDeg += gz * dt * (180.0f / PI);
  }

  static unsigned long lastPrintMs = 0;
  if (millis() - lastPrintMs >= 200) {
    lastPrintMs = millis();
    float distM = readUltrasonicMeters();
    long encL = (count1 + count3) / 2;
    long encR = (count2 + count4) / 2;
    float distTraveled = ((encL + encR) * 0.5f) / COUNTS_PER_METER;

    Serial.printf("HC-SR04: %.3f m | Yaw: %6.2f deg | EncL: %6ld | EncR: %6ld | Dist: %.3f m\n",
                  distM, yawDeg, encL, encR, distTraveled);
  }
}
