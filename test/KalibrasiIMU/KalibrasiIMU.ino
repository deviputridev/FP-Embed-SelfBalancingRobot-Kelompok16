#include <Arduino.h>
#include <Wire.h>
#include <math.h>

const int PIN_SDA = 21, PIN_SCL = 22;
const uint8_t MPU_ADDR = 0x68;
const float ACC_LSB = 8192.0f, GYRO_LSB = 65.5f;

int accFwdAxis = 1, accUpAxis = 2, gyroAxis = 0;
float accFwdSign = -1, accUpSign = 1, gyroSign = -1;
float gyroBias[3] = {0, 0, 0};
float upAcc[3] = {0, 0, 1};
bool plot = true;

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
uint8_t mpuRead8(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}
bool readImu(float acc[3], float gyr[3]) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  for (int i = 0; i < 3; i++) {
    acc[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]) / ACC_LSB;
    gyr[i] = ((int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]) - gyroBias[i]) / GYRO_LSB;
  }
  return true;
}

void average(uint32_t ms, float accOut[3], float gyrRawOut[3]) {
  double sa[3] = {0, 0, 0}, sg[3] = {0, 0, 0};
  int n = 0;
  float acc[3], gyr[3];
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (readImu(acc, gyr)) {
      for (int k = 0; k < 3; k++) { sa[k] += acc[k]; sg[k] += gyr[k] * GYRO_LSB + gyroBias[k]; }
      n++;
    }
    delay(5);
  }
  for (int k = 0; k < 3; k++) { accOut[k] = n ? sa[k] / n : 0; gyrRawOut[k] = n ? sg[k] / n : 0; }
}

float accAngleOf(const float acc[3]) {
  return atan2f(accFwdSign * acc[accFwdAxis], accUpSign * acc[accUpAxis]) * RAD_TO_DEG;
}

void stepUpright() {
  float a[3], graw[3];
  Serial.println("# merekam posisi tegak 2 detik, jangan disentuh...");
  average(2000, a, graw);
  for (int k = 0; k < 3; k++) { upAcc[k] = a[k]; gyroBias[k] = graw[k]; }
  int ax = 0;
  for (int k = 1; k < 3; k++) if (fabsf(a[k]) > fabsf(a[ax])) ax = k;
  accUpAxis = ax; accUpSign = a[ax] >= 0 ? 1 : -1;
  Serial.printf("# acc tegak: X=%.3f Y=%.3f Z=%.3f g  -> sumbu ATAS = %c (tanda %+.0f)\n", a[0], a[1], a[2], "XYZ"[ax], accUpSign);
  Serial.printf("# bias gyro (raw): %.1f %.1f %.1f\n", gyroBias[0], gyroBias[1], gyroBias[2]);
  if (fabsf(fabsf(a[ax]) - 1.0f) > 0.15f) Serial.println("# PERINGATAN: |g| jauh dari 1, cek pemasangan / range sensor");
}

void stepForward() {
  Serial.println("# dalam 3 detik: condongkan robot ke DEPAN 20-30 derajat lalu TAHAN...");
  float gInt[3] = {0, 0, 0}, acc[3], gyr[3];
  uint32_t t0 = millis(), last = micros();
  while (millis() - t0 < 3000) {
    if (readImu(acc, gyr)) {
      uint32_t now = micros(); float dt = (now - last) * 1e-6f; last = now;
      for (int k = 0; k < 3; k++) gInt[k] += gyr[k] * dt;
    }
    delay(5);
  }
  float a[3], graw[3];
  average(1000, a, graw);

  int fwd = -1; float best = 0;
  for (int k = 0; k < 3; k++) {
    if (k == accUpAxis) continue;
    float d = fabsf(a[k] - upAcc[k]);
    if (d > best) { best = d; fwd = k; }
  }
  int gx = 0;
  for (int k = 1; k < 3; k++) if (fabsf(gInt[k]) > fabsf(gInt[gx])) gx = k;
  if (fwd < 0 || best < 0.15f || fabsf(gInt[gx]) < 10.0f) {
    Serial.println("# GAGAL: kemiringan kurang besar. Ulangi  f  dan condongkan 20-30 derajat.");
    return;
  }
  accFwdAxis = fwd; accFwdSign = (a[fwd] - upAcc[fwd]) >= 0 ? 1 : -1;
  gyroAxis = gx;    gyroSign = gInt[gx] >= 0 ? 1 : -1;
  Serial.printf("# gyro terintegrasi: X=%.1f Y=%.1f Z=%.1f deg\n", gInt[0], gInt[1], gInt[2]);
  Serial.printf("# sudut acc sekarang = %.1f deg (harus POSITIF)\n", accAngleOf(a));
  Serial.println("# ===== salin ke src/main.ino (konstanta orientasi MPU) =====");
  Serial.printf("const int   ACC_FWD_AXIS = %d;  const float ACC_FWD_SIGN = %.1ff;\n", accFwdAxis, accFwdSign);
  Serial.printf("const int   ACC_UP_AXIS  = %d;  const float ACC_UP_SIGN  = %.1ff;\n", accUpAxis, accUpSign);
  Serial.printf("const int   GYRO_AXIS    = %d;  const float GYRO_SIGN    = %.1ff;\n", gyroAxis, gyroSign);
}

void stepBalance() {
  float a[3], graw[3];
  Serial.println("# merekam titik seimbang 2 detik, tahan robot...");
  average(2000, a, graw);
  Serial.printf("# angleOffset = %.2f deg  -> isi volatile float angleOffset di main.ino\n", accAngleOf(a));
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  mpuWrite(0x6B, 0x80); delay(100);
  mpuWrite(0x6B, 0x01); delay(10);
  uint8_t who = mpuRead8(0x75);
  Serial.printf("# WHO_AM_I = 0x%02X  (MPU6500 = 0x70, MPU9250 = 0x71, MPU6050 = 0x68, 0xFF = tidak terhubung)\n", who);
  mpuWrite(0x19, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x08); mpuWrite(0x1C, 0x08); mpuWrite(0x1D, 0x03);
  Serial.println("# perintah: u = tegak, f = condong depan, b = titik seimbang, p = plotter on/off");
}

void loop() {
  static float angle = 0, gyroAngle = 0;
  static bool first = true;
  static uint32_t last = micros(), tPrint = 0;
  float acc[3], gyr[3];
  if (readImu(acc, gyr)) {
    uint32_t now = micros(); float dt = (now - last) * 1e-6f; last = now;
    float accAngle = accAngleOf(acc);
    float rate = gyroSign * gyr[gyroAxis];
    if (first) { angle = accAngle; gyroAngle = accAngle; first = false; }
    gyroAngle += rate * dt;
    angle = 0.99f * (angle + rate * dt) + 0.01f * accAngle;
    if (plot && millis() - tPrint >= 20) {
      tPrint = millis();
      Serial.printf("acc:%.2f,gyro:%.2f,complementary:%.2f\n", accAngle, gyroAngle, angle);
    }
  }
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'u') stepUpright();
    else if (c == 'f') stepForward();
    else if (c == 'b') stepBalance();
    else if (c == 'p') plot = !plot;
  }
  delay(5);
}
