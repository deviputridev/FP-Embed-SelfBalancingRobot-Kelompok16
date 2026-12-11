#include <Arduino.h>
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

#define MODE_IN_PWM 1
#define MODE_EN_PWM 2
#define DRIVER_MODE MODE_EN_PWM

const int PIN_ENA = 25;
const int PIN_IN1 = 26, PIN_IN2 = 27;
const int PIN_IN3 = 33, PIN_IN4 = 32;
const int PIN_ENB = 13;
const int PWM_FREQ = 1000, PWM_BITS = 10, PWM_MAX = 1023;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup(int pin, int ch) { (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS); ledcWrite(pin, 0); }
void pwmOut(int pin, int ch, int duty) { (void)ch; ledcWrite(pin, duty); }
#else
void pwmSetup(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwmOut(int pin, int ch, int duty) { (void)pin; ledcWrite(ch, duty); }
#endif

char sel = 'b';
bool fwd = true;
int duty = 0;

void drive(int pinA, int chA, int pinB, int chB, int pinEn, int chEn, bool on) {
  int d = on ? duty : 0;
#if DRIVER_MODE == MODE_IN_PWM
  (void)pinEn; (void)chEn;
  pwmOut(pinA, chA, fwd ? d : 0);
  pwmOut(pinB, chB, fwd ? 0 : d);
#else
  (void)chA; (void)chB;
  digitalWrite(pinA, (on && fwd) ? HIGH : LOW);
  digitalWrite(pinB, (on && !fwd) ? HIGH : LOW);
  pwmOut(pinEn, chEn, d);
#endif
}

void apply() {
  bool L = (sel == 'l' || sel == 'b'), R = (sel == 'r' || sel == 'b');
  drive(PIN_IN1, 0, PIN_IN2, 1, PIN_ENA, 4, L);
  drive(PIN_IN3, 2, PIN_IN4, 3, PIN_ENB, 5, R);
  Serial.printf("motor=%c arah=%s PWM=%d (%.0f %%)\n", sel, fwd ? "maju" : "mundur", duty, duty * 100.0 / PWM_MAX);
}

void setup() {
#if DRIVER_MODE == MODE_IN_PWM
  pwmSetup(PIN_IN1, 0); pwmSetup(PIN_IN2, 1);
  pwmSetup(PIN_IN3, 2); pwmSetup(PIN_IN4, 3);
#else
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pwmSetup(PIN_ENA, 4); pwmSetup(PIN_ENB, 5);
#endif
  Serial.begin(115200);
  delay(200);
  Serial.printf("# PengujianMotor, mode %s\n", DRIVER_MODE == MODE_IN_PWM ? "PWM di IN1..IN4" : "PWM di ENA/ENB");
  Serial.println("# perintah: l r b (pilih), + - (PWM), f v (arah), 0 (stop), s (sapuan)");
  apply();
}

void sweep() {
  while (Serial.available()) Serial.read();
  Serial.println("# sapuan: catat PWM saat roda mulai berputar. Kirim apa saja untuk berhenti.");
  for (duty = 0; duty <= PWM_MAX; duty += 10) {
    apply();
    for (int i = 0; i < 20; i++) {
      delay(10);
      if (Serial.available()) { while (Serial.available()) Serial.read(); duty = 0; apply(); return; }
    }
  }
  duty = 0;
  apply();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 'l': case 'r': case 'b': sel = c; break;
    case '+': duty = min(PWM_MAX, duty + 20); break;
    case '-': duty = max(0, duty - 20); break;
    case 'f': fwd = true; break;
    case 'v': fwd = false; break;
    case '0': duty = 0; break;
    case 's': sweep(); return;
    default: return;
  }
  apply();
}
