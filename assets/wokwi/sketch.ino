#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

const int PIN_ENA = 25;
const int PIN_IN1 = 26, PIN_IN2 = 27;
const int PIN_IN3 = 33, PIN_IN4 = 32;
const int PIN_ENB = 13;
const int PIN_SDA = 21, PIN_SCL = 22;
const int PIN_LED = 2;

#define MODE_IN_PWM 1
#define MODE_EN_PWM 2
#define DRIVER_MODE MODE_EN_PWM

const int   ACC_FWD_AXIS = 0;  const float ACC_FWD_SIGN =  1.0f;
const int   ACC_UP_AXIS  = 2;  const float ACC_UP_SIGN  =  1.0f;
const int   GYRO_AXIS    = 1;  const float GYRO_SIGN    = -1.0f;

const int   PWM_FREQ   = 1000;
const int   PWM_BITS   = 10;
const int   PWM_MAX    = (1 << PWM_BITS) - 1;
const int   PWM_LIMIT  = 1000;
const int   DEADBAND_L = 360;
const int   DEADBAND_R = 460;
const bool  MOTOR_L_INVERT = false;
const bool  MOTOR_R_INVERT = false;

const float    LOOP_HZ        = 200.0f;
const int      OUTER_DIV      = 5;
const float    ALPHA          = 0.99f;
const float    SPEED_TAU      = 0.10f;
const float    FALL_ANGLE     = 40.0f;
const float    START_ANGLE    = 3.0f;
const uint32_t START_HOLD_MS  = 500;
const float    MAX_TILT       = 6.0f;
const float    CMD_RAMP       = 0.5f;
const float    I_LIMIT        = 300.0f;
const uint32_t CMD_TIMEOUT_MS = 600;
const bool     ARM_ON_BOOT    = true;

const char *AP_SSID    = "SBR-Kelompok16";
const char *AP_PASS    = "12345678";
const int   AP_CHANNEL = 6;

struct Motor {
  int pinA, pinB, pinEn;
  int chA, chB, chEn;
  int deadband;
  bool invert;
};

struct PID {
  float integ = 0;
  static float lim(float x, float l) { return x < -l ? -l : (x > l ? l : x); }
  void reset() { integ = 0; }
  float update(float kp, float ki, float kd, float err, float dErr, float dt, float iLim, float outLim) {
    integ = lim(integ + ki * err * dt, iLim);
    return lim(kp * err + integ + kd * dErr, outLim);
  }
};

struct ParamDef {
  const char *key, *label;
  volatile float *val;
  float def, lo, hi, step;
};

enum State : uint8_t { ST_STOP = 0, ST_WAIT = 1, ST_BALANCE = 2, ST_FALLEN = 3, ST_CALIB = 4 };
const char *STATE_NAME[] = {"STOP", "SIAP", "SEIMBANG", "JATUH", "KALIBRASI"};

volatile State    state        = ST_STOP;
volatile bool     armed        = ARM_ON_BOOT;
volatile bool     calibRequest = false;
volatile float    joyX = 0, joyY = 0;
volatile uint32_t lastCmdMs = 0;

volatile float    tAngle = 0, tTarget = 0, tOut = 0, tAccAngle = 0, tRate = 0, tLoopHz = 0;
volatile uint32_t i2cErrors = 0;
volatile bool     plotOn = true;

volatile float Kp, Ki, Kd, angleOffset, KpSpd, KiSpd, maxSpeed, maxTurn;

float gyroBias[3] = {0, 0, 0};
bool  mpuOk = false;
WebServer   server(80);
Preferences prefs;

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

const uint8_t MPU_ADDR = 0x68;
const float   ACC_LSB  = 8192.0f;
const float   GYRO_LSB = 65.5f;

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

uint8_t mpuRead8(uint8_t reg) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}

uint8_t mpuInit() {
  mpuWrite(0x6B, 0x80); delay(100);
  mpuWrite(0x6B, 0x01); delay(10);
  uint8_t who = mpuRead8(0x75);
  mpuWrite(0x19, 0x00);
  mpuWrite(0x1A, 0x03);
  mpuWrite(0x1B, 0x08);
  mpuWrite(0x1C, 0x08);
  mpuWrite(0x1D, 0x03);
  return who;
}

bool mpuReadRaw(int16_t a[3], int16_t g[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    g[i] = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
  }
  return true;
}

void calibrateGyro() {
  double sum[3] = {0, 0, 0};
  int n = 0;
  int16_t a[3], g[3];
  for (int i = 0; i < 600; i++) {
    if (mpuReadRaw(a, g)) {
      for (int k = 0; k < 3; k++) sum[k] += g[k];
      n++;
    }
    delay(2);
  }
  for (int k = 0; k < 3; k++) gyroBias[k] = n ? sum[k] / n : 0;
  Serial.printf("# bias gyro: %.1f %.1f %.1f (dari %d sampel)\n", gyroBias[0], gyroBias[1], gyroBias[2], n);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup(int pin, int ch) { (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS); ledcWrite(pin, 0); }
void pwmOut(int pin, int ch, int duty) { (void)ch; ledcWrite(pin, duty); }
#else
void pwmSetup(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwmOut(int pin, int ch, int duty) { (void)pin; ledcWrite(ch, duty); }
#endif

const Motor MOTOR_L = {PIN_IN1, PIN_IN2, PIN_ENA, 0, 1, 4, DEADBAND_L, MOTOR_L_INVERT};
const Motor MOTOR_R = {PIN_IN3, PIN_IN4, PIN_ENB, 2, 3, 5, DEADBAND_R, MOTOR_R_INVERT};

void motorSetup(const Motor &m) {
#if DRIVER_MODE == MODE_IN_PWM
  pwmSetup(m.pinA, m.chA);
  pwmSetup(m.pinB, m.chB);
#else
  pinMode(m.pinA, OUTPUT); digitalWrite(m.pinA, LOW);
  pinMode(m.pinB, OUTPUT); digitalWrite(m.pinB, LOW);
  pwmSetup(m.pinEn, m.chEn);
#endif
}

int dutyFromCommand(float mag, int deadband) {
  float d;
  if (mag < 1.0f)       d = 0;
  else if (mag < 10.0f) d = mag * (deadband + 10.0f) / 10.0f;
  else                  d = deadband + mag;
  if (d > PWM_LIMIT) d = PWM_LIMIT;
  return (int)d;
}

void motorWrite(const Motor &m, float u) {
  if (m.invert) u = -u;
  int duty = dutyFromCommand(fabsf(u), m.deadband);
#if DRIVER_MODE == MODE_IN_PWM

  pwmOut(m.pinA, m.chA, u >= 0 ? duty : 0);
  pwmOut(m.pinB, m.chB, u >= 0 ? 0 : duty);
#else
  digitalWrite(m.pinA, u >= 0 ? HIGH : LOW);
  digitalWrite(m.pinB, u >= 0 ? LOW : HIGH);
  pwmOut(m.pinEn, m.chEn, duty);
#endif
}

void motorStop(const Motor &m) {
#if DRIVER_MODE == MODE_IN_PWM
  pwmOut(m.pinA, m.chA, 0);
  pwmOut(m.pinB, m.chB, 0);
#else
  pwmOut(m.pinEn, m.chEn, 0);
  digitalWrite(m.pinA, LOW);
  digitalWrite(m.pinB, LOW);
#endif
}

void setMotors(float left, float right) { motorWrite(MOTOR_L, left); motorWrite(MOTOR_R, right); }
void motorsOff() { motorStop(MOTOR_L); motorStop(MOTOR_R); }

PID pidAngle;
PID pidSpeed;

void controlStep(float dt) {
  static bool     first = true;
  static float    angle = 0, speedEst = 0, cmd = 0, target = 0, out = 0, outerDt = 0;
  static int      outerCount = 0, i2cFail = 0;
  static uint32_t uprightSince = 0;

  if (calibRequest) { first = true; return; }

  int16_t a[3], g[3];
  if (!mpuReadRaw(a, g)) {
    i2cErrors = i2cErrors + 1;
    if (++i2cFail > 20) {
      motorsOff();
      if (state == ST_BALANCE) state = ST_FALLEN;
    }
    return;
  }
  i2cFail = 0;
  float acc[3], gyr[3];
  for (int k = 0; k < 3; k++) {
    acc[k] = a[k] / ACC_LSB;
    gyr[k] = (g[k] - gyroBias[k]) / GYRO_LSB;
  }

  float accAngle = atan2f(ACC_FWD_SIGN * acc[ACC_FWD_AXIS], ACC_UP_SIGN * acc[ACC_UP_AXIS]) * RAD_TO_DEG;
  float rate     = GYRO_SIGN * gyr[GYRO_AXIS];
  if (first) { angle = accAngle; first = false; }
  angle = ALPHA * (angle + rate * dt) + (1.0f - ALPHA) * accAngle;
  float tilt = angle - angleOffset;

  switch (state) {
    case ST_BALANCE:
      if (!armed)                         { state = ST_STOP;   motorsOff(); }
      else if (fabsf(tilt) > FALL_ANGLE)  { state = ST_FALLEN; motorsOff(); }
      break;
    case ST_STOP:
      if (armed) state = ST_WAIT;
      uprightSince = 0;
      break;
    case ST_WAIT:
    case ST_FALLEN:
      if (!armed) { state = ST_STOP; break; }
      if (fabsf(tilt) < START_ANGLE) {
        if (uprightSince == 0) uprightSince = millis();
        else if (millis() - uprightSince > START_HOLD_MS) {
          pidAngle.reset(); pidSpeed.reset();
          speedEst = 0; cmd = 0; target = angleOffset; outerCount = 0; outerDt = 0;
          state = ST_BALANCE;
        }
      } else {
        uprightSince = 0;
      }
      break;
    default:
      break;
  }

  if (state == ST_BALANCE) {

    outerDt += dt;
    if (++outerCount >= OUTER_DIV) {
      float step = CMD_RAMP * outerDt;
      cmd += clampf(joyY * maxSpeed - cmd, -step, step);
      float errSpd = cmd - speedEst;
      float shift  = pidSpeed.update(KpSpd, KiSpd, 0.0f, errSpd, 0.0f, outerDt, MAX_TILT, MAX_TILT);
      target = angleOffset + shift;
      outerCount = 0; outerDt = 0;
    }

    float err = angle - target;
    out = pidAngle.update(Kp, Ki, Kd, err, rate, dt, I_LIMIT, (float)PWM_LIMIT);
    float turn = joyX * maxTurn;
    setMotors(out + turn, out - turn);
    speedEst += (dt / SPEED_TAU) * (out / PWM_LIMIT - speedEst);
  } else {
    out = 0; target = angleOffset;
  }

  tAngle = angle; tTarget = target; tOut = out; tAccAngle = accAngle; tRate = rate;
}

void controlTask(void *arg) {
  (void)arg;
  TickType_t period = pdMS_TO_TICKS(1000 / (int)LOOP_HZ);
  if (period == 0) period = 1;
  TickType_t last = xTaskGetTickCount();
  uint32_t tPrev = micros();
  float hz = LOOP_HZ;
  for (;;) {
    vTaskDelayUntil(&last, period);

    if (calibRequest) {
      if (state != ST_BALANCE) {
        State before = state;
        state = ST_CALIB;
        motorsOff();
        calibrateGyro();
        state = (before == ST_STOP || !armed) ? ST_STOP : ST_WAIT;
      }
      controlStep(0);
      calibRequest = false;
      last = xTaskGetTickCount();
      tPrev = micros();
      continue;
    }

    uint32_t now = micros();
    float dt = (now - tPrev) * 1e-6f;
    tPrev = now;
    if (dt <= 0.0f || dt > 0.05f) dt = 1.0f / LOOP_HZ;
    controlStep(dt);
    hz += 0.02f * (1.0f / dt - hz);
    tLoopHz = hz;
  }
}

ParamDef PARAMS[] = {

  {"kp",  "Kp sudut",   &Kp,           50.0f,  0.0f, 300.0f, 1.0f },
  {"ki",  "Ki sudut",   &Ki,          100.0f,  0.0f, 600.0f, 5.0f },
  {"kd",  "Kd sudut",   &Kd,            1.5f,  0.0f,  10.0f, 0.05f},
  {"off", "Setpoint",   &angleOffset,   0.0f,-15.0f,  15.0f, 0.1f },
  {"kps", "Kp speed",   &KpSpd,        20.0f,  0.0f,  60.0f, 0.5f },
  {"kis", "Ki speed",   &KiSpd,         5.0f,  0.0f,  30.0f, 0.1f },
  {"spd", "Kec. maks",  &maxSpeed,      0.20f, 0.0f,   0.5f, 0.01f},
  {"trn", "Belok",      &maxTurn,     220.0f,  0.0f, 500.0f, 10.0f},
};
const int      N_PARAMS      = sizeof(PARAMS) / sizeof(PARAMS[0]);
const uint32_t PARAM_VERSION = 2;

void resetParams() { for (int i = 0; i < N_PARAMS; i++) *PARAMS[i].val = PARAMS[i].def; }

bool setParam(const String &key, float v) {
  for (int i = 0; i < N_PARAMS; i++) {
    if (key == PARAMS[i].key) { *PARAMS[i].val = clampf(v, PARAMS[i].lo, PARAMS[i].hi); return true; }
  }
  return false;
}

void loadParams() {
  resetParams();
  prefs.begin("sbr", true);
  if (prefs.getUInt("ver", 0) == PARAM_VERSION) {
    for (int i = 0; i < N_PARAMS; i++) *PARAMS[i].val = prefs.getFloat(PARAMS[i].key, PARAMS[i].def);
    Serial.println("# parameter dibaca dari flash");
  } else {
    Serial.println("# flash kosong / versi lama -> pakai nilai awal");
  }
  prefs.end();
}

void saveParams() {
  prefs.begin("sbr", false);
  for (int i = 0; i < N_PARAMS; i++) prefs.putFloat(PARAMS[i].key, *PARAMS[i].val);
  prefs.putUInt("ver", PARAM_VERSION);
  prefs.end();
}

String paramsJson() {
  String s = "[";
  for (int i = 0; i < N_PARAMS; i++) {
    char b[160];
    snprintf(b, sizeof(b), "%s{\"k\":\"%s\",\"n\":\"%s\",\"v\":%.3f,\"lo\":%g,\"hi\":%g,\"st\":%g}",
             i ? "," : "", PARAMS[i].key, PARAMS[i].label, (double)*PARAMS[i].val,
             (double)PARAMS[i].lo, (double)PARAMS[i].hi, (double)PARAMS[i].step);
    s += b;
  }
  return s + "]";
}

bool trimOffset() {
  if (state == ST_BALANCE || !mpuOk) return false;
  angleOffset = clampf(tAngle, -15.0f, 15.0f);
  return true;
}

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html lang="id"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>SBR Remote</title><style>
*{box-sizing:border-box}
body{font-family:system-ui,-apple-system,sans-serif;margin:0;padding:8px;background:#121417;color:#e8e8e8;-webkit-user-select:none;user-select:none}
.c{background:#1d2126;border-radius:12px;padding:10px;margin:0 auto 10px;max-width:480px}
#st{font-size:20px;font-weight:700;text-align:center}
.kv{display:grid;grid-template-columns:repeat(4,1fr);gap:4px;font-size:12px;color:#9aa3ad;text-align:center;margin-top:6px}
.kv b{display:block;font-size:17px;color:#e8e8e8}
canvas{width:100%;height:110px;background:#0d0f12;border-radius:8px;margin-top:8px}
#joy{width:220px;height:220px;border-radius:50%;background:radial-gradient(#353b44,#22262c);margin:4px auto 10px;position:relative;touch-action:none}
#kn{width:76px;height:76px;border-radius:50%;background:#2f80ed;position:absolute;left:72px;top:72px;box-shadow:0 2px 8px #000}
.b{display:flex;flex-wrap:wrap;gap:6px;justify-content:center;margin-top:6px}
button{font-size:15px;padding:10px 12px;border:0;border-radius:8px;color:#fff;background:#3a4049}
.go{background:#27ae60;font-size:18px;padding:12px 26px}.no{background:#eb5757;font-size:18px;padding:12px 26px}
.r{display:flex;align-items:center;gap:6px;margin:10px 0}
.r label{width:78px;font-size:14px}.r input{flex:1;min-width:0}
.r span{width:50px;text-align:right;font-variant-numeric:tabular-nums}
.r button{padding:4px 12px;font-size:20px}
small{display:block;color:#9aa3ad;margin-top:6px;text-align:center}
</style></head><body>
<div class="c"><div id="st">menghubungkan...</div>
<div class="kv"><div>sudut<b id="a">-</b></div><div>setpoint<b id="t">-</b></div><div>PWM<b id="o">-</b></div><div>loop Hz<b id="hz">-</b></div></div>
<canvas id="cv" width="600" height="220"></canvas>
<small>biru = sudut, oranye = setpoint, skala &plusmn;20&deg;, 15 detik terakhir</small></div>
<div class="c"><div id="joy"><div id="kn"></div></div>
<div class="b"><button class="go" onclick="q('/arm?on=1')">START</button><button class="no" onclick="q('/arm?on=0')">STOP</button></div>
<small>atas = maju, bawah = mundur, kiri / kanan = belok</small></div>
<div class="c"><b>Tuning PID</b><div id="sl"></div>
<div class="b"><button onclick="q('/trim').then(ld)">Set tegak = sekarang</button><button onclick="q('/calib')">Kalibrasi gyro</button>
<button onclick="q('/save').then(()=>alert('Tersimpan di flash'))">Simpan</button><button onclick="confirm('Kembalikan semua ke nilai awal?')&&q('/reset').then(ld)">Reset</button></div>
<small>Set tegak dan kalibrasi gyro hanya jalan saat robot tidak sedang seimbang. Robot harus diam.</small></div>
<script>
const $=i=>document.getElementById(i);
const q=u=>fetch(u).then(r=>r.text()).catch(()=>'');
const NM=['STOP','SIAP: tegakkan robot','SEIMBANG','JATUH: tegakkan lagi','KALIBRASI GYRO...'];
const CL=['#eb5757','#f2c94c','#27ae60','#eb5757','#56ccf2'];
let tm={};
var dec=s=>s<0.1?2:(s<1?1:0);
var ld=()=>fetch('/get').then(r=>r.json()).then(a=>{$('sl').innerHTML='';a.forEach(p=>{
$('sl').insertAdjacentHTML('beforeend',`<div class="r"><label>${p.n}</label><button onclick="nd('${p.k}',-1)">&minus;</button><input type="range" id="${p.k}" min="${p.lo}" max="${p.hi}" step="${p.st}" value="${p.v}" oninput="sv('${p.k}')"><button onclick="nd('${p.k}',1)">+</button><span id="v_${p.k}">${(+p.v).toFixed(dec(p.st))}</span></div>`)})}).catch(()=>{});
var sv=k=>{const e=$(k);$('v_'+k).textContent=(+e.value).toFixed(dec(+e.step));clearTimeout(tm[k]);tm[k]=setTimeout(()=>q('/set?n='+k+'&v='+e.value),150)};
var nd=(k,d)=>{const e=$(k);e.value=(+e.value)+d*(+e.step);sv(k)};
let jx=0,jy=0,act=false;const J=$('joy'),K=$('kn');
var mv=e=>{const r=J.getBoundingClientRect(),c=r.width/2,R=c-38;let x=(e.clientX-r.left-c)/R,y=(e.clientY-r.top-c)/R,m=Math.hypot(x,y);if(m>1){x/=m;y/=m}jx=x;jy=-y;K.style.left=(c-38+x*R)+'px';K.style.top=(c-38+y*R)+'px'};
var up=()=>{act=false;jx=0;jy=0;K.style.left=K.style.top='72px'};
J.onpointerdown=e=>{act=true;J.setPointerCapture(e.pointerId);mv(e)};J.onpointermove=e=>{if(act)mv(e)};J.onpointerup=J.onpointercancel=up;
const H=[];let busy=0,fail=0,le=0,lt=0;
var dr=()=>{const cv=$('cv'),g=cv.getContext('2d'),w=cv.width,h=cv.height;g.clearRect(0,0,w,h);g.strokeStyle='#333';g.lineWidth=1;
for(const v of [-10,0,10]){const y=h/2-v*h/40;g.beginPath();g.moveTo(0,y);g.lineTo(w,y);g.stroke()}
[[0,'#2f80ed'],[1,'#f2994a']].forEach(([k,c])=>{g.strokeStyle=c;g.lineWidth=3;g.beginPath();
H.forEach((v,i)=>{const x=i*w/149,y=h/2-Math.max(-20,Math.min(20,v[k]))*h/40;i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke()})};
var show=s=>{if(s.e>le){le=s.e;lt=Date.now()}$('st').textContent=NM[s.s]+(Date.now()-lt<2000?' (I2C error!)':'');$('st').style.color=CL[s.s];
$('a').textContent=s.a.toFixed(1);$('t').textContent=s.t.toFixed(1);$('o').textContent=s.o;$('hz').textContent=s.hz;
H.push([s.a,s.t]);if(H.length>150)H.shift();dr()};
var tick=()=>{if(busy)return;busy=1;const ac=new AbortController(),to=setTimeout(()=>ac.abort(),700);
fetch('/j?x='+jx.toFixed(2)+'&y='+jy.toFixed(2),{signal:ac.signal}).then(r=>r.json()).then(s=>{fail=0;show(s)})
.catch(()=>{if(++fail>3){$('st').textContent='TERPUTUS - cek WiFi';$('st').style.color='#888'}}).finally(()=>{clearTimeout(to);busy=0})};
ld();setInterval(tick,100);
</script></body></html>)HTML";

void sendStatus() {
  char b[160];
  snprintf(b, sizeof(b), "{\"s\":%d,\"a\":%.2f,\"t\":%.2f,\"o\":%d,\"hz\":%d,\"arm\":%d,\"e\":%lu}",
           (int)state, (double)tAngle, (double)tTarget, (int)tOut, (int)(tLoopHz + 0.5f),
           armed ? 1 : 0, (unsigned long)i2cErrors);
  server.send(200, "application/json", b);
}

void setupWeb() {
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/j", []() {
    joyX = clampf(server.arg("x").toFloat(), -1.0f, 1.0f);
    joyY = clampf(server.arg("y").toFloat(), -1.0f, 1.0f);
    lastCmdMs = millis();
    sendStatus();
  });
  server.on("/status", sendStatus);
  server.on("/get", []() { server.send(200, "application/json", paramsJson()); });
  server.on("/set", []() {
    bool ok = setParam(server.arg("n"), server.arg("v").toFloat());
    server.send(ok ? 200 : 400, "text/plain", ok ? "ok" : "parameter tidak dikenal");
  });
  server.on("/arm", []() {
    armed = (server.arg("on") == "1");
    server.send(200, "text/plain", armed ? "START" : "STOP");
  });
  server.on("/save",  []() { saveParams();  server.send(200, "text/plain", "tersimpan"); });
  server.on("/reset", []() { resetParams(); server.send(200, "text/plain", "nilai awal (belum disimpan)"); });
  server.on("/trim",  []() {
    bool ok = trimOffset();
    server.send(ok ? 200 : 409, "text/plain", ok ? "setpoint diperbarui" : "tidak bisa saat SEIMBANG");
  });
  server.on("/calib", []() {
    if (state == ST_BALANCE) { server.send(409, "text/plain", "tidak bisa saat SEIMBANG"); return; }
    calibRequest = true;
    server.send(200, "text/plain", "kalibrasi...");
  });
  server.onNotFound([]() { server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.begin();
}

void printHelp() {
  Serial.println("# perintah: help | get | <kp|ki|kd|off|kps|kis|spd|trn> <nilai> | save | reset");
  Serial.println("#           start | stop | trim | calib | plot 0 | plot 1");
}

void printParams() {
  for (int i = 0; i < N_PARAMS; i++)
    Serial.printf("# %-4s = %8.3f   (%s)\n", PARAMS[i].key, (double)*PARAMS[i].val, PARAMS[i].label);
}

void handleSerialLine(String line) {
  line.trim();
  if (!line.length()) return;
  int sp = line.indexOf(' ');
  String cmdName = sp > 0 ? line.substring(0, sp) : line;
  String arg     = sp > 0 ? line.substring(sp + 1) : "";
  if      (cmdName == "help")  printHelp();
  else if (cmdName == "get")   printParams();
  else if (cmdName == "save")  { saveParams();  Serial.println("# tersimpan di flash"); }
  else if (cmdName == "reset") { resetParams(); Serial.println("# nilai awal (ketik save untuk menyimpan)"); }
  else if (cmdName == "start") { armed = true;  Serial.println("# START"); }
  else if (cmdName == "stop")  { armed = false; Serial.println("# STOP"); }
  else if (cmdName == "trim")  Serial.println(trimOffset() ? "# setpoint = sudut sekarang" : "# gagal: robot sedang seimbang");
  else if (cmdName == "calib") { if (state != ST_BALANCE) calibRequest = true; }
  else if (cmdName == "plot")  plotOn = (arg.toInt() != 0);
  else if (sp > 0 && setParam(cmdName, arg.toFloat()))
    Serial.printf("# %s = %.3f\n", cmdName.c_str(), arg.toFloat());
  else printHelp();
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleSerialLine(line); line = ""; }
    else if (line.length() < 60) line += c;
  }
}

void updateLed() {
  uint32_t t = millis();
  bool on = false;
  switch (state) {
    case ST_BALANCE: on = true; break;
    case ST_WAIT:    on = (t / 500) % 2; break;
    case ST_FALLEN:  on = (t / 100) % 2; break;
    case ST_CALIB:   on = (t / 50) % 2;  break;
    default:         on = false;
  }
  digitalWrite(PIN_LED, on ? HIGH : LOW);
}

void setup() {

  motorSetup(MOTOR_L);
  motorSetup(MOTOR_R);
  motorsOff();
  pinMode(PIN_LED, OUTPUT);

  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("# ===== Self-Balancing Robot v2 =====");
  Serial.printf("# mode driver: %s\n", DRIVER_MODE == MODE_IN_PWM ? "PWM di IN1..IN4 (jumper ENA/ENB terpasang)"
                                                                  : "PWM di ENA/ENB (jumper dilepas)");

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(20);
  Wire.setClock(400000);
  uint8_t who = mpuInit();
  mpuOk = (who == 0x70 || who == 0x71 || who == 0x73 || who == 0x68);
  Serial.printf("# WHO_AM_I = 0x%02X %s\n", who, mpuOk ? "(OK)" : "(MPU TIDAK TERDETEKSI: cek SDA/SCL/VCC/GND)");
  Serial.println("# kalibrasi gyro, robot jangan digerakkan...");
  state = ST_CALIB;
  calibrateGyro();
  state = armed ? ST_WAIT : ST_STOP;

  loadParams();
  printParams();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, AP_CHANNEL);
  WiFi.setSleep(false);
  setupWeb();
  Serial.printf("# WiFi \"%s\" sandi \"%s\" -> buka http://%s\n", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  printHelp();

  xTaskCreatePinnedToCore(controlTask, "control", 4096, NULL, 3, NULL, 1);
}

void loop() {
  server.handleClient();
  handleSerial();
  if (millis() - lastCmdMs > CMD_TIMEOUT_MS) { joyX = 0; joyY = 0; }
  updateLed();

  static State lastState = ST_CALIB;
  if (state != lastState) {
    lastState = state;
    Serial.printf("# status: %s\n", STATE_NAME[(int)lastState]);
  }

  static uint32_t tPrint = 0;
  if (plotOn && millis() - tPrint >= 20) {
    tPrint = millis();
    Serial.printf("sudut:%.2f,setpoint:%.2f,sudut_acc:%.2f,pwm_div20:%.1f\n",
                  (double)tAngle, (double)tTarget, (double)tAccAngle, (double)(tOut / 20.0f));
  }
  delay(1);
}
