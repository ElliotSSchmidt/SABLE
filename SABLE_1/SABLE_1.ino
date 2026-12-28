#include <Wire.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

struct Vec3 { float x, y, z; };
struct RatePID { float i, prevMeas, dFilt; };

enum Mode { POT_TEST, FLIGHT, PHONE };
const Mode MODE = PHONE;

const char* WIFI_SSID = "SABLE-1";
const char* WIFI_PASS = "changeme123";
const uint32_t LINK_TIMEOUT_MS = 1000;
const bool DEADMAN = true;
const float MAX_FLIGHT_S = 20.0;
const float LAND_RATE_US_S = 150.0;
const bool DRIFT_GUARD = false;
const float DRIFT_TILT_DEG = 10.0;
const uint32_t DRIFT_TILT_MS = 1000;

const int ESC_PIN = 6;
const int SERVO_X_PIN = 5;
const int SERVO_Y_PIN = 4;
const int ARM_PIN = 7;
const int ESTOP_PIN = 15;
const int VBAT_PIN = 1; //100k/10k
const int POT_PIN = 8;
const int IMU_SDA = 11, IMU_SCL = 12;

const int THR_MIN_US = 1000;
const int THR_CAP_US = 1650;
const float THR_RISE_US_S = 600.0;
const int THR_I_START_US = 1350;

const int SERVO_HZ = 100;
const int SERVO_X_TRIM = 1600;
const int SERVO_Y_TRIM = 1400;
//x stops 800-2060 , y 780-1840  (not linear)
const float X_US_PER_DEG_POS = 23.0;
const float X_US_PER_DEG_NEG = 38.1;
const float Y_US_PER_DEG_POS = 29.3;
const float Y_US_PER_DEG_NEG = 41.3;
int degToUs(float deg, int trim, float pos, float neg) {
  return trim + (int)(deg * (deg >= 0 ? pos : neg));
}
const float GIMBAL_LIMIT_DEG = 12.0;
const float FLIGHT_DIR = -1.0; // flip if it corrects wrong way
const bool SWAP_SERVOS = true;
const float ROLL_SIGN = 1.0;
const float PITCH_SIGN = 1.0;

const bool IMU_UPSIDE_DOWN = false;
const float CF_TAU = 1.0;
const float GYRO_LPF_HZ = 60.0;
const float DTERM_LPF_HZ = 30.0;
const float TILT_CUTOFF_DEG = 70.0;
const float ARM_MAX_TILT_DEG = 10.0;

const float VBAT_DIVIDER = 110.0 / 10.0;
float vbatCal = 1.008;
const float VBAT_WARN = 21.0;
const float VBAT_CUT = 19.8;

const float DEF_AP = 3.0, DEF_RP = 0.05, DEF_RI = 0.03, DEF_RD = 0.002;
const float MAX_AP = 10.0, MAX_RP = 0.30, MAX_RI = 0.20, MAX_RD = 0.020;
float angleKp = DEF_AP;
float rateKp = DEF_RP;
float rateKi = DEF_RI;
float rateKd = DEF_RD;
float rollFlip = 1.0, pitchFlip = 1.0;
const float MAX_TRIM = 8.0;
float trimX = 0, trimY = 0;


bool autoTrimOn = true;
float atStepX = 1.0, atStepY = 1.0;
int atLastX = 0, atLastY = 0;
const int AT_MIN_THR_US = 1200;
const float I_LIMIT_DEG = 5.0;

const float LOOP_HZ = 500.0;


Servo servoX, servoY;

Vec3 acc = {0, 0, 1}, gyr = {0, 0, 0}, gyrBias = {0, 0, 0};
float rollOff = 0, pitchOff = 0;
float accZBias = 0;
float roll = 0, pitch = 0, rollRate = 0, pitchRate = 0;

RatePID pidRoll = {0, 0, 0}, pidPitch = {0, 0, 0};

//insane
bool imuOk = false;
bool estopLatched = false;
WebServer server(80);
volatile uint32_t phoneLastMs = 0;
volatile float phoneThr = 0;
volatile bool phoneTouch = false;
volatile bool phoneStop = false;
bool autoLand = false;
uint32_t flightStartMs = 0, tiltSinceMs = 0;
char statusMsg[48] = "";
bool escAttached = false, throttleLive = false;
uint32_t escArmUntil = 0, escCutAt = 0;
bool armed = false, faultLatched = false, needSwitchCycle = true;
float thrCmd = THR_MIN_US;
float potSmooth = 0;
float outRoll = 0, outPitch = 0;
bool gimbalHold = false;
float holdX = 0, holdY = 0;
float vbat = 0;
bool lowBatCut = false;
uint32_t lowVSince = 0;


uint8_t mpuAddr = 0x68;
int imuErrors = 0;
bool imuLost = false;

bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool imuReadBytes(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(mpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if ((int)Wire.requestFrom((int)mpuAddr, (int)n) != (int)n) return false;
  for (uint8_t k = 0; k < n; k++) buf[k] = Wire.read();
  return true;
}


uint8_t imuRead(uint8_t reg) {
  uint8_t v = 0;
  imuReadBytes(reg, &v, 1);
  return v;
}


bool imuBegin() {
  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(5); //stuck bus
  delay(50);
  bool found = false;
  for (uint8_t a = 0x68; a <= 0x69 && !found; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { mpuAddr = a; found = true; }
  }
  if (!found) return false;
  imuWrite(0x6B, 0x80);
  delay(100);
  imuWrite(0x6B, 0x01);
  delay(10);
  imuWrite(0x19, 0x00);
  imuWrite(0x1A, 0x03);
  imuWrite(0x1B, 0x18);
  imuWrite(0x1C, 0x18);
  delay(60);
  if ((imuRead(0x1B) & 0x18) != 0x18 || (imuRead(0x1C) & 0x18) != 0x18) return false;
  return true;
}

bool imuReadRaw(Vec3& a, Vec3& g) {
  uint8_t b[14];
  if (!imuReadBytes(0x3B, b, 14)) return false;
  int16_t r[7];
  for (int k = 0; k < 7; k++) r[k] = (int16_t)((b[2 * k] << 8) | b[2 * k + 1]);
  a = { r[0] / 2048.0f, r[1] / 2048.0f, r[2] / 2048.0f };
  g = { r[4] / 16.4f, r[5] / 16.4f, r[6] / 16.4f };
  if (IMU_UPSIDE_DOWN) { a.y = -a.y; a.z = -a.z; g.y = -g.y; g.z = -g.z; }
  return true;
}

bool calibrateImu() {
  Serial.println("calibrating dont move");
  const int N = 1000;
  int good = 0;
  Vec3 aSum = {0, 0, 0}, gSum = {0, 0, 0};
  for (int k = 0; k < N; k++) {
    Vec3 a, g;
    delay(2);
    if (!imuReadRaw(a, g)) continue;
    good++;
    aSum.x += a.x; aSum.y += a.y; aSum.z += a.z;
    gSum.x += g.x; gSum.y += g.y; gSum.z += g.z;
  }
  if (good < N * 9 / 10) return false;
  gyrBias = { gSum.x / good, gSum.y / good, gSum.z / good };
  Vec3 aAvg = { aSum.x / good, aSum.y / good, aSum.z / good };
  if (aAvg.z < 0.5f) return false;
  if (fabsf(gyrBias.x) > 10 || fabsf(gyrBias.y) > 10 || fabsf(gyrBias.z) > 10) return false;
  accZBias = aAvg.z - sqrtf(fmaxf(0.0f, 1.0f - aAvg.x * aAvg.x - aAvg.y * aAvg.y));
  aAvg.z -= accZBias;
  rollOff = atan2f(aAvg.y, aAvg.z) * RAD_TO_DEG;
  pitchOff = atan2f(-aAvg.x, sqrtf(aAvg.y * aAvg.y + aAvg.z * aAvg.z)) * RAD_TO_DEG;
  roll = pitch = 0;
  return true;
}

void escHoldLow() {
  pinMode(ESC_PIN, OUTPUT);
  digitalWrite(ESC_PIN, LOW);
}

//check nothing else is driving the esc pin
bool escLineClean() {
  pinMode(ESC_PIN, INPUT_PULLDOWN);
  delay(2);
  long highs = 0, lows = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 300) {
    if (digitalRead(ESC_PIN) == HIGH) highs++; else lows++;
    delayMicroseconds(25);
  }
  escHoldLow();
  float f = (float)highs / (float)(highs + lows);
  if (f > 0.02f && f < 0.98f) return false;
  return true;
}

void haltAll() {
  servoX.detach();
  servoY.detach();
  pinMode(SERVO_X_PIN, OUTPUT); digitalWrite(SERVO_X_PIN, LOW);
  pinMode(SERVO_Y_PIN, OUTPUT); digitalWrite(SERVO_Y_PIN, LOW);
  escHoldLow();
  while (true) {
    Serial.println("esc line fault, unplug battery");
    delay(2000);
  }
}

const int ESC_LEDC_CH = 7;
const int ESC_LEDC_BITS = 14; //s3 max
const int ESC_HZ = 50;

void escWriteUs(int us) {
  us = constrain(us, 1000, 2000);
  uint32_t duty = (uint32_t)((uint64_t)us * ((1UL << ESC_LEDC_BITS) - 1) / (1000000UL / ESC_HZ));
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ESC_PIN, duty);
#else
  ledcWrite(ESC_LEDC_CH, duty);
#endif
}

bool escStart() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  bool ok = ledcAttachChannel(ESC_PIN, ESC_HZ, ESC_LEDC_BITS, ESC_LEDC_CH);
#else
  bool ok = ledcSetup(ESC_LEDC_CH, ESC_HZ, ESC_LEDC_BITS) > 0;
  if (ok) ledcAttachPin(ESC_PIN, ESC_LEDC_CH);
#endif
  escAttached = ok;
  if (ok) escWriteUs(THR_MIN_US);
  return ok;
}

void escStop() {
  if (escAttached) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(ESC_PIN);
#else
    ledcDetachPin(ESC_PIN);
#endif
  }
  escAttached = false;
  escHoldLow();
}

float lpfAlpha(float hz, float dt) {
  float rc = 1.0f / (2.0f * PI * hz);
  return dt / (rc + dt);
}

void updateAttitude(float dt) {
  Vec3 a, g;
  if (!imuReadRaw(a, g)) {
    if (++imuErrors >= 10) imuLost = true;
    return;
  }
  imuErrors = 0;
  acc = a;
  acc.z -= accZBias;
  gyr = g;
  float ag = lpfAlpha(GYRO_LPF_HZ, dt);
  rollRate += ((gyr.x - gyrBias.x) - rollRate) * ag;
  pitchRate += ((gyr.y - gyrBias.y) - pitchRate) * ag;

  float accRoll = atan2f(acc.y, acc.z) * RAD_TO_DEG - rollOff;
  float accPitch = atan2f(-acc.x, sqrtf(acc.y * acc.y + acc.z * acc.z)) * RAD_TO_DEG - pitchOff;

  float k = CF_TAU / (CF_TAU + dt);
  roll = k * (roll + rollRate * dt) + (1.0f - k) * accRoll;
  pitch = k * (pitch + pitchRate * dt) + (1.0f - k) * accPitch;
}

float ratePID(RatePID& s, float target, float meas, float dt, bool integrate) {
  float err = target - meas;
  if (integrate) s.i = constrain(s.i + rateKi * err * dt, -I_LIMIT_DEG, I_LIMIT_DEG);
  float dRaw = -(meas - s.prevMeas) / dt;
  s.prevMeas = meas;
  s.dFilt += (dRaw - s.dFilt) * lpfAlpha(DTERM_LPF_HZ, dt);
  return rateKp * err + s.i + rateKd * s.dFilt;
}

void resetPID(RatePID& s, float meas) {
  s.i = 0;
  s.prevMeas = meas;
  s.dFilt = 0;
}

void writeServosDeg(float xDeg, float yDeg) {
  xDeg = constrain(xDeg + trimX, -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG);
  yDeg = constrain(yDeg + trimY, -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG);
  servoX.writeMicroseconds(degToUs(xDeg, SERVO_X_TRIM, X_US_PER_DEG_POS, X_US_PER_DEG_NEG));
  servoY.writeMicroseconds(degToUs(yDeg, SERVO_Y_TRIM, Y_US_PER_DEG_POS, Y_US_PER_DEG_NEG));
}

void writeGimbal(float rollDeg, float pitchDeg) {
  if (SWAP_SERVOS) writeServosDeg(pitchDeg, rollDeg);
  else writeServosDeg(rollDeg, pitchDeg);
}

float readPot01() {
  int raw = analogRead(POT_PIN);
  potSmooth += (raw - potSmooth) * 0.05f;
  float p = (potSmooth - 80.0f) / (4095.0f - 80.0f);
  return constrain(p, 0.0f, 1.0f);
}

void updateBattery() {
  static uint32_t lastRead = 0;
  if (millis() - lastRead < 100) return;
  lastRead = millis();
  float v = analogReadMilliVolts(VBAT_PIN) * 0.001f * VBAT_DIVIDER * vbatCal;
  vbat = (vbat == 0) ? v : vbat + (v - vbat) * 0.2f;
  // under 5v its just usb
  if (vbat > 5.0f && vbat < VBAT_CUT) {
    if (lowVSince == 0) lowVSince = millis();
    if (millis() - lowVSince > 3000) lowBatCut = true;
  } else {
    lowVSince = 0;
  }
}

bool armSwitchOn() { return digitalRead(ARM_PIN) == LOW; }

void disarm(const char* why) {
  if (armed) escCutAt = millis() + 500;
  armed = false;
  needSwitchCycle = true;
  throttleLive = false;
  autoLand = false;
  flightStartMs = 0;
  tiltSinceMs = 0;
  thrCmd = THR_MIN_US;
  strncpy(statusMsg, why, sizeof(statusMsg) - 1);
  if (escAttached) escWriteUs(THR_MIN_US);
}

void printGains() {
  Serial.printf("ap %.3f rp %.4f ri %.4f rd %.4f vcal %.3f tx %.1f ty %.1f\n",
                angleKp, rateKp, rateKi, rateKd, vbatCal, trimX, trimY);
}

void runCommand(String s) {
  s.trim();
  if (s == "p") { printGains(); return; }
  if (s == "pot") {
    Serial.printf("pot %d %.2f\n", analogRead(POT_PIN), readPot01());
    return;
  }
  int sp = s.indexOf(' ');
  String cmd = (sp < 0) ? s : s.substring(0, sp);
  String arg = (sp < 0) ? "" : s.substring(sp + 1);
  arg.trim();

  if (cmd == "rp") rateKp = arg.toFloat();
  else if (cmd == "ri") rateKi = arg.toFloat();
  else if (cmd == "rd") rateKd = arg.toFloat();
  else if (cmd == "ap") angleKp = arg.toFloat();
  else if (cmd == "vcal") vbatCal = arg.toFloat();
  else if (cmd == "g") {
    if (MODE != POT_TEST) return;
    if (arg == "off") { gimbalHold = false; return; }
    int sp2 = arg.indexOf(' ');
    holdX = (sp2 < 0) ? arg.toFloat() : arg.substring(0, sp2).toFloat();
    holdY = (sp2 < 0) ? 0 : arg.substring(sp2 + 1).toFloat();
    gimbalHold = true;
    return;
  }
  else return;
  printGains();
}

void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) runCommand(line);
      line = "";
    } else if (line.length() < 40) {
      line += c;
    }
  }
}

//This UI was done mostly by AI I hate html
const char PHONE_PAGE[] =
  "<!DOCTYPE html><html><head><meta name=\"viewport\" content=\"width=device-width,initial-scale=1,user-scalable=no\">\n"
  "<title>SABLE-1</title><style>\n"
  "html,body{margin:0;height:100%;background:#111;color:#eee;font-family:-apple-system,Segoe UI,sans-serif;touch-action:none;user-select:none;-webkit-user-select:none;overscroll-behavior:none}\n"
  "#wrap{display:flex;flex-direction:column;height:100%;padding:12px;box-sizing:border-box;gap:10px}\n"
  "#st{font-size:30px;font-weight:800;text-align:center;padding:12px;border-radius:12px;background:#333}\n"
  "#info{font-size:15px;text-align:center;opacity:.85;min-height:20px}\n"
  "#pad{flex:1;position:relative;border-radius:16px;background:#222;overflow:hidden;border:2px solid #444}\n"
  "#fill{position:absolute;left:0;right:0;bottom:0;height:0;background:#2a7}\n"
  "#lbl{position:absolute;left:0;right:0;top:0;bottom:0;display:flex;align-items:center;justify-content:center;font-size:34px;font-weight:800;pointer-events:none;text-align:center}\n"
  "#stop{height:120px;font-size:40px;font-weight:900;border:0;border-radius:16px;background:#d22;color:#fff}\n"
  "#g{background:#1a1a1a;border-radius:12px;padding:4px 10px;font-size:15px}\n"
  "#g summary{font-weight:700;padding:8px 0}\n"
  ".row{display:flex;align-items:center;gap:8px;margin:4px 0}\n"
  ".row b{width:26px}.row input{flex:1;height:34px}\n"
  ".row span{width:62px;text-align:right;font-variant-numeric:tabular-nums}\n"
  ".btns{display:flex;gap:8px;margin:8px 0 4px}\n"
  ".btns button{flex:1;height:44px;font-size:17px;font-weight:700;border:0;border-radius:10px;background:#444;color:#eee}\n"
  "#gmsg{font-size:13px;opacity:.8;min-height:18px;padding-bottom:4px}\n"
  "</style></head><body><div id=\"wrap\">\n"
  "<div id=\"st\">CONNECTING</div><div id=\"info\"></div>\n"
  "<details id=\"g\"><summary>Gains</summary>\n"
  "<div class=\"row\"><b>ap</b><input type=\"range\" id=\"ap\" min=\"0\" max=\"10\" step=\"0.1\"><span id=\"apv\">-</span></div>\n"
  "<div class=\"row\"><b>rp</b><input type=\"range\" id=\"rp\" min=\"0\" max=\"0.3\" step=\"0.005\"><span id=\"rpv\">-</span></div>\n"
  "<div class=\"row\"><b>ri</b><input type=\"range\" id=\"ri\" min=\"0\" max=\"0.2\" step=\"0.005\"><span id=\"riv\">-</span></div>\n"
  "<div class=\"row\"><b>rd</b><input type=\"range\" id=\"rd\" min=\"0\" max=\"0.02\" step=\"0.0005\"><span id=\"rdv\">-</span></div>\n"
  "<div class=\"row\"><b>tX</b><input type=\"range\" id=\"tx\" min=\"-8\" max=\"8\" step=\"0.1\"><span id=\"txv\">-</span></div>\n"
  "<div class=\"row\"><b>tY</b><input type=\"range\" id=\"ty\" min=\"-8\" max=\"8\" step=\"0.1\"><span id=\"tyv\">-</span></div>\n"
  "<div class=\"btns\"><button id=\"atb\">Auto-trim</button></div>\n"
  "<div class=\"btns\"><button id=\"flr\">Flip roll</button><button id=\"flp\">Flip pitch</button></div>\n"
  "<div class=\"btns\"><button id=\"gsave\">Save</button><button id=\"gdef\">Defaults</button></div>\n"
  "<div id=\"gmsg\"></div></details>\n"
  "<div id=\"pad\"><div id=\"fill\"></div><div id=\"lbl\">HOLD + SLIDE UP</div></div>\n"
  "<button id=\"stop\">STOP</button></div>\n"
  "<script>\n"
  "var t=0,down=false,stop=false,ok=0,lastMsg='';\n"
  "var pad=document.getElementById('pad'),fill=document.getElementById('fill'),lbl=document.getElementById('lbl'),st=document.getElementById('st'),info=document.getElementById('info');\n"
  "function setFromY(y){var r=pad.getBoundingClientRect();t=Math.round(Math.max(0,Math.min(1,(r.bottom-y)/r.height))*100);}\n"
  "function draw(){fill.style.height=(down?t:0)+'%';lbl.textContent=down?(t+'%'):'HOLD + SLIDE UP';}\n"
  "pad.addEventListener('pointerdown',function(e){down=true;try{pad.setPointerCapture(e.pointerId);}catch(x){}setFromY(e.clientY);draw();});\n"
  "pad.addEventListener('pointermove',function(e){if(down){setFromY(e.clientY);draw();}});\n"
  "function up(){down=false;t=0;draw();}\n"
  "pad.addEventListener('pointerup',up);pad.addEventListener('pointercancel',up);pad.addEventListener('lostpointercapture',up);\n"
  "document.getElementById('stop').addEventListener('pointerdown',function(){stop=true;up();});\n"
  "document.addEventListener('visibilitychange',function(){if(document.hidden)up();});\n"
  "function show(s,c){st.textContent=s;st.style.background=c;}\n"
  "function tick(){\n"
  "  if(document.hidden){setTimeout(tick,100);return;}\n"
  "  var c=new AbortController();var to=setTimeout(function(){c.abort();},400);\n"
  "  fetch('/c?t='+(down?t:0)+'&d='+(down?1:0)+'&s='+(stop?1:0),{signal:c.signal,cache:'no-store'})\n"
  "  .then(function(r){return r.json();}).then(function(j){\n"
  "    ok=Date.now();\n"
  "    var col={LIVE:'#2a7',ARMING:'#c80',LANDING:'#c80',STOPPED:'#d22',SAFE:'#333'}[j.st]||'#333';\n"
  "    show(stop?'STOPPED':j.st,stop?'#d22':col);\n"
  "    if(j.msg&&j.msg!==lastMsg&&j.msg.indexOf('auto-trim')>=0)gsend('/g');lastMsg=j.msg;\n"
  "    info.textContent='thr '+j.thr+' | '+j.v.toFixed(1)+' V | roll '+j.r+' | pitch '+j.p+(j.msg?' | '+j.msg:'');\n"
  "  }).catch(function(e){}).then(function(){\n"
  "    clearTimeout(to);\n"
  "    if(Date.now()-ok>1000)show('LINK LOST','#d22');\n"
  "    setTimeout(tick,100);\n"
  "  });\n"
  "}\n"
  "var G=['ap','rp','ri','rd','tx','ty'],DEC={ap:1,rp:3,ri:3,rd:4,tx:1,ty:1},gmsg=document.getElementById('gmsg');\n"
  "function glbl(k){document.getElementById(k+'v').textContent=(+document.getElementById(k).value).toFixed(DEC[k]);}\n"
  "function fl(id,on,n){var b=document.getElementById(id);b.textContent=n+(on?': FLIPPED':': normal');b.style.background=on?'#c80':'#444';}\n"
  "function gshow(j){G.forEach(function(k){document.getElementById(k).value=j[k];glbl(k);});fl('flr',j.fr,'Roll');fl('flp',j.fp,'Pitch');var a=document.getElementById('atb');a.textContent='Auto-trim: '+(j.at?'ON':'OFF');a.style.background=j.at?'#2a7':'#444';gmsg.textContent=j.m||'';}\n"
  "function gsend(u){fetch(u,{cache:'no-store'}).then(function(r){return r.json();}).then(gshow).catch(function(){gmsg.textContent='not sent, try again';});}\n"
  "function gq(x){return '/g?'+G.map(function(k){return k+'='+document.getElementById(k).value;}).join('&')+(x||'');}\n"
  "G.forEach(function(k){var e=document.getElementById(k);e.addEventListener('input',function(){glbl(k);});e.addEventListener('change',function(){gsend(gq());});});\n"
  "document.getElementById('gsave').addEventListener('click',function(){gsend(gq('&save=1'));});\n"
  "document.getElementById('atb').addEventListener('click',function(){gsend('/g?auto=1');});\n"
  "document.getElementById('flr').addEventListener('click',function(){gsend('/g?flip=r');});\n"
  "document.getElementById('flp').addEventListener('click',function(){gsend('/g?flip=p');});\n"
  "document.getElementById('gdef').addEventListener('click',function(){gsend('/g?def=1');});\n"
  "gsend('/g');\n"
  "tick();\n"
  "</script></body></html>\n";

bool linkOk() {
  uint32_t last = phoneLastMs;
  return last != 0 && (millis() - last) < LINK_TIMEOUT_MS;
}

float phoneInput() {
  if (!linkOk()) return 0;
  if (DEADMAN && !phoneTouch) return 0;
  return constrain((float)phoneThr, 0.0f, 1.0f);
}

const char* stateName() {
  if (estopLatched) return "STOPPED";
  if (!armed) return "SAFE";
  if (!throttleLive) return "ARMING";
  if (autoLand) return "LANDING";
  return "LIVE";
}

void handleRoot() { server.send(200, "text/html", PHONE_PAGE); }

void handleCtrl() {
  int t = server.arg("t").toInt();
  phoneThr = constrain(t, 0, 100) / 100.0f;
  phoneTouch = (server.arg("d") == "1");
  if (server.arg("s") == "1") phoneStop = true;
  phoneLastMs = millis();
  char buf[192];
  snprintf(buf, sizeof(buf), "{\"st\":\"%s\",\"r\":%.1f,\"p\":%.1f,\"thr\":%d,\"v\":%.2f,\"msg\":\"%s\"}",
           stateName(), roll, pitch, (int)thrCmd, vbat, statusMsg);
  server.send(200, "application/json", buf);
}

void loadGains() {
  Preferences p;
  p.begin("sable", true);
  angleKp = constrain(p.getFloat("ap", DEF_AP), 0.0f, MAX_AP);
  rateKp = constrain(p.getFloat("rp", DEF_RP), 0.0f, MAX_RP);
  rateKi = constrain(p.getFloat("ri", DEF_RI), 0.0f, MAX_RI);
  rateKd = constrain(p.getFloat("rd", DEF_RD), 0.0f, MAX_RD);
  rollFlip = p.getFloat("fr", 1.0f) < 0 ? -1.0f : 1.0f;
  pitchFlip = p.getFloat("fp", 1.0f) < 0 ? -1.0f : 1.0f;
  trimX = constrain(p.getFloat("tx", 0.0f), -MAX_TRIM, MAX_TRIM);
  trimY = constrain(p.getFloat("ty", 0.0f), -MAX_TRIM, MAX_TRIM);
  autoTrimOn = p.getFloat("at", 1.0f) > 0.5f;
  p.end();
}

void saveGains() {
  Preferences p;
  p.begin("sable", false);
  p.putFloat("ap", angleKp);
  p.putFloat("rp", rateKp);
  p.putFloat("ri", rateKi);
  p.putFloat("rd", rateKd);
  p.putFloat("fr", rollFlip);
  p.putFloat("fp", pitchFlip);
  p.putFloat("tx", trimX);
  p.putFloat("ty", trimY);
  p.putFloat("at", autoTrimOn ? 1.0f : 0.0f);
  p.end();
}

int atAxisStep(float c, float mag) { return fabsf(c) > 0.5f * mag ? (c > 0 ? 1 : -1) : 0; }

void autoTrimAfterTip() {
  float cr = FLIGHT_DIR * ROLL_SIGN * rollFlip * (-roll);
  float cp = FLIGHT_DIR * PITCH_SIGN * pitchFlip * (-pitch);
  float cx = SWAP_SERVOS ? cp : cr;
  float cy = SWAP_SERVOS ? cr : cp;
  float mag = fmaxf(fabsf(cx), fabsf(cy));
  if (mag < 1.0f) return;
  int sx = atAxisStep(cx, mag), sy = atAxisStep(cy, mag);
  //went too far, halve it
  if (sx && sx == -atLastX) atStepX = fmaxf(0.25f, atStepX * 0.5f);
  if (sy && sy == -atLastY) atStepY = fmaxf(0.25f, atStepY * 0.5f);
  if (sx) { trimX = constrain(trimX + sx * atStepX, -MAX_TRIM, MAX_TRIM); atLastX = sx; }
  if (sy) { trimY = constrain(trimY + sy * atStepY, -MAX_TRIM, MAX_TRIM); atLastY = sy; }
  saveGains();
  snprintf(statusMsg, sizeof(statusMsg), "tipped: auto-trim X %+.2f Y %+.2f", trimX, trimY);
}

bool gainArg(const char* k, float& v, float hi) {
  if (!server.hasArg(k)) return false;
  float x = server.arg(k).toFloat();
  if (isnan(x)) return false;
  v = constrain(x, 0.0f, hi);
  return true;
}

void handleGains() {
  const char* m = "";
  if (server.hasArg("def")) {
    angleKp = DEF_AP; rateKp = DEF_RP; rateKi = DEF_RI; rateKd = DEF_RD;
    m = "defaults set (not saved)";
  } else {
    bool ch = false;
    ch |= gainArg("ap", angleKp, MAX_AP);
    ch |= gainArg("rp", rateKp, MAX_RP);
    ch |= gainArg("ri", rateKi, MAX_RI);
    ch |= gainArg("rd", rateKd, MAX_RD);
    if (ch) m = "set (not saved)";
  }
  if (server.hasArg("tx") || server.hasArg("ty")) {
    float tx = trimX, ty = trimY;
    if (server.hasArg("tx")) { float v = server.arg("tx").toFloat(); if (!isnan(v)) tx = constrain(v, -MAX_TRIM, MAX_TRIM); }
    if (server.hasArg("ty")) { float v = server.arg("ty").toFloat(); if (!isnan(v)) ty = constrain(v, -MAX_TRIM, MAX_TRIM); }
    if (tx != trimX || ty != trimY) {
      if (armed) m = "disarm first to trim";
      else { trimX = tx; trimY = ty; atStepX = atStepY = 1.0; atLastX = atLastY = 0; m = "trim set (not saved)"; }
    }
  }
  if (server.hasArg("auto")) {
    autoTrimOn = !autoTrimOn;
    m = autoTrimOn ? "auto-trim on (not saved)" : "auto-trim off (not saved)";
  }
  if (server.hasArg("flip")) {
    if (armed) m = "disarm first to flip";
    else {
      String a = server.arg("flip");
      if (a == "r") rollFlip = -rollFlip;
      if (a == "p") pitchFlip = -pitchFlip;
      m = "flipped (not saved)";
    }
  }
  if (server.arg("save") == "1") {
    if (armed) m = "disarm first to save"; //flash write stalls loop
    else { saveGains(); m = "saved"; }
  }
  char buf[240];
  snprintf(buf, sizeof(buf), "{\"ap\":%.2f,\"rp\":%.4f,\"ri\":%.4f,\"rd\":%.5f,\"tx\":%.2f,\"ty\":%.2f,\"fr\":%d,\"fp\":%d,\"at\":%d,\"m\":\"%s\"}",
           angleKp, rateKp, rateKi, rateKd, trimX, trimY, rollFlip < 0 ? 1 : 0, pitchFlip < 0 ? 1 : 0, autoTrimOn ? 1 : 0, m);
  server.send(200, "application/json", buf);
}

void webTask(void* arg) {
  for (;;) {
    server.handleClient();
    vTaskDelay(1);
  }
}

void startPhoneLink() {
  //full power kept resetting the board
  WiFi.mode(WIFI_AP);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  delay(50);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  server.on("/", handleRoot);
  server.on("/c", handleCtrl);
  server.on("/g", handleGains);
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
  Serial.println(WiFi.softAPIP());
}

void setup() {
  escHoldLow();
  Serial.begin(115200);
  delay(300);
  pinMode(ARM_PIN, INPUT_PULLUP);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  analogReadResolution(12);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  servoX.setPeriodHertz(SERVO_HZ);
  servoX.attach(SERVO_X_PIN, 500, 2500);
  servoY.setPeriodHertz(SERVO_HZ);
  servoY.attach(SERVO_Y_PIN, 500, 2500);
  writeServosDeg(0, 0);
  delay(100);
  if (!escLineClean()) haltAll();

  imuOk = imuBegin() && calibrateImu();
  if (!imuOk) Serial.println("imu fail");
  loadGains();
  if (MODE == PHONE) startPhoneLink(); 
  enableLoopWDT();
}


void loop() {
  static uint32_t last = micros();
  uint32_t now = micros();
  

  if (now - last < (uint32_t)(1000000.0f / LOOP_HZ)) return;


  float dt = (now - last) * 1e-6f;
  last = now;
  if (armed && dt > 0.05f) {
    disarm("loop stalled"); 
    faultLatched = true; 
  }
  if (dt > 0.02f) dt = 0.02f;

  handleSerial();
  if (imuOk) updateAttitude(dt);

  float pot = readPot01();
  float input = (MODE == PHONE) ? phoneInput() : pot;
 
  updateBattery();
 

  //latches till reboot
  if (!estopLatched && digitalRead(ESTOP_PIN) == LOW) {

    estopLatched = true;
    disarm("E-STOP pressed");

  }
  if (phoneStop && !estopLatched) {

    estopLatched = true;
    disarm("phone STOP");

  }
  if (MODE == PHONE && armed && !linkOk()) {

    disarm("phone link lost");
    faultLatched = true;

  }

  bool sw = armSwitchOn();
  if (!sw) {


    needSwitchCycle = false;
    faultLatched = false;

    if (armed) disarm("switch off");


  }
  if (!armed && sw && !needSwitchCycle && !faultLatched) {

    bool tilted = fabsf(roll) > ARM_MAX_TILT_DEG || fabsf(pitch) > ARM_MAX_TILT_DEG;


    if (estopLatched || !imuOk || imuLost || tilted || (MODE == PHONE && !linkOk()) || input > 0.03f) {

      faultLatched = true;
      Serial.println("cant arm");
    } else if (!escStart()) {
      faultLatched = true;

      escStop();
    } else {

      armed = true;
      throttleLive = false;
      escArmUntil = millis() + 3000;
      thrCmd = THR_MIN_US;


      resetPID(pidRoll, rollRate);
      resetPID(pidPitch, pitchRate);
      strncpy(statusMsg, "", sizeof(statusMsg));
    }
  }
  if (armed && (fabsf(roll) > TILT_CUTOFF_DEG || fabsf(pitch) > TILT_CUTOFF_DEG)) {
    bool learn = autoTrimOn && throttleLive && thrCmd > AT_MIN_THR_US;
    disarm("tilt past limit");
    faultLatched = true;
    if (learn) autoTrimAfterTip();
  }
  if (armed && lowBatCut) {
    disarm("battery low");
    faultLatched = true;


  }
  if (armed && imuLost) {
    disarm("IMU lost");
    faultLatched = true;
  }
  if (DRIFT_GUARD && armed && throttleLive && (fabsf(roll) > DRIFT_TILT_DEG || fabsf(pitch) > DRIFT_TILT_DEG)) {
    if (tiltSinceMs == 0) tiltSinceMs = millis(); //

    else if (millis() - tiltSinceMs > DRIFT_TILT_MS) {

      disarm("leaning too long (drifting)");
      faultLatched = true;
    }
  } else {
    tiltSinceMs = 0;
  }
  if (armed && throttleLive && MODE != POT_TEST) {
    if (flightStartMs == 0 && thrCmd > THR_I_START_US) flightStartMs = millis();
    if (!autoLand && flightStartMs != 0 && millis() - flightStartMs > (uint32_t)(MAX_FLIGHT_S * 1000)) {

      autoLand = true;
      strncpy(statusMsg, "time limit: landing", sizeof(statusMsg) - 1);


    }
  }




  if (armed && !throttleLive && (int32_t)(millis() - escArmUntil) >= 0) {
    if (input > 0.03f) {
      disarm("throttle moved during arming");
      faultLatched = true;
    } else {
      throttleLive = true;
    }
  }
  // slow up , instant down
  float target = throttleLive ? THR_MIN_US + input * (THR_CAP_US - THR_MIN_US) : THR_MIN_US;
  if (autoLand) target = fminf(target, fmaxf(THR_MIN_US, thrCmd - LAND_RATE_US_S * dt));
  if (target > thrCmd) thrCmd = fminf(target, thrCmd + THR_RISE_US_S * dt);
  else thrCmd = target;
  if (armed && autoLand && thrCmd <= THR_MIN_US + 30) disarm("auto-land done");
  if (escAttached) escWriteUs((int)thrCmd);
  if (!armed && escAttached && (int32_t)(millis() - escCutAt) >= 0) escStop();

  if ((MODE == FLIGHT || MODE == PHONE) && armed) {
    bool integrate = thrCmd > THR_I_START_US;
    float rollRateTarget = angleKp * (0.0f - roll);
    float pitchRateTarget = angleKp * (0.0f - pitch);
    outRoll = FLIGHT_DIR * ROLL_SIGN * rollFlip * ratePID(pidRoll, rollRateTarget, rollRate, dt, integrate);
    outPitch = FLIGHT_DIR * PITCH_SIGN * pitchFlip * ratePID(pidPitch, pitchRateTarget, pitchRate, dt, integrate);
    writeGimbal(outRoll, outPitch);
  } else {
    outRoll = outPitch = 0;
    resetPID(pidRoll, rollRate);
    resetPID(pidPitch, pitchRate);
    if (MODE == POT_TEST && gimbalHold) writeServosDeg(holdX, holdY);
    else writeServosDeg(0, 0);
  }

   


  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 50) {
    lastPrint = millis();
    Serial.printf("%s r %.1f p %.1f g %.1f %.1f thr %d %.2fV%s\n",
                  stateName(), roll, pitch, outRoll, outPitch, (int)thrCmd, vbat,
                  (vbat > 5.0f && vbat < VBAT_WARN) ? " LOW" : "");
  }
}



