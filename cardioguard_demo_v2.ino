/*
  CardioGuard demo v2 - NodeMCU (ESP8266) + MAX30102 + 16x2 I2C LCD
  Board : NodeMCU 1.0 (ESP-12E Module)
  Libs  : "SparkFun MAX3010x Pulse and Proximity Sensor Library"
          "LiquidCrystal I2C" (Frank de Brabander)
  Wiring: SDA -> D2, SCL -> D1 (MAX30102 and LCD share the same two wires)
  Phone : WiFi "CardioGuard" (pass 12345678), open http://192.168.4.1

  What is new in v2 (heart rate part):
   - own beat detector that works for weak AND strong pulse signals
     (the library one rejects strong signals, so HR stayed "--")
   - beat timing from the sample counter (100 samples/s), not millis()
   - HR = average of the last good beat intervals, outliers ignored
   - a short finger slip (under 1.5 s) no longer resets the HR
   - LED power guard: keeps the sensor away from saturation
   - LCD rewritten in place (no clear) and re-initialised every ~20 s
  NOTE: screening demo only, NOT a medical diagnosis.
*/
#include <Wire.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <LiquidCrystal_I2C.h>
#include "MAX30105.h"
#include "spo2_algorithm.h"

const int USER_AGE = 20;                 // change to the person's age for the demo
const uint32_t FINGER_MIN = 30000;       // IR above this = finger on the sensor

LiquidCrystal_I2C *lcd;
MAX30105 sensor;
ESP8266WebServer server(80);

// ---- BEGIN BeatDetector ----
// Feed ONE sample (IR value) at 100 Hz. t = running sample counter.
// Band-pass filter (0.6 to 4 Hz) removes drift and noise, then the shape of the pulse is
// used, so the size of the signal does not matter.
struct BeatDetector {
  // 2nd-order Butterworth filters for 100 samples/s: high-pass 0.6 Hz, low-pass 4 Hz
  static constexpr float HB0 = 0.97369481f, HB1 = -1.94738962f, HB2 = 0.97369481f;
  static constexpr float HA1 = -1.94669754f, HA2 = 0.94808171f;
  static constexpr float LB0 = 0.01335920f, LB1 = 0.02671840f, LB2 = 0.01335920f;
  static constexpr float LA1 = -1.64745998f, LA2 = 0.70089678f;

  float base = 0;
  float hx1 = 0, hx2 = 0, hy1 = 0, hy2 = 0;     // high-pass state
  float lx1 = 0, lx2 = 0, ly1 = 0, ly2 = 0;     // low-pass state
  float amp = 0;
  int warm = 0;
  bool init = false, armed = false, haveBeat = false;
  uint32_t lastBeatT = 0;
  float hist[8];
  int nHist = 0, pos = 0, rejected = 0;
  float bpm = 0;

  void reset() {
    init = false; armed = false; haveBeat = false;
    nHist = 0; pos = 0; rejected = 0; bpm = 0; amp = 0; warm = 0;
  }

  static float medianOf(const float *a, int n) {
    float t[8];
    for (int i = 0; i < n; i++) t[i] = a[i];
    for (int i = 1; i < n; i++) {
      float v = t[i]; int j = i - 1;
      while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
      t[j + 1] = v;
    }
    return (n % 2) ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
  }

  void recompute() {
    if (nHist < 5) { bpm = 0; return; }         // need 5 good intervals first
    float med = medianOf(hist, nHist);
    float sum = 0; int cnt = 0;
    for (int i = 0; i < nHist; i++)
      if (hist[i] > 0.85f * med && hist[i] < 1.15f * med) { sum += hist[i]; cnt++; }
    if (cnt == 0) { bpm = 0; return; }
    bpm = 60000.0f / (sum / cnt);
  }

  void addInterval(float ms) {
    if (nHist >= 3) {
      float med = medianOf(hist, nHist);
      if (ms < 0.7f * med || ms > 1.4f * med) {   // does not fit the recent rhythm
        if (++rejected < 4) return;               // ignore it...
        nHist = 0; pos = 0; rejected = 0;         // ...unless it keeps happening: relearn
      } else {
        rejected = 0;
      }
    }
    hist[pos] = ms;
    pos = (pos + 1) % 8;
    if (nHist < 8) nHist++;
    recompute();
  }

  void update(uint32_t ir, uint32_t t) {
    if (!init) {                                  // start from the first sample (no big step)
      base = (float)ir;
      hx1 = hx2 = 0; hy1 = hy2 = 0; lx1 = lx2 = 0; ly1 = ly2 = 0;
      amp = 0; warm = 0; init = true;
      return;
    }
    float x = (float)ir - base;
    float hp = HB0 * x + HB1 * hx1 + HB2 * hx2 - HA1 * hy1 - HA2 * hy2;
    hx2 = hx1; hx1 = x; hy2 = hy1; hy1 = hp;
    float lp = LB0 * hp + LB1 * lx1 + LB2 * lx2 - LA1 * ly1 - LA2 * ly2;
    lx2 = lx1; lx1 = hp; ly2 = ly1; ly1 = lp;

    if (warm < 150) { warm++; return; }           // ignore the first 1.5 s (finger settling)

    float a = lp < 0 ? -lp : lp;
    amp = (a > amp) ? a : amp * 0.993f;           // size of the pulse (decays slowly)
    float h = 0.3f * amp;
    if (h < 12.0f) h = 12.0f;
    if (lp < -h) armed = true;                    // signal went clearly negative...
    if (armed && lp >= 0) {                       // ...and now crosses back up = one beat
      armed = false;
      if (!haveBeat) {
        lastBeatT = t; haveBeat = true;
      } else {
        uint32_t d = t - lastBeatT;
        if (d >= 30) {                            // at least 300 ms since the last beat
          if (d <= 150) addInterval(d * 10.0f);   // 300 to 1500 ms (40 to 200 BPM)
          lastBeatT = t;
        }
      }
    }
    if (haveBeat && (t - lastBeatT) > 300) {      // no beat for 3 s
      haveBeat = false; nHist = 0; pos = 0; rejected = 0; bpm = 0;
    }
  }
};
// ---- END BeatDetector ----

BeatDetector det;
uint32_t sampleCount = 0;
int lowRun = 0;
uint8_t ledPower = 60;

const int BUF = 100;
uint32_t irBuf[BUF], redBuf[BUF];
int32_t spo2, hr;
int8_t spo2Valid, hrValid;

int showHR = 0, showSpO2 = 0;
bool finger = false;
unsigned long lastFingerMs = 0;
String risk = "--";

String riskLevel(int h, int s) {
  int pts = 0;
  if (h > 100 || h < 50) pts += 2; else if (h > 90 || h < 55) pts += 1;
  if (s < 92) pts += 3; else if (s < 95) pts += 2;
  if (USER_AGE >= 45) pts += 1;
  if (pts >= 4) return "HIGH";
  if (pts >= 2) return "MODERATE";
  return "LOW";
}

const char PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>CardioGuard</title>
<style>
body{font-family:sans-serif;background:#0f172a;color:#e2e8f0;text-align:center;margin:0;padding:20px}
.card{background:#1e293b;border-radius:16px;padding:16px;margin:12px auto;max-width:340px}
.big{font-size:56px;font-weight:700}.small{opacity:.7;font-size:13px}
</style></head><body>
<h2>CardioGuard</h2>
<div class="card"><div class="small">Heart rate (BPM)</div><div class="big" id="hr">--</div></div>
<div class="card"><div class="small">SpO2 (%)</div><div class="big" id="sp">--</div></div>
<div class="card"><div class="small">Screening risk</div><div class="big" id="rk">--</div></div>
<p class="small" id="st">Place finger on sensor</p>
<p class="small">Screening only - not a medical diagnosis.</p>
<script>
setInterval(()=>fetch('/data').then(r=>r.json()).then(d=>{
hr.innerText=d.finger&&d.hr>0?d.hr:'--';sp.innerText=d.finger&&d.spo2>0?d.spo2:'--';rk.innerText=d.finger?d.risk:'--';
st.innerText=d.finger?'Reading...':'Place finger on sensor';}).catch(()=>{}),1000);
</script></body></html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleData() {
  String j = "{\"hr\":" + String(showHR) + ",\"spo2\":" + String(showSpO2) +
             ",\"risk\":\"" + risk + "\",\"finger\":" + (finger ? "true" : "false") + "}";
  server.send(200, "application/json", j);
}

// Read samples at 100/s. Beats are detected on every sample.
// SpO2 buffers get the average of every 4 samples (25/s).
void readSamples(int start) {
  int i = start;
  uint32_t sumRed = 0, sumIr = 0;
  int n = 0;
  while (i < BUF) {
    while (!sensor.available()) { sensor.check(); server.handleClient(); yield(); }
    uint32_t red = sensor.getRed();
    uint32_t ir = sensor.getIR();
    sensor.nextSample();

    sampleCount++;
    if (ir > FINGER_MIN) {
      lowRun = 0;
      det.update(ir, sampleCount);
    } else if (++lowRun > 150) {                 // finger really gone (1.5 s)
      det.reset();
    }

    sumRed += red; sumIr += ir; n++;
    if (n == 4) {
      redBuf[i] = sumRed / 4;
      irBuf[i] = sumIr / 4;
      i++; sumRed = 0; sumIr = 0; n = 0;
    }
  }
}

// Keep the red/IR LEDs away from saturation (IR near 262000) or too weak a signal.
void autoGain(uint32_t avgIR) {
  static unsigned long lastAdj = 0;
  if (millis() - lastAdj < 3000) return;
  if (avgIR > 235000 && ledPower > 20) {
    ledPower -= 8;
  } else if (avgIR > FINGER_MIN && avgIR < 70000 && ledPower < 150) {
    ledPower += 8;
  } else {
    return;
  }
  sensor.setPulseAmplitudeRed(ledPower);
  sensor.setPulseAmplitudeIR(ledPower);
  lastAdj = millis();
}

void printLine(int row, String s) {              // always writes exactly 16 characters
  while (s.length() < 16) s += ' ';
  lcd->setCursor(0, row);
  lcd->print(s.substring(0, 16));
}

void updateLCD() {
  static int n = 0;
  if (++n % 20 == 0) { lcd->init(); lcd->backlight(); }   // re-start the LCD about every 20 s
  if (!finger) {
    printLine(0, "CardioGuard");
    printLine(1, "Place finger...");
    return;
  }
  String hrTxt = (showHR > 0) ? String(showHR) : String("--");
  String spTxt = (showSpO2 > 0) ? String(showSpO2) + "%" : String("--");
  printLine(0, "HR:" + hrTxt + " SpO2:" + spTxt);
  printLine(1, "Risk: " + risk);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(4, 5);

  Serial.println("\nI2C scan:");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.print("found 0x"); Serial.println(a, HEX); }
  }

  uint8_t lcdAddr = 0x27;
  Wire.beginTransmission(0x27);
  if (Wire.endTransmission() != 0) lcdAddr = 0x3F;
  lcd = new LiquidCrystal_I2C(lcdAddr, 16, 2);
  lcd->init(); lcd->backlight();
  lcd->setCursor(0, 0); lcd->print("CardioGuard");
  lcd->setCursor(0, 1); lcd->print("Starting...");

  if (!sensor.begin(Wire, I2C_SPEED_STANDARD)) {
    lcd->clear(); lcd->print("MAX30102 ERROR");
    lcd->setCursor(0, 1); lcd->print("Check wiring");
    Serial.println("MAX30102 not found");
    while (1) { delay(100); }
  }
  // brightness, avg, ledMode(red+IR), sampleRate, pulseWidth, adcRange
  // 400 / 4 averaging = 100 samples per second
  sensor.setup(ledPower, 4, 2, 400, 411, 4096);

  WiFi.mode(WIFI_AP);
  WiFi.softAP("CardioGuard", "12345678");
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();

  readSamples(0);
}

void loop() {
  for (int i = 25; i < BUF; i++) { redBuf[i - 25] = redBuf[i]; irBuf[i - 25] = irBuf[i]; }
  readSamples(75);

  uint32_t avgIR = 0;
  for (int i = BUF - 25; i < BUF; i++) avgIR += irBuf[i];
  avgIR /= 25;

  if (avgIR > FINGER_MIN) lastFingerMs = millis();
  finger = (lastFingerMs != 0) && (millis() - lastFingerMs < 1500);   // hold through short slips

  if (avgIR > FINGER_MIN) {
    maxim_heart_rate_and_oxygen_saturation(irBuf, BUF, redBuf, &spo2, &spo2Valid, &hr, &hrValid);
    if (spo2Valid && spo2 > 70 && spo2 <= 100)
      showSpO2 = (showSpO2 == 0) ? spo2 : (showSpO2 * 3 + spo2) / 4;
    autoGain(avgIR);
  }
  if (finger) {
    showHR = (det.bpm > 0) ? (int)(det.bpm + 0.5f) : 0;
    risk = (showHR > 0 && showSpO2 > 0) ? riskLevel(showHR, showSpO2) : String("--");
  } else {
    showHR = 0; showSpO2 = 0; risk = "--";
  }

  Serial.print("IR="); Serial.print(avgIR);
  Serial.print(" led="); Serial.print(ledPower);
  Serial.print(" bpm="); Serial.println(showHR);

  updateLCD();
  server.handleClient();
}
