/*
  Wi-Fi Spatial Telemetry Probe  -  manual survey version
  ESP32 + MPU6050 + BMP180 + SSD1306 OLED + HC-SR04 ultrasonic

  Everything is operator controlled: nothing is switched or skipped automatically.
  - Room size (grid) is typed on the web page ; every cell is measured at 1.00 m and 1.50 m.
  - Height comes from the ultrasonic sensor (BMP180 temperature corrects the speed of sound).
  - BOOT button: 1 click = switch height level, 2 clicks = next cell, hold 1.5 s = start / stop measurement.
  - Serial Monitor prints only the IP address. Open that IP in a browser on the same Wi-Fi.
*/
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <stdarg.h>
#include <Adafruit_BMP085.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ====== EDIT THESE TWO LINES ======
const char* WIFI_SSID = "YOUR_WIFI_NAME";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
// ==================================

// ---- hardware ----
#define BAUD_RATE        115200
#define MPU_ADDR         0x68
#define SENSOR_HZ        200
#define YAW_SIGN         -1          // use 1 if the polar plot turns the wrong way

// ---- one-page OLED dashboard ----
#define OLED_WIDTH       128
#define OLED_HEIGHT      64
#define OLED_ADDR        0x3C
Adafruit_SSD1306 oled(OLED_WIDTH, OLED_HEIGHT, &Wire, -1, 400000UL, 400000UL);
bool oledReady = false;

// ---- ESP32 BOOT button (active LOW) ----
#define BOOT_BUTTON_PIN       0
#define BOOT_DEBOUNCE_MS      35
#define BOOT_DOUBLE_CLICK_MS  350
#define BOOT_LONG_PRESS_MS    1500

// ---- HC-SR04 ultrasonic height sensor ----
#define ENABLE_ULTRASONIC 1          // 0 = ignore the sensor
#define US_TRIG_PIN      25          // board label D25
#define US_ECHO_PIN      26          // board label D26 (5 V module: 1k + 2k divider on this pin!)
#define US_TIMEOUT_US    28000UL     // about 4.5 m
#define US_MIN_CM        3.0f
#define US_MAX_CM        450.0f
#define US_JUMP_CM       20.0f       // an isolated jump bigger than this is rejected
#define HEIGHT_TOL_M     0.10f       // height this far from the level is shown as a mismatch (information only)

// ---- grid: set from the web page (columns x rows), every cell measured at every level ----
#define GRID_MAX         10          // largest grid: 10 x 10 cells
#define LEVELS           2
const float LEVEL_M[LEVELS] = {1.00f, 1.50f};   // measurement heights (m)
const float CELL_SIZE_M = 1.0f;                 // one cell = 1 m x 1 m
#define NPTS_MAX         (GRID_MAX * GRID_MAX * LEVELS)
int gridW = 4, gridH = 4;
#define NPTS             (gridW * gridH * LEVELS)
#define MEAS_SAMPLES     40          // samples per measurement run (about 10 s at 4 Hz)
#define MEAS_TIMEOUT_MS  60000       // a run with no Wi-Fi is cancelled after this
#define MIN_N            30          // a point needs this many samples to be ranked

// ---- signal and sensor settings ----
#define POLAR_BINS       36
#define POLAR_MAX_DPS    40.0f       // faster rotation is counted as "flagged" (still recorded)
#define STILL_DPS        4.0f
#define LEVEL_DEG        15.0f
#define GYRO_BIAS_TRACK  1
#define P_ALPHA          0.2f
#define TR_N             30          // pressure trend: 30 points ...
#define TR_DT            20000UL     // ... every 20 s = 10 minutes
#define WARMUP_MS        120000
#define ENABLE_MDNS      1

// ---------- one synchronized record ----------
struct Sample {
  uint32_t t_ms;
  bool connected;
  int8_t raw, med;
  float ema;
  float roll, pitch, yaw, gdps;
  float tempC, pressHpa, pTrend;
  float usCm, usH;
  bool usOk;
  uint8_t gx, gy, lv, ch;
  bool still, level;
};

// ---------- statistics of one grid point ----------
struct PointStat {
  uint16_t n;
  float mean, m2, sumP;
  int8_t mn, mx;
  uint8_t runs;
  float rmean, rm2;          // statistics of the per-run power averages
  float sinH, cosH;          // heading sums
  uint16_t hn;
  float hsum;                // sum of measured heights (m)
  uint16_t hc;
  uint16_t fl;               // samples recorded while moving, tilted or at the wrong height
};

struct PolarInfo {
  bool ok;
  float peak, peakDeg, minV, minDeg, bw, fb, avg;
  int filled;
};

Adafruit_BMP085 bmp;
WebServer server(80);
WebSocketsServer wsSrv(81);
Preferences prefs;
SemaphoreHandle_t i2cMutex;
QueueHandle_t sampleQ;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ---------- shared between tasks ----------
float g_rollRaw = 0, g_pitchRaw = 0, g_yawRaw = 0;       // guarded by mux
volatile float g_gmag = 0;
volatile unsigned long g_imuSamples = 0, g_imuFail = 0, g_dropped = 0;
volatile float g_maxGapMs = 0;
volatile bool g_ready = false, g_recal = false;
volatile float g_rollOff = 0, g_pitchOff = 0, g_yawOff = 0;
volatile float g_tempC = 0, g_pressHpa = 0, g_pTrend = 99.0f;
volatile uint8_t g_gx = 0, g_gy = 0, g_lv = 0;
volatile float g_usOffCm = 0, g_usRawCm = 0, g_usTiltF = 1.0f;

float wrap180(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }
float wrap360(float a) { while (a >= 360) a -= 360; while (a < 0) a += 360; return a; }

// ================= MPU (raw registers, no library) =================
void mpuWrite(byte reg, byte val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t rd16() {
  uint8_t h = Wire.read();
  uint8_t l = Wire.read();
  return (int16_t)((h << 8) | l);
}

bool mpuRead(int16_t &ax, int16_t &ay, int16_t &az,
             int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14) != 14) return false;
  ax = rd16(); ay = rd16(); az = rd16();
  rd16();
  gx = rd16(); gy = rd16(); gz = rd16();
  return true;
}

bool calibrateGyro(float &bx, float &by, float &bz, float &accRef) {
  float sx = 0, sy = 0, sz = 0, sa = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    bool ok = false;
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100))) {
      ok = mpuRead(ax, ay, az, gx, gy, gz);
      xSemaphoreGive(i2cMutex);
    }
    if (ok) {
      sx += gx / 131.0f; sy += gy / 131.0f; sz += gz / 131.0f;
      sa += sqrtf((float)ax * ax + (float)ay * ay + (float)az * az);
      n++;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
  if (n < 100) return false;
  bx = sx / n; by = sy / n; bz = sz / n; accRef = sa / n;
  return true;
}

// ================= TASK 1: sensor, Core 1, 200 Hz =================
void sensorTask(void *pv) {
  float bx = 0, by = 0, bz = 0, accRef = 16384.0f;
  calibrateGyro(bx, by, bz, accRef);
  float roll = 0, pitch = 0, yaw = 0, gm = 0, maxGap = 0;
  bool first = true;
  unsigned long tPrev = micros(), gapStart = millis();
  g_ready = true;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    if (g_recal) {
      calibrateGyro(bx, by, bz, accRef);
      g_recal = false; first = true;
      tPrev = micros(); lastWake = xTaskGetTickCount();
      continue;
    }
    int16_t ax, ay, az, gx, gy, gz;
    bool ok = false;
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50))) {
      ok = mpuRead(ax, ay, az, gx, gy, gz);
      xSemaphoreGive(i2cMutex);
    }
    if (ok) {
      unsigned long now = micros();
      float dt = (now - tPrev) / 1e6f;
      tPrev = now;
      if (dt * 1000.0f > maxGap) maxGap = dt * 1000.0f;
      if (dt > 0.1f) dt = 0.1f;

      float gxr = gx / 131.0f, gyr = gy / 131.0f, gzr = gz / 131.0f;
      float gxd = gxr - bx, gyd = gyr - by, gzd = gzr - bz;
      gm = 0.97f * gm + 0.03f * sqrtf(gxd * gxd + gyd * gyd + gzd * gzd);
      float am = sqrtf((float)ax * ax + (float)ay * ay + (float)az * az) / accRef;

#if GYRO_BIAS_TRACK
      if (gm < 0.5f && am > 0.97f && am < 1.03f) {      // still: slowly re-learn the bias
        bx += 0.002f * (gxr - bx);
        by += 0.002f * (gyr - by);
        bz += 0.002f * (gzr - bz);
      }
#endif
      float accRoll  = atan2f((float)ay, (float)az) * 180.0f / PI;
      float accPitch = atan2f(-(float)ax, sqrtf((float)ay * ay + (float)az * az)) * 180.0f / PI;
      if (first) { roll = accRoll; pitch = accPitch; first = false; }
      else {
        roll += gxd * dt; pitch += gyd * dt;
        float k = (am > 0.9f && am < 1.1f) ? 0.02f : 0.0f;   // trust accel only near 1 g
        roll  += k * wrap180(accRoll - roll);
        pitch += k * (accPitch - pitch);
      }
      yaw = wrap180(yaw + gzd * dt);                        // gyro only: drifts

      portENTER_CRITICAL(&mux);
      g_rollRaw = roll; g_pitchRaw = pitch; g_yawRaw = yaw;
      portEXIT_CRITICAL(&mux);
      g_gmag = gm;
      g_imuSamples = g_imuSamples + 1;
    } else {
      g_imuFail = g_imuFail + 1;
    }
    if (millis() - gapStart >= 1000) { g_maxGapMs = maxGap; maxGap = 0; gapStart = millis(); }
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1000 / SENSOR_HZ));
  }
}

// ================= ultrasonic height (called only by rssiTask) =================
float usBuf[5], usEma = 0;
int usI = 0, usN = 0, usBad = 0, usJump = 0;
bool usOkF = false;

void usRead(Sample &s) {
  s.usOk = false; s.usCm = 0; s.usH = 0;
#if ENABLE_ULTRASONIC
  digitalWrite(US_TRIG_PIN, LOW);  delayMicroseconds(3);
  digitalWrite(US_TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(US_TRIG_PIN, LOW);
  unsigned long dur = pulseIn(US_ECHO_PIN, HIGH, US_TIMEOUT_US);
  float tC = (isfinite(g_tempC) && g_tempC >= -20.0f && g_tempC <= 60.0f && g_tempC != 0.0f) ? g_tempC : 25.0f; // BMP180 temperature
  float v = 331.3f + 0.606f * tC;                                       // speed of sound (m/s)
  float cm = dur * v * 5.0e-5f;                                         // round trip: d = v * t / 2
  bool valid = (dur > 0 && cm >= US_MIN_CM && cm <= US_MAX_CM);
  if (valid) {
    if (usOkF && fabsf(cm - usEma) > US_JUMP_CM && usJump < 3) { usJump++; valid = false; }
    else {
      if (usJump >= 3) { usN = 0; usI = 0; usOkF = false; }      // sustained change: restart the filter
      usJump = 0;
    }
  }
  if (!valid) {
    if (++usBad >= 5) { usOkF = false; usN = 0; usI = 0; }
  } else {
    usBad = 0;
    usBuf[usI] = cm; usI = (usI + 1) % 5; if (usN < 5) usN++;
    float t[5];
    for (int i = 0; i < usN; i++) t[i] = usBuf[i];
    for (int i = 1; i < usN; i++) {
      float key = t[i]; int j = i - 1;
      while (j >= 0 && t[j] > key) { t[j + 1] = t[j]; j--; }
      t[j + 1] = key;
    }
    usEma = t[usN / 2];                                  // median of the last 5
    usOkF = true;
  }
  if (usOkF) {
    float cr = cosf(s.roll * DEG_TO_RAD), cp = cosf(s.pitch * DEG_TO_RAD);
    g_usRawCm = usEma; g_usTiltF = cr * cp;
    if (fabsf(s.roll) < 30.0f && fabsf(s.pitch) < 30.0f) {
      s.usCm = usEma + g_usOffCm;
      s.usH = s.usCm * cr * cp / 100.0f;                 // tilt-corrected height (m)
      s.usOk = true;
    }
  }
#endif
}

// ================= TASK 2: RSSI + record builder, Core 0, 4 Hz =================
const float ALPHA = 0.2f;
const int MED_N = 5;
int medBuf[MED_N];
int medCount = 0, medIdx = 0;
float rssiEma = 0;
bool emaReady = false;

int medianRssi(int v) {
  medBuf[medIdx] = v;
  medIdx = (medIdx + 1) % MED_N;
  if (medCount < MED_N) medCount++;
  int t[MED_N];
  for (int i = 0; i < medCount; i++) t[i] = medBuf[i];
  for (int i = 1; i < medCount; i++) {
    int key = t[i], j = i - 1;
    while (j >= 0 && t[j] > key) { t[j + 1] = t[j]; j--; }
    t[j + 1] = key;
  }
  return t[medCount / 2];
}

void rssiTask(void *pv) {
  TickType_t lastWake = xTaskGetTickCount();
  unsigned long lastRetry = 0;
  for (;;) {
    Sample s;
    memset(&s, 0, sizeof(s));
    s.t_ms = millis();
    s.connected = (WiFi.status() == WL_CONNECTED);
    if (s.connected) {
      int rssi = WiFi.RSSI();
      int med = medianRssi(rssi);
      if (!emaReady) { rssiEma = med; emaReady = true; }
      else rssiEma = ALPHA * med + (1.0f - ALPHA) * rssiEma;
      s.raw = rssi; s.med = med; s.ema = rssiEma;
      s.ch = WiFi.channel();
    } else {
      medCount = 0; medIdx = 0; emaReady = false;
      if (millis() - lastRetry > 5000) {
        lastRetry = millis();
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASS);
      }
    }
    float r, p, y;
    portENTER_CRITICAL(&mux);
    r = g_rollRaw; p = g_pitchRaw; y = g_yawRaw;
    portEXIT_CRITICAL(&mux);
    s.roll  = r - g_rollOff;
    s.pitch = p - g_pitchOff;
    s.yaw   = wrap180(y - g_yawOff);
    s.gdps  = g_gmag;
    s.tempC = g_tempC; s.pressHpa = g_pressHpa; s.pTrend = g_pTrend;
    s.gx = g_gx; s.gy = g_gy; s.lv = g_lv;
    s.still = (s.gdps < STILL_DPS);
    s.level = (fabsf(s.roll) < LEVEL_DEG && fabsf(s.pitch) < LEVEL_DEG);
    usRead(s);
    if (xQueueSend(sampleQ, &s, 0) != pdTRUE) g_dropped = g_dropped + 1;
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(250));  // 250 ms between ultrasonic triggers
  }
}

// ================= UI TASK state (touched only by uiTask) =================
PointStat pts[NPTS_MAX], run;
Sample cur;
unsigned long recordCount = 0, chChanges = 0, polFlag = 0, measSkip = 0;
uint8_t prevCh = 0;
float polSum[POLAR_BINS];
uint16_t polCnt[POLAR_BINS];
bool polarRec = false, polarDone = false, polFirst = true;
float polTheta = 0, polPrevYaw = 0;
int ptSnake = 0;
bool meas = false, measReplace = false;
int measIdx = 0, measGot = 0;
unsigned long measT0 = 0;
float pEma = 0, tEma = 0, tOff = 0, imuHz = 0;
float pTr[TR_N];
int pTrN = 0;
bool gridDirty = true, polarDirty = true, infoDirty = false;
bool bootRawLast = HIGH, bootStableState = HIGH, bootLongHandled = false;
unsigned long bootDebounceAt = 0, bootPressAt = 0, bootReleaseAt = 0;
uint8_t bootClickCount = 0;
unsigned long ipBannerUntil = 0;
uint32_t lastIp = 0;
bool serversUp = false, mdnsUp = false;
char g_msg[128];
bool g_msgNew = false;

void handleCommand(String line);

void reply(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(g_msg, sizeof(g_msg), fmt, ap);
  va_end(ap);
  g_msgNew = true;
}

// ---------- points ----------
int ptIndex(int x, int y, int l) { return (l * gridH + y) * gridW + x; }

void initPoint(PointStat &p) { memset(&p, 0, sizeof(p)); p.mn = 127; p.mx = -127; }

void ptAdd(PointStat &p, int rssi) {
  p.n++;
  float d = rssi - p.mean;
  p.mean += d / p.n;
  p.m2 += d * (rssi - p.mean);
  p.sumP += powf(10.0f, rssi / 10.0f);
  if (rssi < p.mn) p.mn = rssi;
  if (rssi > p.mx) p.mx = rssi;
}

void ptMerge(PointStat &a, const PointStat &b) {      // add run b into point a (parallel Welford)
  if (b.n == 0) return;
  float na = a.n, nb = b.n, n = na + nb;
  float d = b.mean - a.mean;
  a.mean = a.mean + d * nb / n;
  a.m2 = a.m2 + b.m2 + d * d * na * nb / n;
  a.sumP += b.sumP;
  if (b.mn < a.mn) a.mn = b.mn;
  if (b.mx > a.mx) a.mx = b.mx;
  a.sinH += b.sinH; a.cosH += b.cosH;
  a.hsum += b.hsum;
  a.hc = (uint16_t)min(65000, (int)a.hc + (int)b.hc);
  a.hn = (uint16_t)min(65000, (int)a.hn + (int)b.hn);
  a.fl = (uint16_t)min(65000, (int)a.fl + (int)b.fl);
  a.n = (uint16_t)min(65000.0f, n);
}

float ptPwr(const PointStat &p) { return p.n ? 10.0f * log10f(p.sumP / p.n) : 0.0f; }
float ptSd(const PointStat &p) { return p.n > 1 ? sqrtf(p.m2 / (p.n - 1)) : 0.0f; }
float ptRunSd(const PointStat &p) { return p.runs > 1 ? sqrtf(p.rm2 / (p.runs - 1)) : 0.0f; }
float ptHeight(const PointStat &p) { return p.hc ? p.hsum / p.hc : -1.0f; }
float ptHeading(const PointStat &p) { return p.hn ? wrap360(atan2f(p.sinH, p.cosH) * RAD_TO_DEG) : -1.0f; }

// snake order over cells; inside a cell the levels come one after another
void setPointSnake(int p) {
  int total = NPTS;
  p %= total; if (p < 0) p += total;
  int l = p % LEVELS, c = p / LEVELS;
  int row = c / gridW, col = c % gridW;
  if (row % 2) col = gridW - 1 - col;
  g_gx = col; g_gy = row; g_lv = l; ptSnake = p;
}

void setXYL(int x, int y, int l) {
  int col = (y % 2) ? (gridW - 1 - x) : x;
  ptSnake = (y * gridW + col) * LEVELS + l;
  g_gx = x; g_gy = y; g_lv = l;
}

// Move to the next / previous cell in snake order; the selected height level stays.
void stepCell(int d) {
  if (meas) { reply("stop the measurement first"); return; }
  int cells = gridW * gridH;
  int c = ((ptSnake / LEVELS) + d + cells) % cells;
  setPointSnake(c * LEVELS + g_lv);
  gridDirty = true;
  reply("cell %d,%d at level %d (%.2f m)", g_gx, g_gy, g_lv, LEVEL_M[g_lv]);
}

void cycleLevel() {
  if (meas) { reply("stop the measurement first"); return; }
  setXYL(g_gx, g_gy, (g_lv + 1) % LEVELS);
  gridDirty = true;
  reply("cell %d,%d at level %d (%.2f m)", g_gx, g_gy, g_lv, LEVEL_M[g_lv]);
}

int rankPoints(int out[3], bool best) {
  int cnt = 0;
  bool used[NPTS_MAX];
  memset(used, 0, sizeof(used));
  int total = NPTS;
  for (int k = 0; k < 3; k++) {
    int bi = -1;
    for (int i = 0; i < total; i++) {
      if (used[i] || pts[i].n < MIN_N) continue;
      if (bi < 0) { bi = i; continue; }
      float a = ptPwr(pts[i]), b = ptPwr(pts[bi]);
      bool better = best ? (a > b) : (a < b);
      if (a == b && ptSd(pts[i]) < ptSd(pts[bi])) better = true;
      if (better) bi = i;
    }
    if (bi < 0) break;
    used[bi] = true;
    out[cnt++] = bi;
  }
  return cnt;
}

int doneCount() {
  int c = 0, total = NPTS;
  for (int i = 0; i < total; i++) if (pts[i].n >= MIN_N) c++;
  return c;
}

// ---------- polar pattern ----------
PolarInfo polarCompute(float filled[POLAR_BINS]) {
  PolarInfo pi;
  memset(&pi, 0, sizeof(pi));
  float v[POLAR_BINS];
  bool has[POLAR_BINS];
  int nf = 0;
  for (int b = 0; b < POLAR_BINS; b++) {
    has[b] = (polCnt[b] > 0);
    v[b] = has[b] ? polSum[b] / polCnt[b] : 0.0f;
    filled[b] = v[b];
    if (has[b]) nf++;
  }
  pi.filled = nf;
  if (nf < 6) return pi;
  for (int b = 0; b < POLAR_BINS; b++) {
    if (has[b]) continue;
    int a = b, da = 0, c = b, dc = 0;
    while (!has[a]) { a = (a + POLAR_BINS - 1) % POLAR_BINS; da++; }
    while (!has[c]) { c = (c + 1) % POLAR_BINS; dc++; }
    filled[b] = v[a] + (v[c] - v[a]) * da / (float)(da + dc);
  }
  int pk = 0, mn = 0;
  float sp = 0;
  for (int b = 0; b < POLAR_BINS; b++) {
    if (filled[b] > filled[pk]) pk = b;
    if (filled[b] < filled[mn]) mn = b;
    sp += powf(10.0f, filled[b] / 10.0f);
  }
  const float bin = 360.0f / POLAR_BINS;
  pi.peak = filled[pk]; pi.peakDeg = (pk + 0.5f) * bin;
  pi.minV = filled[mn]; pi.minDeg = (mn + 0.5f) * bin;
  pi.avg = 10.0f * log10f(sp / POLAR_BINS);
  int l = 0, r = 0;
  while (l < POLAR_BINS / 2 && filled[(pk - 1 - l + 2 * POLAR_BINS) % POLAR_BINS] >= pi.peak - 3.0f) l++;
  while (r < POLAR_BINS / 2 && filled[(pk + 1 + r) % POLAR_BINS] >= pi.peak - 3.0f) r++;
  pi.bw = (l + r + 1) * bin;
  if (pi.bw > 360.0f) pi.bw = 360.0f;
  int ob = (pk + POLAR_BINS / 2) % POLAR_BINS;
  float sb = 0;
  for (int k = -2; k <= 2; k++) sb += powf(10.0f, filled[(ob + k + POLAR_BINS) % POLAR_BINS] / 10.0f);
  pi.fb = pi.peak - 10.0f * log10f(sb / 5.0f);
  pi.ok = true;
  return pi;
}

// ---------- actions ----------
void zeroAll() {
  float r, p, y;
  portENTER_CRITICAL(&mux);
  r = g_rollRaw; p = g_pitchRaw; y = g_yawRaw;
  portEXIT_CRITICAL(&mux);
  g_rollOff = r; g_pitchOff = p; g_yawOff = y;
}

void startMeas(bool replace) {
  if (!cur.connected) { reply("no WiFi - cannot measure"); return; }
  if (meas) { reply("already measuring"); return; }
  initPoint(run);
  measReplace = replace;
  measIdx = ptIndex(g_gx, g_gy, g_lv);
  meas = true; measGot = 0; measSkip = 0; measT0 = millis();
  reply("measuring cell %d,%d at %.2f m (%s) - keep the probe still", g_gx, g_gy, LEVEL_M[g_lv], replace ? "replace" : "add");
}

void abortMeas(const char* why) {
  if (!meas) return;
  meas = false; gridDirty = true;
  reply("measurement stopped: %s (old data kept)", why);
}

void finishMeas() {
  meas = false; gridDirty = true;
  PointStat &p = pts[measIdx];
  if (measReplace) initPoint(p);
  float runPwr = ptPwr(run);
  ptMerge(p, run);
  if (p.runs < 255) p.runs++;
  float d = runPwr - p.rmean;
  p.rmean += d / p.runs;
  p.rm2 += d * (runPwr - p.rmean);
  int x = measIdx % gridW, y = (measIdx / gridW) % gridH, l = measIdx / (gridW * gridH);
  if (run.fl > 0) reply("done %d,%d at %.2f m: %.1f dBm (%u of %d samples flagged: moving, tilted or wrong height)", x, y, LEVEL_M[l], ptPwr(p), (unsigned)run.fl, MEAS_SAMPLES);
  else reply("done %d,%d at %.2f m: %.1f dBm (runs %u)", x, y, LEVEL_M[l], ptPwr(p), (unsigned)p.runs);
}

void startPolar() {
  float r, p, y;
  portENTER_CRITICAL(&mux);
  r = g_rollRaw; p = g_pitchRaw; y = g_yawRaw;
  portEXIT_CRITICAL(&mux);
  g_rollOff = r; g_pitchOff = p; g_yawOff = y;       // this pose = level, heading 0
  memset(polSum, 0, sizeof(polSum)); memset(polCnt, 0, sizeof(polCnt));
  polFlag = 0; polTheta = 0; polFirst = true;
  polarRec = true; polarDone = false; polarDirty = true;
  reply("polar ON: heading 0 = this direction. Turn slowly and flat through 360 degrees, then press Stop");
}

void stopPolar() {
  polarRec = false; polarDone = true; polarDirty = true;
  float f[POLAR_BINS];
  PolarInfo pi = polarCompute(f);
  if (pi.ok) reply("polar stopped: peak %.1f dBm @ %.0f deg, BW %.0f, F/B %.1f dB", pi.peak, pi.peakDeg, pi.bw, pi.fb);
  else reply("polar stopped: only %d/%d bins filled - turn slower and cover 360 degrees", pi.filled, POLAR_BINS);
}

void clearData() {
  for (int i = 0; i < NPTS_MAX; i++) initPoint(pts[i]);
  initPoint(run);
  memset(polSum, 0, sizeof(polSum)); memset(polCnt, 0, sizeof(polCnt));
  meas = false; polarRec = false; polarDone = false; polFlag = 0; polTheta = 0;
  gridDirty = true; polarDirty = true;
}

void setGrid(int w, int h) {
  if (meas || polarRec) { reply("stop the measurement or polar sweep first"); return; }
  if (w < 1 || h < 1 || w > GRID_MAX || h > GRID_MAX) { reply("grid must be 1 to %d cells each way", GRID_MAX); return; }
  gridW = w; gridH = h;
  prefs.putUChar("gw", (uint8_t)w); prefs.putUChar("gh", (uint8_t)h);
  clearData();
  setPointSnake(0);
  infoDirty = true;
  reply("grid %d x %d created: %d points (1.00 m and 1.50 m in every cell)", w, h, NPTS);
}

// Commands come from the web page (WebSocket text).
void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  String low = line;
  low.toLowerCase();
  int a, b;
  float f;
  if (low == "z") { zeroAll(); reply("zeroed roll, pitch, yaw"); }
  else if (low == "n") stepCell(1);
  else if (low == "b") stepCell(-1);
  else if (low.startsWith("c ")) {
    if (meas) reply("stop the measurement first");
    else if (sscanf(low.c_str() + 2, "%d %d", &a, &b) == 2 && a >= 0 && a < gridW && b >= 0 && b < gridH) {
      setXYL(a, b, g_lv); gridDirty = true; reply("cell %d,%d at level %d (%.2f m)", g_gx, g_gy, g_lv, LEVEL_M[g_lv]);
    } else reply("use: c x y (x 0-%d, y 0-%d)", gridW - 1, gridH - 1);
  }
  else if (low.startsWith("lv ")) {
    if (meas) reply("stop the measurement first");
    else if (sscanf(low.c_str() + 3, "%d", &a) == 1 && a >= 0 && a < LEVELS) {
      setXYL(g_gx, g_gy, a); gridDirty = true; reply("cell %d,%d at level %d (%.2f m)", g_gx, g_gy, g_lv, LEVEL_M[g_lv]);
    } else reply("use: lv n (0-%d)", LEVELS - 1);
  }
  else if (low == "m") startMeas(false);
  else if (low == "mr") startMeas(true);
  else if (low == "x") abortMeas("stopped by operator");
  else if (low == "p") { if (polarRec) stopPolar(); else startPolar(); }
  else if (low == "r") { if (meas || polarRec) reply("stop the measurement or polar sweep first"); else { clearData(); reply("all measured data cleared"); } }
  else if (low == "g") { g_recal = true; reply("gyro recalibration - keep the probe still for 1 s"); }
  else if (low.startsWith("usset ")) {
    if (sscanf(low.c_str() + 6, "%f", &f) == 1 && f > 0.02f && f < 4.5f && g_usRawCm > 0 && g_usTiltF > 0.5f) {
      g_usOffCm = f * 100.0f / g_usTiltF - g_usRawCm;
      prefs.putFloat("usoff", g_usOffCm);
      reply("height calibrated to %.2f m (offset %.1f cm)", f, (float)g_usOffCm);
    } else reply("use: usset 1.00 (tape height in m; the sensor must see the floor)");
  }
  else if (low == "usreset") { g_usOffCm = 0.0f; prefs.putFloat("usoff", 0.0f); reply("height calibration reset"); }
  else if (low.startsWith("toff ")) {
    if (sscanf(low.c_str() + 5, "%f", &f) == 1 && f > -20.0f && f < 20.0f) {
      tOff = f; prefs.putFloat("toff", tOff); reply("temperature offset %.1f C", f);
    } else reply("use: toff -2.0 (degrees C added to the BMP180 reading)");
  }
  else if (low.startsWith("grid ")) {
    if (sscanf(low.c_str() + 5, "%d %d", &a, &b) == 2) setGrid(a, b);
    else reply("use: grid 5 5 (columns rows)");
  }
}

// ================= status text =================
bool heightMismatch() { return cur.usOk && fabsf(cur.usH - LEVEL_M[cur.lv]) > HEIGHT_TOL_M; }

const char* statusWhy() {
  if (meas) return "measuring";
  if (polarRec) return "polar sweep";
  if (!cur.connected) return "no Wi-Fi";
#if ENABLE_ULTRASONIC
  if (!cur.usOk) return "no height reading";
#endif
  if (heightMismatch()) return "wrong height for this level";
  if (!cur.still) return "probe moving";
  if (!cur.level) return "probe tilted";
  return "ready";
}

// ================= BOOT button =================
// 1 click = switch height level, 2 clicks = next cell, hold = start / stop measurement
void handleBoot(unsigned long now) {
  bool raw = digitalRead(BOOT_BUTTON_PIN);
  if (raw != bootRawLast) { bootRawLast = raw; bootDebounceAt = now; }
  if (now - bootDebounceAt >= BOOT_DEBOUNCE_MS && raw != bootStableState) {
    bootStableState = raw;
    if (raw == LOW) { bootPressAt = now; bootLongHandled = false; }
    else {
      if (!bootLongHandled) { bootClickCount++; bootReleaseAt = now; }
      bootLongHandled = false;
    }
  }
  if (bootStableState == LOW && !bootLongHandled && now - bootPressAt >= BOOT_LONG_PRESS_MS) {
    bootLongHandled = true; bootClickCount = 0;
    if (meas) abortMeas("stopped by BOOT button"); else startMeas(false);
  }
  if (bootClickCount > 0 && bootStableState == HIGH && now - bootReleaseAt >= BOOT_DOUBLE_CLICK_MS) {
    if (bootClickCount == 1) cycleLevel(); else stepCell(1);
    bootClickCount = 0;
  }
}

// ================= web: JSON + server =================
static char jbuf[16000];

int jp(int pos, const char* fmt, ...) {
  if (pos >= (int)sizeof(jbuf) - 1) return pos;
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(jbuf + pos, sizeof(jbuf) - pos, fmt, ap);
  va_end(ap);
  if (n < 0) return pos;
  pos += n;
  if (pos > (int)sizeof(jbuf) - 1) pos = sizeof(jbuf) - 1;
  return pos;
}

void esc(const char* in, char* out, size_t cap) {
  size_t j = 0;
  for (size_t i = 0; in[i] && j + 2 < cap; i++) {
    char c = in[i];
    if ((uint8_t)c < 0x20) continue;
    if (c == '"' || c == '\\') out[j++] = '\\';
    out[j++] = c;
  }
  out[j] = 0;
}

void sendOut(int num, int n) {
  if (num >= 0) wsSrv.sendTXT((uint8_t)num, jbuf, n);
  else wsSrv.broadcastTXT(jbuf, n);
}

void sendInfo(int num) {
  char e[100];
  esc(WIFI_SSID, e, sizeof(e));
  int p = jp(0, "{\"k\":\"i\",\"ssid\":\"%s\",\"w\":%d,\"h\":%d,\"l\":%d,\"cs\":%.2f,\"min\":%d,\"ms\":%d,\"tol\":%.2f,\"gmax\":%d,\"lv\":[",
             e, gridW, gridH, LEVELS, CELL_SIZE_M, MIN_N, MEAS_SAMPLES, HEIGHT_TOL_M, GRID_MAX);
  for (int i = 0; i < LEVELS; i++) p = jp(p, "%s%.2f", i ? "," : "", LEVEL_M[i]);
  p = jp(p, "]}");
  sendOut(num, p);
}

void sendGrid(int num) {
  int total = NPTS;
  int p = jp(0, "{\"k\":\"g\",\"p\":[");
  for (int i = 0; i < total; i++) {
    if (pts[i].n == 0) p = jp(p, "%s[0]", i ? "," : "");
    else p = jp(p, "%s[%u,%.1f,%.1f,%.1f,%d,%d,%u,%.1f,%.0f,%.3f,%u]", i ? "," : "", (unsigned)pts[i].n, pts[i].mean,
                ptSd(pts[i]), ptPwr(pts[i]), pts[i].mn, pts[i].mx, (unsigned)pts[i].runs, ptRunSd(pts[i]),
                ptHeading(pts[i]), ptHeight(pts[i]), (unsigned)pts[i].fl);
  }
  for (int pass = 0; pass < 2; pass++) {
    int idx[3];
    int c = rankPoints(idx, pass == 0);
    p = jp(p, "],\"%s\":[", pass == 0 ? "top" : "worst");
    for (int k = 0; k < c; k++) {
      int i = idx[k];
      p = jp(p, "%s[%d,%d,%d,%.1f,%.1f,%u]", k ? "," : "", i % gridW, (i / gridW) % gridH,
             i / (gridW * gridH), ptPwr(pts[i]), ptSd(pts[i]), (unsigned)pts[i].n);
    }
  }
  p = jp(p, "]}");
  sendOut(num, p);
}

void sendPolar(int num) {
  float f[POLAR_BINS];
  PolarInfo pi = polarCompute(f);
  int p = jp(0, "{\"k\":\"o\",\"rec\":%d,\"done\":%d,\"th\":%.0f,\"sk\":%lu,\"ok\":%d,"
                "\"pk\":%.1f,\"pd\":%.0f,\"mn\":%.1f,\"md\":%.0f,\"bw\":%.0f,\"fb\":%.1f,\"av\":%.1f,\"cv\":%d,\"b\":[",
             polarRec ? 1 : 0, polarDone ? 1 : 0, polTheta, polFlag, pi.ok ? 1 : 0,
             pi.peak, pi.peakDeg, pi.minV, pi.minDeg, pi.bw, pi.fb, pi.avg, pi.filled);
  for (int b = 0; b < POLAR_BINS; b++)
    p = jp(p, "%s%.1f", b ? "," : "", polCnt[b] ? polSum[b] / polCnt[b] : 0.0f);
  p = jp(p, "],\"c\":[");
  for (int b = 0; b < POLAR_BINS; b++) p = jp(p, "%s%u", b ? "," : "", (unsigned)polCnt[b]);
  p = jp(p, "]}");
  sendOut(num, p);
}

void sendState() {
  int prog = meas ? (measGot * 100 / MEAS_SAMPLES) : -1;
  int p = jp(0, "{\"k\":\"s\",\"t\":%lu,\"c\":%d,\"raw\":%d,\"med\":%d,\"ema\":%.1f,"
                "\"r\":%.1f,\"p\":%.1f,\"y\":%.1f,\"hd\":%.0f,\"tc\":%.1f,\"pr\":%.1f,\"pt\":%.2f,"
                "\"uh\":%.3f,\"ud\":%.1f,\"uv\":%d,\"hw\":%d,\"uo\":%.2f,\"cx\":%d,\"cy\":%d,\"lv\":%d,\"ch\":%d,"
                "\"hz\":%.0f,\"gap\":%.0f,\"rec\":%lu,\"drop\":%lu,\"imf\":%lu,\"mv\":%d,\"tl\":%d,"
                "\"ms\":%d,\"pol\":%d,\"wm\":%d,\"dn\":%d,\"up\":%lu",
             (unsigned long)cur.t_ms, cur.connected ? 1 : 0, cur.raw, cur.med, cur.ema,
             cur.roll, cur.pitch, cur.yaw, wrap360(YAW_SIGN * cur.yaw), cur.tempC, cur.pressHpa, cur.pTrend,
             cur.usH, cur.usCm, cur.usOk ? 1 : 0, heightMismatch() ? 1 : 0, (float)g_usOffCm, cur.gx, cur.gy, cur.lv, cur.ch,
             imuHz, (float)g_maxGapMs, recordCount, (unsigned long)g_dropped, (unsigned long)g_imuFail,
             cur.still ? 0 : 1, cur.level ? 0 : 1,
             prog, polarRec ? 1 : 0, (millis() < WARMUP_MS) ? 1 : 0, doneCount(), millis() / 1000UL);
  if (g_msgNew) {
    char e[260];
    esc(g_msg, e, sizeof(e));
    p = jp(p, ",\"m\":\"%s\"", e);
    g_msgNew = false;
  }
  p = jp(p, "}");
  sendOut(-1, p);
}

void wsEvent(uint8_t num, WStype_t type, uint8_t *payload, size_t length) {
  if (type == WStype_CONNECTED) { sendInfo(num); sendGrid(num); sendPolar(num); }
  else if (type == WStype_TEXT) { String s((char*)payload, length); handleCommand(s); }
}

const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Wi-Fi Spatial Probe</title>
<style>
:root{--bg:#0b1220;--card:#131c2e;--line:#243349;--tx:#e6edf6;--mu:#8da2bd;--ok:#22c55e;--bad:#ef4444;--warn:#f59e0b;--ac:#38bdf8}
*{box-sizing:border-box}html{scroll-behavior:smooth}
body{margin:0;background:var(--bg);color:var(--tx);font:14px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
header{position:sticky;top:0;z-index:20;display:flex;flex-wrap:wrap;gap:8px 18px;align-items:center;padding:10px 16px;background:#0a101df2;border-bottom:1px solid var(--line)}
.brand{flex:1 1 250px}h1{font-size:17px;margin:0;font-weight:650}.sub{color:var(--mu);font-size:12px}
.nav{display:flex;gap:2px;flex-wrap:wrap}.nav a{color:var(--mu);text-decoration:none;font-size:13px;padding:5px 11px;border-radius:999px;border:1px solid transparent}.nav a:hover{color:var(--tx);border-color:var(--line)}
.chips{display:flex;gap:6px;flex-wrap:wrap}.chip{padding:3px 10px;border-radius:999px;font-size:12px;background:#243349;white-space:nowrap}
.chip.ok{background:var(--ok);color:#04130a}.chip.bad{background:var(--bad)}.chip.warn{background:var(--warn);color:#201400}
main{max-width:1480px;margin:0 auto;padding:12px 14px 40px}
.grid{display:grid;grid-template-columns:repeat(12,minmax(0,1fr));gap:12px;align-items:stretch}
.sec{grid-column:1/-1;display:flex;align-items:baseline;flex-wrap:wrap;gap:4px 12px;margin-top:12px;padding-bottom:6px;border-bottom:1px solid var(--line);scroll-margin-top:96px}
.sec h2{margin:0;font-size:16px;font-weight:650}
.card{display:flex;flex-direction:column;min-width:0;background:var(--card);border:1px solid var(--line);border-radius:12px;padding:12px}
.card h3{font-size:11px;letter-spacing:.08em;text-transform:uppercase;color:var(--mu);margin:0 0 8px;font-weight:600}
.s12{grid-column:span 12}.s8{grid-column:span 8}.s7{grid-column:span 7}.s6{grid-column:span 6}.s5{grid-column:span 5}.s4{grid-column:span 4}.kp{grid-column:span 2}
.big{font-size:30px;font-weight:700;line-height:1.1;white-space:nowrap}.big small{font-size:13px;color:var(--mu);font-weight:500}.kp .big{font-size:26px}
.row{display:flex;justify-content:space-between;align-items:center;gap:10px;padding:4px 0;border-bottom:1px dashed #1f2c42}.row:last-child{border:0}.row>span:first-child{color:var(--mu)}.row b{text-align:right}
canvas{width:100%;display:block;background:#0a101d;border-radius:8px;touch-action:none;margin:4px 0}
button,select,input{background:#22314a;color:var(--tx);border:1px solid #2c3f5e;border-radius:8px;padding:8px 10px;margin:2px;font:inherit}
button{cursor:pointer}button:active{background:var(--ac);color:#00131f}button.pri{background:#0e7490;border-color:#0e7490}button.dan{background:#7f1d1d;border-color:#7f1d1d}
input{width:84px}.tabs button.on{background:var(--ac);color:#00131f}
table{width:100%;border-collapse:collapse;font-size:12px}td,th{padding:5px 4px;text-align:left;border-bottom:1px solid #1f2c42}th{color:var(--mu);font-weight:500;position:sticky;top:0;background:var(--card)}
.scroll{max-height:360px;overflow:auto}
#pb{height:8px;background:#22314a;border-radius:4px;overflow:hidden;margin:8px 0}#mb{height:100%;width:0;background:var(--ac);transition:width .2s}
#toast{position:fixed;bottom:12px;left:50%;transform:translateX(-50%);background:#000d;padding:9px 16px;border-radius:10px;display:none;z-index:30;max-width:92%;border:1px solid #334}
.leg{height:10px;border-radius:5px;margin-top:6px;background:linear-gradient(90deg,hsl(0,80%,42%),hsl(60,80%,42%),hsl(120,80%,42%))}.legt{display:flex;justify-content:space-between;font-size:11px;color:var(--mu)}
.grp{margin-top:8px;padding-top:8px;border-top:1px solid #1f2c42}.grp>b{display:block;color:var(--mu);font-size:11px;text-transform:uppercase;letter-spacing:.06em;margin-bottom:3px}
@media(max-width:1100px){.s8,.s7,.s6,.s5,.s4{grid-column:span 12}.kp{grid-column:span 4}}
@media(max-width:640px){.kp{grid-column:span 6}.nav{order:3;width:100%}}
</style></head><body>
<header>
<div class="brand"><h1>Wi-Fi Spatial Telemetry Probe</h1><div class="sub" id="hsub">connecting...</div></div>
<nav class="nav"><a href="#setup">Setup</a><a href="#survey">Survey</a><a href="#live">Live</a><a href="#height">Height</a><a href="#results">Results</a><a href="#polar">Polar</a><a href="#data">Data</a></nav>
<div class="chips"><span class="chip bad" id="st">OFFLINE</span><span class="chip" id="qchip">--</span></div>
</header>
<main><div class="grid">
<section class="card kp"><h3>Wi-Fi signal</h3><div class="big"><span id="ema">--</span><small> dBm</small></div><div class="sub" id="kq">--</div></section>
<section class="card kp"><h3>Height</h3><div class="big"><span id="uh">--</span><small> m</small></div><div class="sub" id="kh">--</div></section>
<section class="card kp"><h3>Temperature</h3><div class="big"><span id="tc">--</span><small> &deg;C</small></div><div class="sub">BMP180 (+ offset)</div></section>
<section class="card kp"><h3>Pressure</h3><div class="big"><span id="pr">--</span><small> hPa</small></div><div class="sub" id="ptr">--</div></section>
<section class="card kp"><h3>Roll / Pitch</h3><div class="big"><span id="rp">--</span><small>&deg;</small></div><div class="sub" id="kbs">--</div></section>
<section class="card kp"><h3>Heading</h3><div class="big"><span id="hd">--</span><small>&deg;</small></div><div class="sub" id="kyaw">yaw --</div></section>

<div class="sec" id="setup"><h2>Setup</h2><span class="sub">Room grid and height calibration</span></div>
<section class="card s4"><h3>Grid setup</h3>
<div class="sub">Enter the room size in metres. One cell = 1 m x 1 m. Every cell is measured at 1.00 m and at 1.50 m.</div>
<div class="row"><span>Room width (cells)</span><input id="gw" type="number" min="1" max="10" value="4"></div>
<div class="row"><span>Room length (cells)</span><input id="gh" type="number" min="1" max="10" value="4"></div>
<div><button class="pri" onclick="makeGrid()">Generate grid</button></div>
<div class="row"><span>Current grid</span><b id="gcur">--</b></div><div class="row"><span>Points measured</span><b id="gpts">--</b></div>
<div class="sub">Largest grid: 10 x 10. Generating a new grid erases the measured data.</div></section>
<section class="card s4"><h3>Height calibration</h3>
<div class="sub">Hold the probe level at a tape-measured height and press the button. The height reading is corrected to match the tape.</div>
<div><input id="tape" value="1.00"> m <button onclick="send('usset '+$('tape').value)">Calibrate to tape</button></div>
<div><input id="toff" value="0"> &deg;C <button onclick="send('toff '+$('toff').value)">Temp offset</button></div>
<div><button class="dan" onclick="send('usreset')">Reset calibration</button></div>
<div class="row"><span>Height offset now</span><b id="cal">--</b></div></section>
<div class="sec" id="survey"><h2>Survey</h2><span class="sub">Select a point, press Start, and watch the heatmap fill in. Nothing is skipped or switched automatically.</span></div>
<section class="card s4"><h3>Survey controls</h3>
<div><select id="sx"></select><select id="sy"></select><select id="sl"></select><button onclick="go()">Go to point</button></div>
<div><button class="pri" onclick="send('m')">Start measurement</button><button onclick="send('mr')">Re-measure (replace)</button><button class="dan" onclick="send('x')">Stop</button></div>
<div><button onclick="send('b')">Previous cell</button><button onclick="send('n')">Next cell</button></div>
<div id="pb"><div id="mb"></div></div><div class="row"><span>Measurement</span><b id="mt">idle</b></div><div class="row"><span>Current point</span><b id="pt">--</b></div>
<div class="grp"><b>Sensors</b><button onclick="send('z')">Zero angles</button><button onclick="send('g')">Recal gyro</button></div>
<div class="grp"><b>Data</b><button class="dan" onclick="if(confirm('Erase all measured data?'))send('r')">Reset all data</button></div>
<div class="sub" style="margin-top:8px">BOOT button: 1 click = switch height level, 2 clicks = next cell, hold 1.5 s = start / stop.</div></section>
<section class="card s8"><h3>Heatmap: <span id="hl">level view</span></h3><div class="tabs" id="tabs"></div>
<div><label class="sub"><input type="checkbox" id="sm" checked onchange="smooth=this.checked;drawHeat()" style="width:auto"> smooth (interpolated) view</label></div>
<canvas id="c3"></canvas><div class="leg"></div><div class="legt"><span id="lg0">weak</span><span>dBm (power average)</span><span id="lg1">strong</span></div><div class="sub">Tap a cell to select it. Numbers are measured; colours between cells are interpolated.</div></section>

<div class="sec" id="live"><h2>Live monitoring</h2><span class="sub">Wi-Fi signal strength and probe orientation</span></div>
<section class="card s8"><h3>RSSI history (60 s): raw dots, EMA line</h3><canvas id="c1"></canvas>
<div class="row"><span>Raw / Median</span><b><i id="raw">--</i> / <i id="med">--</i> dBm</b></div><div class="row"><span>Quality</span><b id="qual">--</b></div><div class="row"><span>Network / Channel</span><b><i id="ssid">--</i> / <i id="ch">--</i></b></div></section>
<section class="card s4"><h3>Orientation (MPU6050)</h3>
<div class="row"><span>Roll / Pitch / Yaw</span><b><i id="r">0</i>&deg; / <i id="p">0</i>&deg; / <i id="y">0</i>&deg;</b></div><div class="row"><span>Board state</span><b id="bstate">--</b></div><canvas id="c2"></canvas></section>

<div class="sec" id="height"><h2>Height (ultrasonic)</h2><span class="sub">Temperature-corrected, tilt-corrected distance to the floor</span></div>
<section class="card s8"><h3>Height history (60 s)</h3><canvas id="c6"></canvas><div class="sub">Solid line = measured height. Dashed lines = the two measurement heights, shaded band = tolerance.</div></section>
<section class="card s4"><h3>Height details</h3>
<div class="row"><span>Distance (corrected)</span><b><i id="dist">--</i> cm</b></div><div class="row"><span>Selected level</span><b><i id="lvm">--</i> m</b></div><div class="row"><span>Height - level</span><b><i id="dh">--</i> m</b></div>
<div class="row"><span>Status</span><b id="stab">--</b></div><div class="row"><span>Speed of sound used</span><b id="sos">--</b></div></section>

<div class="sec" id="results"><h2>Results</h2><span class="sub">3D view and strongest / weakest points</span></div>
<section class="card s6"><h3>3D view (drag to rotate)</h3><canvas id="c4"></canvas></section>
<section class="card s6"><h3>Top 3 strongest</h3><table id="top"></table><h3 style="margin-top:12px">3 weakest</h3><table id="wor"></table></section>

<div class="sec" id="polar"><h2>Polar pattern</h2><span class="sub">Antenna directivity from one slow, flat turn <span id="polst">(idle)</span></span></div>
<section class="card s7"><h3>Signal strength by heading</h3><canvas id="c5"></canvas></section>
<section class="card s5"><h3>Sweep and metrics</h3><div><button class="pri" onclick="send('p')">Start / stop sweep</button></div>
<div class="row"><span>Peak</span><b id="pk">--</b></div><div class="row"><span>-3 dB beamwidth</span><b id="bw">--</b></div><div class="row"><span>Front-to-back</span><b id="fb">--</b></div><div class="row"><span>Null (weakest direction)</span><b id="nl">--</b></div><div class="row"><span>Bins filled / rotation so far</span><b id="pc">--</b></div><div class="row"><span>Flagged samples (tilted / fast)</span><b id="psk">--</b></div>
<div class="sub" style="margin-top:8px">Keep the board flat, press Start, turn slowly through 360 degrees, then press Stop. Nothing stops automatically.</div></section>

<div class="sec" id="data"><h2>Data and export</h2><span class="sub">All measured points, system health and CSV downloads</span></div>
<section class="card s12"><h3>All grid points</h3><div class="scroll"><table id="tbl"></table></div></section>
<section class="card s6"><h3>System</h3><div class="row"><span>IMU rate / longest gap</span><b><i id="hz">--</i> Hz / <i id="gap">--</i> ms</b></div><div class="row"><span>IMU fails / queue drops</span><b id="bad2">--</b></div><div class="row"><span>Records / uptime</span><b><i id="rec">--</i> / <i id="up">--</i> s</b></div></section>
<section class="card s6"><h3>Export (CSV)</h3><div><button class="pri" onclick="dlText('probe_report_'+stamp()+'.csv',csvReport())">Full report (all data)</button></div>
<div><button onclick="dlText('probe_grid_'+stamp()+'.csv',csvGrid())">Grid points</button><button onclick="dlText('probe_polar_'+stamp()+'.csv',csvPolar())">Polar pattern</button><button onclick="dlText('probe_log_'+stamp()+'.csv',csvLive())">Live log</button></div>
<div class="sub">The full report holds a summary, every grid point, the polar pattern with its metrics, and the live log of this browser session.</div></section>
</div></main><div id="toast"></div>
<script>
const $=id=>document.getElementById(id);
let ws,info=null,grid=null,pol=null,last=null,lvSel=0,hist=[],log=[],ang=.6,tilt=.6,dr=null,smooth=true,cwH=1,chH=1;
const set=(i,v)=>{const e=$(i);if(e)e.textContent=v};
const send=c=>{if(ws&&ws.readyState===1&&c)ws.send(c)};
const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
function toast(t){const e=$('toast');e.textContent=t;e.style.display='block';clearTimeout(toast.t);toast.t=setTimeout(()=>e.style.display='none',4500)}
function fit(c,h){const d=window.devicePixelRatio||1,w=c.clientWidth;c.width=w*d;c.height=h*d;c.style.height=h+'px';const x=c.getContext('2d');x.setTransform(d,0,0,d,0,0);return{x:x,w:w,h:h,s:1}}
function chip(id,t,c){const e=$(id);e.textContent=t;e.className='chip '+(c||'')}
function qual(v){return v>=-50?'Excellent':v>=-67?'Good':v>=-80?'Fair':'Weak'}
function hsl2rgb(h,s,l){h/=360;const q=l<.5?l*(1+s):l+s-l*s,p=2*l-q,f=t=>{t=(t+1)%1;return t<1/6?p+(q-p)*6*t:t<.5?q:t<2/3?p+(q-p)*(2/3-t)*6:p};return[f(h+1/3)*255,f(h)*255,f(h-1/3)*255]}
function rng(){let lo=1e9,hi=-1e9;if(grid)grid.p.forEach(p=>{if(p[0]>0){lo=Math.min(lo,p[3]);hi=Math.max(hi,p[3])}});if(lo>hi)return[-90,-30];if(hi-lo<10){const m=(hi+lo)/2;lo=m-5;hi=m+5}return[lo-1,hi+1]}
const tt=(v,r)=>clamp((v-r[0])/(r[1]-r[0]),0,1);
const col=(v,r)=>'hsl('+(tt(v,r)*120)+',80%,42%)';
const rgbOf=(v,r)=>hsl2rgb(tt(v,r)*120,.8,.42);
const stamp=()=>new Date().toISOString().slice(0,16).replace(/[:T]/g,'-');
function go(){send('c '+$('sx').value+' '+$('sy').value);send('lv '+$('sl').value)}
function makeGrid(){const w=parseInt($('gw').value),h=parseInt($('gh').value);if(!(w>=1&&h>=1&&w<=info.gmax&&h<=info.gmax)){toast('Enter 1 to '+info.gmax+' cells in each direction');return}
const any=grid&&grid.p.some(p=>p[0]>0);if(any&&!confirm('A new grid erases the measured data. Continue?'))return;send('grid '+w+' '+h)}
function tab(i){lvSel=i;buildTabs();drawHeat()}
function buildTabs(){$('tabs').innerHTML=info.lv.map((z,i)=>'<button class="'+(i===lvSel?'on':'')+'" onclick="tab('+i+')">L'+i+' &middot; '+z.toFixed(2)+' m</button>').join('');set('hl','level '+lvSel+' at '+info.lv[lvSel].toFixed(2)+' m')}
function onInfo(m){info=m;grid=null;lvSel=0;set('ssid',m.ssid);set('hsub','Grid '+m.w+' x '+m.h+' cells  |  levels '+m.lv.map(z=>z.toFixed(2)).join(' m, ')+' m  |  '+location.hostname);
set('gcur',m.w+' x '+m.h+' cells ('+m.w*m.cs+' m x '+m.h*m.cs+' m)');$('gw').value=m.w;$('gh').value=m.h;
const op=(n,f)=>Array.from({length:n},(_,i)=>'<option value='+i+'>'+f(i)+'</option>').join('');
$('sx').innerHTML=op(m.w,i=>'x '+i);$('sy').innerHTML=op(m.h,i=>'y '+i);$('sl').innerHTML=op(m.l,i=>'L'+i+' '+m.lv[i].toFixed(2)+' m');buildTabs();drawAll()}
function onState(m){last=m;hist.push(m);if(hist.length>240)hist.shift();log.push(m);if(log.length>20000)log.shift();
const c=m.c,z=info?info.lv[m.lv]:0;
set('ema',c?m.ema.toFixed(1):'--');set('kq',c?qual(m.ema)+' (raw '+m.raw+')':'no WiFi');set('raw',c?m.raw:'--');set('med',c?m.med:'--');set('qual',c?qual(m.ema):'no WiFi');set('ch',m.ch||'--');
set('tc',m.tc.toFixed(1));set('pr',m.pr.toFixed(1));set('ptr',m.pt>90?'trend: collecting':'trend '+(m.pt>=0?'+':'')+m.pt.toFixed(2)+' hPa/h');
set('rp',m.r.toFixed(1)+' / '+m.p.toFixed(1));set('kbs',(m.mv?'MOVING':'still')+' / '+(m.tl?'TILTED':'level'));set('hd',m.hd);set('kyaw','yaw '+m.y.toFixed(1)+'\u00b0');
set('r',m.r.toFixed(1));set('p',m.p.toFixed(1));set('y',m.y.toFixed(1));set('bstate',(m.mv?'MOVING':'still')+' / '+(m.tl?'TILTED':'level'));
set('uh',m.uv?m.uh.toFixed(3):'--');set('kh',m.uv?(info?'L'+m.lv+' = '+z.toFixed(2)+' m':''):'no ultrasonic reading');
set('dist',m.uv?m.ud.toFixed(1):'--');set('lvm',info?z.toFixed(2):'--');set('dh',m.uv&&info?(m.uh-z).toFixed(3):'--');
set('stab',m.uv?(m.hw?'does not match this level':'matches this level'):'no reading');set('sos',(331.3+0.606*m.tc).toFixed(1)+' m/s at '+m.tc.toFixed(1)+' \u00b0C');set('cal',m.uo.toFixed(2)+' cm');
chip('qchip',c?qual(m.ema)+' '+m.ema.toFixed(0)+' dBm':'no WiFi',!c?'bad':m.ema>=-67?'ok':m.ema>=-80?'warn':'bad');
set('gpts',m.dn+' of '+(info?info.w*info.h*info.l:'--'));
set('hz',m.hz);set('gap',m.gap);set('bad2',m.imf+' / '+m.drop);set('rec',m.rec);set('up',m.up);set('pt',m.cx+','+m.cy+' at '+z.toFixed(2)+' m');
$('mb').style.width=(m.ms<0?0:m.ms)+'%';set('mt',m.ms<0?'idle':'measuring '+m.ms+'%');set('polst',m.pol?'(recording)':'(idle)');
if(m.m)toast(m.m);
drawChart();drawBubble(m);drawHChart();drawPolar();const k=m.cx+','+m.cy+','+m.lv;if(k!==onState.k){onState.k=k;drawHeat()}}
function drawChart(){const f=fit($('c1'),210),x=f.x,W=f.w,H=f.h,L=36,T=8,B=14,N=240;const v=hist.filter(h=>h.c);let lo=-90,hi=-30;
if(v.length){lo=Math.min.apply(null,v.map(h=>Math.min(h.raw,h.ema)))-3;hi=Math.max.apply(null,v.map(h=>Math.max(h.raw,h.ema)))+3;if(hi-lo<12){const m=(hi+lo)/2;lo=m-6;hi=m+6}}
const yv=d=>H-B-(d-lo)*(H-B-T)/(hi-lo),xv=i=>L+i*(W-L-4)/(N-1);x.clearRect(0,0,W,H);x.strokeStyle='#243349';x.fillStyle='#8da2bd';x.font='10px sans-serif';
for(let k=0;k<=4;k++){const d=lo+(hi-lo)*k/4,y=yv(d);x.beginPath();x.moveTo(L,y);x.lineTo(W-2,y);x.stroke();x.fillText(d.toFixed(0),2,y+3)}
const o=N-hist.length;x.fillStyle='#64748b';hist.forEach((h,i)=>{if(h.c)x.fillRect(xv(i+o)-1,yv(h.raw)-1,2.4,2.4)});
x.strokeStyle='#38bdf8';x.lineWidth=2;x.beginPath();let s=false;hist.forEach((h,i)=>{if(!h.c)return;const px=xv(i+o),py=yv(h.ema);if(!s){x.moveTo(px,py);s=true}else x.lineTo(px,py)});x.stroke();x.lineWidth=1}
function drawHChart(){const f=fit($('c6'),240),x=f.x,W=f.w,H=f.h,L=44,T=10,B=16,N=240,v=hist.filter(h=>h.uv);let lo=0,hi=1.8;
if(info){lo=Math.min.apply(null,info.lv)-.2;hi=Math.max.apply(null,info.lv)+.2}
if(v.length){lo=Math.min(lo,Math.min.apply(null,v.map(h=>h.uh))-.03);hi=Math.max(hi,Math.max.apply(null,v.map(h=>h.uh))+.03)}
const yv=d=>H-B-(d-lo)*(H-B-T)/(hi-lo),xv=i=>L+i*(W-L-4)/(N-1);x.clearRect(0,0,W,H);x.strokeStyle='#243349';x.fillStyle='#8da2bd';x.font='10px sans-serif';
for(let k=0;k<=4;k++){const d=lo+(hi-lo)*k/4,y=yv(d);x.beginPath();x.moveTo(L,y);x.lineTo(W-2,y);x.stroke();x.fillText(d.toFixed(2),2,y+3)}
if(info)info.lv.forEach((z,i)=>{x.fillStyle='rgba(56,189,248,.10)';x.fillRect(L,yv(z+info.tol),W-L-4,yv(z-info.tol)-yv(z+info.tol));x.strokeStyle='#38bdf8';x.setLineDash([5,4]);x.beginPath();x.moveTo(L,yv(z));x.lineTo(W-4,yv(z));x.stroke();x.setLineDash([]);x.fillStyle='#38bdf8';x.fillText('L'+i+'  '+z.toFixed(2)+' m',L+6,yv(z)-4)});
const o=N-hist.length;x.strokeStyle='#22c55e';x.lineWidth=2;x.beginPath();let s=false;hist.forEach((h,i)=>{if(!h.uv){s=false;return}const px=xv(i+o),py=yv(h.uh);if(!s){x.moveTo(px,py);s=true}else x.lineTo(px,py)});x.stroke();x.lineWidth=1;
if(!v.length){x.fillStyle='#8da2bd';x.textAlign='center';x.fillText('no ultrasonic reading',W/2,H/2);x.textAlign='left'}}
function drawBubble(m){const f=fit($('c2'),150),x=f.x,W=f.w,R=54,cy=75,c1=W*.27,c2=W*.73,cl=v=>clamp(v,-30,30)/30*(R-8);
x.strokeStyle='#475569';x.fillStyle='#8da2bd';x.font='10px sans-serif';x.textAlign='center';
x.beginPath();x.arc(c1,cy,R,0,6.283);x.moveTo(c1-R,cy);x.lineTo(c1+R,cy);x.moveTo(c1,cy-R);x.lineTo(c1,cy+R);x.stroke();x.fillText('level',c1,cy+R+12);
x.fillStyle=m.tl?'#fbbf24':'#22c55e';x.beginPath();x.arc(c1+cl(m.r),cy+cl(m.p),8,0,6.283);x.fill();
x.strokeStyle='#475569';x.beginPath();x.arc(c2,cy,R,0,6.283);x.stroke();x.fillStyle='#8da2bd';x.fillText('0',c2,cy-R-3);x.fillText('90',c2+R+10,cy+3);x.fillText('180',c2,cy+R+12);x.fillText('270',c2-R-12,cy+3);
const a=m.hd*Math.PI/180;x.strokeStyle='#f59e0b';x.lineWidth=3;x.beginPath();x.moveTo(c2,cy);x.lineTo(c2+(R-4)*Math.sin(a),cy-(R-4)*Math.cos(a));x.stroke();x.lineWidth=1}
function txt(x,t,px,py,c){x.strokeStyle='#000a';x.lineWidth=3;x.strokeText(t,px,py);x.fillStyle=c||'#fff';x.fillText(t,px,py)}
function drawHeat(){if(!info||!grid)return;const w=info.w,h=info.h,c=$('c3'),W=c.clientWidth,H=Math.min(560,Math.max(200,W*h/w)),f=fit(c,H),x=f.x,cw=W/w,ch=H/h,r=rng(),fs=Math.max(7,Math.min(14,Math.min(cw/5.5,ch/3.2)));cwH=cw;chH=ch;
x.clearRect(0,0,W,H);const P=(i,j)=>grid.p[(lvSel*h+j)*w+i];if(!grid.p.length)return;
if(smooth){const R=Math.max(6,Math.floor(160/Math.max(w,h))),ow=w*R,oh=h*R,oc=document.createElement('canvas');oc.width=ow;oc.height=oh;const ox=oc.getContext('2d'),im=ox.createImageData(ow,oh),q=[];
for(let j=0;j<h;j++)for(let i=0;i<w;i++){const p=P(i,j);if(p&&p[0]>0)q.push([i+.5,j+.5,p[3]])}
for(let py=0;py<oh;py++)for(let px=0;px<ow;px++){const X=(px+.5)/R,Y=(py+.5)/R;let sw=0,sv=0;for(let k=0;k<q.length;k++){const d=(X-q[k][0])*(X-q[k][0])+(Y-q[k][1])*(Y-q[k][1])+.02,wt=1/(d*d);sw+=wt;sv+=wt*q[k][2]}
const o=(py*ow+px)*4;if(sw>0){const g=rgbOf(sv/sw,r);im.data[o]=g[0];im.data[o+1]=g[1];im.data[o+2]=g[2]}else{im.data[o]=30;im.data[o+1]=41;im.data[o+2]=59}im.data[o+3]=255}
ox.putImageData(im,0,0);x.imageSmoothingEnabled=true;x.drawImage(oc,0,0,W,H)}
else{for(let j=0;j<h;j++)for(let i=0;i<w;i++){const p=P(i,j);x.fillStyle=p&&p[0]>0?col(p[3],r):'#1e293b';x.fillRect(i*cw+1,j*ch+1,cw-2,ch-2)}}
x.strokeStyle='#0b1220';x.lineWidth=1.5;for(let i=0;i<=w;i++){x.beginPath();x.moveTo(i*cw,0);x.lineTo(i*cw,H);x.stroke()}for(let j=0;j<=h;j++){x.beginPath();x.moveTo(0,j*ch);x.lineTo(W,j*ch);x.stroke()}
x.textAlign='center';x.font='bold '+fs+'px sans-serif';
for(let j=0;j<h;j++)for(let i=0;i<w;i++){const p=P(i,j),cx=i*cw+cw/2,cy=j*ch+ch/2;if(cw>=46)txt(x,'('+i+','+j+')',cx,j*ch+fs+3,'#cbd5e1');
if(p&&p[0]>0){txt(x,p[3].toFixed(1),cx,cy+4);if(cw>=70&&ch>=50){x.font=(fs-2)+'px sans-serif';txt(x,'sd '+p[2].toFixed(1)+' n '+p[0]+(p[6]>1?' x'+p[6]:''),cx,cy+4+fs+1,'#e2e8f0');x.font='bold '+fs+'px sans-serif'}}else txt(x,'-',cx,cy+4,'#64748b');
const t=(grid.top||[]).findIndex(a=>a[0]===i&&a[1]===j&&a[2]===lvSel),wk=(grid.worst||[]).findIndex(a=>a[0]===i&&a[1]===j&&a[2]===lvSel);
if(t>=0)txt(x,'#'+(t+1),i*cw+cw-fs-2,j*ch+fs+3,'#fde047');else if(wk>=0)txt(x,'W'+(wk+1),i*cw+cw-fs-2,j*ch+fs+3,'#fca5a5')}
if(last&&last.lv===lvSel){x.strokeStyle='#fff';x.lineWidth=3;x.strokeRect(last.cx*cw+3,last.cy*ch+3,cw-6,ch-6);x.lineWidth=1}
set('lg0',r[0].toFixed(0));set('lg1',r[1].toFixed(0))}
function proj(X,Y,Z,f){const ca=Math.cos(ang),sa=Math.sin(ang),ct=Math.cos(tilt),st=Math.sin(tilt),x1=X*ca-Y*sa,y1=X*sa+Y*ca;return{x:f.w/2+x1*f.s,y:f.h/2-(Z*ct-y1*st)*f.s,d:y1*ct+Z*st}}
function draw3D(){if(!info||!grid||!grid.p.length)return;const f=fit($('c4'),340),x=f.x,w=info.w,h=info.h,cs=info.cs,zs=info.lv,zx=Math.max(1.5,Math.max(w,h)*cs/4),zmax=(Math.max.apply(null,zs)||1)*zx,hw=w*cs/2,hh=h*cs/2,zc=zmax/2,r=rng();
f.s=Math.min(f.w,f.h)*.62/Math.max(w*cs,h*cs,zmax);x.clearRect(0,0,f.w,f.h);x.strokeStyle='#475569';
[[-hw,-hh],[hw,-hh],[hw,hh],[-hw,hh]].forEach((c,i,a)=>{const n=a[(i+1)%4],p=proj(c[0],c[1],-zc,f),q=proj(n[0],n[1],-zc,f),u=proj(c[0],c[1],zc,f);x.beginPath();x.moveTo(p.x,p.y);x.lineTo(q.x,q.y);x.moveTo(p.x,p.y);x.lineTo(u.x,u.y);x.stroke()});
const L=[];for(let l=0;l<info.l;l++)for(let j=0;j<h;j++)for(let i=0;i<w;i++)L.push({p:proj((i+.5)*cs-hw,(j+.5)*cs-hh,zs[l]*zx-zc,f),v:grid.p[(l*h+j)*w+i],i:i,j:j,l:l});
const rad=clamp(f.s*cs*.34,3.5,9);L.sort((a,b)=>b.p.d-a.p.d);x.textAlign='center';x.font='bold 9px sans-serif';
L.forEach(o=>{const m=o.v&&o.v[0]>0;x.fillStyle=m?col(o.v[3],r):'#475569';x.beginPath();x.arc(o.p.x,o.p.y,m?rad:rad*.4,0,6.283);x.fill();
const t=(grid.top||[]).findIndex(a=>a[0]===o.i&&a[1]===o.j&&a[2]===o.l);if(t>=0){x.strokeStyle='#fde047';x.lineWidth=2;x.stroke();x.lineWidth=1;x.strokeStyle='#475569'}
if(m&&rad>=7){x.fillStyle='#fff';x.fillText(o.v[3].toFixed(0),o.p.x,o.p.y+3)}})}
function renderTop(){if(!info||!grid)return;const row=(t,i)=>'<tr><td>#'+(i+1)+'</td><td>'+t[0]+','+t[1]+' L'+t[2]+'</td><td>'+((t[0]+.5)*info.cs).toFixed(1)+', '+((t[1]+.5)*info.cs).toFixed(1)+', '+info.lv[t[2]].toFixed(2)+'</td><td>'+t[3].toFixed(1)+'</td><td>'+t[4].toFixed(1)+'</td><td>'+t[5]+'</td></tr>';
const hd='<tr><th></th><th>Point</th><th>x, y, z (m)</th><th>dBm</th><th>sd</th><th>n</th></tr>';
$('top').innerHTML=hd+(grid.top.length?grid.top.map(row).join(''):'<tr><td colspan=6>Measure points first (n >= '+info.min+')</td></tr>');$('wor').innerHTML=hd+(grid.worst.length?grid.worst.map(row).join(''):'<tr><td colspan=6>-</td></tr>')}
function tcrit(d){return[0,12.71,4.30,3.18,2.78,2.57,2.45,2.36,2.31,2.26,2.23][d]||2.0}
function ci(p){return p[6]>1?tcrit(p[6]-1)*p[7]/Math.sqrt(p[6]):1.96*p[2]/Math.sqrt(p[0])}
function renderTable(){if(!info||!grid)return;let s='<tr><th>Point</th><th>x, y, z (m)</th><th>n</th><th>runs</th><th>dBm</th><th>sd</th><th>&plusmn;95%</th><th>hdg</th><th>height</th><th>flagged</th></tr>';
for(let l=0;l<info.l;l++)for(let j=0;j<info.h;j++)for(let i=0;i<info.w;i++){const p=grid.p[(l*info.h+j)*info.w+i];if(!p)continue;const pos=((i+.5)*info.cs).toFixed(2)+', '+((j+.5)*info.cs).toFixed(2)+', '+info.lv[l].toFixed(2),id='<td>'+i+','+j+' L'+l+'</td><td>'+pos+'</td>';
s+=p[0]>0?'<tr>'+id+'<td>'+p[0]+'</td><td>'+p[6]+'</td><td>'+p[3].toFixed(1)+'</td><td>'+p[2].toFixed(1)+'</td><td>'+ci(p).toFixed(2)+'</td><td>'+(p[8]>=0?p[8].toFixed(0):'-')+'</td><td>'+(p[9]>0?p[9].toFixed(3):'-')+'</td><td>'+p[10]+'</td></tr>':'<tr>'+id+'<td colspan=8 style="color:var(--mu)">not measured</td></tr>'}
$('tbl').innerHTML=s}
function fillPolar(b,c){const n=b.length,o=b.map((v,i)=>c[i]>0?v:null);if(o.filter(v=>v!==null).length<2)return o;
return o.map((v,i)=>{if(v!==null)return v;let a=i,da=0;while(o[a]===null){a=(a-1+n)%n;da++}let q=i,db=0;while(o[q]===null){q=(q+1)%n;db++}return o[a]+(o[q]-o[a])*da/(da+db)})}
function drawPolar(){const f=fit($('c5'),340),x=f.x,W=f.w,cx=W/2,cy=170,R=Math.min(145,W/2-28);let lo=-90,hi=-30;const fl=pol?fillPolar(pol.b,pol.c):null;
if(fl){const v=fl.filter(a=>a!==null);if(v.length){lo=Math.min.apply(null,v);hi=Math.max.apply(null,v);if(hi-lo<6){const m=(hi+lo)/2;lo=m-3;hi=m+3}lo-=2;hi+=1}}
const rr=v=>R*clamp((v-lo)/(hi-lo),.03,1);x.strokeStyle='#243349';x.fillStyle='#8da2bd';x.font='10px sans-serif';x.textAlign='center';
[1,.667,.333].forEach(k=>{x.beginPath();x.arc(cx,cy,R*k,0,6.283);x.stroke();x.fillText((lo+(hi-lo)*k).toFixed(0),cx+4,cy-R*k+10)});
for(let a=0;a<360;a+=45){const t=a*Math.PI/180;x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+R*Math.sin(t),cy-R*Math.cos(t));x.stroke();x.fillText(a,cx+(R+13)*Math.sin(t),cy-(R+13)*Math.cos(t)+3)}
if(pol&&fl){const q=[];fl.forEach((v,b)=>{if(v===null)return;const t=(b+.5)*(360/fl.length)*Math.PI/180,d=rr(v);q.push([cx+d*Math.sin(t),cy-d*Math.cos(t),pol.c[b]>0])});
if(q.length>1){x.beginPath();q.forEach((a,i)=>i?x.lineTo(a[0],a[1]):x.moveTo(a[0],a[1]));if(q.length>=fl.length)x.closePath();x.fillStyle='rgba(56,189,248,.18)';if(q.length>=fl.length)x.fill();x.strokeStyle='#38bdf8';x.lineWidth=2;x.stroke();x.lineWidth=1}
q.forEach(a=>{x.fillStyle=a[2]?'#38bdf8':'#475569';x.beginPath();x.arc(a[0],a[1],a[2]?3:2,0,6.283);x.fill()});
if(pol.ok){const t=pol.pd*Math.PI/180;x.fillStyle='#fde047';x.beginPath();x.arc(cx+rr(pol.pk)*Math.sin(t),cy-rr(pol.pk)*Math.cos(t),5,0,6.283);x.fill()}}
if(last){const t=last.hd*Math.PI/180;x.strokeStyle='#f59e0b';x.lineWidth=2;x.beginPath();x.moveTo(cx,cy);x.lineTo(cx+R*.5*Math.sin(t),cy-R*.5*Math.cos(t));x.stroke();x.lineWidth=1}}
function onPolar(m){pol=m;set('pk',m.ok?m.pk.toFixed(1)+' dBm @ '+m.pd+'\u00b0':'--');set('bw',m.ok?m.bw+'\u00b0':'--');set('fb',m.ok?m.fb.toFixed(1)+' dB':'--');set('nl',m.ok?m.mn.toFixed(1)+' dBm @ '+m.md+'\u00b0 ('+(m.pk-m.mn).toFixed(1)+' dB down)':'--');
set('pc',m.cv+'/'+m.b.length+'  |  '+Math.abs(m.th)+'\u00b0 turned');set('psk',m.sk);set('polst',m.rec?'(recording)':m.done?'(complete)':'(idle)');drawPolar()}
const q=s=>'"'+String(s).replace(/"/g,'""')+'"';
function dlText(n,t){const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([t],{type:'text/csv'}));a.download=n;document.body.appendChild(a);a.click();setTimeout(()=>{URL.revokeObjectURL(a.href);a.remove()},600)}
function csvGrid(){if(!info||!grid)return'no data\n';let o='cell_x,cell_y,level,z_m,x_m,y_m,samples,runs,mean_dBm,sd_dB,power_avg_dBm,min_dBm,max_dBm,ci95_dB,spot_sd_dB,heading_deg,measured_height_m,flagged_samples\n';
for(let l=0;l<info.l;l++)for(let j=0;j<info.h;j++)for(let i=0;i<info.w;i++){const p=grid.p[(l*info.h+j)*info.w+i];if(!p)continue;o+=[i,j,l,info.lv[l].toFixed(2),((i+.5)*info.cs).toFixed(2),((j+.5)*info.cs).toFixed(2)].join(',');
o+=p[0]>0?','+[p[0],p[6],p[1].toFixed(1),p[2].toFixed(1),p[3].toFixed(1),p[4],p[5],ci(p).toFixed(2),p[7].toFixed(1),p[8],p[9]>0?p[9].toFixed(3):'',p[10]].join(','):',0,0,,,,,,,,,,';o+='\n'}return o}
function csvPolar(){if(!pol)return'no data\n';const fl=fillPolar(pol.b,pol.c),bw=360/pol.b.length;let o='bin_start_deg,bin_center_deg,samples,mean_dBm,interpolated_dBm\n';
pol.b.forEach((v,i)=>{o+=[(i*bw).toFixed(0),((i+.5)*bw).toFixed(0),pol.c[i],pol.c[i]>0?v.toFixed(1):'',fl[i]===null?'':fl[i].toFixed(1)].join(',')+'\n'});return o}
function csvLive(){let o='t_ms,wifi_connected,raw_dBm,median_dBm,ema_dBm,roll_deg,pitch_deg,yaw_deg,heading_deg,temp_C,pressure_hPa,pressure_trend_hPa_h,us_distance_cm,height_m,height_valid,height_mismatch,cell_x,cell_y,level,channel,moving,tilted,status\n';
log.forEach(m=>{o+=[m.t,m.c,m.raw,m.med,m.ema,m.r,m.p,m.y,m.hd,m.tc,m.pr,m.pt>90?'':m.pt,m.ud,m.uh,m.uv,m.hw,m.cx,m.cy,m.lv,m.ch,m.mv,m.tl,q(m.why)].join(',')+'\n'});return o}
function csvReport(){if(!info||!grid)return'no data\n';const v=[];grid.p.forEach((p,i)=>{if(p[0]>=info.min)v.push([i,p])});let o='# WI-FI SPATIAL TELEMETRY PROBE - REPORT\n';
o+='generated,'+new Date().toISOString()+'\nnetwork,'+q(info.ssid)+'\ngrid,'+info.w+' x '+info.h+' cells x '+info.l+' levels\ncell_size_m,'+info.cs+'\nlevel_heights_m,'+q(info.lv.join(' / '))+'\nsamples_per_run,'+info.ms+'\n';
if(last)o+='height_offset_cm,'+last.uo.toFixed(2)+'\n';
o+='points_measured,'+v.length+' of '+grid.p.length+'\n';
if(v.length){const a=v.map(e=>e[1][3]),mx=Math.max.apply(null,a),mn=Math.min.apply(null,a),pw=10*Math.log10(a.reduce((s,d)=>s+Math.pow(10,d/10),0)/a.length),pos=e=>{const i=e[0],x=i%info.w,y=Math.floor(i/info.w)%info.h,l=Math.floor(i/(info.w*info.h));return x+','+y+',L'+l};
const bi=v.find(e=>e[1][3]===mx),wi=v.find(e=>e[1][3]===mn);o+='strongest_dBm,'+mx.toFixed(1)+',cell '+q(pos(bi))+'\nweakest_dBm,'+mn.toFixed(1)+',cell '+q(pos(wi))+'\nspread_dB,'+(mx-mn).toFixed(1)+'\nmean_of_points_dBm_arith,'+(a.reduce((s,d)=>s+d,0)/a.length).toFixed(1)+'\nmean_of_points_dBm_power,'+pw.toFixed(1)+'\n'}
o+='\n# GRID\n'+csvGrid()+'\n# POLAR METRICS\n';
if(pol&&pol.ok)o+='peak_dBm,'+pol.pk+'\npeak_direction_deg,'+pol.pd+'\nbeamwidth_3dB_deg,'+pol.bw+'\nfront_to_back_dB,'+pol.fb+'\nnull_dBm,'+pol.mn+'\nnull_direction_deg,'+pol.md+'\nmean_dBm_power,'+pol.av+'\nbins_filled,'+pol.cv+'\n';else o+='not recorded\n';
o+='\n# POLAR\n'+csvPolar()+'\n# LIVE LOG\n'+csvLive();return o}
function drawAll(){drawHeat();draw3D();renderTop();renderTable()}
function connect(){ws=new WebSocket('ws://'+location.hostname+':81/');ws.onopen=()=>chip('st','LIVE','ok');ws.onclose=()=>{chip('st','OFFLINE','bad');setTimeout(connect,1500)};
ws.onmessage=e=>{let m;try{m=JSON.parse(e.data)}catch(z){return}if(m.k==='s')onState(m);else if(m.k==='i')onInfo(m);else if(m.k==='g'){grid=m;drawAll()}else if(m.k==='o')onPolar(m)}}
const c4=$('c4');c4.addEventListener('pointerdown',e=>{dr=[e.clientX,e.clientY];c4.setPointerCapture(e.pointerId)});
c4.addEventListener('pointermove',e=>{if(!dr)return;ang+=(e.clientX-dr[0])*.01;tilt=clamp(tilt+(e.clientY-dr[1])*.01,0,1.4);dr=[e.clientX,e.clientY];draw3D()});
c4.addEventListener('pointerup',()=>dr=null);
$('c3').addEventListener('click',e=>{if(!info)return;const b=e.target.getBoundingClientRect(),i=Math.floor((e.clientX-b.left)/cwH),j=Math.floor((e.clientY-b.top)/chH);if(i>=0&&i<info.w&&j>=0&&j<info.h){send('c '+i+' '+j);send('lv '+lvSel)}});
window.addEventListener('resize',()=>{drawAll();drawPolar();drawChart();drawHChart()});connect();
</script></body></html>)rawliteral";

void handleRoot() { server.send_P(200, "text/html", PAGE); }

// ================= sample processing (UI task) =================
void processSample(const Sample &s) {
  cur = s;
  recordCount++;
  if (s.ch) { if (prevCh && s.ch != prevCh) chChanges++; prevCh = s.ch; }

  // Measurement: every sample is recorded; samples taken while moving, tilted or at the wrong height are only counted.
  if (meas && s.t_ms >= measT0) {
    if (ptIndex(s.gx, s.gy, s.lv) != measIdx) abortMeas("the point was changed");
    else if (s.connected) {
      ptAdd(run, s.raw);
      float hr = wrap360(YAW_SIGN * s.yaw) * DEG_TO_RAD;
      run.sinH += sinf(hr); run.cosH += cosf(hr); run.hn++;
      if (s.usOk) { run.hsum += s.usH; run.hc++; }
      if (!s.still || !s.level || (s.usOk && fabsf(s.usH - LEVEL_M[s.lv]) > HEIGHT_TOL_M)) run.fl++;
      if (++measGot >= MEAS_SAMPLES) finishMeas();
    } else measSkip++;
  }
  if (meas && millis() - measT0 > MEAS_TIMEOUT_MS) abortMeas("timeout (no Wi-Fi)");

  // Polar sweep: starts and stops only when the operator says so.
  if (polarRec) {
    if (polFirst) { polPrevYaw = s.yaw; polFirst = false; }
    else { polTheta += YAW_SIGN * wrap180(s.yaw - polPrevYaw); polPrevYaw = s.yaw; }
    if (s.connected) {
      if (!s.level || s.gdps > POLAR_MAX_DPS) polFlag++;
      int b = (int)(wrap360(YAW_SIGN * s.yaw) / (360.0f / POLAR_BINS));
      if (b >= POLAR_BINS) b = POLAR_BINS - 1;
      if (polCnt[b] < 65000) { polSum[b] += s.med; polCnt[b]++; }
    }
  }
}

// ================= OLED: one page =================
const char* quality(float r) {
  if (r >= -50) return "Excellent";
  if (r >= -67) return "Good";
  if (r >= -80) return "Fair";
  return "Weak";
}

void drawOled() {
  if (!oledReady) return;
  oled.clearDisplay();
  oled.setTextSize(1);
  oled.setTextColor(SSD1306_WHITE);
  if (!g_ready) {
    oled.setCursor(0, 0);  oled.println("Calibrating gyro...");
    oled.setCursor(0, 16); oled.println("KEEP BOARD STILL");
  } else if (millis() < ipBannerUntil) {
    oled.setCursor(0, 0);  oled.println("Open in a browser:");
    oled.setCursor(0, 16); oled.println(WiFi.localIP().toString());
    oled.setCursor(0, 32); oled.println("on the SAME WiFi");
  } else {
    oled.setCursor(0, 0);
    if (cur.connected) oled.printf("WiFi %ddBm %s", (int)cur.ema, quality(cur.ema)); else oled.print("WiFi DISCONNECTED");
    oled.setCursor(0, 8);
    if (cur.usOk) oled.printf("H %.3fm  L%d=%.2fm", cur.usH, cur.lv, LEVEL_M[cur.lv]);
    else oled.printf("H --      L%d=%.2fm", cur.lv, LEVEL_M[cur.lv]);
    oled.setCursor(0, 16); oled.printf("Cell %d,%d L%d  %dx%d", cur.gx, cur.gy, cur.lv, gridW, gridH);
    oled.setCursor(0, 24); oled.printf("Done %d/%d  n=%u", doneCount(), NPTS, (unsigned)pts[ptIndex(cur.gx, cur.gy, cur.lv)].n);
    oled.setCursor(0, 32); oled.printf("R%.0f P%.0f Y%.0f", cur.roll, cur.pitch, cur.yaw);
    oled.setCursor(0, 40); oled.printf("%.1fC %.1fhPa", cur.tempC, cur.pressHpa);
    oled.setCursor(0, 48);
    if (meas) oled.printf("MEASURING %d%%", measGot * 100 / MEAS_SAMPLES); else oled.print(statusWhy());
    oled.setCursor(0, 56); oled.print(WiFi.localIP().toString());
  }
  if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(300))) {
    oled.display();
    xSemaphoreGive(i2cMutex);
  }
}

// ---------- pressure trend: least-squares slope over the stored points (hPa per hour) ----------
float pressureTrend() {
  if (pTrN < 9) return 99.0f;
  float mx = (pTrN - 1) / 2.0f, my = 0;
  for (int i = 0; i < pTrN; i++) my += pTr[i];
  my /= pTrN;
  float sxy = 0, sxx = 0;
  for (int i = 0; i < pTrN; i++) { sxy += (i - mx) * (pTr[i] - my); sxx += (i - mx) * (i - mx); }
  return (sxy / sxx) * (3600000.0f / TR_DT);
}

// ================= TASK 3: UI + web + BMP + BOOT button (Core 0) =================
void uiTask(void *pv) {
  unsigned long lastDraw = 0, lastBmp = 0, lastRate = 0, lastCount = 0, lastTr = 0;
  unsigned long lastState = 0, lastGrid = 0, lastPol = 0, lastIpPrint = 0;
  float pBuf[5];
  int pN = 0, pI = 0;

  for (;;) {
    unsigned long now = millis();
    handleBoot(now);

    Sample s;
    while (xQueueReceive(sampleQ, &s, 0) == pdTRUE) processSample(s);

    // ---- IP / servers ----
    if (WiFi.status() == WL_CONNECTED) {
      uint32_t ip = (uint32_t)WiFi.localIP();
      if (ip != 0 && ip != lastIp) {
        lastIp = ip; ipBannerUntil = now + 8000; lastIpPrint = now;
        Serial.printf("IP address: http://%s\n", WiFi.localIP().toString().c_str());
        if (!serversUp) {
          server.on("/", handleRoot);
          server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
          server.begin();
          wsSrv.begin();
          wsSrv.onEvent(wsEvent);
          serversUp = true;
        }
#if ENABLE_MDNS
        if (!mdnsUp) mdnsUp = MDNS.begin("rssi-probe");
#endif
      }
      if (now - lastIpPrint > 10000) {
        lastIpPrint = now;
        Serial.printf("IP address: http://%s\n", WiFi.localIP().toString().c_str());
      }
    }
    if (serversUp) {
      server.handleClient();
      wsSrv.loop();
      if (wsSrv.connectedClients() > 0) {
        if (infoDirty) { infoDirty = false; sendInfo(-1); gridDirty = true; polarDirty = true; }
        if (now - lastState >= 250) { lastState = now; sendState(); }
        if (gridDirty || now - lastGrid >= 3000) { lastGrid = now; gridDirty = false; sendGrid(-1); }
        if (polarDirty || (polarRec && now - lastPol >= 1000)) { lastPol = now; polarDirty = false; sendPolar(-1); }
      } else { g_msgNew = false; infoDirty = false; }
    }

    // ---- BMP180 once per second: temperature and pressure (median -> EMA) ----
    if (now - lastBmp >= 1000) {
      lastBmp = now;
      float t = 0, p = 0;
      if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(200))) {
        t = bmp.readTemperature();
        p = bmp.readPressure() / 100.0f;
        xSemaphoreGive(i2cMutex);
      }
      if (p > 300.0f && p < 1100.0f) {
        pBuf[pI] = p; pI = (pI + 1) % 5; if (pN < 5) pN++;
        float tmp[5];
        for (int i = 0; i < pN; i++) tmp[i] = pBuf[i];
        for (int i = 1; i < pN; i++) {
          float key = tmp[i]; int j = i - 1;
          while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
          tmp[j + 1] = key;
        }
        float pm = tmp[pN / 2];
        pEma = (pEma == 0) ? pm : pEma + P_ALPHA * (pm - pEma);
        tEma = (tEma == 0) ? t : tEma + 0.1f * (t - tEma);
        g_tempC = tEma + tOff; g_pressHpa = pEma;
        if (now - lastTr >= TR_DT) {
          lastTr = now;
          if (pTrN < TR_N) pTr[pTrN++] = pEma;
          else { memmove(pTr, pTr + 1, (TR_N - 1) * sizeof(float)); pTr[TR_N - 1] = pEma; }
          g_pTrend = pressureTrend();
        }
      }
    }
    if (now - lastRate >= 1000) {
      unsigned long c = g_imuSamples;
      imuHz = (c - lastCount) * 1000.0f / (now - lastRate);
      lastCount = c; lastRate = now;
    }
    if (now - lastDraw >= 250) { lastDraw = now; drawOled(); }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================= setup =================
void fatal(const char* msg) {
  Serial.println(msg);
  if (oledReady) { oled.clearDisplay(); oled.setCursor(0, 0); oled.println(msg); oled.display(); }
  while (true) delay(1000);
}

void setup() {
  Serial.begin(BAUD_RATE);
  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
#if ENABLE_ULTRASONIC
  pinMode(US_TRIG_PIN, OUTPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  pinMode(US_ECHO_PIN, INPUT);
#endif
  prefs.begin("probe", false);
  g_usOffCm = prefs.getFloat("usoff", 0.0f);
  tOff = prefs.getFloat("toff", 0.0f);
  int sw = prefs.getUChar("gw", 4), sh = prefs.getUChar("gh", 4);
  if (sw >= 1 && sw <= GRID_MAX && sh >= 1 && sh <= GRID_MAX) { gridW = sw; gridH = sh; }

  Wire.begin(21, 22);
  Wire.setClock(400000);
  i2cMutex = xSemaphoreCreateMutex();
  sampleQ = xQueueCreate(30, sizeof(Sample));
  memset(&cur, 0, sizeof(cur));
  for (int i = 0; i < NPTS_MAX; i++) initPoint(pts[i]);
  initPoint(run);
  memset(polSum, 0, sizeof(polSum)); memset(polCnt, 0, sizeof(polCnt));
  setPointSnake(0);

  oledReady = oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  if (oledReady) {
    oled.clearDisplay(); oled.setTextSize(1); oled.setTextColor(SSD1306_WHITE);
    oled.setCursor(0, 0); oled.println("Wi-Fi spatial probe"); oled.println("starting..."); oled.display();
  }

  mpuWrite(0x6B, 0x00);
  mpuWrite(0x1A, 0x03);
  int16_t a1, a2, a3, g1, g2, g3;
  if (!mpuRead(a1, a2, a3, g1, g2, g3)) fatal("IMU no response");
  if (!bmp.begin(BMP085_ULTRAHIGHRES)) fatal("BMP180 not found");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    if (oledReady) {
      oled.clearDisplay(); oled.setCursor(0, 0);
      oled.println("Connecting to WiFi:"); oled.println(WIFI_SSID);
      oled.display();
    }
    delay(500);
  }

  xTaskCreatePinnedToCore(sensorTask, "sensor", 4096,  NULL, 3, NULL, 1);   // Core 1
  xTaskCreatePinnedToCore(rssiTask,   "rssi",   4096,  NULL, 2, NULL, 0);   // Core 0
  xTaskCreatePinnedToCore(uiTask,     "ui",     16384, NULL, 1, NULL, 0);   // Core 0
}

void loop() { vTaskDelete(NULL); }
