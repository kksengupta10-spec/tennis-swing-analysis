#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <LittleFS.h>
#include <math.h>

// Pins & sensor config (update for your board)
#define SDA_PIN 8
#define SCL_PIN 9
#define ADXL_ADDR 0x53 // SDO -> GND
#define ESPNOW_CH 1

#define SAMPLE_HZ 800
#define SAMPLE_PERIOD_US (1000000UL / SAMPLE_HZ)
#define PRE_TRIG_US 500000
#define POST_TRIG_US 500000
#define COOLDOWN_US 1000000

#define RING_LEN 1400
#define G_SCALE 0.049f // ADXL375 49 mg/LSB
#define TRIG_THRESH_G 8.0f
#define PROTO_MAGIC 0x54454E31 // "TEN1"

enum MsgType : uint8_t {
  MSG_SYNC_REQ = 1,
  MSG_SYNC_RESP = 2,
  MSG_SWING_EVT = 3,
  MSG_SWING_RES = 4
};

struct __attribute__((packed)) RadioMsg {
  uint32_t magic;
  uint8_t type;
  uint32_t seq;
  uint32_t swingId;
  int64_t t1;
  int64_t t2;
  int64_t t3;
  float peakG;
};

struct Sample {
  int64_t ts;
  int16_t x, y, z;
  float shockG;
  uint8_t ok;
};

Sample ringBuf[RING_LEN];
size_t ringHead = 0;
size_t ringCount = 0;

QueueHandle_t rxQueue;
uint32_t curSwingId = 0;
bool swingActive = false;
int64_t trigTs = 0;
int64_t lastTrigTs = -10000000LL;

// High-pass filter state
float lpX = 0, lpY = 0, lpZ = 0;
bool hpInit = false;

uint8_t bcastMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

bool adxlWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(ADXL_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool adxlRead(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(ADXL_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)ADXL_ADDR, (uint8_t)1) != 1)
    return false;
  val = Wire.read();
  return true;
}

bool adxlReadXYZ(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(ADXL_ADDR);
  Wire.write(0x32); // DATAX0
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((uint8_t)ADXL_ADDR, (uint8_t)6) != 6)
    return false;

  uint8_t x0 = Wire.read();
  uint8_t x1 = Wire.read();
  uint8_t y0 = Wire.read();
  uint8_t y1 = Wire.read();
  uint8_t z0 = Wire.read();
  uint8_t z1 = Wire.read();

  x = (int16_t)((x1 << 8) | x0);
  y = (int16_t)((y1 << 8) | y0);
  z = (int16_t)((z1 << 8) | z0);
  return true;
}

bool initADXL() {
  uint8_t devId = 0;
  if (!adxlRead(0x00, devId) || devId != 0xE5)
    return false;

  if (!adxlWrite(0x2D, 0x00))
    return false; // standby
  if (!adxlWrite(0x2C, 0x0D))
    return false; // 800Hz ODR
  if (!adxlWrite(0x2D, 0x08))
    return false; // measure mode
  return true;
}

void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(RadioMsg))
    return;
  RadioMsg msg;
  memcpy(&msg, data, sizeof(msg));
  if (msg.magic != PROTO_MAGIC)
    return;
  xQueueSend(rxQueue, &msg, 0);
}

bool sendRadio(const RadioMsg &msg) {
  return esp_now_send(bcastMac, (const uint8_t *)&msg, sizeof(msg)) == ESP_OK;
}

void initRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(ESPNOW_CH, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed!");
    while (1)
      delay(1000);
  }
  esp_now_register_recv_cb(onEspNowRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, bcastMac, 6);
  peer.channel = ESPNOW_CH;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;

  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("Failed to add bcast peer!");
    while (1)
      delay(1000);
  }

  Serial.print("Racket MAC: ");
  Serial.println(WiFi.macAddress());
}

void processSync() {
  RadioMsg req;
  while (xQueueReceive(rxQueue, &req, 0) == pdTRUE) {
    if (req.type != MSG_SYNC_REQ)
      continue;

    RadioMsg resp = {};
    resp.magic = PROTO_MAGIC;
    resp.type = MSG_SYNC_RESP;
    resp.seq = req.seq;
    resp.t1 = req.t1;
    resp.t2 = esp_timer_get_time();
    resp.t3 = esp_timer_get_time();
    sendRadio(resp);
  }
}

void sendSwingTrigger() {
  RadioMsg evt = {};
  evt.magic = PROTO_MAGIC;
  evt.type = MSG_SWING_EVT;
  evt.swingId = curSwingId;
  evt.t1 = trigTs;

  // Blast 3x so we don't drop packets; receiver filters duplicates by swingId
  for (int i = 0; i < 3; i++) {
    sendRadio(evt);
    delay(3);
  }
}

void sendSwingStats(float peakG, int64_t peakOffsetUs) {
  RadioMsg res = {};
  res.magic = PROTO_MAGIC;
  res.type = MSG_SWING_RES;
  res.swingId = curSwingId;
  res.t1 = peakOffsetUs;
  res.peakG = peakG;

  for (int i = 0; i < 3; i++) {
    sendRadio(res);
    delay(3);
  }
}

void listFiles() {
  Serial.println("<<<LIST_BEGIN,racket>>>");
  File root = LittleFS.open("/");
  File f = root.openNextFile();
  while (f) {
    Serial.printf("%s,%u\n", f.name(), (unsigned)f.size());
    f = root.openNextFile();
  }
  Serial.println("<<<LIST_END>>>");
}

void dumpSwing(uint32_t id) {
  char path[48];
  snprintf(path, sizeof(path), "/racket_%06lu.csv", (unsigned long)id);
  File f = LittleFS.open(path, "r");
  if (!f) {
    Serial.printf("ERROR file not found: %s\n", path);
    return;
  }

  Serial.printf("<<<CSV_BEGIN,racket,%lu>>>\n", (unsigned long)id);
  uint8_t buf[256];
  while (f.available()) {
    size_t n = f.read(buf, sizeof(buf));
    Serial.write(buf, n);
    yield();
  }
  Serial.println();
  f.close();
  Serial.printf("<<<CSV_END,racket,%lu>>>\n", (unsigned long)id);
}

void checkSerial() {
  static String line;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r')
      continue;
    if (c != '\n') {
      if (line.length() < 80)
        line += c;
      continue;
    }

    line.trim();
    if (line.equalsIgnoreCase("HELP")) {
      Serial.println("COMMANDS: HELP | INFO | LIST | DUMP <swing_number>");
    } else if (line.equalsIgnoreCase("INFO")) {
      size_t used = LittleFS.usedBytes();
      size_t total = LittleFS.totalBytes();
      Serial.printf("STORAGE used=%u total=%u free=%u bytes\n", (unsigned)used,
                    (unsigned)total, (unsigned)(total - used));
    } else if (line.equalsIgnoreCase("LIST")) {
      listFiles();
    } else if (line.startsWith("DUMP ") || line.startsWith("dump ")) {
      dumpSwing((uint32_t)line.substring(5).toInt());
    } else if (line.length() > 0) {
      Serial.println("ERROR unknown command; enter HELP");
    }
    line = "";
  }
}

void pollSensor() {
  Sample &s = ringBuf[ringHead];
  s.ts = esp_timer_get_time();
  s.ok = adxlReadXYZ(s.x, s.y, s.z) ? 1 : 0;
  s.shockG = 0.0f;

  if (s.ok) {
    float gx = s.x * G_SCALE;
    float gy = s.y * G_SCALE;
    float gz = s.z * G_SCALE;

    if (!hpInit) {
      lpX = gx;
      lpY = gy;
      lpZ = gz;
      hpInit = true;
    }

    // Simple 1st-order IIR high-pass to strip gravity/swing arc
    float a = 0.05f;
    lpX += a * (gx - lpX);
    lpY += a * (gy - lpY);
    lpZ += a * (gz - lpZ);

    float hx = gx - lpX;
    float hy = gy - lpY;
    float hz = gz - lpZ;
    s.shockG = sqrtf(hx * hx + hy * hy + hz * hz);
  }

  int64_t ts = s.ts;
  float shock = s.shockG;
  bool ok = s.ok;

  ringHead = (ringHead + 1) % RING_LEN;
  if (ringCount < RING_LEN)
    ringCount++;

  if (ok && !swingActive && shock >= TRIG_THRESH_G && (ts - lastTrigTs >= COOLDOWN_US)) {
    lastTrigTs = ts;
    trigTs = ts;
    swingActive = true;
    curSwingId++;

    Serial.printf("IMPACT swing=%lu shock=%.2f g\n", (unsigned long)curSwingId, shock);
    sendSwingTrigger();
  }
}

void saveSwingCSV() {
  char path[48];
  snprintf(path, sizeof(path), "/racket_%06lu.csv", (unsigned long)curSwingId);

  File f = LittleFS.open(path, "w");
  if (!f) {
    Serial.println("ERR: failed to open CSV for write");
    return;
  }

  f.println(
      "swing,relative_time_us,x_raw,y_raw,z_raw,x_g,y_g,z_g,magnitude_g,hp_shock_g,valid");

  int64_t tStart = trigTs - PRE_TRIG_US;
  int64_t tEnd = trigTs + POST_TRIG_US;
  size_t idx = (ringHead + RING_LEN - ringCount) % RING_LEN;

  float peakG = -1.0f;
  int64_t peakOffsetUs = 0;

  for (size_t i = 0; i < ringCount; i++) {
    Sample &s = ringBuf[(idx + i) % RING_LEN];
    if (s.ts < tStart || s.ts > tEnd)
      continue;

    float gx = s.x * G_SCALE;
    float gy = s.y * G_SCALE;
    float gz = s.z * G_SCALE;
    float mag = sqrtf(gx * gx + gy * gy + gz * gz);

    if (s.ok && s.ts >= trigTs && s.shockG > peakG) {
      peakG = s.shockG;
      peakOffsetUs = s.ts - trigTs;
    }

    f.printf("%lu,%lld,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%u\n", (unsigned long)curSwingId,
             (long long)(s.ts - trigTs), s.x, s.y, s.z, gx, gy, gz, mag, s.shockG, s.ok);
  }

  f.close();
  Serial.printf("Saved %s\n", path);

  if (peakG >= 0.0f) {
    Serial.printf("PEAK swing=%lu racket shock=%.2f g at %lld us\n",
                  (unsigned long)curSwingId, peakG, (long long)peakOffsetUs);
    sendSwingStats(peakG, peakOffsetUs);
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nTENNIS RACKET PROTOTYPE v1.2");

  rxQueue = xQueueCreate(12, sizeof(RadioMsg));
  if (!rxQueue) {
    Serial.println("Queue alloc failed");
    while (1)
      delay(1000);
  }

  if (!LittleFS.begin(true)) {
    Serial.println("LittleFS mount failed");
    while (1)
      delay(1000);
  }

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(10);

  if (!initADXL()) {
    Serial.println("ADXL375 not found @ 0x53");
    while (1)
      delay(1000);
  }

  initRadio();
  Serial.println("Ready (type HELP for commands)");
}

void loop() {
  static int64_t nextTickUs = esp_timer_get_time();

  processSync();
  checkSerial();

  int64_t now = esp_timer_get_time();
  if (now >= nextTickUs) {
    nextTickUs = now + SAMPLE_PERIOD_US;
    pollSensor();
  }

  // Note: Flash write blocks sampling briefly, fine for prototype
  if (swingActive && (now >= trigTs + POST_TRIG_US)) {
    swingActive = false;
    saveSwingCSV();
  }

  yield();
}
