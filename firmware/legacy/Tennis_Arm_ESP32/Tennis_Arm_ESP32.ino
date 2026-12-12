#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <LittleFS.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

constexpr int SDA_PIN = 8;
constexpr int SCL_PIN = 9;
constexpr uint8_t WRIST_ADDRESS = 0x53; // ALT/SDO to GND
constexpr uint8_t ELBOW_ADDRESS = 0x1D; // ALT/SDO to 3.3 V
constexpr uint8_t OLED_ADDRESS = 0x3C;
constexpr int OLED_WIDTH = 128;
constexpr int OLED_HEIGHT = 64;
constexpr int OLED_RESET_PIN = -1; // Most 4-pin I2C OLEDs have no reset wire.
constexpr uint8_t ESPNOW_CHANNEL = 1;
constexpr uint16_t SAMPLE_RATE_HZ = 800;
constexpr uint32_t SAMPLE_INTERVAL_US = 1000000UL / SAMPLE_RATE_HZ;
constexpr uint32_t PRE_TRIGGER_US = 500000;
constexpr uint32_t POST_TRIGGER_US = 500000;
constexpr size_t RING_SIZE = 1400;
constexpr float G_PER_COUNT = 0.049f;
constexpr uint32_t PROTOCOL_MAGIC = 0x54454E31;

enum MessageType : uint8_t {
  SYNC_REQUEST = 1,
  SYNC_REPLY = 2,
  SWING_EVENT = 3,
  SWING_RESULT = 4
};
struct __attribute__((packed)) RadioMessage {
  uint32_t magic;
  uint8_t type;
  uint32_t sequence;
  uint32_t swingId;
  int64_t t1;
  int64_t t2;
  int64_t t3;
  float peakShockG;
};

struct ArmSample {
  int64_t wristTimeUs;
  int64_t elbowTimeUs;
  int16_t wx, wy, wz;
  int16_t ex, ey, ez;
  float wristShockG;
  float elbowShockG;
  uint8_t wristValid;
  uint8_t elbowValid;
};

struct ReceivedPacket {
  RadioMessage message;
};

ArmSample ringBuffer[RING_SIZE];
size_t ringWrite = 0;
size_t ringCount = 0;
QueueHandle_t receiveQueue;
const uint8_t broadcastAddress[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, OLED_RESET_PIN);
bool displayAvailable = false;
uint32_t savedSwingCount = 0;
uint32_t displaySwingId = 0;
float displayWristPeakG = 0;
float displayElbowPeakG = 0;
float displayRacketPeakG = 0;
int64_t displayWristPeakUs = 0;
int64_t displayElbowPeakUs = 0;
int64_t displayRacketPeakUs = 0;
uint32_t racketResultSwingId = 0;

uint32_t syncSequence = 0;
int64_t syncT1 = 0;
int64_t clockOffsetUs = 0; // racket time = arm time + offset
int64_t bestRoundTripUs = INT64_MAX;
int64_t lastGoodSyncArmUs = 0;
bool clockSynced = false;

bool eventPending = false;
uint32_t pendingSwingId = 0;
uint32_t lastAcceptedSwingId = 0;
int64_t pendingImpactArmUs = 0;

float wristLowX = 0, wristLowY = 0, wristLowZ = 0;
float elbowLowX = 0, elbowLowY = 0, elbowLowZ = 0;
bool wristFilterInitialized = false;
bool elbowFilterInitialized = false;

void drawStatus(const char *status) {
  if (!displayAvailable)
    return;
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("ARM v1.2 HP PEAK g");
  display.print("Status: ");
  display.println(status);
  display.print("Saved: ");
  display.println(savedSwingCount);
  if (displaySwingId > 0) {
    display.print("Latest: #");
    display.println(displaySwingId);
    if (racketResultSwingId == displaySwingId)
      display.printf("RACKET %.2f %+.0fms\n", displayRacketPeakG,
                     displayRacketPeakUs / 1000.0f);
    else
      display.println("RACKET waiting...");
    display.printf("WRIST %.2f %+.0fms\n", displayWristPeakG, displayWristPeakUs / 1000.0f);
    display.printf("ELBOW %.2f %+.0fms\n", displayElbowPeakG, displayElbowPeakUs / 1000.0f);
  } else {
    display.println("Latest: none");
  }
  display.display();
}

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t address, uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom(address, static_cast<uint8_t>(1)) != 1)
    return false;
  value = Wire.read();
  return true;
}

bool startADXL375(uint8_t address) {
  uint8_t id = 0;
  if (!readRegister(address, 0x00, id) || id != 0xE5)
    return false;
  return writeRegister(address, 0x2D, 0x00) && writeRegister(address, 0x2C, 0x0D) &&
         writeRegister(address, 0x2D, 0x08);
}

bool readAcceleration(uint8_t address, int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(address);
  Wire.write(0x32);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom(address, static_cast<uint8_t>(6)) != 6)
    return false;
  // Consume bytes in an explicit order; operand evaluation order must not
  // determine which Wire.read() supplies the low and high bytes.
  const uint8_t xl = Wire.read(), xh = Wire.read();
  const uint8_t yl = Wire.read(), yh = Wire.read();
  const uint8_t zl = Wire.read(), zh = Wire.read();
  x = static_cast<int16_t>(static_cast<uint16_t>(xl) | (static_cast<uint16_t>(xh) << 8));
  y = static_cast<int16_t>(static_cast<uint16_t>(yl) | (static_cast<uint16_t>(yh) << 8));
  z = static_cast<int16_t>(static_cast<uint16_t>(zl) | (static_cast<uint16_t>(zh) << 8));
  return true;
}

void onDataReceive(const esp_now_recv_info_t *, const uint8_t *data, int length) {
  if (length != static_cast<int>(sizeof(RadioMessage)))
    return;
  ReceivedPacket packet;
  memcpy(&packet.message, data, sizeof(packet.message));
  if (packet.message.magic != PROTOCOL_MAGIC)
    return;
  xQueueSend(receiveQueue, &packet, 0);
}

bool sendMessage(const RadioMessage &message) {
  return esp_now_send(broadcastAddress, reinterpret_cast<const uint8_t *>(&message),
                      sizeof(message)) == ESP_OK;
}

void setupRadio() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("FATAL: ESP-NOW initialization failed");
    while (true)
      delay(1000);
  }
  esp_now_register_recv_cb(onDataReceive);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastAddress, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("FATAL: could not add ESP-NOW broadcast peer");
    while (true)
      delay(1000);
  }
  Serial.print("Arm MAC: ");
  Serial.println(WiFi.macAddress());
}

void sendSyncRequest() {
  RadioMessage request = {};
  request.magic = PROTOCOL_MAGIC;
  request.type = SYNC_REQUEST;
  request.sequence = ++syncSequence;
  request.t1 = esp_timer_get_time();
  syncT1 = request.t1;
  sendMessage(request);
}

void listFiles() {
  Serial.println("<<<LIST_BEGIN,arm>>>");
  File root = LittleFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile())
    Serial.printf("%s,%u\n", f.name(), static_cast<unsigned>(f.size()));
  Serial.println("<<<LIST_END>>>");
}

void dumpSwing(uint32_t n) {
  char name[48];
  snprintf(name, sizeof(name), "/arm_%06lu.csv", (unsigned long)n);
  File f = LittleFS.open(name, "r");
  if (!f) {
    Serial.printf("ERROR file not found: %s\n", name);
    return;
  }
  Serial.printf("<<<CSV_BEGIN,arm,%lu>>>\n", (unsigned long)n);
  uint8_t b[256];
  while (f.available()) {
    size_t count = f.read(b, sizeof(b));
    Serial.write(b, count);
    yield();
  }
  Serial.println();
  f.close();
  Serial.printf("<<<CSV_END,arm,%lu>>>\n", (unsigned long)n);
}

void handleSerialCommands() {
  static String cmd;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r')
      continue;
    if (c != '\n') {
      if (cmd.length() < 80)
        cmd += c;
      continue;
    }
    cmd.trim();
    if (cmd.equalsIgnoreCase("HELP"))
      Serial.println("COMMANDS: HELP | INFO | LIST | DUMP <swing_number>");
    else if (cmd.equalsIgnoreCase("INFO"))
      Serial.printf("STORAGE used=%u total=%u free=%u bytes\n",
                    (unsigned)LittleFS.usedBytes(), (unsigned)LittleFS.totalBytes(),
                    (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
    else if (cmd.equalsIgnoreCase("LIST"))
      listFiles();
    else if (cmd.startsWith("DUMP ") || cmd.startsWith("dump "))
      dumpSwing((uint32_t)cmd.substring(5).toInt());
    else if (cmd.length())
      Serial.println("ERROR unknown command; enter HELP");
    cmd = "";
  }
}

void processRadio() {
  ReceivedPacket packet;
  while (xQueueReceive(receiveQueue, &packet, 0) == pdTRUE) {
    const RadioMessage &m = packet.message;
    if (m.type == SYNC_REPLY && m.sequence == syncSequence && m.t1 == syncT1) {
      const int64_t t4 = esp_timer_get_time();
      const int64_t rtt = (t4 - m.t1) - (m.t3 - m.t2);
      const int64_t offset = ((m.t2 - m.t1) + (m.t3 - t4)) / 2;
      // Refresh the best-delay baseline periodically so slow clock drift is tracked.
      if (!clockSynced || rtt < bestRoundTripUs || t4 - lastGoodSyncArmUs > 10000000LL) {
        const bool firstSuccessfulSync = !clockSynced;
        clockOffsetUs = offset;
        bestRoundTripUs = rtt;
        lastGoodSyncArmUs = t4;
        clockSynced = true;
        Serial.printf("SYNC offset=%lld us rtt=%lld us\n", static_cast<long long>(offset),
                      static_cast<long long>(rtt));
        if (firstSuccessfulSync)
          drawStatus("READY");
      }
    } else if (m.type == SWING_EVENT) {
      if (!clockSynced || esp_timer_get_time() - lastGoodSyncArmUs > 15000000LL) {
        Serial.printf("REJECT swing=%lu: clock not synchronized\n",
                      static_cast<unsigned long>(m.swingId));
        continue;
      }
      if (m.swingId == lastAcceptedSwingId || m.swingId == pendingSwingId)
        continue;
      if (eventPending) {
        Serial.printf("REJECT swing=%lu: previous swing still pending\n",
                      static_cast<unsigned long>(m.swingId));
        continue;
      }
      pendingSwingId = m.swingId;
      lastAcceptedSwingId = m.swingId;
      pendingImpactArmUs = m.t1 - clockOffsetUs;
      eventPending = true;
      // Do not transfer a full OLED frame while recording the impact.
      // The last completed event remains visible until saveSwing finishes.
      Serial.printf("EVENT swing=%lu localImpact=%lld\n",
                    static_cast<unsigned long>(pendingSwingId),
                    static_cast<long long>(pendingImpactArmUs));
    } else if (m.type == SWING_RESULT) {
      racketResultSwingId = m.swingId;
      displayRacketPeakG = m.peakShockG;
      displayRacketPeakUs = m.t1;
      Serial.printf("RACKET PEAK swing=%lu shock=%.2f g at %lld us\n",
                    (unsigned long)m.swingId, m.peakShockG, (long long)m.t1);
      if (displaySwingId == m.swingId)
        drawStatus("READY");
    }
  }
}

void sampleSensors() {
  ArmSample &s = ringBuffer[ringWrite];
  s.wristTimeUs = esp_timer_get_time();
  s.wristValid = readAcceleration(WRIST_ADDRESS, s.wx, s.wy, s.wz) ? 1 : 0;
  s.elbowTimeUs = esp_timer_get_time();
  s.elbowValid = readAcceleration(ELBOW_ADDRESS, s.ex, s.ey, s.ez) ? 1 : 0;
  s.wristShockG = 0;
  s.elbowShockG = 0;

  // Use the same simple high-pass shock calculation as the racket sketch.
  // Matching formulas alone do not validate calibration, timing or coupling.
  constexpr float alpha = 0.05f;
  if (s.wristValid) {
    const float x = s.wx * G_PER_COUNT;
    const float y = s.wy * G_PER_COUNT;
    const float z = s.wz * G_PER_COUNT;
    if (!wristFilterInitialized) {
      wristLowX = x;
      wristLowY = y;
      wristLowZ = z;
      wristFilterInitialized = true;
    }
    wristLowX += alpha * (x - wristLowX);
    wristLowY += alpha * (y - wristLowY);
    wristLowZ += alpha * (z - wristLowZ);
    const float hx = x - wristLowX;
    const float hy = y - wristLowY;
    const float hz = z - wristLowZ;
    s.wristShockG = sqrtf(hx * hx + hy * hy + hz * hz);
  }

  if (s.elbowValid) {
    const float x = s.ex * G_PER_COUNT;
    const float y = s.ey * G_PER_COUNT;
    const float z = s.ez * G_PER_COUNT;
    if (!elbowFilterInitialized) {
      elbowLowX = x;
      elbowLowY = y;
      elbowLowZ = z;
      elbowFilterInitialized = true;
    }
    elbowLowX += alpha * (x - elbowLowX);
    elbowLowY += alpha * (y - elbowLowY);
    elbowLowZ += alpha * (z - elbowLowZ);
    const float hx = x - elbowLowX;
    const float hy = y - elbowLowY;
    const float hz = z - elbowLowZ;
    s.elbowShockG = sqrtf(hx * hx + hy * hy + hz * hz);
  }

  ringWrite = (ringWrite + 1) % RING_SIZE;
  if (ringCount < RING_SIZE)
    ++ringCount;
}

void saveSwing() {
  const uint32_t savedSwing = pendingSwingId;
  const int64_t impact = pendingImpactArmUs;
  char filename[48];
  snprintf(filename, sizeof(filename), "/arm_%06lu.csv",
           static_cast<unsigned long>(savedSwing));
  File file = LittleFS.open(filename, "w");
  if (!file) {
    Serial.println("ERROR: could not create arm file");
    return;
  }
  file.println(
      "swing,wrist_relative_us,elbow_relative_us,wrist_x_raw,wrist_y_raw,wrist_z_raw,wrist_x_g,wrist_y_g,wrist_z_g,wrist_mag_g,wrist_shock_g,wrist_valid,elbow_x_raw,elbow_y_raw,elbow_z_raw,elbow_x_g,elbow_y_g,elbow_z_g,elbow_mag_g,elbow_shock_g,elbow_valid,sync_offset_us,sync_rtt_us");
  const int64_t start = impact - PRE_TRIGGER_US;
  const int64_t end = impact + POST_TRIGGER_US;
  const size_t oldest = (ringWrite + RING_SIZE - ringCount) % RING_SIZE;
  float peakWristShockG = -1.0f;
  float peakElbowShockG = -1.0f;
  // Display post-trigger peaks only; keep the entire raw pre/post window.
  int64_t peakWristRelativeUs = 0;
  int64_t peakElbowRelativeUs = 0;
  for (size_t i = 0; i < ringCount; ++i) {
    const ArmSample &s = ringBuffer[(oldest + i) % RING_SIZE];
    if (s.wristTimeUs < start || s.wristTimeUs > end)
      continue;
    const float wx = s.wx * G_PER_COUNT, wy = s.wy * G_PER_COUNT, wz = s.wz * G_PER_COUNT;
    const float ex = s.ex * G_PER_COUNT, ey = s.ey * G_PER_COUNT, ez = s.ez * G_PER_COUNT;
    const float wm = sqrtf(wx * wx + wy * wy + wz * wz);
    const float em = sqrtf(ex * ex + ey * ey + ez * ez);
    if (s.wristValid && s.wristTimeUs >= impact && s.wristShockG > peakWristShockG) {
      peakWristShockG = s.wristShockG;
      peakWristRelativeUs = s.wristTimeUs - impact;
    }
    if (s.elbowValid && s.elbowTimeUs >= impact && s.elbowTimeUs <= end &&
        s.elbowShockG > peakElbowShockG) {
      peakElbowShockG = s.elbowShockG;
      peakElbowRelativeUs = s.elbowTimeUs - impact;
    }
    file.printf(
        "%lu,%lld,%lld,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%lld,%lld\n",
        static_cast<unsigned long>(savedSwing),
        static_cast<long long>(s.wristTimeUs - impact),
        static_cast<long long>(s.elbowTimeUs - impact), s.wx, s.wy, s.wz, wx, wy, wz, wm,
        s.wristShockG, s.wristValid, s.ex, s.ey, s.ez, ex, ey, ez, em, s.elbowShockG,
        s.elbowValid, static_cast<long long>(clockOffsetUs),
        static_cast<long long>(bestRoundTripUs));
  }
  file.close();
  ++savedSwingCount;
  Serial.printf("Saved %s\n", filename);
  if (peakWristShockG >= 0 && peakElbowShockG >= 0) {
    Serial.printf(
        "PEAK swing=%lu wrist shock=%.2f g at %lld us | elbow shock=%.2f g at %lld us\n",
        static_cast<unsigned long>(savedSwing), peakWristShockG,
        static_cast<long long>(peakWristRelativeUs), peakElbowShockG,
        static_cast<long long>(peakElbowRelativeUs));
    displaySwingId = savedSwing;
    displayWristPeakG = peakWristShockG;
    displayElbowPeakG = peakElbowShockG;
    displayWristPeakUs = peakWristRelativeUs;
    displayElbowPeakUs = peakElbowRelativeUs;
    drawStatus("READY");
  } else {
    Serial.printf("PEAK swing=%lu unavailable: no valid samples in window\n",
                  static_cast<unsigned long>(savedSwing));
    displaySwingId = 0; // Do not present the previous event as the failed one.
    drawStatus("SAMPLE ERROR");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nTENNIS ARM PROTOTYPE v1.2");
  Serial.println(
      "OLED: per-axis high-pass vector PEAK, 0 to +500 ms after trigger; not calibrated vibration RMS.");
  receiveQueue = xQueueCreate(16, sizeof(ReceivedPacket));
  if (!receiveQueue) {
    Serial.println("FATAL: queue allocation failed");
    while (true)
      delay(1000);
  }
  if (!LittleFS.begin(true)) {
    Serial.println("FATAL: LittleFS failed");
    while (true)
      delay(1000);
  }
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  displayAvailable = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS);
  if (displayAvailable) {
    drawStatus("STARTING");
    Serial.println("OLED found at 0x3C");
  } else {
    Serial.println("WARNING: OLED not found at 0x3C; continuing without display");
  }
  if (!startADXL375(WRIST_ADDRESS)) {
    Serial.println("FATAL: wrist ADXL375 not found at 0x53");
    while (true)
      delay(1000);
  }
  if (!startADXL375(ELBOW_ADDRESS)) {
    Serial.println("FATAL: elbow ADXL375 not found at 0x1D");
    while (true)
      delay(1000);
  }
  setupRadio();
  Serial.println("Ready; waiting for clock synchronization");
  Serial.println("Enter HELP for data-export commands");
  drawStatus("WAITING SYNC");
}

void loop() {
  static int64_t nextSampleUs = esp_timer_get_time();
  static int64_t nextSyncUs = esp_timer_get_time();
  processRadio();
  handleSerialCommands();
  const int64_t now = esp_timer_get_time();
  if (now >= nextSampleUs) {
    nextSampleUs = now + SAMPLE_INTERVAL_US;
    sampleSensors();
  }
  if (now >= nextSyncUs) {
    nextSyncUs = now + 1000000LL;
    sendSyncRequest();
  }
  if (eventPending && now >= pendingImpactArmUs + POST_TRIGGER_US) {
    eventPending = false;
    saveSwing(); // Prototype limitation: CSV writing temporarily disrupts sampling.
  }
  yield();
}
