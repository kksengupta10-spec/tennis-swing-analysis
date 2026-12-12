#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <freertos/queue.h>
#include "SwingStats.h"
#include "SensorDiagnostics.h"
constexpr uint32_t PACKET_MAGIC =
    0x534C5335; // V5: 1.5-second capture; swing results carry absolute XYZ peaks; update both boards.
constexpr uint32_t SHADOW_RESULT = 0x53484457;
constexpr int64_t SHADOW_RESULT_WAIT_US = 150000;
enum PacketType : uint8_t {
  SYNC_REQUEST = 1,
  SYNC_REPLY,
  SWING_EVENT,
  SWING_RESULT,
  LIVE,
  RESET_REQUEST
};
struct __attribute__((packed)) LabPacket {
  uint32_t magic = PACKET_MAGIC;
  uint8_t type = 0;
  uint32_t session = 0, swing = 0, sequence = 0;
  int64_t t1 = 0, t2 = 0, t3 = 0;
  float x = 0, y = 0, z = 0, peak = 0, average = 0, gyro = 0;
  uint32_t samples = 0;
  uint8_t flags = 0;
};
struct ReceivedPacket {
  LabPacket p;
  int64_t arrived;
};
QueueHandle_t radioQueue;
const uint8_t broadcastMAC[6] = {255, 255, 255, 255, 255, 255};
const SPISettings sensorSPI(1000000, MSBFIRST, SPI_MODE3);
// These flags are carried in LIVE packets only, never sample or swing-result flags.
constexpr uint8_t LIVE_BAD_ID = 0x02, LIVE_BAD_FIFO = 0x04;
struct SimpleSensor {
  uint8_t cs;
  const char *name;
  bool online = false;
  uint8_t liveFault = 0;
  bool markGap = false;
  int64_t retryAt = 0, waitingSince = 0;
  float x = 0, y = 0, z = 0;
  int64_t lastTime = 0, lastGoodTime = 0;
  SampleHistory history;
  SensorDiagnostics diagnostics;
  SimpleSensor(uint8_t pin, const char *label) : cs(pin), name(label) {}
  uint8_t reg(uint8_t address) {
    SPI.beginTransaction(sensorSPI);
    digitalWrite(cs, LOW);
    SPI.transfer(0x80 | address);
    uint8_t value = SPI.transfer(0);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();
    return value;
  }
  void writeReg(uint8_t address, uint8_t value) {
    SPI.beginTransaction(sensorSPI);
    digitalWrite(cs, LOW);
    SPI.transfer(address);
    SPI.transfer(value);
    digitalWrite(cs, HIGH);
    SPI.endTransaction();
  }
  void markOffline(uint8_t fault, uint8_t value) {
    online = false;
    retryAt = esp_timer_get_time() + 5000;
    liveFault = fault;
    Serial.printf("%s OFFLINE %s=0x%02X\n", name, fault == LIVE_BAD_ID ? "ID" : "FIFO",
                  value);
  }
  void checkIdentity() {
    if (!online)
      return;
    const uint8_t id = reg(0);
    if (id != 0xE5) {
      diagnostics.record(*this, SensorEvent::BadId, id);
      markOffline(LIVE_BAD_ID, id);
    }
  }
  bool begin() {
    const uint8_t id = reg(0);
    online = id == 0xE5;
    liveFault = online ? 0 : LIVE_BAD_ID;
    Serial.printf("%s CS%u ID=0x%02X (expected E5)\n", name, cs, id);
    if (!online) {
      diagnostics.record(*this, SensorEvent::BadId, id);
      return false;
    }
    configure();
    return true;
  }
  void configure() {
    waitingSince = esp_timer_get_time();
    writeReg(0x2D, 0);
    writeReg(0x31, 0x0B);
    writeReg(0x2C, 0x0D);
    writeReg(0x2E, 0);
    writeReg(0x38, 0);
    writeReg(0x38, 0x90);
    writeReg(0x2D, 8);
  }
  bool configured() {
    return reg(0x2D) == 8 && reg(0x31) == 0x0B && reg(0x2C) == 0x0D && reg(0x38) == 0x90;
  }
  void recover(int64_t now) {
    if (now < retryAt)
      return;
    retryAt = now + 20000;
    if (reg(0) != 0xE5) {
      liveFault = LIVE_BAD_ID;
      return;
    }
    // Preserve queued samples after a transient bus error. Reset only if needed.
    if (!configured() || (reg(0x39) & 0x3F) > 32 || liveFault == 0) {
      diagnostics.record(*this, SensorEvent::Reconfigure);
      markGap = lastTime != 0;
      configure();
    }
    if (!configured() || (reg(0x39) & 0x3F) > 32) {
      liveFault = LIVE_BAD_FIFO;
      return;
    }
    online = true;
    waitingSince = now;
    diagnostics.record(*this, SensorEvent::Resumed);
  }
  void drain() {
    const int64_t now = esp_timer_get_time();
    if (!online) {
      recover(now);
      if (!online)
        return;
    }
    diagnostics.poll(now);
    const uint8_t status = reg(0x39);
    const uint8_t n = status & 0x3F;
    // Observe the interrupt source before popping unread samples.
    const int irq = n ? reg(0x30) : -1;
    if (n > 32) {
      diagnostics.record(*this, SensorEvent::FifoInvalid, n, status, irq);
      markOffline(LIVE_BAD_FIFO, n);
      return;
    }
    if (n > diagnostics.maxFifo)
      diagnostics.maxFifo = n;
    if (n == 32)
      diagnostics.record(*this, SensorEvent::FifoFull, 0, status, irq);
    if (irq >= 0 && (irq & 1))
      diagnostics.record(*this, SensorEvent::Overrun, 0, status, irq);
    if (!n && now - max(lastTime, waitingSince) > 100000) {
      diagnostics.record(*this, SensorEvent::NoSamples, 0, status, irq);
      online = false;
      liveFault = 0;
      retryAt = now;
      return;
    }
    // FIFO has no timestamps. Reconstruct from host time and nominal 800 Hz.
    int64_t t = esp_timer_get_time() - (int64_t(n) - 1) * PERIOD_US;
    for (uint8_t i = 0; i < n; ++i, t += PERIOD_US) {
      uint8_t b[6];
      SPI.beginTransaction(sensorSPI);
      digitalWrite(cs, LOW);
      SPI.transfer(0xF2);
      for (uint8_t &v : b)
        v = SPI.transfer(0);
      digitalWrite(cs, HIGH);
      SPI.endTransaction();
      delayMicroseconds(5);
      bool allFF = true;
      for (uint8_t v : b)
        allFF = allFF && v == 255;
      if (allFF) {
        const uint8_t id = reg(0);
        if (id != 0xE5) {
          diagnostics.record(*this, SensorEvent::BadId, id, status, irq, b);
          markOffline(LIVE_BAD_ID, id);
          return;
        }
      }
      int16_t rx = int16_t(uint16_t(b[0]) | uint16_t(b[1]) << 8);
      int16_t ry = int16_t(uint16_t(b[2]) | uint16_t(b[3]) << 8);
      int16_t rz = int16_t(uint16_t(b[4]) | uint16_t(b[5]) << 8);
      const float previousX = x, previousY = y, previousZ = z;
      x = rx * .049f;
      y = ry * .049f;
      z = rz * .049f;
      const bool corrupt = diagnostics.sample(*this, b, rx, ry, rz, status, irq);
      const uint8_t flags =
          (markGap ? INCOMPLETE : 0) |
          (corrupt ? (CORRUPT_SAMPLE | INCOMPLETE)
                   : (repeatedSensorPayload(b) ? SUSPECT_SPIKE : 0)) |
          (n == 32 ? FIFO_FULL : 0) |
          ((!corrupt && (fabsf(x) >= 195 || fabsf(y) >= 195 || fabsf(z) >= 195)) ? CLIPPED
                                                                                 : 0);
      if (corrupt) {
        x = previousX;
        y = previousY;
        z = previousZ;
      }
      int64_t sampleTime = t > lastTime ? t : lastTime + 1;
      if (!corrupt)
        lastGoodTime = sampleTime;
      markGap = false;
      if (!corrupt) {
        liveFault = 0;
        waitingSince = 0;
      }
      history.add(sampleTime, rx, ry, rz, flags);
      lastTime = sampleTime;
    }
    const int64_t elapsed = esp_timer_get_time() - now;
    if (elapsed > diagnostics.maxDrain)
      diagnostics.maxDrain = elapsed;
  }
  bool fresh(int64_t now) const {
    return online && !waitingSince && lastGoodTime && now - lastGoodTime < 100000;
  }
};
void prepareCS(uint8_t pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, HIGH);
}
void receivePacket(const esp_now_recv_info_t *, const uint8_t *data, int size) {
  if (size != sizeof(LabPacket))
    return;
  ReceivedPacket r;
  r.arrived = esp_timer_get_time();
  memcpy(&r.p, data, sizeof(r.p));
  if (r.p.magic == PACKET_MAGIC)
    xQueueSend(radioQueue, &r, 0);
}
bool beginRadio() {
  radioQueue = xQueueCreate(16, sizeof(ReceivedPacket));
  if (!radioQueue)
    return false;
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  // ESP-NOW only: no hotspot, website, credentials or Wi-Fi connection.
  if (esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE) != ESP_OK || esp_now_init() != ESP_OK)
    return false;
  esp_now_register_recv_cb(receivePacket);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastMAC, 6);
  peer.channel = 1;
  peer.ifidx = WIFI_IF_STA;
  return esp_now_add_peer(&peer) == ESP_OK;
}
void sendPacket(const LabPacket &p) {
  esp_now_send(broadcastMAC, reinterpret_cast<const uint8_t *>(&p), sizeof(p));
}
void putStats(LabPacket &p, const WindowStats &s) {
  p.x = s.x;
  p.y = s.y;
  p.z = s.z; // Same-window independent absolute axis peaks.
  p.peak = s.peak;
  p.average = s.average;
  p.samples = s.samples;
  p.flags = s.flags;
}
