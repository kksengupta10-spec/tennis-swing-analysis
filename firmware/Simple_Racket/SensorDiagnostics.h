#pragma once
#include <Arduino.h>
#include <esp_timer.h>

enum class SensorEvent : uint8_t {
  FifoFull,
  FifoInvalid,
  Overrun,
  BadId,
  SuspectBytes,
  HighAtRest,
  NoSamples,
  Reconfigure,
  Resumed,
  Count
};

inline bool repeatedSensorPayload(const uint8_t *bytes) {
  if (bytes[0] == 0 || bytes[0] == 255)
    return false;
  for (size_t i = 1; i < 6; ++i)
    if (bytes[i] != bytes[0])
      return false;
  return true;
}

struct SensorDiagnostics {
  static constexpr size_t capacity = 32;
  static constexpr size_t kindCount = static_cast<size_t>(SensorEvent::Count);
  static constexpr uint8_t registers[] = {0x00, 0x2C, 0x2D, 0x31, 0x38, 0x1E, 0x1F, 0x20};
  struct Event {
    int64_t timeUs, pollGapUs;
    SensorEvent kind;
    uint8_t fifo, irq, detail, bytes[6], state[sizeof(registers)];
    bool hasFifo, hasIrq, hasBytes;
  };
  Event events[capacity]{};
  uint32_t counts[kindCount]{}, samples = 0;
  size_t used = 0;
  int64_t lastPoll = 0, pollGap = 0, maxPollGap = 0, maxDrain = 0;
  uint8_t maxFifo = 0;
  bool stationary = false;
  uint16_t highRun = 0;
  uint32_t stationarySamples = 0;
  double magnitudeSum = 0;
  float maxMagnitude = 0;

  void clearForStationaryTest() {
    used = 0;
    samples = 0;
    lastPoll = pollGap = maxPollGap = maxDrain = 0;
    maxFifo = 0;
    highRun = 0;
    stationarySamples = 0;
    magnitudeSum = 0;
    maxMagnitude = 0;
    memset(counts, 0, sizeof(counts));
    stationary = true;
  }

  void poll(int64_t now) {
    pollGap = lastPoll ? now - lastPoll : 0;
    if (pollGap > maxPollGap)
      maxPollGap = pollGap;
    lastPoll = now;
  }

  template <typename Sensor>
  void record(Sensor &sensor, SensorEvent kind, uint8_t detail = 0, int fifo = -1,
              int irq = -1, const uint8_t *bytes = nullptr) {
    const auto index = static_cast<size_t>(kind);
    const uint32_t occurrence = ++counts[index];
    // Keep the first two snapshots of each type and count all later occurrences.
    if (used == capacity || occurrence > 2)
      return;
    Event &e = events[used++];
    e.timeUs = esp_timer_get_time();
    e.pollGapUs = pollGap;
    e.kind = kind;
    e.detail = detail;
    e.hasFifo = fifo >= 0;
    e.fifo = uint8_t(fifo);
    e.hasIrq = irq >= 0;
    e.irq = uint8_t(irq);
    e.hasBytes = bytes != nullptr;
    if (bytes)
      memcpy(e.bytes, bytes, sizeof(e.bytes));
    for (size_t i = 0; i < sizeof(registers); ++i)
      e.state[i] = sensor.reg(registers[i]);
  }

  template <typename Sensor>
  bool sample(Sensor &sensor, const uint8_t *bytes, int16_t x, int16_t y, int16_t z,
              uint8_t fifo, int irq) {
    ++samples;
    // An all-zero or all-FF payload can represent ordinary small signed counts.
    const bool outsideFormat =
        x < -4096 || x > 4095 || y < -4096 || y > 4095 || z < -4096 || z > 4095;
    if (outsideFormat || repeatedSensorPayload(bytes))
      record(sensor, SensorEvent::SuspectBytes, outsideFormat, fifo, irq, bytes);
    if (!stationary || outsideFormat)
      return outsideFormat;
    const float g = sqrtf(sensor.x * sensor.x + sensor.y * sensor.y + sensor.z * sensor.z);
    ++stationarySamples;
    magnitudeSum += g;
    if (g > maxMagnitude)
      maxMagnitude = g;
    if (g <= 2)
      highRun = 0;
    else if (highRun < 80 && ++highRun == 80)
      record(sensor, SensorEvent::HighAtRest, 0, fifo, irq, bytes);
    return false;
  }

  template <typename Sensor> void dump(Sensor &sensor) {
    static constexpr const char *names[] = {"full",       "invalid_fifo",  "overrun_bit",
                                            "bad_id",     "suspect_bytes", "high_at_rest",
                                            "no_samples", "reconfigure",   "resumed"};
    Serial.printf(
        "DIAG_SENSOR %s cs=%u samples=%lu max_fifo=%u max_poll_gap_us=%lld max_drain_us=%lld online=%u\n",
        sensor.name, sensor.cs, (unsigned long)samples, maxFifo, (long long)maxPollGap,
        (long long)maxDrain, sensor.online);
    if (stationary && stationarySamples)
      Serial.printf("DIAG_REST %s mean_g=%.4f max_g=%.4f\n", sensor.name,
                    magnitudeSum / stationarySamples, maxMagnitude);
    stationary = false;
    for (size_t i = 0; i < kindCount; ++i)
      Serial.printf("DIAG_COUNT %s %s %lu\n", sensor.name, names[i],
                    (unsigned long)counts[i]);
    Serial.printf("DIAG_REGS %s", sensor.name);
    for (uint8_t address : registers)
      Serial.printf(" %02X=%02X", address, sensor.reg(address));
    Serial.println();
    for (size_t i = 0; i < used; ++i) {
      const Event &e = events[i];
      Serial.printf("DIAG_EVENT %s %s time_us=%lld poll_gap_us=%lld detail=%02X", sensor.name,
                    names[static_cast<size_t>(e.kind)], (long long)e.timeUs,
                    (long long)e.pollGapUs, e.detail);
      if (e.hasFifo)
        Serial.printf(" fifo=%02X", e.fifo);
      if (e.hasIrq)
        Serial.printf(" irq=%02X", e.irq);
      if (e.hasBytes) {
        Serial.print(" bytes=");
        for (uint8_t byte : e.bytes)
          Serial.printf("%02X", byte);
      }
      for (size_t j = 0; j < sizeof(registers); ++j)
        Serial.printf(" %02X=%02X", registers[j], e.state[j]);
      Serial.println();
    }
  }
};
