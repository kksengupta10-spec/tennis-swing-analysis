#pragma once
#include "CompactFormat.h"
#include <algorithm>
constexpr size_t COMPACT_BUFFER_SIZE = 2600;
CompactRecord compactBuffer[COMPACT_BUFFER_SIZE];
bool compactFsReady = false;
uint32_t compactBootId = 0;
constexpr size_t ARM_STORAGE_WARNING_BYTES =
    sizeof(CompactHeader) + COMPACT_BUFFER_SIZE * sizeof(CompactRecord) + 8 * 1024;
size_t armFreeBytes = 0;

void refreshArmFreeBytes() {
  if (!compactFsReady)
    return;
  const size_t total = LittleFS.totalBytes(), used = LittleFS.usedBytes();
  armFreeBytes = used <= total ? total - used : 0;
}

void compactBaseHeader(CompactHeader &h, uint32_t id, bool synthetic) {
  memset(&h, 0, sizeof(h));
  memcpy(h.magic, "SSARM01", 7);
  h.version = 1;
  h.headerBytes = sizeof(h);
  h.recordBytes = sizeof(CompactRecord);
  h.sourceFlags = synthetic ? COMPACT_SYNTHETIC : COMPACT_PHYSICAL;
  h.sessionId = synthetic ? 0xdeadbeef : session;
  h.swingId = id;
  h.preUs = PRE_TRIGGER_US;
  h.postUs = synthetic ? 500000 : POST_TRIGGER_US;
  h.nominalRateHz = 800;
  for (unsigned s = 0; s < 2; ++s)
    for (unsigned k = 0; k < 3; ++k) {
      h.bias[s][k] = synthetic ? 0 : ARM_CAL_BIAS[s][k];
      h.gain[s][k] = synthetic ? .049f : ARM_CAL_GAIN[s][k];
    }
  snprintf(h.calibrationId, sizeof(h.calibrationId), "%s",
           synthetic ? "SYNTHETIC_NOMINAL" : ARM_CALIBRATION_ID);
}
bool compactVerify(const String &name, CompactHeader *result = nullptr) {
  File f = LittleFS.open(name, "r");
  if (!f)
    return false;
  CompactHeader h;
  if (f.read((uint8_t *)&h, sizeof(h)) != sizeof(h) || memcmp(h.magic, "SSARM01\0", 8) ||
      h.version != 1 || h.headerBytes != 160 || h.recordBytes != 11 ||
      h.headerCrc != compactCrc(&h, offsetof(CompactHeader, headerCrc))) {
    f.close();
    return false;
  }
  uint32_t n = h.wristCount + h.elbowCount;
  if (n > COMPACT_BUFFER_SIZE || f.size() != sizeof(h) + n * sizeof(CompactRecord)) {
    f.close();
    return false;
  }
  uint32_t crc = 0xffffffff;
  uint8_t b[512];
  while (f.available()) {
    size_t nread = f.read(b, sizeof(b));
    if (!nread) {
      f.close();
      return false;
    }
    crc = compactCrcUpdate(crc, b, nread);
    yield();
  }
  f.close();
  if ((crc ^ 0xffffffff) != h.payloadCrc)
    return false;
  if (result)
    *result = h;
  return true;
}
bool compactWrite(const String &name, CompactHeader &h) {
  if (!compactFsReady || LittleFS.exists(name))
    return false;
  uint32_t n = h.wristCount + h.elbowCount;
  if (n > COMPACT_BUFFER_SIZE)
    return false;
  h.payloadCrc = compactCrc(compactBuffer, n * sizeof(CompactRecord));
  h.headerCrc = compactCrc(&h, offsetof(CompactHeader, headerCrc));
  String temp = name + ".partial";
  if (LittleFS.exists(temp))
    return false;
  File f = LittleFS.open(temp, "w");
  if (!f)
    return false;
  bool ok = f.write((uint8_t *)&h, sizeof(h)) == sizeof(h);
  const uint8_t *data = (const uint8_t *)compactBuffer;
  size_t total = n * sizeof(CompactRecord);
  for (size_t pos = 0; ok && pos < total;) {
    size_t count = std::min(size_t(1024), total - pos);
    ok = f.write(data + pos, count) == count;
    pos += count;
    yield();
  }
  f.flush();
  ok = ok && !f.getWriteError();
  f.close();
  if (!ok || !compactVerify(temp) || !LittleFS.rename(temp, name)) {
    LittleFS.remove(temp);
    return false;
  }
  return true;
}
void compactDemoName(char *name, size_t size, unsigned id) {
  snprintf(name, size, "/DEMO_SYNTH_V2_%04u.arm", id);
}
bool compactGenerate(unsigned id) {
  CompactHeader h;
  compactBaseHeader(h, id, true);
  h.wristCount = h.elbowCount = 800;
  const float frequencies[6] = {20, 30, 40, 80, 120, 180};
  float frequency = frequencies[(id - 1) % 6], amp = 2.f + (id - 1) % 4,
        tau = .06f + .02f * ((id - 1) % 3);
  for (unsigned sensor = 0; sensor < 2; ++sensor)
    for (unsigned i = 0; i < 800; ++i) {
      int32_t us = -500000 + (int32_t)i * 1250;
      float t = us * 1e-6f, env = t >= 0 ? expf(-t / tau) : 0, phase = 2 * PI * frequency * t,
            m = sensor ? .55f : 1.f;
      compactBuffer[sensor * 800 + i] = {
          us, (int16_t)lroundf(amp * env * sinf(phase) * m / .049f),
          (int16_t)lroundf(amp * .25f * env * sinf(phase + PI / 4) * m / .049f),
          (int16_t)lroundf(1 / .049f), 0};
    }
  char name[48];
  compactDemoName(name, sizeof(name), id);
  return compactWrite(name, h);
}
bool compactPackLegacyDemo(unsigned id) {
  if (!compactFsReady)
    return false;
  char source[48], target[48];
  snprintf(source, sizeof(source), "/DEMO_SYNTH_V1_%04u.csv", id);
  compactDemoName(target, sizeof(target), id);
  if (LittleFS.exists(target))
    return compactVerify(target);
  File f = LittleFS.open(source, "r");
  if (!f)
    return false;
  String header = f.readStringUntil('\n');
  if (!header.startsWith("swing,wrist_relative_us,elbow_relative_us,")) {
    f.close();
    return false;
  }
  unsigned rows = 0;
  bool ok = true;
  while (f.available() && ok) {
    String row = f.readStringUntil('\n');
    row.trim();
    if (!row.length())
      continue;
    if (rows >= 800) {
      ok = false;
      break;
    }
    char text[512];
    row.toCharArray(text, sizeof(text));
    char *save = nullptr, *token = strtok_r(text, ",", &save);
    long long values[24];
    unsigned count = 0;
    while (token && count < 24) {
      values[count++] = strtoll(token, nullptr, 10);
      token = strtok_r(nullptr, ",", &save);
    }
    if (count != 24 || token || values[0] != (long long)id || values[23] != 3735928559LL) {
      ok = false;
      break;
    }
    compactBuffer[rows] = {(int32_t)values[1], (int16_t)values[3], (int16_t)values[4],
                           (int16_t)values[5], (uint8_t)(values[11] ? 0 : 128)};
    compactBuffer[800 + rows] = {(int32_t)values[2], (int16_t)values[12], (int16_t)values[13],
                                 (int16_t)values[14], (uint8_t)(values[20] ? 0 : 128)};
    ++rows;
  }
  f.close();
  if (!ok || rows != 800)
    return false;
  CompactHeader h;
  compactBaseHeader(h, id, true);
  h.wristCount = h.elbowCount = 800;
  return compactWrite(target, h);
}
void compactSavePhysical() {
  CompactHeader h;
  compactBaseHeader(h, swing, false);
  if (compactManualCapture)
    h.sourceFlags |= 4;
  h.nominalRateHz = (uint16_t)(1000000 / wrist.periodUs);
  if (wrist.periodUs != elbow.periodUs)
    h.qualityFlags |= 0x200;
  h.triggerArmUs = startUs;
  h.syncOffsetUs = clockOffset;
  if (!synced)
    h.qualityFlags |= 0x100;
  h.syncRttUs = bestRTT >= 0 && bestRTT <= UINT32_MAX ? (uint32_t)bestRTT : UINT32_MAX;
  size_t pos = 0;
  for (unsigned sensor = 0; sensor < 2; ++sensor) {
    const SampleHistory &history = sensor ? elbow.history : wrist.history;
    size_t oldest = (history.head + history.CAPACITY - history.count) % history.CAPACITY;
    uint8_t channelFlags = 0;
    unsigned count = 0;
    int64_t first = 0, last = 0;
    for (size_t i = 0; i < history.count; ++i) {
      const RawSample &s = history.data[(oldest + i) % history.CAPACITY];
      int64_t rel = s.time - startUs;
      if (rel < -PRE_TRIGGER_US || rel > POST_TRIGGER_US)
        continue;
      if (pos >= COMPACT_BUFFER_SIZE) {
        channelFlags |= INCOMPLETE;
        break;
      }
      if (!count)
        first = rel;
      else if (s.time - last > 5000 || s.time <= last)
        channelFlags |= INCOMPLETE;
      channelFlags |=
          s.flags & (FIFO_FULL | CLIPPED | INCOMPLETE | CORRUPT_SAMPLE | SUSPECT_SPIKE);
      compactBuffer[pos++] = {(int32_t)rel, s.x, s.y, s.z, s.flags};
      last = s.time;
      ++count;
    }
    if (count < (unsigned)(h.nominalRateHz * 1.5f * .8f) || first > -PRE_TRIGGER_US + 5000 ||
        !count || last - startUs < POST_TRIGGER_US - 5000)
      channelFlags |= INCOMPLETE;
    h.qualityFlags |= channelFlags;
    if (sensor) {
      h.elbowCount = count;
      elbowRecordingFlags = channelFlags;
    } else {
      h.wristCount = count;
      wristRecordingFlags = channelFlags;
    }
  }
  char name[80];
  snprintf(name, sizeof(name), "/ARM_%08lx_%08lx_%06lu.arm", (unsigned long)compactBootId,
           (unsigned long)session, (unsigned long)swing);
  const size_t freeBefore = armFreeBytes;
  const size_t expectedBytes = sizeof(h) + pos * sizeof(CompactRecord);
  bool ok = compactWrite(name, h);
  compactStorageFailed = !ok;
  refreshArmFreeBytes();
  Serial.printf("ARM_SPACE before=%u expected=%u committed=%u free=%u warn_below=%u\n",
                (unsigned)freeBefore, (unsigned)expectedBytes,
                (unsigned)(ok ? expectedBytes : 0), (unsigned)armFreeBytes,
                (unsigned)ARM_STORAGE_WARNING_BYTES);
  Serial.printf("COMPACT_REAL_SAVE ok=%u file=%s wrist=%u elbow=%u quality=%u\n", ok, name,
                h.wristCount, h.elbowCount, h.qualityFlags);
}
bool compactCommand(const String &cmd) {
  if ((capturing || diagnosticActive) &&
      (cmd.startsWith("PACK_") || cmd.startsWith("DROP_") || cmd == "FILL_COMPACT")) {
    Serial.println("COMPACT_BUSY");
    return true;
  }
  if (cmd == "COMPACT_INFO") {
    Serial.printf("COMPACT_FORMAT version=1 header_bytes=160 record_bytes=11 calibrated=%s\n",
                  ARM_CALIBRATION_ID);
    Serial.printf("STORAGE total=%u used=%u free=%u\n", (unsigned)LittleFS.totalBytes(),
                  (unsigned)LittleFS.usedBytes(),
                  (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
    Serial.println("COMPACT_INFO_END");
    return true;
  }
  if (cmd.startsWith("PACK_DEMO ")) {
    unsigned id = cmd.substring(10).toInt();
    bool ok = id >= 1 && id <= 1000 && compactPackLegacyDemo(id);
    Serial.printf("PACK_END id=%u ok=%u\n", id, ok);
    return true;
  }
  if (cmd.startsWith("DROP_LEGACY ")) {
    unsigned id = cmd.substring(12).toInt();
    char old[48], packed[48];
    snprintf(old, sizeof(old), "/DEMO_SYNTH_V1_%04u.csv", id);
    compactDemoName(packed, sizeof(packed), id);
    // Host must first verify the lossless converted payload against its backup.
    bool ok = id >= 1 && id <= 1000 && compactVerify(packed) &&
              (!LittleFS.exists(old) || LittleFS.remove(old));
    Serial.printf("DROP_END id=%u ok=%u\n", id, ok);
    return true;
  }
  if (cmd == "FILL_COMPACT") {
    unsigned count = 0, failed = 0;
    for (unsigned id = 1; id <= 1000; ++id) {
      char name[48];
      compactDemoName(name, sizeof(name), id);
      if (LittleFS.exists(name)) {
        if (!compactVerify(name)) {
          Serial.println("COMPACT_FILL_ERROR existing corrupt file");
          return true;
        }
        ++count;
        continue;
      }
      if (!compactGenerate(id)) {
        failed = id;
        break;
      }
      ++count;
      Serial.printf("COMPACT_SAVED id=%u bytes=17760\n", id);
      yield();
    }
    Serial.printf("COMPACT_FILL_END completed=%u failed_id=%u used=%u total=%u free=%u\n",
                  count, failed, (unsigned)LittleFS.usedBytes(),
                  (unsigned)LittleFS.totalBytes(),
                  (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
    return true;
  }
  if (cmd.startsWith("DROP_TEMP_DEMO ")) {
    unsigned id = cmd.substring(15).toInt();
    char name[48];
    compactDemoName(name, sizeof(name), id);
    bool ok = id >= 16 && id <= 1000 && (!LittleFS.exists(name) || LittleFS.remove(name));
    Serial.printf("TEMP_DROP_END id=%u ok=%u\n", id, ok);
    return true;
  }
  if (cmd == "SAVE_MANUAL") {
    if (diagnosticActive || capturing || wrist.history.count < 700 ||
        elbow.history.count < 700) {
      Serial.println("MANUAL_ERROR busy_or_warmup");
      return true;
    }
    compactManualCapture = true;
    startUs = esp_timer_get_time();
    ++swing;
    capturing = true;
    haveRacketResult = false;
    Serial.println("MANUAL_STARTED");
    return true;
  }
  return false;
}
