#pragma once
#include <LittleFS.h>
#include <map>
#include "CompactFormat.h"
bool racketFs = false;
uint32_t racketBoot = 0;
CompactRecord racketRecords[1300];
void racketStorageBegin() {
  racketFs = LittleFS.begin(false);
  racketBoot = esp_random();
  Serial.printf("RACKET_STORAGE ready=%u pre_us=500000 post_us=1000000 role=racket\n",
                racketFs);
}
constexpr const char *swingCounterPath = "/swing.counter";
constexpr const char *swingCounterTemp = "/swing.counter.tmp";

bool storeSwingNumber(uint32_t number) {
  File file = LittleFS.open(swingCounterTemp, "w");
  if (!file)
    return false;
  const bool written = file.write(reinterpret_cast<const uint8_t *>(&number),
                                  sizeof(number)) == sizeof(number);
  file.close();
  return written && LittleFS.rename(swingCounterTemp, swingCounterPath);
}

bool loadSwingNumber(uint32_t &number) {
  if (!racketFs)
    return false;
  const bool migrated = LittleFS.exists(swingCounterPath);
  if (migrated) {
    File file = LittleFS.open(swingCounterPath, "r");
    if (!file || file.size() != sizeof(number) ||
        file.read(reinterpret_cast<uint8_t *>(&number), sizeof(number)) != sizeof(number))
      return false;
  }
  File root = LittleFS.open("/");
  if (!root)
    return false;
  // Before migration, each session numbered swings independently.
  std::map<uint32_t, uint32_t> sessionLast;
  for (File file = root.openNextFile(); file; file = root.openNextFile()) {
    unsigned long boot, sessionId, swingId;
    int end = 0;
    const char *name = file.name();
    if (*name == '/')
      ++name;
    if (sscanf(name, "RACKET_%8lx_%8lx_%lu.arm%n", &boot, &sessionId, &swingId, &end) != 3 ||
        !end || name[end])
      continue;
    if (migrated)
      number = max(number, uint32_t(swingId));
    else
      sessionLast[sessionId] = max(sessionLast[sessionId], uint32_t(swingId));
  }
  if (migrated)
    return true;
  for (const auto &entry : sessionLast) {
    if (entry.second > UINT32_MAX - number)
      return false;
    number += entry.second;
  }
  return storeSwingNumber(number);
}

bool verifyRacketFile(const String &name) {
  File f = LittleFS.open(name, "r");
  CompactHeader h;
  if (!f || f.read((uint8_t *)&h, sizeof(h)) != sizeof(h) ||
      h.headerCrc != compactCrc(&h, offsetof(CompactHeader, headerCrc))) {
    if (f)
      f.close();
    return false;
  }
  uint32_t gyroSamples = 0;
  if (h.version == 2)
    memcpy(&gyroSamples, h.reserved, sizeof(gyroSamples));
  if (f.size() != sizeof(h) + (h.wristCount + gyroSamples) * sizeof(CompactRecord)) {
    f.close();
    return false;
  }
  uint32_t crc = 0xffffffff;
  uint8_t b[512];
  while (f.available()) {
    size_t n = f.read(b, sizeof(b));
    if (!n) {
      f.close();
      return false;
    }
    crc = compactCrcUpdate(crc, b, n);
    yield();
  }
  f.close();
  return (crc ^ 0xffffffff) == h.payloadCrc;
}
uint8_t saveRacketRecording(const SampleHistory &history, uint32_t session, uint32_t swing,
                            int64_t trigger) {
  if (!racketFs) {
    Serial.println("RACKET_SAVE_ERROR no_fs");
    return INCOMPLETE;
  }
  CompactHeader h = {};
  memcpy(h.magic, "SSARM01", 7);
  h.version = 2;
  h.headerBytes = 160;
  h.recordBytes = 11;
  h.sourceFlags = COMPACT_PHYSICAL;
  h.sessionId = session;
  h.swingId = swing;
  h.preUs = PRE_TRIGGER_US;
  h.postUs = POST_TRIGGER_US;
  h.nominalRateHz = 800;
  h.triggerArmUs = trigger;
  h.syncRttUs = UINT32_MAX;
  snprintf(h.calibrationId, sizeof(h.calibrationId), "RACKET_NOMINAL_049");
  for (unsigned s = 0; s < 2; ++s)
    for (unsigned k = 0; k < 3; ++k)
      h.gain[s][k] = .049f;
  size_t oldest = (history.head + history.CAPACITY - history.count) % history.CAPACITY;
  int64_t first = 0, last = 0;
  for (size_t i = 0; i < history.count; ++i) {
    const auto &r = history.data[(oldest + i) % history.CAPACITY];
    int64_t rel = r.time - trigger;
    if (rel < -PRE_TRIGGER_US || rel > POST_TRIGGER_US)
      continue;
    if (h.wristCount >= 1300) {
      h.qualityFlags |= INCOMPLETE;
      break;
    }
    if (!h.wristCount)
      first = rel;
    else if (r.time - last > 5000 || r.time <= last)
      h.qualityFlags |= INCOMPLETE;
    h.qualityFlags |=
        r.flags & (FIFO_FULL | CLIPPED | INCOMPLETE | CORRUPT_SAMPLE | SUSPECT_SPIKE);
    racketRecords[h.wristCount++] = {(int32_t)rel, r.x, r.y, r.z, r.flags};
    last = r.time;
  }
  if (h.wristCount < 960 || first > -PRE_TRIGGER_US + 5000 ||
      last - trigger < POST_TRIGGER_US - 5000)
    h.qualityFlags |= INCOMPLETE;
  const uint32_t gyroSamples = sliceGyroWindow(trigger);
  memcpy(h.reserved, &gyroSamples, sizeof(gyroSamples));
  const uint32_t accelCrc =
      compactCrcUpdate(0xffffffffUL, racketRecords, h.wristCount * sizeof(CompactRecord));
  h.payloadCrc = compactCrcUpdate(accelCrc, gyroWindow, gyroSamples * sizeof(CompactRecord)) ^
                 0xffffffffUL;
  h.headerCrc = compactCrc(&h, offsetof(CompactHeader, headerCrc));
  char name[80];
  snprintf(name, sizeof(name), "/RACKET_%08lx_%08lx_%06lu.arm", (unsigned long)racketBoot,
           (unsigned long)session, (unsigned long)swing);
  String tmp = String(name) + ".partial";
  bool ok = !LittleFS.exists(name) && !LittleFS.exists(tmp);
  File f;
  if (ok)
    f = LittleFS.open(tmp, "w");
  ok = ok && bool(f);
  if (ok) {
    ok = f.write((uint8_t *)&h, sizeof(h)) == sizeof(h) &&
         f.write((uint8_t *)racketRecords, h.wristCount * sizeof(CompactRecord)) ==
             h.wristCount * sizeof(CompactRecord) &&
         f.write((uint8_t *)gyroWindow, gyroSamples * sizeof(CompactRecord)) ==
             gyroSamples * sizeof(CompactRecord);
    f.flush();
    ok = ok && !f.getWriteError();
    f.close();
  }
  ok = ok && verifyRacketFile(tmp) && LittleFS.rename(tmp, name);
  if (!ok)
    LittleFS.remove(tmp);
  Serial.printf("RACKET_SAVE ok=%u file=%s samples=%u gyro=%u quality=%u\n", ok, name,
                h.wristCount, gyroSamples, h.qualityFlags);
  return h.qualityFlags | (ok ? RECORDING_SAVED : INCOMPLETE);
}
void racketStorageCommand(const String &cmd) {
  if (cmd == "INFO") {
    Serial.printf(
        "RACKET_WINDOW pre_us=500000 post_us=1000000 gyro_trigger_dps=%.0f protocol=V5 storage_ready=%u\n",
        TRIGGER_DPS, racketFs);
    if (racketFs)
      Serial.printf("STORAGE total=%u used=%u free=%u\n", (unsigned)LittleFS.totalBytes(),
                    (unsigned)LittleFS.usedBytes(),
                    (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
    Serial.println("INFO_END");
  } else if (cmd == "LIST") {
    if (racketFs) {
      File root = LittleFS.open("/");
      for (File f = root.openNextFile(); f; f = root.openNextFile())
        if (String(f.name()).endsWith(".arm"))
          Serial.printf("FILE %s %u\n", f.name(), (unsigned)f.size());
      root.close();
    }
    Serial.println("LIST_END");
  } else if (cmd.startsWith("GET ") && racketFs) {
    String name = cmd.substring(4);
    if (name.indexOf('/') >= 0 || name.indexOf("..") >= 0)
      return;
    File f = LittleFS.open("/" + name, "r");
    if (!f)
      return;
    Serial.printf("FILE_BEGIN %s %u\n", name.c_str(), (unsigned)f.size());
    uint8_t b[512];
    while (f.available()) {
      size_t n = f.read(b, sizeof(b));
      Serial.write(b, n);
      yield();
    }
    f.close();
    Serial.println("FILE_END");
  }
}
