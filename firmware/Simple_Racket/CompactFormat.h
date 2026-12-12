#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
// Little-endian on ESP32. Version 2 appends gyro records after acceleration.
// The first four reserved bytes hold the version 2 gyro record count.
struct __attribute__((packed)) CompactHeader {
  char magic[8];
  uint16_t version, headerBytes, recordBytes, sourceFlags;
  uint32_t sessionId, swingId, wristCount, elbowCount, preUs, postUs;
  int64_t triggerArmUs, syncOffsetUs;
  uint32_t syncRttUs;
  uint16_t nominalRateHz, qualityFlags;
  float bias[2][3], gain[2][3];
  char calibrationId[32];
  uint8_t reserved[8];
  uint32_t payloadCrc, headerCrc;
};
struct __attribute__((packed)) CompactRecord {
  int32_t relativeUs;
  int16_t x, y, z;
  uint8_t flags;
};
static_assert(sizeof(CompactHeader) == 160, "header layout");
static_assert(sizeof(CompactRecord) == 11, "record layout");
constexpr uint16_t COMPACT_SYNTHETIC = 1, COMPACT_PHYSICAL = 2;
inline uint32_t compactCrcUpdate(uint32_t crc, const void *data, size_t size) {
  const uint8_t *p = (const uint8_t *)data;
  while (size--) {
    crc ^= *p++;
    for (unsigned i = 0; i < 8; ++i)
      crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320UL : 0);
  }
  return crc;
}
inline uint32_t compactCrc(const void *data, size_t size) {
  return compactCrcUpdate(0xffffffffUL, data, size) ^ 0xffffffffUL;
}
