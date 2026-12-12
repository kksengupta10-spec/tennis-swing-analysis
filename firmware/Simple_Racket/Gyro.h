#pragma once
#include <Wire.h>
#include "CompactFormat.h"
constexpr float TRIGGER_DPS = 500;
uint8_t icmAddress = 0;
bool icmAvailable = false, gyroValid = false, swingArmed = false;
float gyroSpeedDps = 0;
int64_t gyroLastReadUs = 0;
constexpr uint8_t GYRO_READ_ERROR = 1;
constexpr size_t GYRO_HISTORY_CAPACITY = 180;
constexpr size_t GYRO_WINDOW_CAPACITY = 151;
struct GyroSample {
  int64_t time;
  int16_t x, y, z;
  uint8_t flags;
};
GyroSample gyroHistory[GYRO_HISTORY_CAPACITY];
size_t gyroHead = 0, gyroCount = 0;
CompactRecord gyroWindow[GYRO_WINDOW_CAPACITY];

void bufferGyroSample(int64_t now, const int16_t axes[3], bool valid) {
  gyroHistory[gyroHead] = {now, axes[0], axes[1], axes[2],
                           uint8_t(valid ? 0 : GYRO_READ_ERROR)};
  gyroHead = (gyroHead + 1) % GYRO_HISTORY_CAPACITY;
  if (gyroCount < GYRO_HISTORY_CAPACITY)
    ++gyroCount;
}

size_t sliceGyroWindow(int64_t trigger) {
  size_t count = 0;
  const size_t oldest =
      (gyroHead + GYRO_HISTORY_CAPACITY - gyroCount) % GYRO_HISTORY_CAPACITY;
  for (size_t i = 0; i < gyroCount; ++i) {
    const auto &sample = gyroHistory[(oldest + i) % GYRO_HISTORY_CAPACITY];
    const int64_t relative = sample.time - trigger;
    if (relative < -PRE_TRIGGER_US || relative > POST_TRIGGER_US)
      continue;
    gyroWindow[count++] = {int32_t(relative), sample.x, sample.y, sample.z, sample.flags};
  }
  return count;
}

bool icmWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(icmAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}
bool icmRead(uint8_t reg, uint8_t *data, uint8_t size) {
  Wire.beginTransmission(icmAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(icmAddress, size) != size)
    return false;
  for (uint8_t i = 0; i < size; ++i)
    data[i] = Wire.read();
  return true;
}
bool startICM20948() {
  uint8_t id = 0;
  for (uint8_t address : {uint8_t(0x68), uint8_t(0x69)}) {
    icmAddress = address;
    if (icmWrite(0x7f, 0) && icmRead(0x00, &id, 1) && id == 0xea)
      break;
    id = 0;
  }
  if (id != 0xea || !icmWrite(0x06, 0x80))
    return false;
  delay(100);
  if (!icmWrite(0x7f, 0) || !icmWrite(0x06, 0x01) || !icmWrite(0x07, 0))
    return false;
  // Bank 2: 1125/(1+9) = 112.5 Hz gyro output, DLPF enabled, full scale ±2000 dps.
  if (!icmWrite(0x7f, 0x20) || !icmWrite(0x00, 9) || !icmWrite(0x01, 0x07) ||
      !icmWrite(0x7f, 0))
    return false;
  delay(50);
  return true;
}
