#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <stdlib.h>
#include "Calibration.h"
constexpr uint8_t VALID = 1, FIFO_FULL = 2, CLIPPED = 4, INCOMPLETE = 8, GYRO_OK = 16,
                  RECORDING_SAVED = 32, CORRUPT_SAMPLE = 64;
constexpr int64_t PRE_TRIGGER_US = 500000, POST_TRIGGER_US = 1000000,
                  WINDOW_US = POST_TRIGGER_US, PERIOD_US = 1250;
// x/y/z are independent absolute per-axis peaks in the same swing window.
struct WindowStats {
  float peak = 0, average = 0, x = 0, y = 0, z = 0;
  uint32_t samples = 0;
  uint8_t flags = 0;
};
struct RawSample {
  int64_t time;
  int16_t x, y, z;
  uint8_t flags;
};
// Sample/result bit 4 is advisory. On LIVE packets, the same bit means GYRO_OK.
constexpr uint8_t SUSPECT_SPIKE = 16;

// Advisory only. The middle sample remains in the recording and in the statistics.
inline bool suspectAxisSpike(const RawSample &before, const RawSample &middle,
                             const RawSample &after) {
  constexpr uint8_t unusable = CORRUPT_SAMPLE | CLIPPED | INCOMPLETE | FIFO_FULL;
  if ((before.flags | middle.flags | after.flags) & unusable)
    return false;
  const int64_t left = middle.time - before.time, right = after.time - middle.time;
  if (left < PERIOD_US / 2 || right < PERIOD_US / 2 || left > 2 * PERIOD_US ||
      right > 2 * PERIOD_US)
    return false;
  const int16_t a[] = {before.x, before.y, before.z};
  const int16_t b[] = {middle.x, middle.y, middle.z};
  const int16_t c[] = {after.x, after.y, after.z};
  unsigned isolatedAxes = 0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    const int32_t first = int32_t(b[axis]) - a[axis], second = int32_t(b[axis]) - c[axis];
    if (abs(int32_t(a[axis]) - c[axis]) > 64)
      return false;
    if ((first >= 500 && second >= 500) || (first <= -500 && second <= -500))
      ++isolatedAxes;
    else if (abs(first) > 96 || abs(second) > 96)
      return false;
  }
  return isolatedAxes == 1;
}
// Isolated jumps with a partly repeated SPI payload can be in range on every axis.
inline bool suspectPartialRepeat(const RawSample &before, const RawSample &middle,
                                 const RawSample &after) {
  constexpr uint8_t unusable = CORRUPT_SAMPLE | CLIPPED | INCOMPLETE | FIFO_FULL;
  if ((before.flags | middle.flags | after.flags) & unusable)
    return false;
  if (before.time >= middle.time || middle.time >= after.time ||
      after.time - before.time > 5000)
    return false;

  const int16_t a[] = {before.x, before.y, before.z};
  const int16_t b[] = {middle.x, middle.y, middle.z};
  const int16_t c[] = {after.x, after.y, after.z};
  bool largeJump = false;
  for (unsigned axis = 0; axis < 3; ++axis) {
    if (abs(int32_t(a[axis]) - c[axis]) > 64)
      return false;
    largeJump |=
        abs(int32_t(b[axis]) - a[axis]) >= 800 && abs(int32_t(b[axis]) - c[axis]) >= 800;
  }
  if (!largeJump)
    return false;

  const uint8_t bytes[] = {uint8_t(b[0]), uint8_t(uint16_t(b[0]) >> 8),
                           uint8_t(b[1]), uint8_t(uint16_t(b[1]) >> 8),
                           uint8_t(b[2]), uint8_t(uint16_t(b[2]) >> 8)};
  for (unsigned i = 0; i < 3; ++i) {
    unsigned matches = 1;
    for (unsigned j = i + 1; j < 6; ++j)
      matches += bytes[i] == bytes[j];
    if (matches >= 4)
      return true;
  }
  return false;
}
struct SampleHistory {
  uint8_t sensorCs = 18;
  static constexpr size_t CAPACITY =
      1400; // 1.75 s retention: 1.5 s capture plus scheduling margin.
  RawSample data[CAPACITY];
  size_t head = 0, count = 0;
  void add(int64_t t, int16_t x, int16_t y, int16_t z, uint8_t flags) {
    data[head] = {t, x, y, z, flags};
    head = (head + 1) % CAPACITY;
    if (count < CAPACITY)
      ++count;
    if (count >= 3) {
      RawSample &middle = data[(head + CAPACITY - 2) % CAPACITY];
      const RawSample &before = data[(head + CAPACITY - 3) % CAPACITY];
      const RawSample &after = data[(head + CAPACITY - 1) % CAPACITY];
      if (suspectAxisSpike(before, middle, after) ||
          suspectPartialRepeat(before, middle, after))
        middle.flags |= SUSPECT_SPIKE;
    }
  }
  WindowStats summarize(int64_t start) const {
    WindowStats out;
    double sum = 0;
    int64_t first = 0, last = 0;
    bool gap = false;
    const size_t oldest = (head + CAPACITY - count) % CAPACITY;
    for (size_t i = 0; i < count; ++i) {
      const RawSample &s = data[(oldest + i) % CAPACITY];
      if (s.time < start || s.time > start + WINDOW_US)
        continue;
      out.flags |= s.flags;
      if (s.flags & CORRUPT_SAMPLE) {
        out.flags |= INCOMPLETE;
        continue;
      }
      if (!out.samples)
        first = s.time;
      else if (s.time - last > 5000 || s.time <= last)
        gap = true;
      last = s.time;
      const float x = calibratedAxis(sensorCs, 0, s.x), y = calibratedAxis(sensorCs, 1, s.y),
                  z = calibratedAxis(sensorCs, 2, s.z);
      const float g = sqrtf(x * x + y * y + z * z); // Includes gravity; no high-pass filter.
      sum += g;
      out.x = fmaxf(out.x, fabsf(x));
      out.y = fmaxf(out.y, fabsf(y));
      out.z = fmaxf(out.z, fabsf(z));
      out.peak = fmaxf(out.peak, g);
      ++out.samples;
    }
    if (out.samples) {
      out.average = sum / out.samples;
    }
    if (out.samples < 640 || first - start > 5000 || start + WINDOW_US - last > 5000 || gap)
      out.flags |= INCOMPLETE;
    if (out.samples && !(out.flags & (INCOMPLETE | FIFO_FULL)))
      out.flags |= VALID;
    return out;
  }
};
