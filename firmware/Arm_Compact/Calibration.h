#pragma once
#include <stdint.h>
constexpr const char *ARM_CALIBRATION_ID = "ARM_STATIC_20261101_V1";
// Per-device preliminary static calibration. Raw captures remain unchanged.
constexpr float ARM_CAL_BIAS[2][3] = {
    {17.3255028499f, 7.2869592740f, -9.0270502362f},
    {4.7410361964f, 5.2345699845f, 4.0941786726f},
};
constexpr float ARM_CAL_GAIN[2][3] = {
    {0.0513288462f, 0.0508517328f, 0.0495352745f},
    {0.0506288376f, 0.0518486299f, 0.0498651291f},
};
inline float calibratedAxis(uint8_t cs, uint8_t axis, int16_t raw) {
  if (axis > 2)
    return 0;
  const unsigned sensor = cs == 19 ? 1 : 0;
  return (raw - ARM_CAL_BIAS[sensor][axis]) * ARM_CAL_GAIN[sensor][axis];
}
