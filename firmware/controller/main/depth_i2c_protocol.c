#include "depth_i2c_protocol.h"

#include <limits.h>

uint16_t depth_i2c_u16(const uint8_t bytes[2]) {
  return (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

uint32_t depth_i2c_u24(const uint8_t bytes[3]) {
  return ((uint32_t)bytes[0] << 16) | ((uint32_t)bytes[1] << 8) | bytes[2];
}

uint8_t depth_prom_crc4(const uint16_t prom[7]) {
  uint16_t words[8] = {0};
  for (unsigned i = 0; i < 7; ++i)
    words[i] = prom[i];
  words[0] &= 0x0FFFu;
  words[7] = 0;

  uint16_t remainder = 0;
  for (unsigned i = 0; i < 16; ++i) {
    remainder ^= (i & 1u) ? (uint16_t)(words[i >> 1] & 0x00FFu)
                          : (uint16_t)(words[i >> 1] >> 8);
    for (unsigned bit = 0; bit < 8; ++bit)
      remainder = (uint16_t)((remainder & 0x8000u)
                                 ? ((remainder << 1) ^ 0x3000u)
                                 : (remainder << 1));
  }
  return (uint8_t)((remainder >> 12) & 0x0Fu);
}

bool depth_prom_check(const uint16_t prom[7]) {
  bool all_zero = true;
  bool all_ones = true;
  for (unsigned i = 0; i < 7; ++i) {
    all_zero = all_zero && prom[i] == 0;
    all_ones = all_ones && prom[i] == 0xFFFFu;
  }
  return !all_zero && !all_ones &&
         (uint8_t)(prom[0] >> 12) == depth_prom_crc4(prom);
}

depth_model_t depth_model_identify(const uint16_t prom[7]) {
  if (prom[1] < 26000u || prom[1] > 49000u)
    return DEPTH_MODEL_UNKNOWN;
  return prom[1] > 37000u ? DEPTH_MODEL_MS5837_02BA
                          : DEPTH_MODEL_MS5837_30BA;
}

const char *depth_model_name(depth_model_t model) {
  switch (model) {
  case DEPTH_MODEL_MS5837_30BA:
    return "MS5837-30BA";
  case DEPTH_MODEL_MS5837_02BA:
    return "MS5837-02BA";
  default:
    return "unknown";
  }
}

static int64_t square(int64_t value) { return value * value; }

bool depth_calculate(depth_model_t model, const uint16_t prom[7],
                     uint32_t d1, uint32_t d2, depth_i2c_result_t *out) {
  if (!out || !depth_prom_check(prom) || model == DEPTH_MODEL_UNKNOWN)
    return false;

  const int64_t dt = (int64_t)d2 - (int64_t)prom[5] * 256;
  int64_t sensitivity;
  int64_t offset;
  if (model == DEPTH_MODEL_MS5837_02BA) {
    sensitivity = (int64_t)prom[1] * 65536 + (int64_t)prom[3] * dt / 128;
    offset = (int64_t)prom[2] * 131072 + (int64_t)prom[4] * dt / 64;
  } else {
    sensitivity = (int64_t)prom[1] * 32768 + (int64_t)prom[3] * dt / 256;
    offset = (int64_t)prom[2] * 65536 + (int64_t)prom[4] * dt / 128;
  }

  int64_t temperature = 2000 + dt * (int64_t)prom[6] / 8388608LL;
  int64_t temp_adjustment = 0;
  int64_t offset_adjustment = 0;
  int64_t sensitivity_adjustment = 0;

  if (model == DEPTH_MODEL_MS5837_02BA) {
    if (temperature < 2000) {
      temp_adjustment = 11 * square(dt) / 34359738368LL;
      offset_adjustment = 31 * square(temperature - 2000) / 8;
      sensitivity_adjustment = 63 * square(temperature - 2000) / 32;
    }
  } else if (temperature < 2000) {
    temp_adjustment = 3 * square(dt) / 8589934592LL;
    offset_adjustment = 3 * square(temperature - 2000) / 2;
    sensitivity_adjustment = 5 * square(temperature - 2000) / 8;
    if (temperature < -1500) {
      offset_adjustment += 7 * square(temperature + 1500);
      sensitivity_adjustment += 4 * square(temperature + 1500);
    }
  } else {
    temp_adjustment = 2 * square(dt) / 137438953472LL;
    offset_adjustment = square(temperature - 2000) / 16;
  }

  temperature -= temp_adjustment;
  offset -= offset_adjustment;
  sensitivity -= sensitivity_adjustment;

  const int64_t pressure_unscaled =
      (int64_t)d1 * sensitivity / 2097152LL - offset;
  int64_t pressure =
      pressure_unscaled /
      (model == DEPTH_MODEL_MS5837_02BA ? 32768LL : 8192LL);
  if (model == DEPTH_MODEL_MS5837_30BA)
    pressure *= 10;

  if (temperature < INT32_MIN || temperature > INT32_MAX ||
      pressure < INT32_MIN || pressure > INT32_MAX)
    return false;
  out->temperature_centi_c = (int32_t)temperature;
  out->pressure_pa = (int32_t)pressure;
  return true;
}

