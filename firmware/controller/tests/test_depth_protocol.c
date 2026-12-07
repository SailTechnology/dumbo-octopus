#include "depth_i2c_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void) {
  const uint8_t two[] = {0x12, 0x34};
  const uint8_t three[] = {0x12, 0x34, 0x56};
  assert(depth_i2c_u16(two) == 0x1234);
  assert(depth_i2c_u24(three) == 0x123456);

  const uint16_t prom02[] = {32768, 46372, 43981, 29059,
                             27842, 31553, 28165};
  assert(depth_prom_crc4(prom02) == 8);
  assert(depth_prom_check(prom02));
  assert(depth_model_identify(prom02) == DEPTH_MODEL_MS5837_02BA);
  assert(!strcmp(depth_model_name(DEPTH_MODEL_MS5837_02BA), "MS5837-02BA"));
  depth_i2c_result_t result = {0};
  assert(depth_calculate(DEPTH_MODEL_MS5837_02BA, prom02, 6465444, 8077636,
                         &result));
  assert(result.pressure_pa == 110002 && result.temperature_centi_c == 2000);

  uint16_t prom30[] = {0, 35000, 35000, 25000, 25000, 30000, 30000};
  prom30[0] = (uint16_t)depth_prom_crc4(prom30) << 12;
  assert(depth_prom_check(prom30));
  assert(depth_model_identify(prom30) == DEPTH_MODEL_MS5837_30BA);
  assert(depth_calculate(DEPTH_MODEL_MS5837_30BA, prom30, 5000000,
                         (uint32_t)prom30[5] * 256 - 1000000, &result));
  assert(result.temperature_centi_c < 0);
  assert(result.pressure_pa > 0);

  uint16_t zero_prom[7] = {0};
  uint16_t bad_prom[7];
  memcpy(bad_prom, prom02, sizeof(bad_prom));
  bad_prom[1] = 10000;
  assert(!depth_prom_check(zero_prom));
  assert(depth_model_identify(bad_prom) == DEPTH_MODEL_UNKNOWN);
  assert(!depth_calculate(DEPTH_MODEL_UNKNOWN, prom02, 6465444, 8077636,
                          &result));
  puts("depth I2C protocol OK");
}
