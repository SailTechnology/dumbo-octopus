#pragma once

#include <stdbool.h>
#include <stdint.h>

#define DEPTH_MS5837_I2C_ADDRESS_PRIMARY 0x76u
#define DEPTH_MS5837_I2C_ADDRESS_ALTERNATE 0x77u
#define DEPTH_MS5837_RESET 0x1Eu
#define DEPTH_MS5837_ADC_READ 0x00u
#define DEPTH_MS5837_PROM_READ 0xA0u
#define DEPTH_MS5837_CONVERT_D1_OSR4096 0x48u
#define DEPTH_MS5837_CONVERT_D1_OSR8192 0x4Au
#define DEPTH_MS5837_CONVERT_D2_OSR2048 0x56u
#define DEPTH_MS5837_CONVERT_D2_OSR8192 0x5Au

typedef enum {
  DEPTH_MODEL_UNKNOWN = 0,
  DEPTH_MODEL_MS5837_30BA,
  DEPTH_MODEL_MS5837_02BA,
} depth_model_t;

typedef struct {
  int32_t pressure_pa;
  int32_t temperature_centi_c;
} depth_i2c_result_t;

uint16_t depth_i2c_u16(const uint8_t bytes[2]);
uint32_t depth_i2c_u24(const uint8_t bytes[3]);
uint8_t depth_prom_crc4(const uint16_t prom[7]);
bool depth_prom_check(const uint16_t prom[7]);
depth_model_t depth_model_identify(const uint16_t prom[7]);
const char *depth_model_name(depth_model_t model);
bool depth_calculate(depth_model_t model, const uint16_t prom[7],
                     uint32_t d1, uint32_t d2, depth_i2c_result_t *out);

