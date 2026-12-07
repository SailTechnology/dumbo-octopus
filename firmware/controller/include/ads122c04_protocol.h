#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* TI SBAS751B sections 8.3.13, 8.5, 8.6. MSB first. The diagnostic build
 * disables both RDATA and RREG CRC; the hardware data counter remains enabled
 * so stale or skipped conversions are still detected. */
#define ADS122_RESET 0x06
#define ADS122_START 0x08
#define ADS122_RDATA 0x10
#define ADS122_RREG(r) ((uint8_t)(0x20 | ((r) << 2)))
#define ADS122_WREG(r) ((uint8_t)(0x40 | ((r) << 2)))
#define ADS122_REG0(ch) ((uint8_t)(0x81 | ((ch) << 4)))
/* 2000 SPS ADC setting, turbo, SINGLE SHOT, AVDD reference, temperature off.
 * This is NOT the effective per-quadrant rate. AVDD is nominally 2.8 V. */
#define ADS122_REG1 0xd4
/* SBAS751B 8.4.2.2 / Table 20: CM=1, followed by START/SYNC. */
#define ADS122_REG1_CONTINUOUS (ADS122_REG1 | 0x08)
#define ADS122_CRC_ENABLED 0
#define ADS122_REG2 (ADS122_CRC_ENABLED ? 0x60 : 0x40)
#define ADS122_REG3 0x00
#define ADS122_RDATA_BYTES (ADS122_CRC_ENABLED ? 6 : 4)
#define ADS122_RREG_BYTES (ADS122_CRC_ENABLED ? 3 : 1)
#define OPTICAL_NOMINAL_AVDD 2.8

static inline uint16_t ads122_crc16(const uint8_t *bytes, size_t length)
{
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < length; ++i) {
        crc ^= (uint16_t)bytes[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static inline bool ads122_crc_ok(const uint8_t *bytes, size_t payload)
{
    return ads122_crc16(bytes, payload) == ((uint16_t)bytes[payload] << 8 | bytes[payload + 1]);
}

static inline int32_t ads122_signed24(const uint8_t *bytes)
{
    uint32_t word = ((uint32_t)bytes[0] << 16) | ((uint32_t)bytes[1] << 8) | bytes[2];
    return (word & 0x800000) ? (int32_t)word - 0x1000000 : (int32_t)word;
}

static inline double ads122_nominal_volts(int32_t raw)
{
    return raw * (OPTICAL_NOMINAL_AVDD / 8388608.0);
}
