#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
  uint8_t buf[11];
  size_t len;
  uint64_t last_ms;
  uint32_t crc_errors;
  uint32_t exception_frames;
} depth_parser_t;

typedef struct {
  uint32_t pressure_pa;
  uint16_t temperature_raw;
} depth_measurement_t;

static inline uint16_t depth_crc(const uint8_t *data, size_t size) {
  uint16_t crc = 0xffff;
  while (size--) {
    crc ^= *data++;
    for (int i = 0; i < 8; ++i) {
      crc = (crc >> 1) ^ ((crc & 1) ? 0xa001 : 0);
    }
  }
  return crc;
}

static inline void depth_request(uint8_t id, uint8_t out[8]) {
  const uint8_t request[8] = {id, 3, 0, 0, 0, 3, 0, 0};
  memcpy(out, request, sizeof(request));
  uint16_t crc = depth_crc(out, 6);
  out[6] = (uint8_t)crc;
  out[7] = (uint8_t)(crc >> 8);
}

/* Sliding window re-synchronizes after noise. Count only addressed, shaped
 * frames. */
static inline bool depth_parse_byte(depth_parser_t *parser, uint8_t id,
                                    uint8_t byte, uint64_t now_ms,
                                    uint32_t gap_ms, depth_measurement_t *out) {
  if (parser->len &&
      (now_ms < parser->last_ms || now_ms - parser->last_ms > gap_ms)) {
    parser->len = 0;
  }
  parser->last_ms = now_ms;
  if (parser->len < sizeof(parser->buf)) {
    parser->buf[parser->len++] = byte;
  }
  while (parser->len) {
    if (parser->buf[0] != id ||
        (parser->len > 1 && parser->buf[1] != 3 && parser->buf[1] != 0x83) ||
        (parser->len > 2 && parser->buf[1] == 3 && parser->buf[2] != 6)) {
      memmove(parser->buf, parser->buf + 1, --parser->len);
      continue;
    }
    if (parser->len < 2)
      return false;
    size_t length = parser->buf[1] == 0x83 ? 5 : 11;
    if (parser->len < length)
      return false;
    uint16_t crc = depth_crc(parser->buf, length - 2);
    if (parser->buf[length - 2] != (uint8_t)crc ||
        parser->buf[length - 1] != (uint8_t)(crc >> 8)) {
      ++parser->crc_errors;
      memmove(parser->buf, parser->buf + 1, --parser->len);
      continue;
    }
    if (length == 5) {
      ++parser->exception_frames;
      parser->len = 0;
      return false;
    }
    out->pressure_pa = ((uint32_t)parser->buf[3] << 24) |
                       ((uint32_t)parser->buf[4] << 16) |
                       ((uint32_t)parser->buf[5] << 8) | parser->buf[6];
    out->temperature_raw = ((uint16_t)parser->buf[7] << 8) | parser->buf[8];
    parser->len = 0;
    return true;
  }
  return false;
}
