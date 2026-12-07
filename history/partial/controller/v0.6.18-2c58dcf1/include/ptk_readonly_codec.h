#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef enum {
    PTK_RESPONSE_ANY,
    PTK_RESPONSE_BLOCK,
    PTK_RESPONSE_AF,
    PTK_RESPONSE_WRITE_ACK,
} ptk_response_kind_t;

/* Only vendor v2.1.3 read requests. There is deliberately no raw/write path. */
static inline bool ptk_af_read_register(uint8_t reg)
{
    return reg == 0x38 || reg == 0x3d || reg == 0x3f ||
           reg == 0x50 || reg == 0x51 || reg == 0x52 || reg == 0x53 || reg == 0x54;
}

static inline size_t ptk_make_read_request(bool af, uint8_t reg, uint8_t tx[10])
{
    if (!af) {
        const uint8_t block[] = {0x81, 0, 0, 0x81};
        memcpy(tx, block, sizeof(block));
        return sizeof(block);
    }
    if (!ptk_af_read_register(reg)) return 0;
    const uint8_t request[] = {0xaf, 0xfa, 0, 10, reg, 0, 0, 0, 0, (uint8_t)(10 + reg)};
    memcpy(tx, request, sizeof(request));
    return sizeof(request);
}

/* Search responses without deleting any byte value, including legal checksum 81.
 * A 10-byte AF request echo cannot be mistaken for a 9-byte response. */
static inline size_t ptk_find_expected_response(const uint8_t *rx, size_t size,
                                               ptk_response_kind_t expected, size_t *offset)
{
    for (size_t i = 0; i < size; ++i) {
        if (expected == PTK_RESPONSE_WRITE_ACK && size-i >= 4 &&
            rx[i] == 0x80 && rx[i+1] == 0x80 && rx[i+2] == 0x80 && rx[i+3] == 0x80) {
            *offset=i; return 4;
        }
        if ((expected == PTK_RESPONSE_ANY || expected == PTK_RESPONSE_AF) && size-i >= 9 &&
            rx[i] == 0xaf && rx[i+1] == 0xfa && rx[i+2] == 0 && rx[i+3] == 9) {
            uint8_t sum = 0;
            for (size_t j = 2; j < 8; ++j) sum += rx[i+j];
            if (sum == rx[i+8]) { *offset = i; return 9; }
        }
        if ((expected == PTK_RESPONSE_ANY || expected == PTK_RESPONSE_BLOCK) && size-i >= 38 && rx[i] == 0x26) {
            uint8_t sum = 0;
            for (size_t j = 0; j < 37; ++j) sum += rx[i+j];
            if ((uint8_t)(sum-1) == rx[i+37]) { *offset = i; return 38; }
        }
    }
    *offset = 0;
    return 0;
}

static inline size_t ptk_find_read_response(const uint8_t *rx, size_t size, size_t *offset)
{
    return ptk_find_expected_response(rx, size, PTK_RESPONSE_ANY, offset);
}

static inline bool ptk_readonly_codec_selftest(void)
{
    uint8_t tx[10];
    if (ptk_make_read_request(false, 0, tx) != 4 || tx[0] != 0x81 || tx[3] != 0x81) return false;
    for (unsigned int i = 0; i < 256; ++i) {
        const bool allowed = i == 0x38 || i == 0x3d || i == 0x3f || (i >= 0x50 && i <= 0x54);
        if ((ptk_make_read_request(true, (uint8_t)i, tx) == 10) != allowed) return false;
    }
    uint8_t valid[] = {0xaf, 0xfa, 0, 9, 0, 0xa7, 0, 0xd1, 0x81};
    size_t offset;
    if (ptk_find_read_response(valid, sizeof(valid), &offset) != 9 || offset) return false;
    valid[8] ^= 1;
    if (ptk_find_read_response(valid, sizeof(valid), &offset)) return false;
    valid[8] ^= 1;
    if (ptk_make_read_request(true, 0x3d, tx) != 10) return false;
    if (ptk_find_read_response(tx, sizeof(tx), &offset)) return false;
    uint8_t stream[19]; memcpy(stream, tx, 10); memcpy(stream+10, valid, 9);
    if (ptk_find_read_response(stream, sizeof(stream), &offset) != 9 || offset != 10) return false;
    if (ptk_find_read_response(valid, sizeof(valid)-1, &offset)) return false;
    uint8_t block[38] = {0x26, 0x40};
    block[5] = 0x81;
    uint8_t sum = 0;
    for (size_t i = 0; i < 37; ++i) sum += block[i];
    block[37] = (uint8_t)(sum-1);
    if (ptk_find_read_response(block, sizeof(block), &offset) != 38) return false;
    block[37] ^= 1;
    return ptk_find_read_response(block, sizeof(block), &offset) == 0;
}
