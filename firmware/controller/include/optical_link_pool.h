#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { OL_POOL_WINDOW = 512, OL_POOL_HARMONICS = 8, OL_POOL_PHASES = 16 };

typedef struct {
    uint64_t end_us;
    float amplitude, error;
    uint32_t phase_mask;
    uint8_t wire[8];
    bool inverted, threshold_rescue, header_rescue;
} ol_pool_candidate_t;

typedef struct {
    uint64_t us;
    float value;
    uint16_t angle;
} ol_pool_sample_t;

typedef struct {
    uint64_t bucket;
    float sum, previous[4], levels[64];
    uint8_t pos, filled, history;
    bool started;
} ol_pool_phase_t;

typedef struct {
    ol_pool_sample_t ring[OL_POOL_WINDOW];
    ol_pool_phase_t phase[2][OL_POOL_PHASES];
    /* Window sums of harmonic products and of the optical input projected
     * onto DC, cos(1..8), sin(1..8). */
    float cos_sum[17], sin_sum[17], target[17], coeff[17];
    uint32_t index, ref_count, fit_index;
    uint16_t valid_samples;
    int32_t baseline;
    uint64_t ref_us, previous_clean_us[2];
    float period_us, angle_us, read_offset_us, previous_clean[2];
    ol_pool_candidate_t candidates[4];
    uint64_t candidate_end_us, candidate_due_us;
    uint64_t crc8_pending_end_us;
    uint8_t crc8_pending_sequence,crc8_last_sequence;
    bool crc8_pending_valid,crc8_confirmed;
    uint8_t candidate_count;
    bool candidate_overflow;
} ol_pool_receiver_t;
