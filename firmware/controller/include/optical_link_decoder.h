#pragma once
#include "optical_link_wire.h"
#include "optical_link_pool.h"

typedef struct {
    ol_packet_t packet;
    uint64_t start_us, end_us;
    float amplitude_counts, header_error;
    bool inverted;
    uint8_t wire[OL_FRAME_BYTES]; /* canonical, de-inverted frame */
} ol_decoded_t;

typedef struct {
    int64_t bucket;
    uint64_t start_us;
    double sum;
    uint32_t count;
    float header[16], midpoint, contrast, error;
    uint8_t hpos, hcount, bits, bytes[OL_FRAME_BYTES];
    bool synced;
} ol_phase_t;

enum { OL_MAX_PHASES = 8 };

typedef struct {
    unsigned bitrate, bit_us, phase_count, phase_step_us, crc_bits;
    unsigned window_begin_us, window_end_us;
    bool equalize, initialized, counter_valid, background_ready;
    uint8_t last_counter;
    uint64_t last_us, last_packet_us;
    double last_y, last_v;
    float minimum_amplitude, background_dc, background_coeff[6];
    float conversion_period_us, conversion_offset_us;
    uint16_t last_crc;
    uint32_t samples, counter_gaps, timing_gaps, short_gaps, resets;
    uint32_t header_candidates, crc_failures, duplicates, packets;
    uint32_t pool_threshold_rescues, pool_header_rescues, pool_ambiguous_candidates;
    uint32_t pool_vote_rejects, pool_continuity_rejects;
    ol_phase_t phase[OL_MAX_PHASES];
    ol_pool_receiver_t pool;
} ol_decoder_t;

void ol_decoder_init(ol_decoder_t *d,unsigned bitrate,bool equalize,float minimum_amplitude);
void ol_decoder_init_crc(ol_decoder_t *d,unsigned bitrate,bool equalize,float minimum_amplitude,unsigned crc_bits);
/* Use only actual ADC readings and receiver timestamps. A short low-rate gap
 * can preserve candidates. Invalid timing and larger gaps reset them. */
bool ol_decoder_feed(ol_decoder_t *d,uint64_t us,int32_t raw,uint8_t counter,ol_decoded_t *out);
void ol_decoder_gap(ol_decoder_t *d);
bool ol_pool_receiver_feed(ol_decoder_t *d,uint64_t us,int32_t raw,uint8_t counter,ol_decoded_t *out);
