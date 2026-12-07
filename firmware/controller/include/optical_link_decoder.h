#pragma once
#include "optical_link_wire.h"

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

typedef struct {
    unsigned bitrate, bit_us;
    bool equalize, initialized, counter_valid;
    uint8_t last_counter;
    uint64_t last_us, last_packet_us;
    double last_y, last_v;
    float minimum_amplitude;
    uint16_t last_crc;
    uint32_t samples, counter_gaps, timing_gaps, header_candidates, crc_failures, duplicates, packets;
    ol_phase_t phase[4];
} ol_decoder_t;

void ol_decoder_init(ol_decoder_t *d,unsigned bitrate,bool equalize,float minimum_amplitude);
/* No I/O, heap, sender reference values, or computer clocks. Non-monotonic
 * time or missing hardware counters reset candidates, never fill in samples. */
bool ol_decoder_feed(ol_decoder_t *d,uint64_t us,int32_t raw,uint8_t counter,ol_decoded_t *out);
void ol_decoder_gap(ol_decoder_t *d);
