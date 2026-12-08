#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Candidate screening only: the 10 ms difference suppresses DC and stable
 * 100 Hz harmonics. This is not a target ID, SNR or CRC qualification. */
enum { OL_STRENGTH_WINDOW_US=80000, OL_STRENGTH_RING=64 };
typedef struct {
    uint64_t us[OL_STRENGTH_RING],first_us,last_us;
    int32_t value[OL_STRENGTH_RING];
    unsigned pos,filled,samples,differences;
    double sum,square;
    bool clipped;
} ol_strength_t;
void ol_strength_init(ol_strength_t *s);
void ol_strength_window(ol_strength_t *s);
void ol_strength_feed(ol_strength_t *s,uint64_t us,int32_t raw,bool clipped);
bool ol_strength_result(const ol_strength_t *s,float *strength);
