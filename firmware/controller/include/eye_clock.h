#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

typedef struct {
    uint8_t eye, channel, data[4];
    int64_t launch_us, read_us, started_us;
} eye_clock_sample_t;

typedef struct {
    uint32_t visits, missed[2], stale, counter_errors, queue_overflows;
    uint32_t aux_reads, max_tick_late_us, max_tick_gap_us, fault;
    uint32_t last_flags, last_stage;
    uint64_t isr_us;
} eye_clock_stats_t;

/* Called on the optical task. Each seed describes the real conversion already in flight. */
esp_err_t eye_clock_start(const uint8_t channel[2], const uint8_t counter[2], int64_t ready_us);
void eye_clock_stop(void);
size_t eye_clock_drain(eye_clock_sample_t *out, size_t capacity, eye_clock_stats_t *stats);
void eye_clock_get_stats(eye_clock_stats_t *stats);
esp_err_t eye_clock_aux_read(uint8_t address, uint8_t command, uint8_t *data,
    uint8_t size, int required_channel);
