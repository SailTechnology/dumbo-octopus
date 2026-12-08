#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_http_server.h"
#include "navigation.h"

#ifdef __cplusplus
extern "C" {
#endif

/* On-wire raw record: little endian, no implicit or synthesized samples.
 * flags bit 3 marks samples captured during an in-session route rescan. */
typedef struct {
    uint64_t read_us;
    int32_t raw;
    uint8_t eye, channel, counter, flags;
} optical_link_raw_record_t;

bool optical_link_busy(void);
/* Scan routes use distinct generations. A temporary false request asks the
 * worker to restore the old ADC first; only its standard_restored ack enables
 * the next route. ready=false with any other reason rejects a scan candidate,
 * or freezes a locked/manual session. A periodic rescan preserves the session
 * and recording deadline and uses the same restoration handshake. */
bool optical_link_sampling_request(uint32_t *generation, uint8_t *eye, uint8_t *channel);
void optical_link_sampler_ready(uint32_t generation, bool ready, const char *reason);
void optical_link_raw(uint32_t generation, uint64_t read_us, int32_t raw, uint8_t counter, uint8_t flags);
void optical_link_tick(uint64_t now_us);
void optical_link_abort(const char *reason);
void optical_link_imu(const navigation_frame_t *frame);
void optical_link_depth(uint64_t board_us, uint32_t seq, int32_t pressure_pa,
                        int32_t temp_centi_c, uint32_t raw_d1, uint32_t raw_d2);
esp_err_t optical_link_http_register(httpd_handle_t server);

#ifdef __cplusplus
}
#endif
