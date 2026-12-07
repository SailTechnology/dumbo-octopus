#pragma once
#include "servo_test.h"
#include "power_monitor.h"
/* Replay schedule primitive. The caller must hold the servo mutex and stop
 * outputs on a negative result; timestamps are monotonic microseconds. */
int fin_bench_replay_index(uint64_t first_us, uint64_t now_us, uint32_t dt_ms,
                           uint32_t count, uint32_t last_index, uint32_t *index);
#if defined(ESP_PLATFORM) || defined(FIN_BENCH_HOST_TEST)
#include "esp_http_server.h"
esp_err_t fin_bench_register(httpd_handle_t server);
bool fin_bench_live(void);
bool fin_bench_replay_enabled_locked(void);
bool fin_bench_replay_started_locked(uint64_t us,const power_snapshot_t *power);
int fin_bench_replay_next_locked(uint64_t us,uint16_t pulses[5],uint32_t *index);
bool fin_bench_replay_written_locked(uint32_t index,uint64_t us,const power_snapshot_t *power);
void fin_bench_stopped_locked(const char *reason, bool driver_ok);
const char *fin_bench_guard_locked(uint64_t now, const power_snapshot_t *p,
    const servo_group_snapshot_t *g,const motion_snapshot_t *m);
int fin_bench_light(uint8_t rgb[3], uint8_t peak, char token[33]);
void fin_bench_light_sent(int index, const char *token, uint64_t us);
#else
static inline bool fin_bench_live(void){return false;}
static inline bool fin_bench_replay_enabled_locked(void){return false;}
static inline bool fin_bench_replay_started_locked(uint64_t u,const power_snapshot_t *p){(void)u;(void)p;return false;}
static inline int fin_bench_replay_next_locked(uint64_t u,uint16_t p[5],uint32_t *i){(void)u;(void)p;(void)i;return -1;}
static inline bool fin_bench_replay_written_locked(uint32_t i,uint64_t u,const power_snapshot_t *p){(void)i;(void)u;(void)p;return false;}
static inline void fin_bench_stopped_locked(const char *r,bool ok){(void)r;(void)ok;}
static inline const char *fin_bench_guard_locked(uint64_t n,const power_snapshot_t *p,
    const servo_group_snapshot_t *g,const motion_snapshot_t *m){(void)n;(void)p;(void)g;(void)m;return NULL;}
#endif
