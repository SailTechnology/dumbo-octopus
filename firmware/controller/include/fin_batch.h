#pragma once
#include "servo_test.h"
#include "power_monitor.h"
#include "navigation.h"
#if defined(ESP_PLATFORM) || defined(FIN_BATCH_HOST_TEST)
#include "esp_http_server.h"
esp_err_t fin_batch_register(httpd_handle_t server);
bool fin_batch_live(void);
bool fin_batch_replay_enabled(void);
bool fin_batch_started(uint64_t us,const power_snapshot_t *p);
int fin_batch_next(uint64_t us,uint16_t pwm[5],uint32_t *index);
bool fin_batch_written(uint32_t index,uint64_t us,const power_snapshot_t *p);
void fin_batch_stopped(const char *reason,bool ok);
const char *fin_batch_guard(uint64_t now,const power_snapshot_t *p,
    const servo_group_snapshot_t *g,const motion_snapshot_t *m);
void fin_batch_step(void);
void fin_batch_imu(uint64_t us,const navigation_snapshot_t *nav);
int fin_batch_light(uint8_t rgb[3],uint8_t peak,char token[33]);
void fin_batch_light_sent(int index,const char *token,uint64_t us);
#else
static inline esp_err_t fin_batch_register(void *s){(void)s;return 0;}
static inline bool fin_batch_live(void){return false;}
static inline bool fin_batch_replay_enabled(void){return false;}
static inline bool fin_batch_started(uint64_t u,const power_snapshot_t *p){(void)u;(void)p;return false;}
static inline int fin_batch_next(uint64_t u,uint16_t p[5],uint32_t *i){(void)u;(void)p;(void)i;return -1;}
static inline bool fin_batch_written(uint32_t i,uint64_t u,const power_snapshot_t *p){(void)i;(void)u;(void)p;return false;}
static inline void fin_batch_stopped(const char *r,bool ok){(void)r;(void)ok;}
static inline const char *fin_batch_guard(uint64_t n,const power_snapshot_t *p,const servo_group_snapshot_t *g,const motion_snapshot_t *m){(void)n;(void)p;(void)g;(void)m;return NULL;}
static inline void fin_batch_step(void){}
static inline void fin_batch_imu(uint64_t u,const navigation_snapshot_t *n){(void)u;(void)n;}
static inline int fin_batch_light(uint8_t r[3],uint8_t p,char t[33]){(void)r;(void)p;(void)t;return -1;}
static inline void fin_batch_light_sent(int i,const char *t,uint64_t u){(void)i;(void)t;(void)u;}
#endif
