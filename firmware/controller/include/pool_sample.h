#pragma once
#include "navigation.h"
#include "optical_eye.h"
#include "pool_sample_state.h"
#ifdef __cplusplus
extern "C" {
#endif
bool pool_sample_live(void);
void pool_sample_summary(ps_run_t *out);
void pool_sample_led_applied(uint32_t session_id,ps_phase_t shown,uint64_t emitted_us);
ps_phase_t pool_sample_tick(uint64_t now_us,const char *stop_reason,uint64_t *remaining_us);
void pool_sample_maintenance(void);
void pool_sample_imu(const navigation_frame_t *r);
void pool_sample_eye(const optical_frame_t *r,const optical_calibration_t *cal);
void pool_sample_depth(uint64_t board_us,uint32_t seq,int32_t pressure_pa,int32_t temp_centi_c,
                       uint32_t raw_d1,uint32_t raw_d2);
void pool_sample_eye_io(unsigned eye,uint64_t now,esp_err_t error,const char *stage,int channel,int reg);
esp_err_t pool_sample_http_register(httpd_handle_t server);
#ifdef __cplusplus
}
#endif
