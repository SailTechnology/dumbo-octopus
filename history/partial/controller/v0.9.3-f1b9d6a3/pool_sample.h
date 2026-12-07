#pragma once
#include "navigation.h"
#include "optical_eye.h"
#include "pool_sample_state.h"
#ifdef __cplusplus
extern "C" {
#endif
bool pool_sample_live(void);
ps_phase_t pool_sample_tick(uint64_t now_us,bool unsafe,uint64_t *remaining_us);
void pool_sample_imu(const navigation_frame_t *r);
void pool_sample_eye(const optical_frame_t *r,const optical_calibration_t *cal);
esp_err_t pool_sample_http_register(httpd_handle_t server);
#ifdef __cplusplus
}
#endif
