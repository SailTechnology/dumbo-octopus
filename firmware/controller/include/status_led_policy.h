#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "pool_sample_state.h"

#define MOVEMENT_LED_POLICY_VERSION 3
#define SAMPLE_LED_POLICY_VERSION 3

typedef struct { uint8_t rgb[3]; const char *state; } status_indicator_t;

static inline status_indicator_t sample_indicator(ps_phase_t p,uint64_t remaining_us,uint64_t ms,uint8_t peak) {
    (void)remaining_us;(void)ms;
    status_indicator_t o={{0,0,0},ps_name(p)};
    if(p==PS_DELAY) o.rgb[0]=o.rgb[1]=peak;
    /* The capture window is already open in STARTING. Do not wait for the
     * slower depth first frame before showing the recording boundary. */
    else if(p==PS_STARTING || p==PS_RECORDING) o.rgb[1]=peak;
    else if(p==PS_DONE) o.rgb[0]=o.rgb[1]=o.rgb[2]=peak;
    else if(p==PS_DIAGNOSTIC)o.rgb[0]=o.rgb[2]=peak;
    else if(p==PS_FAILED)o.rgb[0]=peak;
    else if(p==PS_CANCELLED || p==PS_IDLE)o.rgb[2]=peak;
    return o;
}

static inline status_indicator_t battery_indicator(bool valid,bool connected,float cell1,float cell2,uint64_t ms,uint8_t peak)
{
    (void)connected;(void)ms;
    status_indicator_t o={{0,0,0},"battery_unknown"};
    if(!valid) { o.rgb[0]=o.rgb[1]=peak; return o; }
    float cell=cell1<cell2?cell1:cell2;
    if(cell<=3.8f) {o.state="battery_low";o.rgb[0]=peak;}
    else if(cell<4.0f) {o.state="battery_mid";o.rgb[0]=peak;o.rgb[1]=peak/2;}
    else {o.state="battery_good";o.rgb[1]=peak;}
    return o;
}

typedef struct {
    bool fault, ota, enabled, generator, stabilize, autonomous, saturated;
    float phase_rad;
    uint64_t remaining_ms;
    const char *stop_reason;
} movement_status_t;

static inline bool movement_fault_reason(const char *reason)
{
    return reason && strcmp(reason,"fault_reset") &&
        (strstr(reason,"error") || strstr(reason,"timeout") || strstr(reason,"stale") || strstr(reason,"invalid") ||
         strstr(reason,"fault") || strstr(reason,"tilt_limit") || strstr(reason,"safety_limit") || strstr(reason,"lease_expired") ||
         !strcmp(reason,"motion_imu_busy") || !strcmp(reason,"battery_shutdown"));
}

static inline bool movement_manual_stop(const char *reason)
{
    return reason && (!strcmp(reason,"manual") || !strcmp(reason,"manual_stop") ||
        !strcmp(reason,"motion_manual_stop") || !strcmp(reason,"manual_group_stop"));
}

/* Modes are encoded independently of Wi-Fi. Green reports controller activity,
 * not an attitude-tolerance or hydrodynamic success measurement. */
static inline status_indicator_t movement_indicator(const movement_status_t *s,uint64_t ms,uint8_t peak)
{
    (void)ms;
    status_indicator_t o={{0,0,0},"idle"};
    if(s->fault){o.state="motion_fault";o.rgb[0]=peak;}
    else if(s->ota){o.state="updating";o.rgb[0]=o.rgb[1]=o.rgb[2]=peak;}
    else if(s->generator && s->enabled){
        if(s->autonomous && s->remaining_ms<=3000) {
            o.state="motion_finishing";o.rgb[0]=o.rgb[1]=peak;
        } else if(s->saturated) {
            o.state="motion_limited";o.rgb[0]=o.rgb[1]=peak;
        } else if(s->autonomous) {
            o.state="autonomous_stabilize";o.rgb[1]=peak;
        } else if(s->stabilize) {
            o.state="attitude_assist";o.rgb[1]=peak;
        } else {
            o.state="fin_generator";
            o.rgb[1]=o.rgb[2]=peak;
        }
    }
    else if(s->enabled){o.state="servo_manual";o.rgb[0]=peak/2;o.rgb[2]=peak;}
    else if(s->stop_reason && !strcmp(s->stop_reason,"motion_complete")) {
        o.state="motion_complete";o.rgb[0]=o.rgb[1]=o.rgb[2]=peak;
    }
    else if(movement_manual_stop(s->stop_reason)){o.state="motion_stopped";o.rgb[2]=peak;}
    else o.rgb[2]=peak;
    return o;
}
