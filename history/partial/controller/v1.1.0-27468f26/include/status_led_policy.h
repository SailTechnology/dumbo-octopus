#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "pool_sample_state.h"

#define MOVEMENT_LED_POLICY_VERSION 2

typedef struct { uint8_t rgb[3]; const char *state; } status_indicator_t;

static inline status_indicator_t sample_indicator(ps_phase_t p,uint64_t remaining_us,uint64_t ms,uint8_t peak) {
    status_indicator_t o={{0,0,0},ps_name(p)};
    if(p==PS_DELAY || p==PS_STARTING) {
        bool fast=p==PS_STARTING || remaining_us<=3000000u;
        bool on=fast?ms%300<140:ms%1000<400;
        o.rgb[0]=on?peak:0;o.rgb[1]=on?peak/2:0;
    }else if(p==PS_RECORDING) o.rgb[1]=peak; /* no LED modulation during optical acquisition */
    else if(p==PS_DONE) {
        uint64_t t=ms%1800;bool on=t<180 || (t>=350 && t<530);
        o.rgb[0]=o.rgb[1]=o.rgb[2]=on?peak:0;
    }else if(p==PS_DIAGNOSTIC){o.rgb[0]=peak;o.rgb[1]=ms%1000<500?peak/2:0;}
    else if(p==PS_FAILED)o.rgb[0]=ms%400<200?peak:0;
    else if(p==PS_CANCELLED)o.rgb[2]=ms%1200<250?peak:0;
    return o;
}

static inline status_indicator_t battery_indicator(bool valid,bool connected,float cell1,float cell2,uint64_t ms,uint8_t peak)
{
    status_indicator_t o={{0,0,0},"battery_unknown"};
    if(!valid) { o.rgb[0]=o.rgb[1]=ms%2000<180?peak:0; return o; }
    float cell=cell1<cell2?cell1:cell2;
    if(cell<=3.8f) {o.state="battery_low";o.rgb[0]=peak;}
    else if(cell<4.0f) {o.state="battery_mid";o.rgb[0]=peak;o.rgb[1]=peak/2;}
    else {o.state="battery_good";o.rgb[1]=peak;}
    if(!connected && ms%1000>=500) memset(o.rgb,0,sizeof(o.rgb));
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
        (strstr(reason,"error") || strstr(reason,"timeout") || strstr(reason,"stale") ||
         strstr(reason,"fault") || strstr(reason,"tilt_limit") || strstr(reason,"lease_expired") ||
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
    status_indicator_t o={{0,0,0},"idle"};
    const unsigned second=ms%1000;
    const bool double_flash=second<150 || (second>=300 && second<450);
    if(s->fault){o.state="motion_fault";o.rgb[0]=ms%400<200?peak:0;}
    else if(s->ota){o.state="updating";o.rgb[0]=o.rgb[1]=o.rgb[2]=ms%400<200?peak:0;}
    else if(s->generator && s->enabled){
        if(s->autonomous && s->remaining_ms<=3000) {
            o.state="motion_finishing";o.rgb[0]=o.rgb[1]=double_flash?peak:0;
        } else if(s->saturated) {
            o.state="motion_limited";o.rgb[0]=o.rgb[1]=ms%400<200?peak:0;
        } else if(s->autonomous) {
            o.state="autonomous_stabilize";o.rgb[1]=double_flash?peak:0;
        } else if(s->stabilize) {
            o.state="attitude_assist";o.rgb[1]=second<200?peak:0;
        } else {
            o.state="fin_generator";
            o.rgb[1]=o.rgb[2]=s->phase_rad<3.1415927f?peak:peak/5;
        }
    }
    else if(s->enabled){o.state="servo_manual";o.rgb[0]=peak/2;o.rgb[2]=peak;}
    else if(s->stop_reason && !strcmp(s->stop_reason,"motion_complete")) {
        o.state="motion_complete";o.rgb[0]=o.rgb[1]=o.rgb[2]=ms%2000<500?peak:0;
    }
    else if(movement_manual_stop(s->stop_reason)){o.state="motion_stopped";o.rgb[2]=peak;}
    else {unsigned t=ms%2000; o.rgb[2]=2+(peak-2)*(t<1000?t:2000-t)/1000;}
    return o;
}
