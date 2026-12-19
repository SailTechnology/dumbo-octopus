#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

typedef struct {
    uint16_t min_angle, neutral, max_angle, min_pulse_us, max_pulse_us;
    bool inversion;
} servo_program_config_t;

typedef struct {
    bool active;
    uint8_t servo;
    uint32_t session_id, revision, ticks, missed_deadlines;
    uint32_t interval_min_ms, interval_max_ms;
    uint64_t updated_ms, interval_total_ms;
    double position, half_period_s, half_period_down_s;
    double hold_a_s, hold_b_s;
    uint64_t hold_until_ms;
    uint64_t air_end_ms;
    bool holding;
    int direction;
    uint16_t pulse_us;
    servo_program_config_t config;
    const char *reason;
} servo_program_snapshot_t;

static inline bool servo_program_valid(const servo_program_config_t *c, double up_seconds, double down_seconds,
                                       double hold_a_seconds, double hold_b_seconds)
{
    return c && c->min_angle < c->max_angle && c->max_angle <= 4096 &&
        c->min_angle <= c->neutral && c->neutral <= c->max_angle &&
        c->min_pulse_us > 0 && c->min_pulse_us < c->max_pulse_us && c->max_pulse_us <= 4096 &&
        isfinite(up_seconds) && up_seconds >= .02 &&
        isfinite(down_seconds) && down_seconds >= .02 &&
        isfinite(hold_a_seconds) && hold_a_seconds >= 0 &&
        isfinite(hold_b_seconds) && hold_b_seconds >= 0;
}

static inline uint16_t servo_program_pulse(const servo_program_snapshot_t *s)
{
    const servo_program_config_t *c=&s->config;
    double center=(c->min_pulse_us+c->max_pulse_us)/2.0, pulse=center;
    if(s->position<c->neutral && c->neutral>c->min_angle)
        pulse+=(s->position-c->neutral)*(center-c->min_pulse_us)/(c->neutral-c->min_angle);
    else if(s->position>c->neutral && c->max_angle>c->neutral)
        pulse+=(s->position-c->neutral)*(c->max_pulse_us-center)/(c->max_angle-c->neutral);
    if(c->inversion)pulse=c->min_pulse_us+c->max_pulse_us-pulse;
    return (uint16_t)lround(fmax(c->min_pulse_us,fmin(c->max_pulse_us,pulse)));
}

#define AIR_DIRECTION_MS 1800U
#define AIR_DELTA_US 20
/* One positive PWM excursion. Use elapsed time so a missed tick cannot
 * turn a single direction check into repeated oscillation. */
static inline void servo_air_advance(servo_program_snapshot_t *s,uint64_t now)
{
    uint64_t ms=now-(s->air_end_ms-AIR_DIRECTION_MS);
    double fraction=ms<=400 || ms>=1400 ? 0 :
        ms<600 ? (ms-400)/200.0 : ms>1200 ? (1400-ms)/200.0 : 1;
    s->direction=ms<=400 || ms>=1400 ? 0 : ms<1200 ? 1 : -1;
    s->position=s->config.neutral+fraction*AIR_DELTA_US;
    s->pulse_us=servo_program_pulse(s);
    uint32_t dt=(uint32_t)(now-s->updated_ms);
    if(!s->ticks || dt<s->interval_min_ms)s->interval_min_ms=dt;
    if(dt>s->interval_max_ms)s->interval_max_ms=dt;
    s->interval_total_ms+=dt;s->updated_ms=now;++s->ticks;
}

/* Execute one local output period. HTTP timing never enters this integration. */
static inline void servo_program_advance(servo_program_snapshot_t *s, uint64_t now)
{
    if(s->holding && now<s->hold_until_ms){
        uint32_t dt=(uint32_t)(now-s->updated_ms);
        if(!s->ticks || dt<s->interval_min_ms)s->interval_min_ms=dt;
        if(dt>s->interval_max_ms)s->interval_max_ms=dt;
        s->interval_total_ms+=dt;s->updated_ms=now;++s->ticks;
        s->pulse_us=servo_program_pulse(s);
        return;
    }
    if(s->holding){s->holding=false;s->updated_ms=s->hold_until_ms;}
    int travel=s->direction;
    double half_period=travel>0?s->half_period_s:s->half_period_down_s;
    double step=(s->config.max_angle-s->config.min_angle)*(now-s->updated_ms)/(1000.0*half_period);
    double position=s->position+travel*step;
    if(position>=s->config.max_angle && travel>0){
        position=s->config.max_angle;s->direction=-1;
        if(s->hold_b_s>0){s->holding=true;s->hold_until_ms=now+(uint64_t)llround(s->hold_b_s*1000);}
    }
    if(position<=s->config.min_angle && travel<0){
        position=s->config.min_angle;s->direction=1;
        if(s->hold_a_s>0){s->holding=true;s->hold_until_ms=now+(uint64_t)llround(s->hold_a_s*1000);}
    }
    uint32_t dt=(uint32_t)(now-s->updated_ms);
    if(!s->ticks || dt<s->interval_min_ms)s->interval_min_ms=dt;
    if(dt>s->interval_max_ms)s->interval_max_ms=dt;
    s->interval_total_ms+=dt;s->updated_ms=now;s->position=position;++s->ticks;
    s->pulse_us=servo_program_pulse(s);
}
