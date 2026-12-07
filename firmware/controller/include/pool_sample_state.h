#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum { PS_DELAY_S=30, PS_DURATION_S=60, PS_DEPTH=3, PS_STREAMS=4 };
typedef enum { PS_IDLE,PS_DELAY,PS_STARTING,PS_RECORDING,PS_DONE,PS_CANCELLED,PS_FAILED,PS_DIAGNOSTIC } ps_phase_t;
typedef struct {
    ps_phase_t phase;
    uint32_t id,n[PS_STREAMS]; /* IMU, left ADC, right ADC, depth */
    uint32_t dropped[PS_STREAMS],fault_src,fault_index,fault_mask;
    uint64_t begin,end,first[PS_STREAMS],last[PS_STREAMS],fault_us,frozen_us;
    uint64_t led_start_us; /* First successful external status RMT completion. */
    ps_phase_t led_start_phase;
    const char *reason,*first_fault;
} ps_run_t;
static inline bool ps_live(ps_phase_t p) { return p==PS_DELAY || p==PS_STARTING || p==PS_RECORDING || p==PS_DIAGNOSTIC; }
static inline bool ps_arm(ps_run_t *s,uint64_t now) {
    if(s->phase!=PS_IDLE || s->id==UINT32_MAX) return false;
    ps_run_t r; memset(&r,0,sizeof(r)); r.phase=PS_DELAY; r.id=s->id+1;
    r.begin=now+PS_DELAY_S*1000000ULL; r.end=r.begin+PS_DURATION_S*1000000ULL; r.reason="ok"; *s=r; return true;
}
static inline void ps_sensor_fault(ps_run_t *s,unsigned src,uint64_t now,const char *reason) {
    if(!ps_live(s->phase) || src>=PS_STREAMS) return;
    s->fault_mask|=1u<<src;
    if(!s->first_fault){s->first_fault=reason;s->fault_src=src;s->fault_us=now;s->fault_index=s->n[src];}
    if(now>=s->begin)s->phase=PS_DIAGNOSTIC;
    s->reason=s->first_fault;
}
static inline void ps_freeze(ps_run_t *s,ps_phase_t phase,uint64_t now,const char *reason) {
    if(ps_live(s->phase)){s->phase=phase;s->frozen_us=now;s->reason=reason;}
}
static inline void ps_full(ps_run_t *s,unsigned src,uint64_t now) {
    ps_sensor_fault(s,src,now,src==PS_DEPTH?"depth_buffer_full":src?"eye_buffer_full":"imu_buffer_full");
    s->dropped[src]++;
}
static inline bool ps_in_window(const ps_run_t *s,uint64_t first,uint64_t last) {
    return ps_live(s->phase) && first>=s->begin && last<s->end && last>=first;
}
static inline void ps_mark_led_start(ps_run_t *s,uint32_t id,ps_phase_t shown,uint64_t emitted_us) {
    if(s->id!=id || s->led_start_us || !ps_in_window(s,emitted_us,emitted_us))return;
    if(shown!=PS_STARTING && shown!=PS_RECORDING && shown!=PS_DIAGNOSTIC)return;
    s->led_start_us=emitted_us;s->led_start_phase=shown;
}
static inline bool ps_sample(ps_run_t *s,unsigned src,uint64_t stamp) {
    if(src>=PS_STREAMS || !ps_in_window(s,stamp,stamp)) return false;
    uint64_t prev=s->n[src]?s->last[src]:s->begin;
    if((s->n[src] && stamp<=prev) || (stamp>prev && stamp-prev>(src==PS_DEPTH?85000u:src?150000u:20000u))) {
        ps_sensor_fault(s,src,stamp,src==PS_DEPTH?"depth_gap":src?"eye_gap":"imu_gap");
    }
    if(!s->n[src])s->first[src]=stamp;
    s->last[src]=stamp; ++s->n[src];
    s->phase=s->first_fault?PS_DIAGNOSTIC:(s->n[0] && s->n[1] && s->n[2] && s->n[PS_DEPTH])?PS_RECORDING:PS_STARTING;
    return true;
}
static inline void ps_tick(ps_run_t *s,uint64_t now,bool unsafe) {
    if(!ps_live(s->phase)) return;
    if(unsafe){ps_freeze(s,PS_FAILED,now,"hardware_busy_or_fault");return;}
    if(now<s->begin) return;
    if(s->phase==PS_DELAY)s->phase=s->first_fault?PS_DIAGNOSTIC:PS_STARTING;
    /* Allow for FIFO delivery after the scheduled last sample. Never infer
       completion from a timer without coverage of all data sources. */
    if(now>=s->end+150000u) {
        for(unsigned i=0;i<PS_STREAMS;i++) if(!s->n[i] || s->end-s->last[i]>(i==PS_DEPTH?85000u:i?150000u:20000u)) {
            ps_sensor_fault(s,i,now,"incomplete_tail");
        }
        ps_freeze(s,s->first_fault?PS_FAILED:PS_DONE,now,s->first_fault?s->first_fault:"ok");return;
    }
    for(unsigned i=0;i<PS_STREAMS;i++) {
        uint64_t t=s->n[i]?s->last[i]:s->begin;
        if(now>t && now-t>350000u)ps_sensor_fault(s,i,now,i==PS_DEPTH?"depth_stale":i?"eye_stale":"imu_stale");
    }
}
static inline const char *ps_name(ps_phase_t p) {
    const char *const names[]={"idle","countdown","starting","recording","complete","cancelled","failed","diagnostic"};
    return (unsigned)p<8?names[p]:"failed";
}
