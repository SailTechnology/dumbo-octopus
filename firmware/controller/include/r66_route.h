#pragma once

/* Route headings are offsets from the single launch capture. Never
 * integrate an offset into the previous leg. One conversion advances at
 * most one leg, even if the same pressure frame spans many control ticks. */
static inline void water_route_step(water_work_t *w,water_result_t *r,motion_snapshot_t *m,uint64_t now)
{
    const water_task_t *t=&r->task;
    if(!w->route_started){
        w->route_origin_deg=m->target_yaw_deg;
        w->route_started=true;
        r->route_since_ms=now;
    }
    uint64_t stamp=m->depth_sample_ms;
    bool fresh=m->depth_valid && !m->depth_rejected && stamp && stamp<=now && now-stamp<=210 &&
        isfinite(m->depth_m) && stamp>=w->route_sample_ms;
    bool next=fresh && stamp>w->route_sample_ms;
    if(next)w->route_sample_ms=stamp;
    unsigned prev=r->route_step;
    if(t->route_kind==ROUTE_CRUISE){
        /* Pressure depth only. There is no bottom range measurement. */
        r->route_step=fresh && fabsf(m->depth_m-t->route_cm[0]/100.f)<=.050001f;
    }else if(prev<4){
        float err=m->depth_m-t->route_cm[prev]/100.f;
        if(next && (prev%2?err<=.020001f:err>=-.020001f))w->route_arrived=true;
        /* Finish a committed stroke before changing the target. */
        if(w->route_arrived && fresh && (w->front.stage<WR_CLOSE || w->front.stage==WR_RECOVER)){
            ++r->route_step;
            w->route_arrived=false;
            w->front=(wrist_front_t){0};
        }
    }
    if(prev!=r->route_step){
        r->route_since_ms=now;
        w->depth.next=0;
        w->capacity_error=0;
        w->adaptive=(r66_coord_adaptive_t){.estimate=w->adaptive.estimate};
    }
    unsigned i=t->route_kind==ROUTE_CRUISE?0:r->route_step<4?r->route_step:3;
    m->depth_target_m=t->route_cm[i]/100.f;
    m->depth_error_m=m->depth_m-m->depth_target_m;
    m->target_yaw_deg=motion_wrap_deg(w->route_origin_deg+t->route_yaw[i]);
    m->yaw_error_deg=motion_wrap_deg(m->target_yaw_deg-m->body_rpy_deg[2]);
}
