#pragma once
/* Offline WP4 controller. Explicit init -> begin -> tick -> stop lifecycle.
 * This interface produces records, not hardware writes. The production servo
 * owner still requires WP0/WP5/WP8/WP10 integration before selecting this path. */
#include "motion_generator.h"
#include "wp4_tables.h"

typedef struct { wp4_params_t trim; double integral[3]; } wp4_trim_bank_t;
typedef struct {
    wp4_tables_t tables;
    wp4_calibration_t calibration;
    wp4_trim_bank_t bank[WP4_MODE_COUNT];
    wp4_params_t from, to, queued, arm_from, arm_to;
    wp4_mode_t mode, requested_mode, queued_mode;
    wp4_state_t state;
    bool initialized, active, pending;
    double started_s, updated_s, phase_cycles, hz;
    double blend_started_s, blend_s, arm_started_s, arm_blend_s, last_control_s;
    uint64_t update_bucket;
    uint32_t updates, allocation_reasons;
    wp4_sample_t sample;
    wp4_log_fn logger;
    void *logger_user;
} wp4_controller_t;

static inline bool wp4_tables_valid(const wp4_tables_t *t) {
    if(!t) return false;
    const double scalars[]={t->startup_s,t->transition_s,t->frequency_slew_hz_s,t->update_cycles,
        t->motion_max_age_s,t->imu_max_age_s,t->max_tick_s,t->frequency_min_hz,t->frequency_max_hz,
        t->local_frequency_min_hz,t->local_frequency_max_hz,t->trim_frequency_min_hz,t->trim_frequency_max_hz};
    for(unsigned i=0;i<sizeof(scalars)/sizeof(*scalars);i++) if(!isfinite(scalars[i])) return false;
    if(t->startup_s<0 || t->transition_s<=0 || t->frequency_slew_hz_s<=0 ||
        (t->update_cycles!=1 && t->update_cycles!=.5) || t->motion_max_age_s<=0 ||
        t->imu_max_age_s<=0 || t->max_tick_s<=0 || t->max_tick_s>.1 ||
        t->frequency_min_hz<.1 || t->frequency_max_hz>1.5 || t->frequency_min_hz>=t->frequency_max_hz ||
        t->local_frequency_min_hz<.6 || t->local_frequency_max_hz>.9 ||
        t->local_frequency_min_hz>=t->local_frequency_max_hz ||
        t->frequency_min_hz>t->local_frequency_min_hz || t->frequency_max_hz<t->local_frequency_max_hz ||
        t->trim_frequency_min_hz<.75 || t->trim_frequency_max_hz>1 ||
        t->trim_frequency_min_hz>t->trim_frequency_max_hz) return false;
    for(unsigned m=0;m<2;m++) {
        const wp4_model_t *d=&t->model[m];
        for(unsigned r=0;r<6;r++) {
            if(!isfinite(d->baseline[r]) || !isfinite(d->b_up[r]) || !isfinite(d->b_down[r])) return false;
            for(unsigned c=0;c<8;c++) if(!isfinite(d->derivative[r][c])) return false;
        }
        for(unsigned j=0;j<3;j++) if(!isfinite(d->com_m[j])) return false;
        for(unsigned j=0;j<8;j++) for(unsigned k=0;k<3;k++) if(!isfinite(d->source_window_s[j][k][0]) ||
            !isfinite(d->source_window_s[j][k][1]) || d->source_window_s[j][k][0]>=d->source_window_s[j][k][1]) return false;
        if(d->derivative[2][0]<=0 || d->b_up[2]<=0 || d->b_down[2]<=0 ||
            fabs(d->derivative[0][3])<1e-9 || fabs(d->derivative[5][4])<1e-9) return false;
    }
    for(unsigned m=0;m<WP4_MODE_COUNT;m++) {
        const wp4_mode_table_t *p=&t->mode[m];
        if(!wp4_params_valid(&p->trim) || p->model_index>1 ||
            p->trim.frequency_hz<t->trim_frequency_min_hz || p->trim.frequency_hz>t->trim_frequency_max_hz ||
            !isfinite(p->net_weight_g) || p->net_weight_g<0 ||
            !isfinite(p->passive_cds_m2) || p->passive_cds_m2<0) return false;
        for(unsigned j=0;j<3;j++) if(!isfinite(p->kp[j]) || p->kp[j]<0 ||
            !isfinite(p->kd[j]) || p->kd[j]<0 || !isfinite(p->ki[j]) || p->ki[j]<0 ||
            !isfinite(p->integral_limit[j]) || p->integral_limit[j]<0) return false;
    }
    return true;
}

/* WP0 has no measured slopes or directions. Start from the legacy mapping,
 * preserve its centres/trims/bounds, and assign the unused physical channel to
 * the wrist. Do not silently overwrite a fin if historical S4 is assigned A1. */
static inline bool wp4_nominal_calibration(const motion_config_t *c,wp4_calibration_t *out) {
    if(!c || !out) return false;
    wp4_calibration_t v; memset(&v,0,sizeof(v));
    unsigned used=0;
    for(unsigned j=0;j<4;j++) {
        if(c->channel[j]>4 || (used&(1u<<c->channel[j]))) return false;
        used|=1u<<c->channel[j]; v.channel[j]=c->channel[j]; v.direction[j]=c->direction[j];
    }
    for(unsigned ch=0;ch<5;ch++) if(!(used&(1u<<ch))) v.channel[4]=(uint8_t)ch;
    v.direction[4]=1;
    for(unsigned j=0;j<5;j++) {
        unsigned ch=v.channel[j];
        v.zero_us[j]=c->center_us[ch]+c->trim_us[ch]; v.us_per_deg[j]=1000.0/90.0;
        double span=j<4?c->pwm_half_span_us[j]:4096;
        v.min_us[j]=fmax(c->min_us[ch],v.zero_us[j]-span);
        v.max_us[j]=fmin(c->max_us[ch],v.zero_us[j]+span);
    }
    if(!wp4_calibration_valid(&v)) return false;
    *out=v; return true;
}

static inline bool wp4_init(wp4_controller_t *s,const wp4_tables_t *t,const wp4_calibration_t *cal) {
    if(!s || !wp4_tables_valid(t) || !wp4_calibration_valid(cal)) return false;
    memset(s,0,sizeof(*s)); s->tables=*t; s->calibration=*cal; s->initialized=true;
    s->state=WP4_STOPPED; s->sample.state=WP4_STOPPED;
    for(unsigned m=0;m<WP4_MODE_COUNT;m++) s->bank[m].trim=t->mode[m].trim;
    return true;
}
static inline void wp4_stop(wp4_controller_t *s,bool fault) {
    if(!s) return;
    s->active=false; s->pending=false; s->state=fault?WP4_FAULT:WP4_STOPPED;
    s->sample.state=s->state; s->sample.valid=false; s->sample.hardware_ready=false;
    if(fault) s->sample.reasons|=WP4_INVALID;
}
static inline bool wp4_begin(wp4_controller_t *s,wp4_mode_t mode,double now_s) {
    if(!s || !s->initialized || s->active || !wp4_mode_valid(mode) || !isfinite(now_s) || now_s<0) return false;
    s->mode=s->requested_mode=mode; s->from=s->to=s->bank[mode].trim;
    s->started_s=s->updated_s=s->last_control_s=now_s;
    s->phase_cycles=0; s->hz=s->to.frequency_hz; s->blend_s=0; s->blend_started_s=now_s;
    s->arm_from=s->arm_to=s->to; s->arm_blend_s=0; s->arm_started_s=now_s;
    s->update_bucket=0; s->updates=0; s->allocation_reasons=0;
    memset(&s->sample,0,sizeof(s->sample)); s->active=true; s->state=WP4_RUNNING;
    return true;
}
static inline bool wp4_request_mode(wp4_controller_t *s,wp4_mode_t mode) {
    if(!s || !s->active || !wp4_mode_valid(mode)) return false;
    s->requested_mode=mode; return true; /* Latest request waits for the current blend. */
}
static inline bool wp4_queue_params(wp4_controller_t *s,wp4_mode_t mode,const wp4_params_t *p) {
    if(!s || !s->active || !wp4_mode_valid(mode) || !wp4_params_valid(p) ||
        p->frequency_hz<s->tables.frequency_min_hz || p->frequency_hz>s->tables.frequency_max_hz) return false;
    s->queued=*p; s->queued_mode=mode; s->pending=true; return true;
}
static inline bool wp4_local_params(const wp4_tables_t *t,const wp4_params_t *p) {
    return wp4_params_valid(p) && fabs(p->a_deg-45)<1e-9 && p->b_deg>=35 && p->b_deg<=45 &&
        fabs(p->a_bias_deg)<=10 && fabs(p->b_bias_deg)<=5 &&
        fabs(p->common_warp)<=.2 && fabs(p->differential_warp)<=.2 &&
        p->frequency_hz>=t->local_frequency_min_hz-1e-12 && p->frequency_hz<=t->local_frequency_max_hz+1e-12;
}
static inline bool wp4_predict(const wp4_tables_t *t,const wp4_model_t *m,const wp4_params_t *p,double out[6]) {
    if(!wp4_local_params(t,p)) return false;
    const double u[]={p->frequency_hz-.75,p->b_deg-40,p->a_bias_deg,p->common_warp,
        p->differential_warp,0,0,p->b_bias_deg};
    for(unsigned r=0;r<6;r++) {
        double v=m->baseline[r];
        for(unsigned j=0;j<8;j++) v+=(j==1?(u[1]>=0?m->b_up[r]:m->b_down[r]):m->derivative[r][j])*u[j];
        if(!isfinite(v)) return false;
        out[r]=v;
    }
    return true;
}
static inline bool wp4_observation_valid(const wp4_observation_t *o,const wp4_reference_t *r,double now) {
    if(!o || !r) return false;
    const double ref[]={r->z_m,r->vz_m_s,r->vx_relative_m_s,r->yaw_rad};
    for(unsigned j=0;j<4;j++) if(!isfinite(ref[j])) return false;
    if(o->motion_valid && (!isfinite(o->motion_time_s) || o->motion_time_s<0 || o->motion_time_s>now ||
        !isfinite(o->z_m) || !isfinite(o->vz_m_s) || !isfinite(o->vx_relative_m_s))) return false;
    if(o->imu_valid && (!isfinite(o->imu_time_s) || o->imu_time_s<0 || o->imu_time_s>now ||
        !isfinite(o->roll_rad) || !isfinite(o->pitch_rad) || !isfinite(o->yaw_rad) || !isfinite(o->yaw_rate_rad_s))) return false;
    return true;
}
static inline void wp4_allocate(const wp4_tables_t *t,const wp4_model_t *m,const double target[6],
        const bool enabled[3],wp4_params_t *p,uint32_t *reason) {
    double w[6];
    for(unsigned pass=0;pass<6;pass++) {
        if(enabled[0]) {
            p->b_deg=40; wp4_predict(t,m,p,w);
            double f=p->frequency_hz+(target[2]-w[2])/m->derivative[2][0];
            p->frequency_hz=wp4_clip(f,t->local_frequency_min_hz,t->local_frequency_max_hz);
            wp4_predict(t,m,p,w);
            double err=target[2]-w[2],b=40+err/(err>=0?m->b_up[2]:m->b_down[2]);
            p->b_deg=wp4_clip(b,35,45);
        }
        if(enabled[1]) {
            wp4_predict(t,m,p,w);
            p->common_warp=wp4_clip(p->common_warp+(target[0]-w[0])/m->derivative[0][3],-.2,.2);
        }
        if(enabled[2]) {
            wp4_predict(t,m,p,w);
            p->differential_warp=wp4_clip(p->differential_warp+(target[5]-w[5])/m->derivative[5][4],-.2,.2);
        }
    }
    /* Reconcile vertical priority after the horizontal/yaw adjustments. */
    if(enabled[0]) {
        p->b_deg=40; wp4_predict(t,m,p,w);
        double f=p->frequency_hz+(target[2]-w[2])/m->derivative[2][0];
        p->frequency_hz=wp4_clip(f,t->local_frequency_min_hz,t->local_frequency_max_hz);
        if(p->frequency_hz!=f) *reason|=WP4_LIMIT_FREQUENCY;
        wp4_predict(t,m,p,w);
        double err=target[2]-w[2],b=40+err/(err>=0?m->b_up[2]:m->b_down[2]);
        p->b_deg=wp4_clip(b,35,45); if(p->b_deg!=b) *reason|=WP4_LIMIT_B;
    }
    if(fabs(p->common_warp)>=.2-1e-12 || fabs(p->differential_warp)>=.2-1e-12) *reason|=WP4_LIMIT_WARP;
}
static inline bool wp4_pwm_envelope_fits(const wp4_calibration_t *c,const wp4_params_t *p) {
    const double lower[]={-p->a_bias_deg-p->a_deg,p->b_bias_deg-p->b_deg,
        p->a_bias_deg-p->a_deg,-p->b_bias_deg-p->b_deg,
        p->arm_cycle?fmin(p->arm_open_deg,p->arm_closed_deg):p->arm_hold_deg};
    const double upper[]={-p->a_bias_deg+p->a_deg,p->b_bias_deg+p->b_deg,
        p->a_bias_deg+p->a_deg,-p->b_bias_deg+p->b_deg,
        p->arm_cycle?fmax(p->arm_open_deg,p->arm_closed_deg):p->arm_hold_deg};
    for(unsigned j=0;j<5;j++) {
        double a=c->zero_us[j]+c->direction[j]*c->us_per_deg[j]*lower[j];
        double b=c->zero_us[j]+c->direction[j]*c->us_per_deg[j]*upper[j];
        if(fmin(a,b)<c->min_us[j] || fmax(a,b)>c->max_us[j]) return false;
    }
    return true;
}
static inline bool wp4_control_update(wp4_controller_t *s,const wp4_observation_t *o,
        const wp4_reference_t *ref,bool motion_ok,bool imu_ok,double dt,bool transition,wp4_params_t *p) {
    const wp4_mode_table_t *table=&s->tables.mode[s->mode];
    const wp4_model_t *model=&s->tables.model[table->model_index];
    double previous[6];
    s->sample.target_valid=false;
    if(!wp4_predict(&s->tables,model,p,previous)) {s->allocation_reasons|=WP4_OUTSIDE_MODEL; return true;}
    bool enabled[]={table->enable[0]&&motion_ok&&imu_ok&&!transition,
        table->enable[1]&&motion_ok&&!transition,table->enable[2]&&imu_ok};
    double error[3]={0,0,0};
    double *integral=s->bank[s->mode].integral;
    memcpy(s->sample.target,previous,sizeof(previous));
    /* Off axes remain zero requested loads: predicted cross-couplings are logged. */
    s->sample.target[1]=s->sample.target[3]=s->sample.target[4]=0;
    if(enabled[0]) {
        double ez=ref->z_m-o->z_m,ev=ref->vz_m_s-o->vz_m_s;
        error[0]=table->vertical_velocity_only?ev:ez;
        double fz=table->net_weight_g*.00980665+table->kd[0]*ev+integral[0];
        if(table->vertical_velocity_only)
            fz+=500*table->passive_cds_m2*ref->vz_m_s*fabs(ref->vz_m_s);
        else fz+=table->kp[0]*ez;
        s->sample.target[0]=-sin(o->pitch_rad)*fz;
        s->sample.target[1]=sin(o->roll_rad)*cos(o->pitch_rad)*fz;
        s->sample.target[2]=cos(o->roll_rad)*cos(o->pitch_rad)*fz;
    }
    if(enabled[1]) {
        error[1]=ref->vx_relative_m_s-o->vx_relative_m_s;
        /* Body-X request; with no vertical loop, replace the old model Fx. */
        if(!enabled[0]) s->sample.target[0]=0;
        s->sample.target[0]+=table->kp[1]*error[1]+integral[1];
    }
    if(enabled[2]) {
        error[2]=remainder(ref->yaw_rad-o->yaw_rad,2*FIN_PI);
        s->sample.target[5]=table->kp[2]*error[2]-table->kd[2]*o->yaw_rate_rad_s+integral[2];
    }
    for(unsigned j=0;j<6;j++) if(!isfinite(s->sample.target[j])) return false;
    s->sample.target_valid=true;
    wp4_allocate(&s->tables,model,s->sample.target,enabled,p,&s->allocation_reasons);
    double achieved[6]; wp4_predict(&s->tables,model,p,achieved);
    const unsigned row[]={2,0,5};
    for(unsigned j=0;j<3;j++) {
        double residue=s->sample.target[row[j]]-achieved[row[j]];
        if(enabled[j] && fabs(residue)>(j==2?1e-7:1e-5)) s->allocation_reasons|=WP4_RESIDUAL;
        /* Conditional integration: saturation may unwind, never wind up.
         * Freeze all banks through transitions/startup or real PWM clipping. */
        if(enabled[j] && !transition && wp4_pwm_envelope_fits(&s->calibration,p) &&
            fabs(p->frequency_hz-s->hz)<.005 && !(s->sample.reasons&WP4_LIMIT_PWM) && error[j]*residue<=1e-10)
            integral[j]=wp4_clip(integral[j]+table->ki[j]*error[j]*dt,-table->integral_limit[j],table->integral_limit[j]);
    }
    return true;
}
static inline bool wp4_params_equal(const wp4_params_t *a,const wp4_params_t *b) {
    /* Avoid padding comparisons; tables and queue are value objects. */
    return a->frequency_hz==b->frequency_hz && a->a_deg==b->a_deg && a->b_deg==b->b_deg &&
        a->a_bias_deg==b->a_bias_deg && a->b_bias_deg==b->b_bias_deg && a->common_warp==b->common_warp &&
        a->differential_warp==b->differential_warp && a->arm_open_deg==b->arm_open_deg &&
        a->arm_closed_deg==b->arm_closed_deg && a->arm_hold_deg==b->arm_hold_deg &&
        a->arm_close_fraction==b->arm_close_fraction && a->arm_phase_cycles==b->arm_phase_cycles && a->arm_cycle==b->arm_cycle;
}
static inline bool wp4_tick(wp4_controller_t *s,double now,const wp4_observation_t *o,const wp4_reference_t *r) {
    if(!s || !s->active) return false;
    if(!isfinite(now) || now<s->updated_s || now-s->updated_s>s->tables.max_tick_s+1e-9 ||
        !wp4_observation_valid(o,r,now)) {wp4_stop(s,true); return false;}
    double dt=now-s->updated_s,old_hz=s->hz;
    /* Exact integral of the piecewise linear frequency slew, including reaching
     * the target inside this tick. Primary frequency target changes at a beat. */
    double delta=s->to.frequency_hz-old_hz,rate=s->tables.frequency_slew_hz_s;
    double ramp_time=fmin(dt,fabs(delta)/rate),sign=delta<0?-1:1;
    double next_hz=old_hz+sign*rate*ramp_time;
    s->phase_cycles+=old_hz*ramp_time+.5*sign*rate*ramp_time*ramp_time+next_hz*(dt-ramp_time);
    s->hz=next_hz;
    double hz_s=ramp_time>=dt && delta!=0?sign*rate:0;
    bool motion_ok=o->motion_valid && now-o->motion_time_s<=s->tables.motion_max_age_s;
    bool imu_ok=o->imu_valid && now-o->imu_time_s<=s->tables.imu_max_age_s;
    bool busy=now-s->blend_started_s<s->blend_s-1e-12;
    bool arm_busy=now-s->arm_started_s<s->arm_blend_s-1e-12;
    if(!arm_busy && (s->state==WP4_CONTRACTING || s->state==WP4_EXPANDING)) s->state=WP4_RUNNING;
    uint64_t bucket=(uint64_t)floor((s->phase_cycles+1e-12)/s->tables.update_cycles);
    if(bucket>s->update_bucket) {
        s->update_bucket=bucket;
        /* A frozen transition is never retargeted mid-way; requests remain queued. */
        if(!busy && now-s->started_s>=s->tables.startup_s) {
            double period=now-s->last_control_s; s->last_control_s=now; s->updates++;
            s->allocation_reasons=0;
            wp4_params_t next=s->to;
            bool mode_change=!arm_busy && s->mode!=s->requested_mode;
            if(mode_change) {
                s->bank[s->mode].trim=s->to;
                s->mode=s->requested_mode; next=s->bank[s->mode].trim;
                s->state=(s->mode==WP4_M1 || s->mode==WP4_M2)?WP4_EXPANDING:WP4_CONTRACTING;
            }
            bool manual=!arm_busy && s->pending && s->queued_mode==s->mode;
            if(manual) { next=s->queued; s->pending=false; s->sample.target_valid=false; }
            else if(!mode_change && !wp4_control_update(s,o,r,motion_ok,imu_ok,period,arm_busy,&next)) {
                wp4_stop(s,true); return false;
            }
            if(mode_change) {
                s->sample.target_valid=false;
                s->arm_from=s->to; s->arm_to=next;
                s->arm_started_s=now; s->arm_blend_s=s->tables.transition_s;
                arm_busy=true;
            }
            if(mode_change || !wp4_params_equal(&next,&s->to)) {
                s->from=s->to; s->to=next; s->blend_started_s=now;
                s->blend_s=s->tables.update_cycles/s->hz;
            }
            s->bank[s->mode].trim=next;
        }
    }
    s->sample.reasons=s->allocation_reasons|WP4_UNQUALIFIED;
    if(!motion_ok) s->sample.reasons|=WP4_LOST_MOTION;
    if(!imu_ok) s->sample.reasons|=WP4_LOST_IMU;
    s->sample.time_s=now; s->sample.phase_cycles=fmod(s->phase_cycles,2);
    s->sample.phase_hz=s->hz; s->sample.selected=s->to;
    s->sample.mode=s->mode; s->sample.requested_mode=s->requested_mode; s->sample.state=s->state;
    s->sample.observation=*o; s->sample.reference=*r; s->sample.update_count=s->updates;
    const wp4_mode_table_t *mode=&s->tables.mode[s->mode];
    s->sample.predicted_valid=wp4_predict(&s->tables,&s->tables.model[mode->model_index],&s->to,s->sample.predicted);
    if(!s->sample.predicted_valid) {
        memset(s->sample.predicted,0,sizeof(s->sample.predicted)); s->sample.reasons|=WP4_OUTSIDE_MODEL;
    }
    for(unsigned j=0;j<6;j++) s->sample.residual[j]=s->sample.target_valid?s->sample.target[j]-s->sample.predicted[j]:0;
    memcpy(s->sample.integral,s->bank[s->mode].integral,sizeof(s->sample.integral));
    bool ok=generator_wp4_evaluate(&s->from,&s->to,s->sample.phase_cycles,s->hz,hz_s,
        now-s->blend_started_s,s->blend_s,now-s->started_s,s->tables.startup_s,&s->calibration,&s->sample);
    if(!ok) {wp4_stop(s,true); return false;}
    if(arm_busy) {
        /* Keep wrist endpoints frozen while yaw can update on its own beat.
         * Never restart a wrist transition when another mode is requested. */
        wp4_sample_t wrist; memset(&wrist,0,sizeof(wrist));
        if(!generator_wp4_evaluate(&s->arm_from,&s->arm_to,s->sample.phase_cycles,s->hz,hz_s,
            now-s->arm_started_s,s->arm_blend_s,now-s->started_s,s->tables.startup_s,&s->calibration,&wrist)) {
            wp4_stop(s,true); return false;
        }
        s->sample.command_deg[4]=wrist.command_deg[4];
        s->sample.velocity_deg_s[4]=wrist.velocity_deg_s[4];
        s->sample.acceleration_deg_s2[4]=wrist.acceleration_deg_s2[4];
        unsigned channel=s->calibration.channel[4]; s->sample.pwm_us[channel]=wrist.pwm_us[channel];
        s->sample.reasons|=wrist.reasons;
    }
    if(arm_busy || s->sample.blend_fraction<1 || s->sample.startup_fraction<1) {
        s->sample.reasons|=WP4_TRANSIENT; s->sample.predicted_valid=false;
    }
    if(s->sample.reasons&WP4_LIMIT_PWM) s->sample.predicted_valid=false;
    s->sample.valid=true; s->updated_s=now;
    if(s->logger) s->logger(s->logger_user,&s->sample);
    return true;
}
