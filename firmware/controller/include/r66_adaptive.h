#pragma once
/* R66 replay-only supervisor. None of the identifiers below are wire commands. */
#ifndef R66_CFD_REPLAY
#error R66 adaptive control requires the offline replay harness
#endif
#include "motion_control.h"

enum { R66_GAIN=1, R66_LOAD=2, R66_BALANCE=4, R66_BIAS=8, R66_ALL=15 };
enum { R66_WARM=1, R66_HELD=2, R66_TILT=4, R66_LIMIT=8, R66_CONFLICT=16 };

typedef struct {
    float time, held_time, drive, moment, speed, err, projected[3], mx, my;
    unsigned blocked;
} r66_period_t;

typedef struct {
    /* One session and one gait family; no carry-over or NVS learning. */
    uint32_t session, last_tick;
    uint8_t mode, features;
    bool bound, stopped;
    unsigned blocks, rejected, gain_updates, loads, poses, trims;
    float phase, yaw0, last_stamp;
    r66_period_t beat;
    float yaw_input, yaw_prediction;
    float x[12], y[12];
    int8_t support[12];
    unsigned history, cursor, bad_sign, weak_windows;
    float proposal, coherence;
    float normal[3], arm_x_mm, arm_y_mm, projection, yaw_arm;
    float lift[16], v[16], t[16], equilibrium, innovation, lift_delta;
    float start_z, start_v, start_response, start_position;
    float start_depth[10], start_scale[10];
    unsigned start_count;
    unsigned n, head;
    float bias_error;
    unsigned persistence;
} r66_adapt_t;

static inline bool r66_adapt_begin(r66_adapt_t *a,const motion_snapshot_t *m,unsigned features)
{
    if(!a || !m || !m->active || !m->session_id || m->ticks || !m->heading_valid ||
       !m->imu_valid || !m->depth_valid || !isfinite(m->depth_target_m) ||
       (m->cfd.mode!=R66_HOLD && m->cfd.mode!=R66_CRUISE) ||
       (features&~R66_ALL) || !motion_config_valid(&m->config) || !r66_trial_config(&m->config))
        return false;
    *a=(r66_adapt_t){.bound=true,.session=m->session_id,.mode=m->cfd.mode,
        .features=(uint8_t)features,.normal={0,0,1},.equilibrium=m->config.unified_net_weight_n,
        .yaw0=m->body_rpy_deg[2],.last_stamp=-1};
    return true;
}

static inline void r66_clear_fit(r66_adapt_t *a)
{
    a->history=0;a->cursor=0;
}

/* Fit an effective rate response with a free intercept (a constant current is
 * not a control gain). Both samples are averages over the same complete
 * gait cycle, after the nominal lag and damping model. */
static inline void r66_response_fit(r66_adapt_t *a,r66_closed_t *b,float predicted,float speed,float torque)
{
    a->x[a->cursor]=predicted;
    a->y[a->cursor]=speed;
    /* A free decay after an external kick can align with the lagged model.
     * Require actual post-slew commands and matching measured rotation on
     * at least two distinct beats in each direction before applying a fit. */
    a->support[a->cursor]=(torque>.35f && predicted>1.5f && speed>1.5f) ? 1 :
        (torque<-.35f && predicted<-1.5f && speed<-1.5f) ? -1 : 0;
    a->cursor=(a->cursor+1)%12;
    if(a->history<12)++a->history;
    if(a->history<6)return;
    float mx=0,my=0,hi=-100,lo=100;
    unsigned pos=0,neg=0;
    for(unsigned j=0;j<a->history;++j){
        pos+=a->support[j]>0;neg+=a->support[j]<0;
        mx+=a->x[j];my+=a->y[j];
        hi=fmaxf(hi,a->x[j]);lo=fminf(lo,a->x[j]);
    }
    mx/=a->history;my/=a->history;
    float xx=0,yy=0,xy=0;
    for(unsigned j=0;j<a->history;++j){
        float dx=a->x[j]-mx,dy=a->y[j]-my;
        xx+=dx*dx;yy+=dy*dy;xy+=dx*dy;
    }
    if(hi-lo<8 || hi<1.5f || lo>-1.5f || xx<5*a->history){++a->rejected;return;}
    a->coherence=yy>1.e-6f?xy/sqrtf(xx*yy):0;
    a->proposal=xy/xx;
    /* Two independent strong reversals without a measurable response are
     * not evidence for an arbitrarily small positive gain. */
    if(hi>5 && lo<-5 && xx>14*a->history && yy<.035f*xx){
        ++a->weak_windows;
        ++a->rejected;
        r66_clear_fit(a);
        return;
    }
    if(a->coherence<-.85f && a->proposal<-.35f && lo<-3 && hi>3){
        ++a->bad_sign;
        a->blocks|=R66_CONFLICT;
    }
    if(pos<2 || neg<2 || yy<8 || a->coherence<.84f || a->proposal<.32f || a->proposal>2.1f || a->bad_sign){
        ++a->rejected;
        return;
    }
    a->weak_windows=0;
    float k=unified_clip(a->proposal,.7f,1.3f);
    float step=unified_clip(.4f*(k-b->response),-.08f,.08f);
    if(fabsf(step)>.002f){b->response+=step;++a->gain_updates;}
    /* Do not count the same maneuver as fresh evidence on every beat. */
    r66_clear_fit(a);
}

/* During a stationary launch compare the pressure slope with that of a
 * nominal heave model sampled through the same ten-stamp regression. The
 * second trajectory is its sensitivity to a constant residual load (N).
 * This is a bounded warm start, not a persistent buoyancy calibration. */
static inline void r66_launch_sample(r66_adapt_t *a,motion_snapshot_t *m)
{
    r66_closed_t *b=&m->cfd;
    if(b->elapsed>2.6f || !b->count || m->unified.depth_held)return;
    if(a->start_count==10){
        memmove(a->start_depth,a->start_depth+1,9*sizeof(float));
        memmove(a->start_scale,a->start_scale+1,9*sizeof(float));
        --a->start_count;
    }
    const float lag=fminf(.12f,b->elapsed);
    a->start_depth[a->start_count]=a->start_z-lag*a->start_v;
    a->start_scale[a->start_count++]=a->start_position-lag*a->start_response;
    if(a->start_count<10 || b->count!=10 || m->unified.ramp<1 ||
       fabsf(m->body_rpy_deg[0])>15 || fabsf(m->body_rpy_deg[1])>15)return;
    float mean=0,xy=0,xx=0;
    for(unsigned i=0;i<10;i++)mean+=b->stamp[i]*.1f;
    for(unsigned i=0;i<10;i++){
        float x=b->stamp[i]-mean;
        xy+=x*(b->depth[i]-a->start_depth[i]);
        xx+=x*a->start_scale[i];
    }
    if(xx<.14f)return;
    float mismatch=unified_clip(xy/xx,-.030f,.030f);
    float change=mismatch-m->unified.depth_integral_force;
    if((m->unified.flags&U_FORCE_LIMITED) && (m->unified.q[U_F]<.95f?change<0:change>0))return;
    float move=unified_clip(.29f*change,-.003f,.003f);
    m->unified.depth_integral_force=unified_clip(m->unified.depth_integral_force+move,-.04f,.04f);
    a->lift_delta+=move;
    ++a->loads;
}

/* With slowly changing frequency only the equivalent nominal lift needed for
 * equilibrium is observable. Do not solve separately for buoyancy and scale.
 * The pressure regression is roughly half a beat old; lag the force as well. */
static inline void r66_learn_load(r66_adapt_t *a,motion_snapshot_t *m,float force)
{
    r66_closed_t *b=&m->cfd;
    unified_state_t *s=&m->unified;
    if(s->depth_held || !b->count || b->stamp[b->count-1]<=a->last_stamp){
        a->n=0;return;
    }
    float stamp=b->stamp[b->count-1];
    if(stamp-a->last_stamp>.18f)a->n=0;
    a->last_stamp=stamp;
    r66_launch_sample(a,m);
    if(b->count<10 || s->ramp<1 || (a->blocks&(R66_TILT|R66_CONFLICT)) ||
       fabsf(m->body_rpy_deg[0])>18 || fabsf(m->body_rpy_deg[1])>18){a->n=0;return;}
    unsigned i=a->head;
    a->lift[i]=force;a->v[i]=b->vz;a->t[i]=stamp;
    a->head=(i+1)%16;
    if(a->n<16)++a->n;
    if(a->n<16 || b->elapsed<2.6f)return;
    unsigned old=(i+8)%16;
    float T=stamp-a->t[old];
    if(T<.48f || T>1.24f)return;
    float average=0;
    for(unsigned j=6;j<14;++j)average+=a->lift[(i+16-j)%16]*.125f;
    float v=.5f*(a->v[old]+b->vz);
    float observed=average+.98f*(b->vz-a->v[old])/T+.31f*v+3.5f*v*fabsf(v);
    if(!isfinite(observed) || observed<.018f || observed>.15f)return;
    float dt=stamp-a->t[(i+15)%16];
    a->innovation=unified_clip(observed-a->equilibrium,-.035f,.035f);
    float delta=unified_clip(a->innovation*.65f,-.012f,.012f)*dt;
    if((s->flags&U_FORCE_LIMITED) && (s->q[U_F]<.85f?delta<0:delta>0))return;
    a->equilibrium=unified_clip(a->equilibrium+delta,.038f,.118f);
    ++a->loads;
    /* Recenter the existing PI store, never add a second unbounded integrator. */
    float offset=a->equilibrium-m->config.unified_net_weight_n-a->projection;
    float change=offset-s->depth_integral_force;
    if((fabsf(b->vz)>.007f || fabsf(b->dz)>.015f) &&
       change*(b->dz+1.25f*b->vz)>0){
        float move=unified_clip(.85f*change,-.010f,.010f)*dt;
        s->depth_integral_force=unified_clip(s->depth_integral_force+move,-.040f,.040f);
        a->lift_delta+=move;
    }
}

static inline void r66_pose_trim(r66_adapt_t *a,motion_snapshot_t *m)
{
    const r66_period_t *p=&a->beat;
    float n[3];
    for(unsigned j=0;j<3;j++)n[j]=p->projected[j]/p->time;
    if(n[2]<.94f)return;
    for(unsigned j=0;j<3;j++)a->normal[j]+=.38f*(n[j]-a->normal[j]);
    /* Apparent horizontal lever arm only. Unknown restoring height, drag
     * and fin moments make it different from a physical COM measurement. */
    float buoy=8.1f;
    float x=(-p->my/(p->time*buoy)-.0047925f*n[0])/n[2];
    float y=( p->mx/(p->time*buoy)-.0047925f*n[1])/n[2];
    a->arm_x_mm+=.38f*(unified_clip(x*1000,-1.5f,1.5f)-a->arm_x_mm);
    a->arm_y_mm+=.38f*(unified_clip(y*1000,-1.5f,1.5f)-a->arm_y_mm);
    ++a->poses;
    const float *w=m->unified.wrench;
    float projection=a->normal[0]*w[0]+a->normal[1]*w[1]+(a->normal[2]-1)*w[2];
    float inc=unified_clip(projection-a->projection,-.0015f,.0015f);
    a->projection+=inc;
    m->unified.depth_integral_force=unified_clip(m->unified.depth_integral_force-inc,-.040f,.040f);
    float arm=unified_clip(a->arm_y_mm*w[0]-a->arm_x_mm*w[1],-.06f,.06f);
    m->cfd.trim=unified_clip(m->cfd.trim-(arm-a->yaw_arm),-.85f,.85f);
    a->yaw_arm=arm;
}

static inline void r66_complete_beat(r66_adapt_t *a,motion_snapshot_t *m)
{
    r66_period_t *p=&a->beat;
    float T=p->time,rate=p->speed/T,e=p->err/T;
    float from_yaw=remainderf(m->body_rpy_deg[2]-a->yaw0,360)/T;
    a->yaw0=m->body_rpy_deg[2];
    bool bad=T<.75f || T>1.32f || fabsf(from_yaw-rate)>5;
    if(p->projected[2]/T<.966f)p->blocked|=R66_TILT;
    /* Isolated rejected pressure samples do not corrupt the IMU integral.
     * Only act on an accepted frame; never reuse rejected depth values. */
    if(m->unified.depth_held || p->held_time>.10f*T)p->blocked|=R66_HELD;
    a->blocks=p->blocked|(bad?R66_HELD:0)|(a->bad_sign?R66_CONFLICT:0);
    bool valid=!a->blocks;
    if(valid && (a->features&R66_GAIN))
        r66_response_fit(a,&m->cfd,p->drive/T,rate,p->moment/T);
    else r66_clear_fit(a);
    if(a->bad_sign || a->weak_windows>=2)return;
    if(valid && (a->features&R66_BALANCE) && fabsf(rate)<12)
        r66_pose_trim(a,m);
    if(valid && (a->features&R66_BIAS) && fabsf(e)<24 && fabsf(rate)<9 &&
       fabsf(m->cfd.dz)<.055f && fabsf(m->cfd.vz)<.045f){
        if(e*a->bias_error<=0){a->bias_error=0;a->persistence=0;}
        a->bias_error+=.55f*(e-a->bias_error);
        if(++a->persistence>=2 && fabsf(a->bias_error)>.8f){
            float amount=unified_clip(.014f*a->bias_error,-.065f,.065f);
            m->cfd.trim=unified_clip(m->cfd.trim+amount,-.85f,.85f);
            ++a->trims;
        }
    }else{a->persistence=0;a->bias_error=0;}
    *p=(r66_period_t){0};
}

static inline bool r66_adapt_advance(r66_adapt_t *a,motion_snapshot_t *m,uint64_t now,
                                    bool fresh,const double q[4],const double gyro[3])
{
    if(!a || !m || a->stopped || !a->bound || a->mode!=m->cfd.mode ||
       a->session!=m->session_id || m->ticks!=a->last_tick || now<=m->updated_ms){
        if(a)a->stopped=true;
        if(m)m->reason="adaptive_session";
        return false;
    }
    float dt=(float)(now-m->updated_ms)*.001f;
    unified_state_t *s=&m->unified;
    unsigned allocations=s->allocations;
    if(!motion_advance(m,now,fresh,q,gyro)){a->stopped=true;return false;}
    a->last_tick=m->ticks;
    if(!a->features)return true;
    r66_period_t *p=&a->beat;
    float up[3],heading[3];
    unified_axes(m->body_rpy_deg,up,heading);
    p->time+=dt;
    float torque=1000.f*s->wrench[5]*s->ramp;
    p->moment+=torque*dt;
    a->yaw_input+=dt/(.14f+dt)*(torque-a->yaw_input);
    a->yaw_prediction+=dt*(11.f*a->yaw_input-1.05f*a->yaw_prediction);
    p->drive+=a->yaw_prediction*dt;
    if((a->features&R66_LOAD) && m->cfd.elapsed<=2.6f){
        float drag=.31f+3.5f*fabsf(a->start_v);
        float acc=m->config.unified_net_weight_n-s->wrench[2]*s->ramp-drag*a->start_v;
        a->start_z+=dt*(a->start_v+.5f*dt*acc);
        a->start_v+=dt*acc;
        a->start_response+=dt*(1-drag*a->start_response);
        a->start_position+=dt*a->start_response;
    }
    p->speed+=unified_heading_rate_dps(m->body_rpy_deg,m->body_rate_dps)*dt;
    p->err+=m->yaw_error_deg*dt;
    for(unsigned j=0;j<3;++j)p->projected[j]+=dt*up[j];
    p->mx+=dt*s->wrench[3];p->my+=dt*s->wrench[4];
    if(s->ramp<1)p->blocked|=R66_WARM;
    if(s->depth_held)p->held_time+=dt;
    if(!fresh || (s->flags&U_PWM_CLIPPED))p->blocked|=R66_HELD;
    if(fabsf(m->body_rpy_deg[0])>20 || fabsf(m->body_rpy_deg[1])>20)p->blocked|=R66_TILT;
    if(s->flags&U_FORCE_LIMITED)p->blocked|=R66_LIMIT;
    if(a->phase>s->phase)r66_complete_beat(a,m);
    a->phase=s->phase;
    if(a->bad_sign){a->stopped=true;m->reason="adaptive_direction_conflict";return false;}
    if(a->weak_windows>=2){a->stopped=true;m->reason="adaptive_no_response";return false;}
    if((a->features&R66_LOAD) && allocations!=s->allocations)
        r66_learn_load(a,m,s->wrench[2]+a->projection);
    return true;
}
