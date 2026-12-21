/* Paired host-only closed loops. Example:
 * cc -std=c11 -O2 -Iinclude tests/test_r66_maneuver_loop.c -lm -o loop
 * stdout: one CSV row per run. stderr: paired summaries and failures.
 * Synthetic sensitivity study, not a calibrated vehicle or a pool test. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "r66_water.h"

enum { STEP_MS=5, RUN_S=30, TICKS=RUN_S*1000/STEP_MS };
static const float dt=STEP_MS*.001f, reference_m=.25f;

typedef struct {
    float yaw_gain, inertia_s; /* steady deg/s per mN*m; rate time constant */
    float initial_error_deg, drift_dps;
    bool disturbed, extend_yaw, extend_thrust;
} scenario_t;

typedef struct {
    float depth, vz, yaw, rate, surge, x, y, phase;
    float lift_n, thrust_n, moment_mnm;
} vehicle_t;

/* The only controller input here is the issued, post-slew gait. In particular
 * no target, estimated wrench, adaptive gain, ramp or mode reaches the plant.
 * K=1 means EQ=5 deg AND DW=-.10 for BOTH policies. Use the same
 * conservative K response even for larger experimental differential warp. */
static void propagate(vehicle_t *v,const scenario_t *p,const float q[UQ_COUNT],float t)
{
    float k=q[U_EQ]/5.f;
    assert(q[U_EQ]*q[U_DW]<=0 && fabsf(k)<=fabsf(q[U_DW])/.10f+.0001f);
    assert(fabsf(q[U_DW])<=.18001f);
    float drive=fminf(1,fmaxf(-1,k)),hz=fminf(q[U_F],1.25f);
    float ratio=-q[U_W]/.20f,warp=fminf(1,fmaxf(-1,ratio));
    float x0=r66_predict(0,hz,drive,0),z0=r66_predict(0,hz,drive,2);
    float m0=r66_predict(0,hz,drive,5);
    /* Bare-fin hold/cruise interpolation. For |W|>.20 independently
     * compare capped vs linear thrust. Mirror only incremental thrust for
     * positive warp. Other phase/bias effects are unmodelled. */
    float fx=x0+(p->extend_thrust?ratio:warp)*(r66_predict(1,hz,drive,0)-x0);
    float fz=z0+fabsf(warp)*(r66_predict(1,hz,drive,2)-z0);
    float mz=m0+fabsf(warp)*(r66_predict(1,hz,drive,5)-m0);
    /* Independent assumptions: squared stroke-speed scaling for lift and
     * thrust, linear stroke scaling for torque. Outside the table compare
     * capped torque with linear K and f^2 extension, never extra CFD nodes. */
    float a=hypotf(q[U_A],q[U_DA])/45.f,b=q[U_B]/40.f;
    float stroke=a*b*fminf(1,t/.75f),freq=q[U_F]/hz;
    float scale=stroke*stroke*freq*freq;
    if(p->extend_yaw)mz*=fmaxf(1,fabsf(k))*freq*freq;
    float lift_gain=p->disturbed?.85f:1.f;
    float load=.070f+(p->disturbed && t>=6 && t<13?.012f:0);
    float gust=p->disturbed && t>=2 && t<3?8.f:0;
    v->lift_n+=dt/.12f*(.001f*lift_gain*scale*fz-v->lift_n);
    v->thrust_n+=dt/.12f*(.001f*scale*fx-v->thrust_n);
    v->moment_mnm+=dt/.12f*(stroke*mz-v->moment_mnm);
    /* Positive depth down. Effective translating mass 1 kg. No sideslip,
     * pitch, roll, bottom or surface model. Drift is a sustained yaw load. */
    v->vz+=dt*(load-v->lift_n-(.45f+3.5f*fabsf(v->vz))*v->vz);
    v->depth+=dt*v->vz;
    v->rate+=dt/p->inertia_s*(p->yaw_gain*v->moment_mnm+p->drift_dps+gust-v->rate);
    v->yaw+=dt*v->rate;
    v->surge+=dt*(v->thrust_n-(.3f+2.f*fabsf(v->surge))*v->surge);
    v->x+=dt*v->surge*cosf(v->yaw*MOTION_PI/180);
    v->y+=dt*v->surge*sinf(v->yaw*MOTION_PI/180);
    v->phase=fmodf(v->phase+dt*2*MOTION_PI*q[U_F],2*MOTION_PI);
}

typedef struct {
    double yaw_mae, tail_deg, depth_mae_cm, mean_hz, thrust_mn;
    float peak_deg, overshoot_deg, settle_s, peak_cm, x, y;
    unsigned saturated, clipped, rejected;
    bool lost;
} score_t;

static score_t run(const scenario_t *p,unsigned id,bool maneuver)
{
    water_result_t r={.id=id,.session=1,.plan_id=1,.wrist=WATER_OPEN,.w4_extra_um=680,
        .weight_mn=70,.task={.enabled=true,.maneuver=maneuver,.wait_s=1,.run_s=RUN_S,
        .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=45,.b_deg=40,
        .depth_kp=.68f,.depth_ki=.13f,.depth_kd=.95f,.yaw_kp=id==WATER_DIRECT?.085f:.054f,
        .yaw_kd=.0233f,.yaw_pct=100,.forward_pct=100}};
    water_work_t w={.session=r.session,.wrist=r.wrist,.w4_extra_um=r.w4_extra_um};
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&r.task);
    const unsigned channel[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.channel[j]=channel[j];c.direction[j]=-1;}
    c.center_us[2]=0;
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,r.session);
    /* Start displaced from a previously captured heading and pressure.
     * No reference changes, state resets or controller overrides in flight. */
    vehicle_t v={.depth=reference_m+(p->disturbed?.020f:0),.yaw=-p->initial_error_deg};
    m.heading_valid=m.depth_valid=true;
    m.target_yaw_deg=0;
    m.depth_target_m=reference_m;
    m.depth_raw_m=m.depth_m=v.depth;
    m.depth_raw_ms=m.depth_sample_ms=m.started_ms;
    float pressure=v.depth;
    unsigned period=p->disturbed?100:50;
    score_t s={0};
    unsigned last_outside=0;
    for(unsigned i=1;i<=TICKS;i++){
        unsigned ms=i*STEP_MS,age=ms%period;
        uint64_t now=1000+ms;
        /* Distinct conversions, beat ripple, transient pressure offset and
         * one bad conversion. Only the regular firmware pressure gate rejects. */
        if(!age){
            pressure=v.depth+.0007f*sinf(2*v.phase);
            if(p->disturbed && ms>=6000 && ms<13000)pressure+=.004f;
            if(p->disturbed && ms==12000)pressure+=.30f;
        }
        motion_depth_sample(&m,pressure,now-age,age,true);
        double half=v.yaw*MOTION_PI/360;
        double attitude[]={cos(half),0,0,sin(half)},gyro[]={0,0,v.rate*MOTION_PI/180};
        const char *err=water_advance(&w,&r,&m,now,true,attitude,gyro);
        if(err){
            fprintf(stderr,"#%u mode=%d step=%g drift=%g gain=%g tau=%g disturbed=%d extend=%d/%d ms=%u: %s\n",
                id,maneuver,p->initial_error_deg,p->drift_dps,p->yaw_gain,p->inertia_s,
                p->disturbed,p->extend_yaw,p->extend_thrust,ms,err);
            exit(1);
        }
        const float *q=m.unified.q;
        for(unsigned j=0;j<UQ_COUNT;j++)assert(isfinite(q[j]));
        assert(motion_range(q[U_F],r.task.min_hz,r.task.max_hz));
        assert(((m.unified.flags&WATER_M_ACTIVE)!=0)==maneuver);
        for(unsigned j=0;j<4;j++){
            float deg=fabsf(lroundf(m.output_us[channel[j]])-1500.f)*(j%2?.06f:.09f);
            assert(deg<=(j%2?40.f:46.f)+.05f);
        }
        assert(m.output_us[2]==0);
        if(id==WATER_COORD)water_coord_commit(&w,&r,&m); /* assumed write success */
        propagate(&v,p,q,i*dt);
        assert(isfinite(v.depth) && isfinite(v.yaw) && isfinite(v.x) && isfinite(v.y));
        float yaw=fabsf(v.yaw),cm=100*fabsf(v.depth-reference_m);
        if(yaw>5)last_outside=i;
        if(id==WATER_DIRECT)
            s.overshoot_deg=fmaxf(s.overshoot_deg,v.yaw*copysignf(1,p->initial_error_deg));
        s.yaw_mae+=yaw;
        if(i>TICKS-5000/STEP_MS)s.tail_deg+=yaw;
        s.depth_mae_cm+=cm;
        s.peak_cm=fmaxf(s.peak_cm,cm);
        s.peak_deg=fmaxf(s.peak_deg,yaw);
        s.mean_hz+=q[U_F];
        s.thrust_mn+=1000*v.thrust_n;
        s.saturated+=m.saturated;
        s.clipped+=(m.unified.flags&U_PWM_CLIPPED)!=0;
        s.lost|=m.unified.yaw_cycle.lost;
    }
    assert(m.ticks==TICKS && m.depth_rejections==(unsigned)p->disturbed);
    s.rejected=m.depth_rejections;
    s.yaw_mae/=TICKS;s.tail_deg/=5000/STEP_MS;s.depth_mae_cm/=TICKS;
    s.mean_hz/=TICKS;s.thrust_mn/=TICKS;s.x=v.x;s.y=v.y;
    /* Last entry into +/-5 deg through the end, at least 2 s. -1 = censored. */
    s.settle_s=last_outside>=TICKS-2000/STEP_MS?-1:(last_outside?last_outside+1:0)*dt;
    return s;
}

static void report(unsigned id,const scenario_t *p,bool maneuver,const score_t *s)
{
    printf("%u,%d,%g,%g,%g,%g,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
           "%.3f,%.3f,%.4f,%.4f,%.2f,%u,%u,%d\n",
           id,maneuver,p->initial_error_deg,p->drift_dps,p->yaw_gain,p->inertia_s,
           p->disturbed,p->extend_yaw,p->extend_thrust,s->yaw_mae,s->tail_deg,s->peak_deg,s->settle_s,
           s->overshoot_deg,s->depth_mae_cm,s->peak_cm,s->mean_hz,s->thrust_mn,s->x,s->y,
           100.*s->saturated/TICKS,s->clipped,s->rejected,s->lost);
}

int main(void)
{
    const float gains[]={4,8,12},inertia[]={.25f,.95f};
    const float errors[]={-90,-60,60,90},drift[]={-3,3};
    puts("task,maneuver,initial_error_deg,drift_dps,gain_dps_per_mNm,tau_s,disturbed,extend_yaw,extend_thrust,"
         "yaw_mae_deg,tail5_deg,peak_yaw_deg,settle5_s,overshoot_deg,depth_mae_cm,peak_depth_cm,"
         "mean_hz,mean_thrust_mN,x_m,y_m,saturated_pct,pwm_clipped_ticks,rejections,yaw_lost");
    for(unsigned id=WATER_DIRECT;id<=WATER_COORD;id++)
    for(unsigned linear=0;linear<=(unsigned)(id==WATER_COORD);linear++){
        unsigned pairs=0,lower_yaw=0,lower_z=0,both=0,faster=0,more_over=0,farther=0;
        unsigned unsettled[2]={0},lost[2]={0};
        float worst[2]={0};
        for(unsigned g=0;g<3;g++)for(unsigned j=0;j<2;j++)
        for(unsigned d=0;d<2;d++)for(unsigned ext=0;ext<2;ext++)
        for(unsigned k=0;k<(id==WATER_DIRECT?4u:2u);k++){
            scenario_t p={.yaw_gain=gains[g],.inertia_s=inertia[j],.disturbed=d,
                          .extend_yaw=ext,.extend_thrust=linear};
            if(id==WATER_DIRECT)p.initial_error_deg=errors[k];
            else p.drift_dps=drift[k];
            score_t s[2];
            for(unsigned mode=0;mode<2;mode++){
                s[mode]=run(&p,id,mode);
                report(id,&p,mode,&s[mode]);
                unsettled[mode]+=s[mode].settle_s<0;
                lost[mode]+=s[mode].lost;
                worst[mode]=fmaxf(worst[mode],s[mode].overshoot_deg);
            }
            pairs++;
            lower_yaw+=s[1].yaw_mae<s[0].yaw_mae;
            lower_z+=s[1].depth_mae_cm<s[0].depth_mae_cm;
            farther+=s[1].x>s[0].x;
            more_over+=s[1].overshoot_deg>s[0].overshoot_deg;
            if(s[0].settle_s>=0 && s[1].settle_s>=0){
                both++;faster+=s[1].settle_s<s[0].settle_s;
            }
        }
        fprintf(stderr,"Synthetic #%u: %u pairs; maneuver lower MAE yaw=%u depth=%u; "
                "unsettled old/new=%u/%u lost=%u/%u\n",id,pairs,lower_yaw,lower_z,
                unsettled[0],unsettled[1],lost[0],lost[1]);
        if(id==WATER_DIRECT)
            fprintf(stderr,"  faster among both settled=%u/%u; more overshoot=%u; worst old/new=%.2f/%.2f deg\n",
                    faster,both,more_over,worst[0],worst[1]);
        else fprintf(stderr,"  %s thrust beyond |W|=.20: greater along-track distance=%u/%u\n",
                     linear?"linear":"capped",farther,pairs);
    }
    return 0;
}
