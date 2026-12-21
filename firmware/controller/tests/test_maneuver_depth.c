/* Host-only pressure and issued-effort fixtures. No hardware or lift calibration. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

typedef struct {
    water_work_t w;
    water_result_t r;
    motion_snapshot_t m;
} trial_t;

static trial_t trial(unsigned id)
{
    trial_t t={.r={.id=id,.plan_id=1,.weight_mn=70,.task={
        .enabled=true,.maneuver=true,.min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=45,.b_deg=40,
        .depth_kp=WATER_KP,.depth_ki=WATER_KI,.depth_kd=WATER_KD}}};
    t.w.depth.elapsed=6;
    t.m.depth_target_m=.082f;
    t.m.depth_valid=true;
    t.m.config.unified_net_weight_n=.070f;
    water_gains(&t.m.config,&t.r.task);
    t.m.unified.ramp=t.m.unified.q[U_F]=1;
    return t;
}

static void sample(trial_t *t,float z,unsigned ms)
{
    motion_snapshot_t *m=&t->m;
    m->depth_sample_ms+=ms;
    m->depth_m=m->depth_target_m+z;
    m->depth_error_m=z;
    m->unified.flags=0;
    water_depth_demand(&t->w,&t->r,m,t->r.task.min_hz,t->r.task.max_hz);
    assert(m->depth_target_m==.082f);
    assert(motion_range(t->w.depth.hz_goal,t->r.task.min_hz,t->r.task.max_hz));
    assert(motion_range(m->depth_target_rate_mps,-.035f,.030f));
}

static void legacy(void)
{
    const unsigned ids[]={WATER_HOLD,WATER_FORWARD,WATER_DIRECT,WATER_COORD,WATER_DIRECT};
    for(unsigned i=0;i<sizeof ids/sizeof ids[0];i++){
        trial_t t=trial(ids[i]);
        if(i==2 || i==3)t.r.task.maneuver=false;
        if(i==4)t.r.plan_id=0;
        t.w.maneuver_turn=true;
        t.w.maneuver_floor=1.4f;
        sample(&t,.15f,100);
        assert(t.m.depth_target_rate_mps==0);
        assert(fabsf(t.m.unified.target[2]-(.070f+WATER_KP*.15f))<1e-6f);
        assert(!t.w.online.beat.bad_depth);
    }
}

static void disturbance(void)
{
    /* A slow drift on the ceiling used to move +27.5 mN toward +87.5 mN.
     * A clean beat after release must not inherit it as a new payload. */
    trial_t t=trial(WATER_DIRECT);
    t.m.unified.depth_integral_force=.0275f;
    t.m.unified.q[U_F]=1.5f;
    for(int i=0;i<370;i++){
        sample(&t,.27f+.0004f*i,100);
        water_online_step(&t.w.online,&t.w.depth,&t.r,&t.m,.1f,0,i%7==6);
        assert(t.r.trim_n==.0275f && t.m.unified.depth_integral_force==.0275f);
        assert(t.w.depth.hz_goal==1.5f && (t.m.unified.flags&U_FORCE_LIMITED));
    }
    t=trial(WATER_DIRECT);
    t.m.unified.q[U_F]=.8f;
    for(int i=0;i<30;i++){
        sample(&t,-.04f-.0005f*i,100);
        water_online_step(&t.w.online,&t.w.depth,&t.r,&t.m,.1f,0,i%12==11);
        assert(t.m.unified.depth_integral_force==0);
    }
    /* Separate requested and actually issued saturation during slew. */
    t=trial(WATER_DIRECT);
    t.m.unified.q[U_F]=1.5f;
    for(int i=0;i<10;i++)sample(&t,.010f,100);
    assert(t.w.depth.hz_goal<1.5f && t.r.trim_n==0 && t.w.online.beat.bad_depth);
    t.m.unified.q[U_F]=1;
    sample(&t,.010f,0);
    assert(t.r.trim_n==0);
    t.m.depth_rejected=true;
    sample(&t,2,100);
    assert(t.r.trim_n==0 && t.w.depth.stamp[9]==1 && t.w.depth.dz<.011f);
    t.m.depth_rejected=false;
    sample(&t,.010f,150);
    assert(t.r.trim_n==0);
    sample(&t,.010f,100);
    assert(t.r.trim_n>0);
}

static void turns(void)
{
    for(int mode=0;mode<3;mode++){
        trial_t t=trial(mode?WATER_COORD:WATER_DIRECT);
        t.r.task.forward_pct=mode==2?60:0;
        t.w.maneuver_turn=true;
        t.w.maneuver_floor=1.25f;
        t.m.body_rpy_deg[0]=45;
        t.m.unified.q[U_F]=1.25f;
        for(int i=0;i<10;i++)sample(&t,.02f+i*.0005f,100);
        assert(t.r.trim_n==0 && t.w.depth.hz_goal<1.25f);
        assert(t.m.unified.target[2] <= (mode?.059f:.0821f));
        if(!mode){
            t.w.plant=r66_plant(WATER_OPEN);
            t.w.effort_scale=water_coord_scale(t.w.plant);
            t.w.coord_limit_deg=46;
            assert(water_maneuver_allocate(&t.w,&t.r,&t.m));
            assert(t.m.unified.goal[U_F]>=1.25f && t.m.unified.goal[U_A]<=t.r.task.a_deg);
            assert(fabsf(t.w.capacity_error)<.003f);
            /* The last pressure update of a contaminated beat is clean. */
            t.w.maneuver_turn=false;
            t.w.maneuver_floor=0;
            t.m.config.unified_depth_ki=0;
            sample(&t,.025f,100);
            water_online_step(&t.w.online,&t.w.depth,&t.r,&t.m,1,0,true);
            assert(t.r.trim_n==0);
            for(int i=1;i<=10;i++)sample(&t,.025f+i*.0005f,100);
            water_online_step(&t.w.online,&t.w.depth,&t.r,&t.m,1,0,true);
            assert(t.r.trim_n>0 && t.r.trim_n<=.003f);
        }else{
            t.w.maneuver_turn=false;
            t.w.maneuver_floor=mode==2?1.4f:0;
            t.w.capacity_error=.004f;
            sample(&t,.025f,100);
            assert(t.r.trim_n==0);
            t.w.capacity_error=0;
            t.m.unified.residual[2]=.004f;
            sample(&t,.0255f,100);
            assert(t.r.trim_n==0);
            t.m.unified.residual[2]=-.004f;
            sample(&t,.026f,100);
            assert(t.r.trim_n>0);
        }
        t=trial(mode?WATER_COORD:WATER_DIRECT);
        t.w.maneuver_turn=true;
        t.w.maneuver_floor=1.4f;
        sample(&t,-.065f,100);
        assert(t.w.depth.hz_goal<1 && t.m.depth_target_rate_mps>0);
        t.w.depth=(r66_closed_t){.elapsed=6};
        sample(&t,.25f,100);
        assert(t.w.depth.hz_goal==1.5f && t.m.depth_target_rate_mps<-.03f);
    }
}

/* Simplified vertical mass and drag, initially displaced from target.
 * Check the release and approach, not just a clamp on the logged reference. */
static void recovery(float start,float load,float trim)
{
    trial_t t=trial(WATER_DIRECT);
    float z=start,v=0,phase=0,peak=0,shallow=z;
    t.m.unified.depth_integral_force=trim;
    t.m.unified.q[U_F]=z>0?1.5f:.8f;
    for(int i=0;i<600;i++){
        sample(&t,z,100);
        float *hz=&t.m.unified.q[U_F];
        *hz+=unified_clip(t.w.depth.hz_goal-*hz,-.05f,.05f);
        phase+=.1f*(*hz);
        water_online_step(&t.w.online,&t.w.depth,&t.r,&t.m,.1f,0,phase>=1);
        if(phase>=1)phase-=1;
        v+=.1f*(load-water_effort(*hz)-(.45f+3.5f*fabsf(v))*v);
        z+=.1f*v;
        peak=fmaxf(peak,-v);
        shallow=fminf(shallow,z);
    }
    printf("synthetic %.1f mN: peak ascent %.2f cm/s min error %.2f cm tail %.2f cm\n",
           1000*load,100*peak,100*shallow,100*z);
    assert(peak<.05f && shallow>=fminf(start,-.015f) && fabsf(z)<.005f);
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    legacy();
    disturbance();
    turns();
    recovery(.4f,.0975f,.0275f);
    recovery(.4f,.130f,0);
    recovery(.4f,.070f,-.012f);
    recovery(-.075f,.050f,.0848f);
    puts("PASS maneuver depth: gating, pressure, saturation, turns, coordinated residual, recovery");
    return 0;
}
