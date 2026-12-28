/* 200 Hz host feedback injection. No actuator IO or simulated fluid force. */
#include <assert.h>
#include <stdio.h>
#include "r66_wrist_assist.h"

static r66_wrist_profile_t profile;
static const double level[]={1,0,0,0},still[]={0,0,0};

typedef struct {
    water_work_t w;
    water_result_t r;
    motion_snapshot_t m;
    r66_wrist_assist_t a;
    r66_wrist_permit_t permit;
    float position,dz;
    unsigned period;
} rig_t;

static rig_t make(bool maneuver,unsigned forward,float dz)
{
    rig_t b={.w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680},
        .r={.id=WATER_COORD,.plan_id=1,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
            .task={.enabled=true,.log_enabled=true,.maneuver=maneuver,.wait_s=20,.run_s=8,
                .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=45,.b_deg=40,.depth_kp=.68f,
                .depth_kd=.95f,.depth_ki=.13f,.yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100,
                .forward_pct=forward}},
        .permit={.empty_confirmed=true,.power_ok=true},.dz=dz,.period=20};
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&b.r.task);
    const unsigned ch[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=ch[j];}
    c.center_us[2]=0;
    motion_begin(&b.m,&c,1000,1);
    b.m.depth_target_m=.20f;
    b.m.depth_m=.20f+dz;
    b.m.depth_sample_ms=b.m.depth_raw_ms=1000;
    b.m.heading_valid=b.m.depth_valid=true;
    assert(r66_wrist_assist_begin(&b.a,&b.w,&profile,b.m.updated_ms));
    return b;
}

static void tick(rig_t *b,float dz,float yaw)
{
    motion_snapshot_t *m=&b->m;
    uint64_t now=m->updated_ms+5;
    double q[]={cos(yaw*MOTION_PI/360),0,0,sin(yaw*MOTION_PI/360)};
    b->dz+=unified_clip(dz-b->dz,-.0005f,.0005f);
    unsigned age=(now-1000)%b->period;
    motion_depth_sample(m,m->depth_target_m+b->dz,now-age,age,true);
    float cmd=b->a.wrist.command,trim=m->unified.depth_integral_force,phase=m->unified.phase;
    r66_coord_estimate_t previous=b->w.adaptive.estimate;
    b->position+=.125f*(cmd-b->position);
    r66_wrist_feedback_t f={now,b->position,true};
    const char *err=r66_wrist_assist_advance(&b->a,b->permit,f,&b->w,&b->r,m,now,true,q,still);
    if(err)fprintf(stderr,"at %llu ms: %s\n",(unsigned long long)now,err);
    assert(!err);
    water_coord_commit(&b->w,&b->r,m);
    assert(m->output_us[2]==0 && b->w.plant->wrist==WATER_OPEN);
    assert(fabsf(m->unified.phase-fmodf(phase+2*MOTION_PI*m->current_frequency_hz*.005f,2*MOTION_PI))<.00001f);
    assert(m->unified.allocation_evaluations<=WATER_COORD_MAX_EVAL);
    assert(water_angles_within(b->w.coord_limit_deg,m->unified.angles_deg));
    assert(motion_range(b->a.wrist.command-cmd,-profile.open_per_s*.005f-.00001f,
                        profile.close_per_s*.005f+.00001f));
    if(cmd || b->a.wrist.command || b->a.phase==WA_OPEN)
        assert(b->w.transient && b->w.coord_limit_deg==profile.swept_a_deg);
    if(b->w.transient){
        assert(!b->w.adaptive.started && !b->w.adaptive.lift.n && !b->w.adaptive.yaw.n);
        assert(!memcmp(&previous,&b->w.adaptive.estimate,sizeof previous));
        assert(trim==m->unified.depth_integral_force);
    }
}

static void run(rig_t *b,unsigned ticks,float dz,float yaw)
{ for(unsigned i=0;i<ticks;++i)tick(b,dz,yaw); }

static void until(rig_t *b,r66_assist_phase_t phase)
{
    for(unsigned i=0;i<800 && b->a.phase!=phase;++i)tick(b,b->dz,0);
    if(b->a.phase!=phase)fprintf(stderr,"phase=%d expected=%d up=%.1f gap=%.1f blocks=%u\n",
        b->a.phase,phase,b->m.unified.target[2]*1000,b->w.capacity_error*1000,b->a.blocks);
    assert(b->a.phase==phase);
}

static void pulse(bool maneuver,unsigned forward)
{
    float deep=maneuver?.18f:.28f;
    rig_t b=make(maneuver,forward,deep);
    b.period=forward?40:20;
    until(&b,WA_PREPARE);
    uint64_t request=b.m.updated_ms;
    assert(request>=1000+750+b.a.tuning.confirm_ms-b.period && !b.a.wrist.command);
    b.w.adaptive.estimate.yaw_updates=1;
    b.w.adaptive.estimate.yaw_gain_dps=15.25f;
    until(&b,WA_CLOSE);
    assert(b.a.pulses==1 && b.a.wrist.view.endpoint==WATER_OPEN);
    assert(b.a.swept_ms>request && b.m.depth_sample_ms>b.a.swept_ms && b.a.wrist.sample_ms>b.a.swept_ms);
    uint64_t start=b.m.updated_ms;
    printf("mode=%d forward=%u%% prepare=%llu close=%llu up=%.2f gap=%.2f mN equivalent\n",
           maneuver,forward,(unsigned long long)(request-1000),(unsigned long long)(start-1000),
           1000*b.m.unified.target[2],1000*b.w.capacity_error);
    until(&b,WA_HOLD);
    assert(b.a.wrist.view.endpoint==WATER_FOLDED && b.a.wrist.command==1);
    until(&b,WA_OPEN);
    assert(b.m.updated_ms-b.a.held_ms>=b.a.tuning.hold_ms);
    until(&b,WA_OBSERVE);
    assert(b.a.wrist.view.endpoint==WATER_OPEN && b.a.wrist.command==0 && b.w.transient);
    until(&b,WA_LOCKED);
    assert(b.a.observed_beats>=1);
    run(&b,1400,deep,0);
    assert(b.a.pulses==1 && b.a.phase==WA_LOCKED && !b.w.transient && b.w.adaptive.started);
    assert(b.w.coord_limit_deg==46 && b.w.adaptive.estimate.yaw_updates==1);
    run(&b,1200,0,0);
    assert(b.a.phase==WA_READY && b.a.pulses==1);
    run(&b,1000,deep,0);
    assert(b.a.pulses==2);
}

static unsigned blocks(const rig_t *b)
{ return r66_assist_blocks(&b->a,b->permit,&b->w,&b->r,&b->m); }

static void gates(void)
{
    rig_t b=make(true,100,.18f);
    run(&b,208,.18f,0);
    assert(!blocks(&b) && b.a.samples>=3 && !b.a.pulses);
    b.m.unified.target[2]=.070f;
    b.w.capacity_error=0;
    assert(!blocks(&b));
    b.m.depth_rate_mps=-.025f;
    assert(blocks(&b)==WA_RISING);
    b.m.depth_rate_mps=0;
    b.m.depth_error_m=.159f;
    assert(blocks(&b)==WA_TRAVEL);
    b.m.depth_error_m=.16f;
    b.m.depth_m=.075f;
    assert(blocks(&b)==WA_TRAVEL);
    b.m.depth_m=.26f;
    b.m.body_rpy_deg[0]=16;
    assert(blocks(&b)==WA_MOTION);
    b.m.body_rpy_deg[0]=0;
    b.m.unified.yaw_cycle.lost=true;
    assert(blocks(&b)==WA_STEERING);
    b.m.unified.yaw_cycle.lost=false;
    b.m.unified.flags|=WATER_M_BRAKE;
    assert(blocks(&b)==WA_STEERING);
    b.m.unified.flags&=~WATER_M_BRAKE;
    b.permit.deadline_ms=b.m.updated_ms+1000;
    assert(blocks(&b)==WA_TIME);
    b.permit.deadline_ms=0;
    b.m.depth_rejected=true;
    assert(blocks(&b)==WA_PRESSURE);
    b.m.depth_rejected=false;
    b.m.depth_sample_ms=b.m.updated_ms-121;
    assert(blocks(&b)==WA_PRESSURE);
    r66_wrist_assist_t a={0};
    for(unsigned i=0;i<200;++i)assert(!r66_assist_confirm(&a,true,true,500));
    assert(a.samples==1);
    assert(!r66_assist_confirm(&a,true,false,550) && a.samples==1);
    assert(!r66_assist_confirm(&a,false,false,560) && !a.samples);
    b=make(true,100,.12f);
    b.a.tuning.enter_m=.08f;
    run(&b,208,.12f,0);
    b.permit.power_ok=false;
    tick(&b,.12f,0);
    assert(!b.a.samples);
    b.permit.power_ok=true;
    run(&b,55,.12f,0);
    assert(b.a.phase==WA_READY);
    run(&b,300,.12f,45);
    assert(b.a.phase==WA_READY && !b.a.pulses && b.a.blocks&WA_STEERING);
    puts("PASS depth threshold, surface/rise, pressure freshness, steering and continuous dwell");
}

static void retry(void)
{
    rig_t b=make(true,0,.16f);
    r66_wrist_depth_t t=r66_wrist_depth_defaults();
    t.enter_m=.08f;t.max_strokes=2;t.interval_ms=2400;t.hold_ms=225;
    assert(r66_wrist_assist_configure(&b.a,&b.w,&profile,t,1000));
    t.reset_m=t.enter_m;
    assert(!r66_wrist_assist_configure(&b.a,&b.w,&profile,t,1000));
    until(&b,WA_CLOSE);
    until(&b,WA_OBSERVE);
    rig_t stalled=b;
    run(&stalled,1500,.16f,0);
    assert(stalled.a.pulses==1 && stalled.a.phase==WA_LOCKED);
    run(&b,475,.13f,0);
    assert(b.a.pulses==1 && b.a.phase==WA_LOCKED);
    rig_t aborted=b;
    until(&aborted,WA_PREPARE);
    aborted.permit.grip_requested=true;
    tick(&aborted,.13f,0);
    assert(aborted.a.phase==WA_LOCKED && aborted.a.pulses==1);
    until(&b,WA_CLOSE);
    assert(b.a.pulses==2);
    run(&b,1400,.10f,0);
    assert(b.a.pulses==2 && b.a.phase==WA_LOCKED);
    run(&b,900,0,0);
    assert(b.a.phase==WA_READY && !b.a.burst);
    b=make(true,0,-.15f);
    run(&b,1200,-.15f,0);
    assert(!b.a.pulses);
    puts("PASS shallow veto, verified improvement before retry, interval, stroke cap and hysteresis");
}

static void priorities(void)
{
    rig_t b=make(true,100,.085f);
    b.a.tuning.enter_m=.08f;
    until(&b,WA_CLOSE);
    assert(b.w.maneuver_forward==0);
    run(&b,240,0,0);
    assert(b.w.transient && b.w.maneuver_forward>.90f && b.m.unified.target[4]>0);
    run(&b,40,0,45);
    assert(b.w.transient && b.w.maneuver_turn && b.m.unified.target[4]==0);
    assert(b.m.unified.target[3]<0 && b.m.unified.q[U_EQ]<0 && !b.w.turn_assist);
    run(&b,365,0,0);
    assert(b.a.pulses==1 && b.a.phase==WA_LOCKED && b.a.wrist.command==0);
    run(&b,600,0,0);
    assert(b.a.phase==WA_READY);
    puts("PASS depth recovery restores cruise during pulse; a turn retains K and suppresses cruise");
}

static void expect_stop(rig_t b,r66_wrist_feedback_t f,const char *reason)
{
    uint64_t t=b.m.updated_ms;
    float last=b.a.wrist.command;
    const char *err=r66_wrist_assist_advance(&b.a,b.permit,f,&b.w,&b.r,&b.m,t+5,true,level,still);
    assert(err && !strcmp(err,reason) && b.m.updated_ms==t && b.a.wrist.command==last);
    assert(b.a.phase==WA_FAULT);
    assert(r66_wrist_assist_advance(&b.a,b.permit,f,&b.w,&b.r,&b.m,t+5,true,level,still));
}

static void faults(void)
{
    rig_t b=make(true,100,.20f);
    until(&b,WA_PREPARE);
    rig_t cancel=b;
    cancel.permit.grip_requested=true;
    run(&cancel,400,.20f,0);
    assert(cancel.a.phase==WA_READY && !cancel.a.pulses && !cancel.a.wrist.command);
    cancel=b;
    tick(&cancel,.20f,40);
    assert(cancel.a.phase==WA_READY && !cancel.a.pulses);
    until(&b,WA_CLOSE);
    run(&b,40,.20f,0);
    r66_wrist_feedback_t f={b.m.updated_ms,b.position,true};
    cancel=b;
    cancel.permit.power_ok=false;
    expect_stop(cancel,f,"wrist_interlock");
    f.fins_clear=false;
    expect_stop(b,f,"wrist_sweep");
    f.fins_clear=true;
    f.sample_ms-=profile.max_age_ms;
    expect_stop(b,f,"wrist_feedback");
    f.sample_ms=b.m.updated_ms;
    f.position=1;
    expect_stop(b,f,"wrist_tracking");
    until(&b,WA_HOLD);
    f=(r66_wrist_feedback_t){b.m.updated_ms,b.position,true};
    cancel=b;
    cancel.permit.empty_confirmed=false;
    expect_stop(cancel,f,"wrist_interlock");
    b.permit.grip_requested=true;
    expect_stop(b,f,"wrist_interlock");
    b=make(true,100,0);
    f=(r66_wrist_feedback_t){1000,0,true};
    b.r.task.fast_stroke=true;
    b.r.task.stroke_ratio=2;
    b.r.task.lift_ratio=1.5f;
    expect_stop(b,f,"water_task");
    b=make(true,100,0);
    b.r.id=WATER_DIRECT;
    expect_stop(b,f,"water_task");
    b=make(true,100,0);
    assert(!strcmp(water_advance_context(&b.w,&b.r,&b.m,1005,true,level,still,&b.a.wrist.view),"water_task"));
    puts("PASS pre-motion cancel, interlocks, feedback faults and unsupported modes");
}

int main(void)
{
    profile=r66_wrist_preview_profile(300,1600);
    gates();
    retry();
    priorities();
    faults();
    for(unsigned mode=0;mode<2;++mode){
        pulse(mode,0);
        pulse(mode,100);
    }
    puts("PASS single wrist pulse, transient isolation, rearm");
    return 0;
}
