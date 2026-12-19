#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "motion_control.h"
#include "pool_trial_sequence.h"

static void test_pool_trial_sequence(void)
{
    assert(pool_trial_forward_level(0)==0);
    assert(pool_trial_forward_level(29999999ULL)==0);
    assert(pool_trial_forward_level(30000000ULL)==1);
    assert(pool_trial_forward_level(59999999ULL)==1);
    assert(fabsf(pool_trial_forward_model_force(.12f,false)+.12f)<1e-6f);
    assert(fabsf(pool_trial_forward_model_force(.27f,false)+.27f)<1e-6f);
    assert(pool_trial_forward_model_force(0,false)==0);
    assert(pool_trial_forward_model_force(.12f,true)==.12f);
    assert(pool_trial_forward_model_force(.27f,true)==.27f);
    assert(fabsf(pool_trial_depth_limit_m(1)-.10f)<1e-6f);
    assert(fabsf(pool_trial_depth_limit_m(2)-.40f)<1e-6f);
    assert(fabsf(pool_trial_depth_limit_m(3)-.10f)<1e-6f);
    assert(fabsf(pool_trial_depth_limit_m(4)-.10f)<1e-6f);
    assert(!pool_trial_depth_gains_valid(0,0,0));
    assert(!pool_trial_depth_gains_valid(0,NAN,1));
    assert(pool_trial_depth_gains_valid(1,0,0));
    assert(pool_trial_depth_gains_valid(-1,2,3));
    pool_trial_sequence_t p={0};
    float target=0.0f;
    uint64_t t=1000000;
    assert(pool_trial_begin(&p,2,t,1.0f,.30f,.03f,.015f));
    for(unsigned i=0;i<999;i++) {
        t+=20000;
        assert(pool_trial_update(&p,t,true,2.0f,&target)==POOL_TRIAL_WAIT_PLACEMENT);
    }
    assert(pool_trial_update(&p,t+20000,true,2.0f,&target)==POOL_TRIAL_RUNNING);
    t+=20000;
    assert(p.stage==POOL_TRIAL_STAGE_HOLD_INITIAL && fabsf(p.reference_m-2.0f)<1e-5f);
    uint64_t stop=t+300000000ULL;
    float last=target, max_speed=0.0f, max_accel=0.0f;
    float prior_velocity=0.0f;
    for(;t<stop && p.state==POOL_TRIAL_RUNNING;t+=20000) {
        pool_trial_update(&p,t,true,2.0f,&target);
        float speed=fabsf(p.velocity_mps);
        if(speed>max_speed)max_speed=speed;
        if(fabsf(p.velocity_mps-prior_velocity)/.02f>max_accel)
            max_accel=fabsf(p.velocity_mps-prior_velocity)/.02f;
        prior_velocity=p.velocity_mps;
        if(p.stage==POOL_TRIAL_STAGE_DESCEND || p.stage==POOL_TRIAL_STAGE_HOLD_LOW)
            assert(target>=last-1e-6f);
        if(p.stage==POOL_TRIAL_STAGE_ASCEND || p.stage==POOL_TRIAL_STAGE_HOLD_HIGH)
            assert(target<=last+1e-6f);
        last=target;
    }
    assert(p.state==POOL_TRIAL_COMPLETE && p.stage==POOL_TRIAL_STAGE_FINISHED);
    assert(fabsf(p.reference_m-2.0f)<1e-4f && fabsf(target-2.0f)<1e-4f);
    assert(max_speed<=.03001f && max_accel<=.0151f);
    assert(!pool_trial_begin(&p,8,t,1.0f,.3f,.03f,.015f));
    for(unsigned id=6;id<=7;id++){
        assert(pool_trial_begin(&p,id,t,1.0f,.3f,.03f,.015f));
        assert(pool_trial_update(&p,t+20000000,true,2,&target)==POOL_TRIAL_RUNNING);
        assert(p.stage==POOL_TRIAL_STAGE_HOLD_HIGH);
        for(unsigned i=1;i<120;i++)
            assert(pool_trial_update(&p,t+20000000+i*100000,true,2,&target)==POOL_TRIAL_RUNNING);
        assert(pool_trial_update(&p,t+32000000,true,2,&target)==POOL_TRIAL_FAILED);
        assert(!strcmp(p.reason,"yaw_probe_timeout"));
    }
    assert(pool_trial_begin(&p,5,t,1.0f,.3f,.03f,.015f));
    assert(pool_trial_update(&p,t+19999999,true,2,&target)==POOL_TRIAL_WAIT_PLACEMENT);
    assert(pool_trial_update(&p,t+20000000,true,2,&target)==POOL_TRIAL_RUNNING);
    assert(p.stage==POOL_TRIAL_STAGE_HOLD_HIGH && target==2);
    for(unsigned i=1;i<300;i++)
        assert(pool_trial_update(&p,t+20000000+i*100000,true,2,&target)==POOL_TRIAL_RUNNING);
    assert(pool_trial_update(&p,t+50000000,true,2,&target)==POOL_TRIAL_FAILED);
    assert(!strcmp(p.reason,"yaw_probe_timeout"));
    assert(pool_trial_begin(&p,3,t,1.0f,.3f,.03f,.015f));
    pool_trial_update(&p,t+10000,true,1.0f,&target);
    pool_trial_fail(&p,"depth_invalid");
    assert(p.state==POOL_TRIAL_FAILED);

    pool_trial_sequence_t timing={0};
    assert(pool_trial_begin(&timing,1,1000000,POOL_TRIAL_DEFAULT_HOLD_S,.30f,.03f,.015f));
    timing.state=POOL_TRIAL_RUNNING;timing.stage=POOL_TRIAL_STAGE_HOLD_HIGH;timing.stage_start_us=2000000;
    uint64_t hold_end=timing.stage_start_us+(uint64_t)(POOL_TRIAL_DEFAULT_HOLD_S*1000000.0f);
    assert(!pool_trial_hold_done(&timing,hold_end-1));
    assert(pool_trial_hold_done(&timing,hold_end));
    assert(!pool_trial_begin(&timing,1,1000000,120.001f,.30f,.03f,.015f));
    assert(pool_trial_begin(&timing,2,1000000,POOL_TRIAL_DEFAULT_HOLD_S,.30f,.03f,.015f));
    timing.state=POOL_TRIAL_RUNNING;timing.stage=POOL_TRIAL_STAGE_HOLD_INITIAL;timing.stage_start_us=2000000;
    assert(!pool_trial_hold_done(&timing,11999999));
    assert(pool_trial_hold_done(&timing,12000000));
    assert(pool_trial_begin(&timing,3,1000000,POOL_TRIAL_DEFAULT_HOLD_S,.30f,.03f,.015f));
    timing.state=POOL_TRIAL_RUNNING;timing.stage=POOL_TRIAL_STAGE_FORWARD;timing.stage_start_us=2000000;
    assert(!pool_trial_hold_done(&timing,61999999));
    assert(pool_trial_hold_done(&timing,62000000));
    assert(pool_trial_begin(&timing,4,1000000,POOL_TRIAL_DEFAULT_HOLD_S,.30f,.03f,.015f));
    timing.state=POOL_TRIAL_RUNNING;timing.stage=POOL_TRIAL_STAGE_HOLD_INITIAL;timing.stage_start_us=2000000;
    assert(!pool_trial_hold_done(&timing,6999999));
    assert(pool_trial_hold_done(&timing,7000000));

    pool_trial_sequence_t calibration={0};
    assert(pool_trial_begin(&calibration,4,1000000,POOL_TRIAL_DEFAULT_HOLD_S,.30f,.03f,.015f));
    calibration.state=POOL_TRIAL_RUNNING;calibration.stage=POOL_TRIAL_STAGE_HOLD_INITIAL;
    calibration.reference_m=1.25f;calibration.target_m=calibration.goal_m=1.25f;
    calibration.stage_start_us=calibration.last_update_us=2000000;
    for(t=2020000;t<=7000000;t+=20000)
        pool_trial_update(&calibration,t,true,1.25f,&target);
    assert(calibration.stage==POOL_TRIAL_STAGE_DESCEND);
    assert(fabsf(calibration.goal_m-1.25f-POOL_TRIAL_CALIBRATION_TRAVEL_M)<1e-6f);
    for(t=calibration.last_update_us+20000;calibration.stage==POOL_TRIAL_STAGE_DESCEND;t+=20000)
        pool_trial_update(&calibration,t,true,1.25f,&target);
    assert(calibration.stage==POOL_TRIAL_STAGE_HOLD_LOW);
    assert(fabsf(target-1.30f)<1e-5f);
    uint64_t hold_low_end=calibration.stage_start_us+5000000;
    while(t<hold_low_end){t+=20000;pool_trial_update(&calibration,t,true,1.25f,&target);}
    t+=20000;pool_trial_update(&calibration,t,true,1.25f,&target);
    assert(calibration.stage==POOL_TRIAL_STAGE_ASCEND);
    for(t=calibration.last_update_us+20000;calibration.stage==POOL_TRIAL_STAGE_ASCEND;t+=20000)
        pool_trial_update(&calibration,t,true,1.25f,&target);
    assert(calibration.stage==POOL_TRIAL_STAGE_HOLD_HIGH);
    assert(fabsf(target-calibration.reference_m)<1e-5f);
    uint64_t hold_high_end=calibration.stage_start_us+5000000;
    while(t<hold_high_end){t+=20000;pool_trial_update(&calibration,t,true,1.25f,&target);}
    t+=20000;
    assert(pool_trial_update(&calibration,t,true,1.25f,&target)==POOL_TRIAL_COMPLETE);
}

int main(void) {
    motion_config_t c=motion_defaults();controller_state_t s={0};
    float rpy[3]={0},rate[3]={0},out[3];
    c.controller_id=1;c.rate_target_dps[0]=100;c.rate_p[0]=0;c.rate_i[0]=1;c.rate_imax[0]=5;
    for(unsigned k=0;k<1000;k++)controller_step(&c,&s,.02f,rpy,rate,0,false,out);
    assert(fabsf(s.i[0]-5)<1e-5 && out[0]==5);
    c.rate_target_dps[0]=-100;controller_step(&c,&s,.02f,rpy,rate,0,true,out);
    assert(s.i[0]<5); /* Saturation allows unwinding, never further accumulation. */
    controller_reset(&s);c.rate_target_dps[0]=100;c.control_limit_us=1;
    for(unsigned k=0;k<1000;k++)controller_step(&c,&s,.02f,rpy,rate,0,false,out);
    assert(fabsf(out[0])<=1 && s.i[0]==0);
    c=motion_defaults();c.stabilize=true;c.controller_id=2;c.rate_i[0]=1;c.target_roll_deg=10;
    motion_snapshot_t m;motion_begin(&m,&c,0,1);double q[4]={1,0,0,0},g[3]={0};
    assert(motion_advance(&m,20,true,q,g));assert(m.correction_us[0]>0);
    assert(motion_advance(&m,40,false,q,g));assert(m.correction_us[0]==0 && !m.controller.initialized);
    assert(motion_advance(&m,60,true,q,g));assert(m.controller.initialized);
    float phase=m.phase_rad;motion_config_t update=c;update.amplitude_us=80;
    assert(parameter_live_compatible(&c,&update));update.channel[0]=4;assert(!parameter_live_compatible(&c,&update));
    assert(m.phase_rad==phase);
    c=motion_defaults();c.trim_us[0]=200;c.min_us[0]=1600;c.max_us[0]=1800;
    assert(motion_config_valid(&c));motion_begin(&m,&c,0,1);assert(m.output_us[0]==1700);
    c.trim_us[0]=500;assert(!motion_config_valid(&c));
    c=motion_defaults();c.waveform_id=1;c.stroke_fraction=.2f;
    for(unsigned k=0;k<10000;k++)assert(fabsf(generator_wave(&c,k*.01f))<=1.00001f);
    c.stroke_fraction=0;assert(!motion_config_valid(&c));
    c=motion_defaults();c.controller_id=0;c.stabilize=true;c.depth_hold=true;
    c.depth_kp_us_per_m=100;c.depth_ki_us_per_m_s=0;c.depth_kd_us_per_mps=0;
    motion_begin(&m,&c,0,2);m.depth_valid=true;m.depth_target_m=1.0f;m.depth_m=1.2f;m.depth_error_m=.2f;
    assert(motion_advance(&m,20,true,q,g));assert(fabsf(m.depth_correction_us-20)<1e-4f);
    c.depth_kp_us_per_m=-100;motion_begin(&m,&c,0,3);m.depth_valid=true;m.depth_error_m=.2f;
    assert(motion_advance(&m,20,true,q,g));assert(fabsf(m.depth_correction_us+20)<1e-4f);
    c.depth_kp_us_per_m=0;c.depth_kd_us_per_mps=100;motion_begin(&m,&c,0,7);m.depth_valid=true;m.depth_rate_mps=.2f;
    assert(motion_advance(&m,20,true,q,g));assert(fabsf(m.depth_correction_us-20)<1e-4f);
    c.depth_kd_us_per_mps=0;
    c.depth_kp_us_per_m=1000;motion_begin(&m,&c,0,4);m.depth_valid=true;m.depth_error_m=.2f;
    assert(motion_advance(&m,20,true,q,g));assert(fabsf(m.depth_correction_us-200.0f)<1e-4f);
    c.depth_kp_us_per_m=0;c.depth_ki_us_per_m_s=20;
    for(unsigned i=0;i<4;i++){c.min_us[i]=c.center_us[i];c.max_us[i]=c.center_us[i];}
    motion_begin(&m,&c,0,5);m.depth_valid=true;m.depth_error_m=.2f;
    assert(motion_advance(&m,20,true,q,g));float integral=m.depth_integral_m_s;assert(m.saturated);
    assert(motion_advance(&m,40,true,q,g));assert(m.depth_integral_m_s==integral);
    motion_begin(&m,&c,0,6);assert(!motion_advance(&m,20,true,q,g));
    assert(strcmp(m.reason,"motion_depth_stale")==0);
    test_pool_trial_sequence();
    puts("PASS controller integration/antiwindup/stale IMU/reset/trim/live topology/wave bounds");
}
