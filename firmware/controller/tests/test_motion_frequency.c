#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <float.h>
#include "motion_control.h"
static void test_pool_overlay(void){
    motion_config_t c=motion_defaults();c.frequency_hz=.75f;c.inertial_assist=false;
    for(unsigned i=0;i<4;i++)c.channel[i]=i;
    motion_snapshot_t s;double q[4]={1,0,0,0},g[3]={0,0,0};
    motion_begin(&s,&c,1000,7);s.parameter_revision=3;
    assert(motion_advance(&s,1010,true,q,g));float phase=s.phase_rad;
    assert(!motion_pool_request(&s,8,3,1010,1020,.80f));
    assert(!motion_pool_request(&s,7,4,1010,1020,.80f));
    assert(!motion_pool_request(&s,7,3,1010,1020,.86f));
    assert(!motion_pool_request(&s,7,3,999,1010,.80f));
    assert(!motion_pool_request(&s,7,3,1011,1010,.80f));
    assert(!motion_pool_request(&s,7,3,1010,1361,.80f));
    assert(motion_pool_request(&s,7,3,1010,1020,.80f));
    assert(!motion_pool_request(&s,7,3,1010,1025,.82f));
    assert(s.phase_rad==phase && s.config.frequency_hz==.75f && s.parameter_revision==3);
    assert(motion_advance(&s,1030,true,q,g) && s.current_frequency_hz==.80f);
    assert(motion_advance(&s,2010,true,q,g) && s.current_frequency_hz==.75f && s.active && s.pool_expired);
    assert(!motion_pool_request(&s,7,3,2011,2012,.8f));
    motion_begin(&s,&c,2100,8);s.parameter_revision=4;assert(motion_advance(&s,2110,true,q,g));
    assert(motion_pool_request(&s,8,4,2110,2110,.8f));
    assert(motion_set_frequency(&s,.70f) && s.pool_expired);
    assert(motion_advance(&s,2130,true,q,g) && s.current_frequency_hz==.70f);
    motion_begin(&s,&c,2200,9);s.parameter_revision=5;assert(motion_advance(&s,2210,true,q,g));
    for(uint64_t t=2210;t<62210;t+=500)assert(motion_pool_request(&s,9,5,t,t,.8f));
    assert(!motion_pool_request(&s,9,5,62210,62210,.8f));
    c.channel[0]=4;motion_begin(&s,&c,65000,10);s.imu_valid=true;
    assert(!motion_pool_request(&s,10,0,65010,65010,.75f));
}
static void test_identification_frequency_lock(void){
    for(unsigned mode=U_IDENTIFICATION_FIXED;mode<=U_IDENTIFICATION_DEPTH;mode++) {
        motion_config_t c=motion_defaults();
        c.controller_id=3;c.stabilize=true;c.depth_hold=mode==U_IDENTIFICATION_DEPTH;
        c.unified_adaptation=false;c.unified_identification_mode=mode;
        c.frequency_hz=.75f;
        for(unsigned i=0;i<4;i++)c.channel[i]=i;
        assert(motion_config_valid(&c));
        motion_snapshot_t s;motion_begin(&s,&c,1000,7);
        s.parameter_revision=3;s.imu_valid=true;s.phase_rad=.5f;
        motion_snapshot_t before=s;
        assert(!motion_set_frequency(&s,.80f));
        assert(memcmp(&s,&before,sizeof s)==0);
        assert(!motion_pool_request(&s,7,3,1010,1020,.80f));
        assert(memcmp(&s,&before,sizeof s)==0);
    }
    puts("PASS identification rejects live frequency and overlay updates without state changes");
}
int main(void){
    test_pool_overlay();
    test_identification_frequency_lock();
    motion_config_t c=motion_defaults();c.frequency_hz=5;c.amplitude_us=300;c.twist_us=200;
    c.target_roll_deg=80;c.center_us[0]=1000;assert(motion_config_valid(&c));
    motion_snapshot_t s;motion_begin(&s,&c,1000,1);
    double q[4]={1,0,0,0},g[3]={0,0,0};
    assert(motion_advance(&s,1020,true,q,g));float phase=s.phase_rad;
    assert(motion_set_frequency(&s,8));assert(s.phase_rad==phase);
    assert(motion_advance(&s,1040,true,q,g));assert(s.current_frequency_hz==8);
    assert(fabsf(s.phase_rad-fmodf(phase+2*MOTION_PI*8*.02f,2*MOTION_PI))<.0001f);
    assert(motion_advance(&s,70000,false,q,g));assert(s.active && !s.deadline_ms && !s.end_ms);
    for(unsigned i=0;i<5;i++)assert(s.output_us[i]>=0 && s.output_us[i]<=4096);
    assert(!motion_set_frequency(&s,0));assert(!motion_set_frequency(&s,NAN));
    c=motion_defaults();c.channel[0]=4;c.channel[1]=3;c.channel[2]=1;c.channel[3]=0;
    c.amplitude_us=100;c.twist_us=80;assert(motion_config_valid(&c));
    motion_begin(&s,&c,0,4);assert(motion_advance(&s,200,true,q,g));
    assert(s.output_us[2]==c.center_us[2]);assert(s.output_us[4]!=c.center_us[4]);
    c=motion_defaults();c.frequency_hz=FLT_MAX;
    motion_begin(&s,&c,0,2);
    assert(!motion_advance(&s,1000,true,q,g));
    assert(strcmp(s.reason,"motion_numeric_fault")==0);
    c=motion_defaults();c.controller_id=0;c.stabilize=true;c.kp_roll=FLT_MAX;c.target_roll_deg=FLT_MAX;
    motion_begin(&s,&c,0,3);
    assert(!motion_advance(&s,20,true,q,g));
    assert(strcmp(s.reason,"motion_numeric_fault")==0);
    puts("unrestricted frequency, continuous phase, manual stop timing, hardware PWM range: passed");
    return 0;
}
