#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <float.h>
#include "motion_control.h"
int main(void){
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
    c=motion_defaults();c.frequency_hz=FLT_MAX;
    motion_begin(&s,&c,0,2);
    assert(!motion_advance(&s,1000,true,q,g));
    assert(strcmp(s.reason,"motion_numeric_fault")==0);
    c=motion_defaults();c.stabilize=true;c.kp_roll=FLT_MAX;c.target_roll_deg=FLT_MAX;
    motion_begin(&s,&c,0,3);
    assert(!motion_advance(&s,20,true,q,g));
    assert(strcmp(s.reason,"motion_numeric_fault")==0);
    puts("unrestricted frequency, continuous phase, manual stop timing, hardware PWM range: passed");
    return 0;
}
