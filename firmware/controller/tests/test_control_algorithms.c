#include <assert.h>
#include <stdio.h>
#include "motion_control.h"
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
    puts("PASS controller integration/antiwindup/stale IMU/reset/trim/live topology/wave bounds");
}
