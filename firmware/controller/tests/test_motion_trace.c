#include <stdio.h>
#include "motion_control.h"
int main(void)
{
    puts("[");
    for(unsigned scenario=0;scenario<12;scenario++) {
        /* This trace qualifies the legacy/browser generator only. Unified
         * allocation has its own C and closed-loop tests. */
        motion_config_t c=motion_defaults();c.controller_id=0;
        if(scenario>0)c.stabilize=true;
        if(scenario==2){c.amplitude_us=80;c.twist_us=60;c.bias_us=40;c.slew_us_s=60;c.center_us[0]=1550;}
        if(scenario==3){c.channel[0]=4;c.channel[1]=3;c.channel[2]=1;c.channel[3]=0;c.direction[1]=-1;c.frequency_hz=1.3f;}
        if(scenario==5){c.frequency_hz=1.3f;c.frequency_slew_hz_s=1;}
        if(scenario==4){c.target_roll_deg=5;c.target_pitch_deg=-3;}
        if(scenario==5){c.target_roll_deg=-4;c.target_pitch_deg=7;}
        if(scenario>=6){c.controller_id=(scenario%2)?2:1;c.rate_target_dps[0]=15;c.rate_target_dps[1]=-10;
            c.rate_i[0]=.1f;c.rate_i[1]=.2f;c.rate_d[0]=.02f;c.rate_ff[0]=.05f;
            c.target_roll_deg=5;c.target_pitch_deg=3;c.logical_gain[1]=.8f;c.phase_deg[3]=30;
            if(scenario>=8){c.waveform_id=1;c.stroke_fraction=.2f;}
            if(scenario>=10){c.trim_us[0]=200;c.min_us[0]=1690;c.max_us[0]=1710;c.rate_imax[0]=2;}}
        double a=10*MOTION_PI/360,b=-5*MOTION_PI/360;
        double q[4]={cos(a)*cos(b),sin(a)*cos(b),cos(a)*sin(b),-sin(a)*sin(b)};
        double gyro[3]={MOTION_PI/180,2*MOTION_PI/180,-3*MOTION_PI/180};
        motion_snapshot_t s;motion_begin(&s,&c,0,1);
        if(scenario)puts(",");
        puts("[");
        for(unsigned k=1;k<=200;k++) {
            if(scenario==4) {
                if(k==21)motion_set_frequency(&s,1.5f);
                if(k==91)motion_set_frequency(&s,.1f);
                if(k==151)motion_set_frequency(&s,.603f);
            }
            if(scenario==5) {
                if(k==1)motion_set_frequency(&s,.1f);
                if(k==81)motion_set_frequency(&s,1.5f);
                if(k>=131 && k<=160)motion_set_frequency(&s,k%2?.1f:1.5f);
            }
            s.deadline_ms=k*20+800;
            if(!motion_advance(&s,k*20,true,q,gyro))return 1;
            if(k>1)puts(",");
            printf("[%.6f,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f]",s.output_us[0],s.output_us[1],s.output_us[2],s.output_us[3],s.output_us[4],s.phase_rad,s.current_frequency_hz);
        }
        puts("]");
    }
    puts("]");return 0;
}
