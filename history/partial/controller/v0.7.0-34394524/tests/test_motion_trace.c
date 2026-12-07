#include <stdio.h>
#include "motion_control.h"
int main(void)
{
    puts("[");
    for(unsigned scenario=0;scenario<4;scenario++) {
        motion_config_t c=motion_defaults();
        if(scenario>0)c.stabilize=true;
        if(scenario==2){c.amplitude_us=80;c.twist_us=60;c.bias_us=40;c.slew_us_s=60;c.center_us[0]=1550;}
        if(scenario==3){c.channel[0]=3;c.channel[3]=0;c.direction[1]=-1;c.frequency_hz=1.3f;}
        double a=10*MOTION_PI/360,b=-5*MOTION_PI/360;
        double q[4]={cos(a)*cos(b),sin(a)*cos(b),cos(a)*sin(b),-sin(a)*sin(b)};
        double gyro[3]={MOTION_PI/180,2*MOTION_PI/180,-3*MOTION_PI/180};
        motion_snapshot_t s;motion_begin(&s,&c,0,1);
        if(scenario)puts(",");puts("[");
        for(unsigned k=1;k<=200;k++) {
            s.deadline_ms=k*20+800;
            if(!motion_advance(&s,k*20,true,q,gyro))return 1;
            if(k>1)puts(",");
            printf("[%.6f,%.6f,%.6f,%.6f,%.6f]",s.output_us[0],s.output_us[1],s.output_us[2],s.output_us[3],s.output_us[4]);
        }
        puts("]");
    }
    puts("]");return 0;
}
