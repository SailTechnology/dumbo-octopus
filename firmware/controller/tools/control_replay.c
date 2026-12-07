/* Replay the production C pipeline against timestamped measurements. No hardware. */
#include <stdio.h>
#include "motion_control.h"
int main(void) {
    motion_config_t c=motion_defaults();double value;
#define PARAM_FIELD(name,type,count,scalar) for(unsigned k=0;k<count;k++){if(scanf("%lf",&value)!=1)return 2;((type *)&c.name)[k]=(type)value;}
#include "parameter_fields.inc"
#undef PARAM_FIELD
    if(!motion_config_valid(&c))return 3;
    motion_snapshot_t s;bool began=false;double t,r,p,y,gx,gy,gz;int valid;
    puts("time_s,phase_rad,S0_us,S1_us,S2_us,S3_us,S4_us,roll_us,pitch_us,yaw_us,p_roll,i_roll,d_roll,saturated,imu_valid");
    while(scanf("%lf %lf %lf %lf %lf %lf %lf %d",&t,&r,&p,&y,&gx,&gy,&gz,&valid)==8) {
        if(!isfinite(t)||t<0)return 4;
        uint64_t now=(uint64_t)llround(t*1000);
        if(!began){motion_begin(&s,&c,now,1);began=true;}
        double a=r*MOTION_PI/360,b=p*MOTION_PI/360,d=y*MOTION_PI/360;
        double q[4]={cos(a)*cos(b)*cos(d)+sin(a)*sin(b)*sin(d),sin(a)*cos(b)*cos(d)-cos(a)*sin(b)*sin(d),cos(a)*sin(b)*cos(d)+sin(a)*cos(b)*sin(d),cos(a)*cos(b)*sin(d)-sin(a)*sin(b)*cos(d)};
        double gyro[3]={gx*MOTION_PI/180,gy*MOTION_PI/180,gz*MOTION_PI/180};
        if(!motion_advance(&s,now,valid,q,gyro))return 5;
        printf("%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%d\n",t,s.phase_rad,s.output_us[0],s.output_us[1],s.output_us[2],s.output_us[3],s.output_us[4],s.correction_us[0],s.correction_us[1],s.correction_us[2],s.controller.p[0],s.controller.i[0],s.controller.d[0],s.saturated,s.imu_valid);
    }
    return began?0:6;
}
