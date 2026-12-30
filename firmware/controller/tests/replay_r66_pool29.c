/* Frozen input replay only. Depth, velocity, yaw channel and trim follow the
 * log, not the new outputs. For D, start at the recorded closure event. */
#include <stdio.h>
#include "r66_water.h"

int main(int argc,char **argv)
{
    if(argc!=2)return 2;
    bool grasp=argv[1][0]=='D',second=!strcmp(argv[1],"C2");
    water_result_t r={.network=true,.id=WATER_COORD,.wrist=WATER_OPEN,.weight_mn=70,
        .w4_extra_um=680,.plan_id=1,.session=1,.task={.enabled=true,.wait_s=50,.run_s=60,
        .min_hz=.2f,.start_hz=1,.max_hz=1.5f,.a_deg=42,.b_deg=40,.depth_kp=1.f,
        .depth_ki=.05f,.depth_kd=3.8f,.yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100}};
    water_task_t *t=&r.task;
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    if(grasp){
        t->wrist_grasp=true;
        t->grasp_close_ms=2000;t->grasp_release_cm=20;t->grasp_travel_cm=80;
        grasp_contact_defaults(t);
        w.grasp.stage=GR_CLOSE;
    }else{
        t->wrist_assist=t->wrist_variable=t->wrist_aggression_set=true;
        t->wrist_delay_s=second?5:8;t->wrist_aggression=second?0:50;
        t->wrist_hz=1;t->wrist_amp_pct=85;
        t->wrist_close_pct=second?15:20;t->wrist_hold_pct=second?15:9;
    }
    if(!water_task_valid(t))return 3;
    motion_snapshot_t m={.started_ms=1000,.depth_target_m=.2f,.depth_valid=true};
    m.config.unified_net_weight_n=.070f;
    water_gains(&m.config,t);
    m.unified.q[U_F]=t->start_hz;
    float d,v,yaw,trim,target;
    unsigned age,rejected,ms=0,stamp,ticks;
    while(scanf("%f%f%f%f%f%u%u%u%u",&d,&v,&yaw,&trim,&target,
                &age,&rejected,&stamp,&ticks)==9){
        if(!ticks || ticks>10 || age>1000+stamp)return 6;
        if(grasp && !ms)w.grasp.contact_m=target;
        m.depth_m=d;m.depth_error_m=d-.2f;m.depth_rate_mps=v;
        m.depth_sample_ms=1000+stamp-age;m.depth_rejected=rejected;
        m.yaw_error_deg=yaw/t->yaw_kp;
        m.unified.depth_integral_force=trim;
        for(unsigned i=0;i<ticks;i++){
            ms+=5;
            if(!pilot9_step(&w,&r,&m,1000+ms,.005f,0,42,42,40,.2f,1.5f))return 4;
        }
        pilot9_gait_t g=pilot9_unpack(m.unified.q);
        printf("%u %.6f %.6f %.6f %.6f %.6f\n",r.wrist_pwm_us,m.unified.target[2],
            g.a,g.d,m.unified.wrench[2],m.unified.wrench[5]);
    }
    return ms && feof(stdin)?0:5;
}
