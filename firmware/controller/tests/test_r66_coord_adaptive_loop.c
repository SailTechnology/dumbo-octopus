/* Host-only task 16 ablation. No PWM driver, external device or measured
 * wrist plant. Both arms use exactly the same feedback and allocator. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

typedef struct {
    float mean_cm, tail_cm, yaw_deg, gain, bias, scale;
    unsigned beats, trim, lift, yaw, bias_changes;
} score_t;

static score_t simulate(unsigned wrist,unsigned forward,unsigned period,float scale,bool learn,bool tracking)
{
    water_result_t r={.id=WATER_COORD,.wrist=wrist,.weight_mn=70,.plan_id=1,
        .w4_extra_um=wrist==WATER_OPEN?680:0,.task={.enabled=true,.wait_s=1,.run_s=60,
        .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=45,.b_deg=40,
        .depth_kp=.68f,.depth_kd=.95f,.depth_ki=.13f,.yaw_kp=.054f,.yaw_kd=.0233f,
        .yaw_pct=100,.forward_pct=forward}};
    if(tracking){r.task.depth_kp=1.2f;r.task.depth_kd=.35f;}
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&r.task);
    const unsigned ch[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=ch[j];}
    c.center_us[2]=0;
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_target_m=m.depth_m=1;m.depth_valid=true;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    double q[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&m,1000,true,q,gyro));
    water_work_t w={.session=1,.wrist=wrist,.w4_extra_um=r.w4_extra_um};
    float z=1,v=tracking?.025f:0,lift=0,yaw=0,rate=0,sample=1,effort=0,u=0;
    score_t score={0};
    const float dt=.005f;
    for(int i=1;i<=12000;i++){
        float t=i*dt;
        float load=.070f+(!tracking && t>=24 && t<40?.012f:0);
        lift+=dt/.13f*(scale*effort-lift);
        v+=dt*(load-lift-((tracking?.31f:.45f)+3.5f*fabsf(v))*v);
        z+=v*dt;
        rate+=dt/.32f*(12*u+1.8f-rate);
        /* Test-only changing heading reference. Task 16 itself latches a
         * fixed target; the estimator has no reference or motion generator. */
        if(tracking)m.target_yaw_deg=11*sinf(2*MOTION_PI*t/8);
        float speed=rate+(tracking?0:t>=12 && t<13?14:t>=32 && t<33?-14:0);
        yaw+=dt*speed;
        q[0]=cos(yaw*MOTION_PI/360);q[3]=sin(yaw*MOTION_PI/360);
        gyro[2]=speed*MOTION_PI/180;
        uint64_t now=1000+5*i,age=(5*i)%period;
        if(!age)sample=z+.0007f*sinf(2*m.phase_rad);
        motion_depth_sample(&m,sample,now-age,age,true);
        const char *err=water_advance(&w,&r,&m,now,true,q,gyro);
        if(err)printf("t=%.3f wrist=%u forward=%u error=%s\n",t,wrist,forward,err);
        assert(!err);
        if(learn)water_coord_commit(&w,&r,&m);
        assert(motion_range(m.current_frequency_hz,.8f,1.5f));
        assert(motion_range(c.unified_net_weight_n+r.trim_n,.019999f,.150001f));
        assert(motion_range(r.effective,12,18) && motion_range(r.bias,-3,3));
        assert(motion_range(m.unified.estimator.theta[3],.7999f,1.2001f));
        u=m.unified.q[U_EQ]/YAW_K_EQ_DEG;
        effort=m.ramp*w.effort_scale*water_coord_dot(m.unified.up,m.unified.wrench);
        score.mean_cm+=100*fabsf(z-1)/12000;
        if(i>10000){
            score.tail_cm+=100*fabsf(z-1)/2000;
            score.yaw_deg+=fabsf(yaw-m.target_yaw_deg)/2000;
        }
    }
    score.beats=r.beats;score.trim=r.trim_updates;score.lift=r.lift_updates;score.yaw=r.updates;
    score.gain=r.effective;score.bias=r.bias;score.scale=m.unified.estimator.theta[3];
    score.bias_changes=m.unified.yaw_cycle.updates;
    if(learn)assert(score.beats>=47 && score.beats<=90);
    else assert(!score.trim && !score.lift && !score.yaw);
    assert(!w.online.age && !w.online.beat.seconds && !r.source_session);
    return score;
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    printf("gait provider: %s\n",R66_GAIT_PROVIDER);
    unsigned n=0,improved=0,trims=0,lifts=0,yaws=0;
    float baseline=0,adaptive=0,tail0=0,tail1=0;
    const unsigned period[]={100,50,20};
    for(unsigned wrist=1;wrist<=2;wrist++)for(unsigned forward=0;forward<=60;forward+=60)
    for(unsigned p=0;p<3;p++)for(unsigned k=0;k<2;k++){
        float scale=k?1.12f:.72f;
        score_t a=simulate(wrist,forward,period[p],scale,false,false);
        score_t b=simulate(wrist,forward,period[p],scale,true,false);
        ++n;improved+=b.mean_cm<a.mean_cm;
        trims+=b.trim;lifts+=b.lift;yaws+=b.yaw;
        baseline+=a.mean_cm;adaptive+=b.mean_cm;tail0+=a.tail_cm;tail1+=b.tail_cm;
        printf("w%u f%u %ums x%.2f MAE cm %.3f -> %.3f tail %.3f -> %.3f yaw tail deg %.3f -> %.3f trim/lift/yaw %u/%u/%u\n",
            wrist,forward,period[p],scale,a.mean_cm,b.mean_cm,a.tail_cm,b.tail_cm,
            a.yaw_deg,b.yaw_deg,b.trim,b.lift,b.yaw);
    }
    printf("%u paired cases; depth MAE %.3f -> %.3f cm, last 10 s %.3f -> %.3f cm, improved %u; updates %u/%u/%u\n",
           n,baseline/n,adaptive/n,tail0/n,tail1/n,improved,trims,lifts,yaws);
    assert(n==24 && improved==n && trims>0 && !lifts && !yaws && adaptive<baseline && tail1<tail0);
    unsigned lift_cases=0,yaw_cases=0;
    for(unsigned wrist=1;wrist<=2;wrist++)for(unsigned k=0;k<2;k++){
        float scale=k?1.18f:.75f;
        score_t a=simulate(wrist,0,50,scale,false,true);
        score_t b=simulate(wrist,0,50,scale,true,true);
        printf("tracking w%u x%.2f: MAE cm %.3f -> %.3f, heading tail deg %.3f -> %.3f; gain=%.3f bias=%.3f scale=%.3f updates %u/%u/%u/%u\n",
            wrist,scale,a.mean_cm,b.mean_cm,a.yaw_deg,b.yaw_deg,b.gain,b.bias,b.scale,b.trim,b.lift,b.yaw,b.bias_changes);
        if(b.lift){
            ++lift_cases;
            assert((b.scale-1)*(scale-1)>0);
        }
        if(b.yaw && b.bias_changes){
            ++yaw_cases;
            assert(b.gain<15 && b.bias>0 && b.yaw_deg<a.yaw_deg);
        }
    }
    assert(lift_cases==4 && yaw_cases==4);
    return 0;
}
