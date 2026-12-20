/* Production control against a deliberately simple force/drag and yaw lag
 * plant. Hold A/B identical for all variants; this is not a W4 thrust model. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

static void learning(void)
{
    water_result_t r={.id=WATER_DIRECT,.weight_mn=70,.effective=15,
        .task={.min_hz=.8f,.max_hz=1.5f}};
    water_online_t o={.beat={.seconds=1,.effort=.095f}};
    unified_state_t s={0};
    r66_closed_t b={.count=10,.vz=.012f,.dz=.05f};
    b.stamp[9]=1;
    water_learn_depth(&o,&b,&r,&s);
    assert(fabsf(s.depth_integral_force-.008f)<1e-6f);
    float saved=s.depth_integral_force;
    water_learn_depth(&o,&b,&r,&s);
    assert(s.depth_integral_force==saved);
    o.beat.bad_depth=true;b.stamp[9]=2;
    water_learn_depth(&o,&b,&r,&s);
    assert(s.depth_integral_force==saved);
    assert(fabsf(water_balance_limit(&r,1)-.0875f)<1e-6f);
    assert(fabsf(water_balance_limit(&r,-1)+.0252f)<1e-6f);
    for(int i=0;i<28;i++){
        float u=i<12?.4f:i<24?-.4f:i<26?.4f:-.4f;
        float speed=(i<12?-12:12)*u;
        o.beat.drive=u;o.beat.rate=speed;
        o.heading=179;
        water_learn_yaw(&o,&r,&s,motion_wrap_deg(o.heading+speed));
        if(i<24)assert(!r.updates && r.effective==15);
    }
    assert(r.updates==1 && r.effective<15 && r.effective>=14);
    o.beat.bad_yaw=true;
    water_learn_yaw(&o,&r,&s,0);
    assert(!o.n[0] && !o.n[1] && r.updates==1);
    puts("PASS held pressure, bounded equilibrium, one-sided/reversed turns, natural response and yaw wrap");
}

typedef struct {float peak,mean,tail,yaw,trim,top;} score_t;

static score_t simulate(unsigned version,unsigned period,float efficiency,float load,float drift)
{
    const float dt=.005f;
    water_result_t r={.id=WATER_DIRECT,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
        .plan_id=version?1:0,.task={.enabled=true,.wait_s=1,.run_s=60,
        .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=33.75f,.b_deg=40,
        .depth_kp=.68f,.depth_kd=.95f,.depth_ki=.13f,.yaw_kp=.054f,.yaw_kd=.0233f,
        .yaw_pct=100,.forward_pct=100}};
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
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    float z=1,v=0,lift=0,yaw=0,rate=0,sample=1;
    score_t score={0};
    for(int i=1;i<=12000;i++){
        float t=i*dt,hz=m.current_frequency_hz,u=m.unified.q[U_EQ]/YAW_K_EQ_DEG;
        float weight=load+(t>=24 && t<40?.012f:0);
        lift+=dt/.12f*(.070f*efficiency*hz*hz*m.ramp-lift);
        v+=dt*(weight-lift-(.45f+3.5f*fabsf(v))*v);
        z+=v*dt;
        rate+=dt/.32f*(12*u+drift-rate);
        float speed=rate+(t>=12 && t<13?20:t>=32 && t<33?-20:0);
        yaw+=dt*speed;
        q[0]=cos(yaw*MOTION_PI/360);q[3]=sin(yaw*MOTION_PI/360);
        gyro[2]=speed*MOTION_PI/180;
        uint64_t now=1000+5*i,age=(5*i)%period;
        if(!age)sample=z+.0007f*sinf(2*m.phase_rad);
        motion_depth_sample(&m,sample,now-age,age,true);
        /* Ablation: same effort scale and limits, without beat learning. */
        if(version==1)w.online.beat.bad_depth=w.online.beat.bad_yaw=true;
        assert(!water_advance(&w,&r,&m,now,true,q,gyro));
        assert(motion_range(m.current_frequency_hz,.8f,1.5f));
        assert(m.unified.q[U_A]==33.75f && m.unified.q[U_B]==40);
        score.peak=fmaxf(score.peak,100*fabsf(z-1));
        score.mean+=100*fabsf(z-1)/12000;
        if(i>10000){
            score.tail+=100*fabsf(z-1)/2000;
            score.yaw+=fabsf(yaw)/2000;
            score.top+=(m.current_frequency_hz>=1.499f)/2000.f;
        }
    }
    score.trim=r.trim_n;
    if(version==2)assert(motion_range(score.trim,-.02521f,.08751f));
    return score;
}

/* Study outside the task envelope. Sweep reversal timing through one cycle
 * with startup, opposite yaw demands and the production speed constraint. */
static void slew_study(void)
{
    float dt=.005f;
    for(int flap=40;flap<=45;flap+=flap==40?2:3){
        float peak=0,lag=0;
        for(unsigned delay=0;delay<134;delay++){
            float issued[4]={0},phase=0,drive=0;
            for(unsigned i=1;i<=1200;i++){
                float target=((i+delay)/134)%2?YAW_K_DRIVE:-YAW_K_DRIVE;
                drive+=unified_clip(target-drive,-2.5f*dt,2.5f*dt);
                float q[UQ_COUNT]={0},angle[4];
                q[U_EQ]=5*drive;q[U_DW]=-.1f*drive;
                q[U_A]=fminf(45,46-fabsf(q[U_EQ]));q[U_AP]=-30;q[U_B]=flap;
                phase=fmodf(phase+2*MOTION_PI*1.5f*dt,2*MOTION_PI);
                unified_angles(q,phase,angle);
                for(unsigned j=0;j<4;j++){
                    float demand=angle[j]*fminf(i*dt/.75f,1);
                    float step=unified_clip(demand-issued[j],-460*dt,460*dt);
                    peak=fmaxf(peak,fabsf(step)/dt);
                    issued[j]+=step;
                    lag=fmaxf(lag,fabsf(demand-issued[j]));
                    assert(fabsf(issued[j])<=(j%2?flap:46)+.001f);
                }
            }
        }
        printf("reversal B%d max_command_dps=%.3f limiter_lag_deg=%.4f\n",flap,peak,lag);
        if(flap==40)assert(lag<.01f);
    }
}

int main(void)
{
    learning();
    slew_study();
    const unsigned period[]={100,50,20};
    const float efficiency[]={.54f,.68f,.90f,1.1f};
    const float load[]={.060f,.078f};
    score_t total[3]={0};
    unsigned count=0,improved=0;
    for(unsigned p=0;p<3;++p)for(unsigned e=0;e<4;++e)for(unsigned l=0;l<2;l++){
        score_t scores[3];
        for(unsigned i=0;i<3;i++){
            score_t s=simulate(i,period[p],efficiency[e],load[l],l?1.8f:-1.8f);
            scores[i]=s;
            total[i].mean+=s.mean;total[i].peak+=s.peak;total[i].tail+=s.tail;total[i].yaw+=s.yaw;
        }
        improved+=scores[2].mean<scores[1].mean;
        ++count;
    }
    for(int i=0;i<3;i++)printf("variant %d n=%u mean_cm=%.3f peak_cm=%.3f tail_cm=%.3f yaw_tail_deg=%.3f\n",
        i,count,total[i].mean/count,total[i].peak/count,total[i].tail/count,total[i].yaw/count);
    printf("online vs same limits without learning: %u/%u lower mean depth error\n",improved,count);
    assert(improved>=20 && total[2].mean<total[1].mean && total[2].yaw<total[1].yaw);
    score_t weak=simulate(2,100,.4f,.078f,0);
    printf("insufficient lift: tail %.2f cm ceiling %.1f%%\n",weak.tail,100*weak.top);
    assert(weak.top>.99f && weak.tail>5);
    return 0;
}
