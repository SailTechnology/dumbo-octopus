/* Host-only disturbance recovery. Build the same file against 1.8 headers
 * for the baseline. These are synthetic plants, not water measurements. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "r66_water.h"

static void simulate(unsigned id,float offset,float gain,unsigned pct,unsigned beta,unsigned period,
                     float kp,float ki,float kd,int alternate,float ykp,float ykd)
{
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    water_result_t r={.id=WATER_COORD,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
        .plan_id=1,.session=1,.network=true,.task={.enabled=true,.log_enabled=true,
        .wait_s=2,.run_s=45,.min_hz=.2f,.start_hz=1,.max_hz=1.5f,.a_deg=54.9f,.b_deg=54.9f,
        .depth_kp=kp,.depth_ki=ki,.depth_kd=kd,.yaw_kp=ykp,.yaw_kd=ykd,.yaw_pct=100,
        .forward_pct=pct,.c5=true,.c5_beta_pct=beta}};
#ifdef C5_FZ_MAX_MN
    const float cap=.48f;
    if(alternate>=3)water_full_stroke(&r.task,.2f+.4f*((alternate-3)%3));
#else
    const float cap=.32f;
#endif
    assert(water_task_allowed(&r.task,r.id,r.wrist,70,680));
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&r.task);
    const unsigned ch[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=ch[j];}
    assert(motion_config_valid(&c) && water_config(&c));
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_valid=true;
    float target=alternate>=3?.2f:1.f;
    float d=target+offset,v=0,sample=d,fin=0,yaw=0,rate=0,position=0;
    bool closed=false;
    unsigned pulses=0;
    m.depth_m=m.depth_raw_m=d;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    double q[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&m,1000,true,q,gyro));
    m.output_us[2]=500;
    /* Test-only offset from a latched depth and heading after disturbance. */
    m.depth_target_m=target;
    m.target_yaw_deg=pct?30:0;
    const float dt=.005f;
    float last=0,overshoot=0,mae=0,tail=0,yerr=0,yover=0,peak=0;
    unsigned clips=0;
    for(unsigned i=1;i<=9000;i++){
        uint64_t now=1000+5*i,age=5*i%period;
        if(!age)sample=d+(alternate==2?.002f:.0007f)*sinf(2*m.phase_rad);
        motion_depth_sample(&m,sample,now-age,age,true);
        q[0]=cos(yaw*MOTION_PI/360);q[3]=sin(yaw*MOTION_PI/360);
        gyro[2]=rate*MOTION_PI/180;
        const char *err=water_advance(&w,&r,&m,now,true,q,gyro);
        if(err)fprintf(stderr,"case %u t=%.3f %s\n",id,i*dt,err);
        assert(!err);
        water_coord_commit(&w,&r,&m);
        unified_state_t *s=&m.unified;
        assert(motion_range(s->target[2],-.32f,cap));
        assert(s->allocation_evaluations==1);
        float pulse=m.output_us[2],wrist=0;
        if(alternate<3)assert(pulse==500);
        else{
            assert(motion_range(pulse,500,2500));
            assert(!!(s->flags&WATER_C4_FOLDED)==(pulse!=500));
            if(pulse==2500)closed=true;
            if(pulse==500 && closed){++pulses;closed=false;}
            if(w.transient){
                assert(s->target[2]>=0 && s->wrench[2]>=0 && s->q[U_A]>=0);
                assert(s->q[U_B]<=60.001f && r.wrist_stroke_pct==100);
            }
            /* Same synthetic actuator and W4 wrist drag as test_r66_wrist_pool.
             * Reverse flow on the return; do not feed this force to the pilot. */
            float speed=((pulse-500)/2000-position)/.040f;
            float theta=(position+.5f*dt*speed)*.9521433f,omega=speed*.9521433f;
            position+=speed*dt;
            float strength=.5f+.75f*((alternate-3)/3);
            wrist=strength*575.f*.0001370792f*omega*fabsf(omega)*cosf(theta)*(omega<0?.65f:1);
        }
        assert(motion_range(r.effective,12,18) && motion_range(r.bias,-3,3));
        assert(motion_range(c.unified_net_weight_n+r.trim_n,-.10001f,.22001f));
        if(s->flags&U_PWM_CLIPPED)clips++;
        peak=fmaxf(peak,s->target[2]);
        float x=s->wrench[0],u=s->wrench[5]/.012f,lift=s->wrench[2];
        if(alternate==1 || alternate>=3){
            /* Separate signed fin approximation from the wrist pool test,
             * plus deliberately unmodelled thrust/heave/turn interactions. */
            float drive=s->q[U_B]*s->q[U_F]/40;
            lift=.100f*drive*drive*s->q[U_A]/42-.08f*x-.010f*fabsf(u);
        }
        float mass=alternate==2?4.6f:5.969f;
        float lag=alternate==2?.36f:alternate?.22f:.12f;
        fin+=dt/lag*(gain*m.ramp*m.ramp*lift-fin);
        float load=alternate==2?.09f:.070f;
        v+=dt*(load-fin-wrist-(.45f+24.90f*fabsf(v))*v)/mass;
        d+=dt*v;
        rate+=dt/(alternate==2?.7f:.35f)*((gain<1?12:18)*m.ramp*u+(alternate?6*x:0)-rate);
        yaw+=dt*rate;
        float e=d-target;
        assert(isfinite(d) && isfinite(yaw));
        if(fabsf(e)>.02f)last=i*dt;
        overshoot=fmaxf(overshoot,offset>0?-e:e);
        mae+=fabsf(e)/9000;
        if(i>7000)tail+=fabsf(e)/2000;
        yerr+=fabsf(yaw-m.target_yaw_deg)/9000;
        yover=fmaxf(yover,yaw-m.target_yaw_deg);
    }
    if(alternate>=3){
        assert(r.wrist_strokes==pulses && !closed && m.output_us[2]==500);
        if(offset<=.15f)assert(!pulses);
        if(offset>=.35f)assert(pulses);
    }
    printf("%u,%u,%.2f,%.2f,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%u,%u,%u\n",
        id,alternate,offset,gain,pct,r.task.c5_beta_pct,period,100*mae,last,100*overshoot,
        100*tail,yerr,yover,1000*peak,clips,r.trim_updates,pulses);
}

int main(int argc,char **argv)
{
    float kp=argc>1?atof(argv[1]):1.8f,ki=argc>2?atof(argv[2]):.04f,kd=argc>3?atof(argv[3]):4.f;
    float ykp=argc>4?atof(argv[4]):.08f,ykd=argc>5?atof(argv[5]):.035f;
    const float offset[]={.06f,.20f,.60f,-.20f},gain[]={.75f,1,1.2f};
    const unsigned period[]={50,100,125};
    unsigned id=0;
    puts("case,alt,offset,gain,forward,beta,ms,mae_cm,last_out_s,over_cm,tail_cm,yaw_mae,yaw_over,peak_mn,clip_ticks,trims,strokes");
    for(unsigned alt=0;alt<3;alt++)for(unsigned z=0;z<4;z++)
        for(unsigned j=0;j<3;j++)for(unsigned k=0;k<3;k++)for(unsigned b=0;b<3;b++){
            simulate(id++,offset[z],gain[j],k*50,b*50,period[(k+j+z+b)%3],kp,ki,kd,alt,ykp,ykd);
        }
#ifdef C5_FZ_MAX_MN
    if(argc==1){
        const float left[]={.12f,.16f,.35f,.60f};
        for(unsigned alt=3;alt<12;alt++)for(unsigned z=0;z<4;z++)for(unsigned j=0;j<3;j++)
            simulate(id++,left[z],gain[j],0,((j+alt)%3)*50,period[(alt+z)%3],kp,ki,kd,alt,ykp,ykd);
    }
#endif
    return 0;
}
