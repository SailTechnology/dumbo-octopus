/* Synthetic vertical pool: actual board task/control functions, no hardware.
 * No trim, load, motion state or realized wrist force feeds the pilot. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

static water_result_t settings(void)
{
    return (water_result_t){.id=WATER_COORD,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
        .plan_id=1,.session=1,.task={.enabled=true,.wait_s=2,.run_s=60,
        .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=42,.b_deg=40,.depth_kp=1.0f,
        .depth_ki=.05f,.depth_kd=3.8f,.yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100,
        .wrist_assist=true,.wrist_hz=1,.wrist_close_pct=20,.wrist_hold_pct=9,.wrist_amp_pct=85}};
}

typedef struct {
    float settle,overshoot,tail,trim,final;
    unsigned strokes;
} score_t;

static score_t pool(float bottom,float load,float fin_gain,float wrist_gain,float back,
        unsigned period,float hz,bool trace)
{
    const float dt=.005f;
    const unsigned ticks=18000;
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    water_result_t r=settings();
    r.task.wrist_hz=hz;
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&r.task);
    const unsigned ch[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=ch[j];}
    c.center_us[2]=0;
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_valid=true;
    m.depth_m=m.depth_raw_m=bottom;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    const double q[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&m,1000,true,q,gyro));
    m.depth_target_m=WRIST_SURFACE_M;
    m.output_us[2]=wrist_pulse_us(&r.task,0);
    float d=bottom,v=0,sample=d,fin=0,position=0;
    score_t out={0};
    for(unsigned i=1;i<=ticks;i++){
        uint64_t now=1000+5*i,age=(i*5)%period;
        if(!age)sample=d+.0007f*sinf(2*m.phase_rad);
        motion_depth_sample(&m,sample,now-age,age,true);
        float before=m.unified.depth_integral_force;
        const char *err=water_advance(&w,&r,&m,now,true,q,gyro);
        if(err)printf("ERROR t=%.3f %s\n",i*dt,err);
        assert(!err);
        water_coord_commit(&w,&r,&m);
        if(w.transient)assert(before==m.unified.depth_integral_force);
        assert(motion_range(m.output_us[2],500,2200));
        assert(fabsf(m.unified.q[U_EQ])+m.unified.q[U_A]<=42.0001f);
        assert(m.unified.forward_request_n==0);
        /* Compare the independent rigid-fin reference with an assumed
         * 40 ms actuator lag and the project's W4 axial drag moment. */
        float f=m.current_frequency_hz,ref=fminf(1.25f,f);
        float ratio=m.ramp*m.unified.q[U_A]/45.f*f/ref;
        fin+=dt/.12f*(.001f*fin_gain*r66_predict(0,ref,0,2)*ratio*ratio-fin);
        float speed=((m.output_us[2]-500)/2000-position)/.040f;
        float theta=(position+.5f*dt*speed)*.9521433f,rate=speed*.9521433f;
        position+=speed*dt;
        float wrist=wrist_gain*575.f*.0001370792f*rate*fabsf(rate)*cosf(theta)*(rate<0?back:1);
        /* Open geometry projected body + membrane; no adhesion or wall lift. */
        v+=dt*(load*.001f-fin-wrist-(.45f+24.90f*fabsf(v))*v)/5.969f;
        d+=dt*v;
        if(d>bottom){d=bottom;v=0;}
        float e=d-WRIST_SURFACE_M;
        if(fabsf(e)>.02f)out.settle=i*dt;
        if(i>ticks-2000)out.tail=fmaxf(out.tail,fabsf(e));
        out.overshoot=fmaxf(out.overshoot,-e);
        assert(isfinite(d));
        if(trace && i%400==0)printf("t=%4.1f d=%.3f v=%+.3f f=%.2f trim=%.2f lift=%.1f wrist=%s n=%u\n",
            i*dt,d,v,f,r.wrist_trim_mn,1000*fin,r.wrist_phase,r.wrist_strokes);
    }
    out.trim=r.wrist_trim_mn;out.strokes=r.wrist_strokes;out.final=d;
    printf("start=%.2f load=%3.0f fin=%.2f wrist=%.1f back=%.1f %ums %.2fHz n=%u settle=%.2f over=%.2fcm tail=%.2fcm d=%.3f trim=%.1f\n",
        bottom,load,fin_gain,wrist_gain,back,period,hz,out.strokes,out.settle,100*out.overshoot,100*out.tail,d,out.trim);
    if(load<150){
        assert(out.settle<60 && out.tail<.02f && out.overshoot<.025f);
        assert(r.trim_updates && out.strokes && !w.transient);
    }
    return out;
}

int main(int argc,char **argv)
{
    (void)argv;
    setvbuf(stdout,NULL,_IONBF,0);
    const unsigned periods[]={100,50,20};
    for(unsigned i=0;i<3;i++){
        pool(1.05f,70,1,1,1,periods[i],1,argc>1 && i==0);
        pool(1.05f,70,1,0,1,periods[i],1,false);
        pool(.60f,90,.9f,.5f,1,periods[i],.5f,false);
        pool(.80f,50,1,1,1,periods[i],1,false);
    }
    pool(1.05f,70,1,1,4,100,1,false);
    pool(.85f,70,1,1,1,50,.2f,false);
    pool(.85f,70,1,1,1,20,1.5f,false);
    score_t weak=pool(1.05f,150,.5f,0,1,100,1,false);
    assert(weak.final==1.05f && weak.strokes>3 && weak.trim==70);
    puts("PASS synthetic W4: 15 captures and one deliberately insufficient lift case");
    return 0;
}
