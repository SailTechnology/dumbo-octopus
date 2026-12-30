/* Synthetic vertical pool: actual board task/control functions, no hardware.
 * No trim, load, motion state or realized wrist force feeds the pilot. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

static bool pilot9;

static water_result_t settings(void)
{
    return (water_result_t){.id=WATER_COORD,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
        .plan_id=1,.session=1,.task={.enabled=true,.wait_s=2,.run_s=60,
        .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=42,.b_deg=40,.depth_kp=1.0f,
        .depth_ki=.05f,.depth_kd=3.8f,.yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100,
        .wrist_assist=true,.wrist_delay_s=1,.wrist_hz=1,.wrist_close_pct=20,.wrist_hold_pct=9,.wrist_amp_pct=85}};
}

typedef struct {
    float settle,overshoot,tail,trim,final;
    unsigned strokes,shortest_ms,longest_ms;
    float peak_slope;
} score_t;

static score_t pool(float bottom,float load,float fin_gain,float wrist_gain,float back,
        unsigned period,float hz,bool trace,int level,bool variable)
{
    const float dt=.005f;
    const unsigned ticks=18000;
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    water_result_t r=settings();
    if(pilot9){
        r.network=true;
        r.task.min_hz=.2f;
        r.task.wrist_reverse=true;
    }
    r.task.wrist_hz=hz;
    r.task.wrist_variable=variable;
    if(level>=0){
        r.task.wrist_aggression_set=true;
        r.task.wrist_aggression=(uint8_t)level;
        assert(water_task_valid(&r.task));
        printf("aggression=%d ",level);
    }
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
    score_t out={.shortest_ms=10000};
    for(unsigned i=1;i<=ticks;i++){
        uint64_t now=1000+5*i,age=(i*5)%period;
        if(!age)sample=d+.0007f*sinf(2*m.phase_rad);
        motion_depth_sample(&m,sample,now-age,age,true);
        float before=m.unified.depth_integral_force;
        float pulse=m.output_us[2];
        wrist_stage_t stage=w.front.stage;
        const char *err=water_advance(&w,&r,&m,now,true,q,gyro);
        if(err)printf("ERROR t=%.3f %s\n",i*dt,err);
        assert(!err);
        water_coord_commit(&w,&r,&m);
        if(w.transient)assert(before==m.unified.depth_integral_force);
        float physical=pulse;
        pulse=m.output_us[2];
        if(pilot9){
            assert(m.unified.allocation_evaluations==1);
            assert(fabsf(m.unified.q[U_EQ])+fabsf(m.unified.q[U_RB])+fabsf(m.unified.q[U_A])<=42.0001f);
            physical=3000-physical;pulse=3000-pulse;
        }else assert(fabsf(m.unified.q[U_EQ])+m.unified.q[U_A]<=42.0001f);
        assert(motion_range(pulse,500,2200));
        assert(m.unified.forward_request_n==0);
        out.peak_slope=fmaxf(out.peak_slope,(pulse-physical)/5.f);
        if(variable && w.front.stage==WR_CLOSE && stage!=WR_CLOSE){
            if(r.wrist_close_ms<out.shortest_ms)out.shortest_ms=r.wrist_close_ms;
            if(r.wrist_close_ms>out.longest_ms)out.longest_ms=r.wrist_close_ms;
            assert(fabsf((float)r.wrist_cycle_ms-r.wrist_close_ms-800.f/hz)<=1.01f);
            assert(r.wrist_stroke_pct>0 && r.wrist_stroke_pct<=r.task.wrist_amp_pct);
            if(trace)printf("pull t=%.2f d=%.3f v=%.3f amp=%.1f close=%ums cycle=%ums\n",
                i*dt,d,v,r.wrist_stroke_pct,r.wrist_close_ms,r.wrist_cycle_ms);
        }
        /* Compare the independent rigid-fin reference with an assumed
         * 40 ms actuator lag and the project's W4 axial drag moment. */
        float f=m.current_frequency_hz,ref=fminf(1.25f,f);
        float ratio=m.ramp*m.unified.q[U_A]/45.f*f/ref;
        float lift=.001f*r66_predict(0,ref,0,2)*ratio*ratio;
        if(pilot9){
            /* Same independent signed heave approximation as test_r66_grasp. */
            float drive=m.ramp*m.unified.q[U_B]*f/40.f;
            lift=.100f*drive*drive*m.unified.q[U_A]/42.f;
        }
        fin+=dt/.12f*(fin_gain*lift-fin);
        float speed=((pulse-500)/2000-position)/.040f;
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
    if(variable)printf("variable close=%u..%ums ",out.shortest_ms,out.longest_ms);
    printf("slope=%.1f ",out.peak_slope);
    printf("start=%.2f load=%3.0f fin=%.2f wrist=%.1f back=%.1f %ums %.2fHz n=%u settle=%.2f over=%.2fcm tail=%.2fcm d=%.3f trim=%.1f\n",
        bottom,load,fin_gain,wrist_gain,back,period,hz,out.strokes,out.settle,100*out.overshoot,100*out.tail,d,out.trim);
    if(load<150){
        assert(out.settle<60 && out.tail<.02f && out.overshoot<.025f);
        assert(r.trim_updates && !w.transient);
        if(bottom-WRIST_SURFACE_M>.07f)assert(out.strokes);
    }
    return out;
}

static void check_aggression(void)
{
    water_result_t r=settings();
    water_task_t *t=&r.task;
    motion_snapshot_t m={.depth_error_m=.075f};
    m.config.unified_net_weight_n=.070f;
    float baseline=wrist_request(t,&m).amplitude,previous=0;
    assert(baseline>0 && water_wrist_aggression(t)==50);
    t->wrist_aggression_set=true;
    for(unsigned i=0;i<=100;i++){
        t->wrist_aggression=i;
        float a=wrist_request(t,&m).amplitude;
        assert(water_task_valid(t) && a>=previous && a<=.85f);
        if(i==0)assert(a==0);
        if(i==50)assert(a==baseline);
        if(i==100)assert(a>baseline);
        if(i%25==0)printf("aggression=%u error=7.5cm request=%.2f%%\n",i,100*a);
        previous=a;
    }
    m.depth_error_m=.02f;
    assert(wrist_request(t,&m).amplitude==0);
    m.depth_error_m=.6f;
    assert(fabsf(wrist_request(t,&m).amplitude-.85f)<1e-6f);
    m.depth_rate_mps=-.06f;
    assert(wrist_request(t,&m).amplitude==0);
    m.depth_rate_mps=0;
    m.depth_rejected=true;
    assert(wrist_request(t,&m).amplitude==0);
    t->wrist_aggression=101;
    assert(!water_task_valid(t));
}

static void check_variable(void)
{
    water_result_t r=settings();
    water_task_t *t=&r.task;
    motion_snapshot_t m={.depth_error_m=.06f};
    m.config.unified_net_weight_n=.070f;
    m.unified.q[U_F]=1;
    assert(!wrist_request(t,&m).amplitude);
    t->wrist_variable=true;
    wrist_pull_t small=wrist_request(t,&m);
    assert(small.amplitude>.22f && small.amplitude<.24f && small.close>.35f);
    m.depth_error_m=.02f;
    assert(!wrist_request(t,&m).amplitude);
    m.depth_error_m=.08f;
    m.depth_rate_mps=-.06f;
    assert(!wrist_request(t,&m).amplitude);
    m.depth_error_m=.60f;
    assert(wrist_request(t,&m).amplitude>0);
    m.depth_rejected=true;
    assert(!wrist_request(t,&m).amplitude);
    m.depth_rejected=false;
    m.depth_rate_mps=0;
    m.depth_error_m=.085f;
    t->wrist_aggression_set=true;
    wrist_pull_t last={.close=.41f};
    for(unsigned level=0;level<=100;level++){
        t->wrist_aggression=level;
        wrist_pull_t pull=wrist_request(t,&m);
        assert(pull.amplitude>last.amplitude && pull.amplitude<=.85f);
        assert(pull.close<last.close && pull.close>=.20f);
        last=pull;
    }
    t->wrist_aggression=50;
    for(unsigned i=0;i<2;i++){
        m.depth_error_m=i?.85f:.06f;
        wrist_front_t a={0};
        r.wrist_strokes=r.wrist_close_ms=r.wrist_cycle_ms=0;
        r.wrist_stroke_pct=0;
        wrist_front_step(&a,&r,&m,.005f);
        assert(a.stage==WR_PREPARE && !wrist_transient(&a,t) && !r.wrist_close_ms);
        for(int j=0;j<42 && a.stage==WR_PREPARE;j++)wrist_front_step(&a,&r,&m,.005f);
        assert(a.stage==WR_CLOSE && wrist_transient(&a,t));
        unsigned ms=r.wrist_close_ms, hold=0, open=0;
        float pct=r.wrist_stroke_pct;
        assert(i?(ms<230 && pct>80):(ms>350 && pct<25));
        /* A new observation cannot resize or interrupt a stroke in flight. */
        m.depth_error_m=i?0:.85f;
        for(unsigned j=0;j<250 && a.stage!=WR_RECOVER;j++){
            wrist_front_step(&a,&r,&m,.005f);
            assert(r.wrist_close_ms==ms && r.wrist_cycle_ms==ms+800 && r.wrist_stroke_pct==pct);
            if(a.stage==WR_HOLD)hold+=5;
            if(a.stage==WR_OPEN)open+=5;
        }
        assert(hold==90 && open==710 && a.stage==WR_RECOVER && r.wrist_strokes==1);
        assert(a.position==0 && r.wrist_pwm_us==500);
    }
}

static void check_network_assist(void)
{
    water_result_t r=settings();
    r.network=true;
    r.task.wrist_variable=true;
    water_work_t w={0};
    motion_snapshot_t m={.depth_error_m=.623f,.depth_rate_mps=-.246f,.depth_sample_ms=1000};
    m.config.unified_net_weight_n=.070f;
    water_gains(&m.config,&r.task);
    m.unified.q[U_F]=1.5f;
    /* Pool C1: unload on the pull, don't punch down with 62 cm left. */
    assert(fabsf(pilot9_vertical(&w,&r,&m)-.070f)<1e-6f);
    assert(m.unified.flags&U_FORCE_LIMITED);
    wrist_observe(&w.front,&m);
    m.depth_rate_mps=.03f;
    wrist_observe(&w.front,&m);
    assert(w.front.trend_mps==-.246f);
    m.depth_sample_ms+=100;
    m.depth_rejected=true;
    wrist_observe(&w.front,&m);
    assert(w.front.trend_mps==-.246f);
    m.depth_rejected=false;
    wrist_observe(&w.front,&m);
    assert(w.front.trend_mps>-.246f && w.front.trend_mps<-.05f);
    assert(!wrist_assist_request(&w.front,&r.task,&m).amplitude);
    m.depth_error_m=.01f;
    m.depth_rate_mps=-.12f;
    assert(pilot9_vertical(&w,&r,&m)==0);
    m.depth_error_m=-.005f;
    assert(fabsf(pilot9_vertical(&w,&r,&m)+.080f)<1e-5f);
    m.depth_error_m=-.03f;
    assert(pilot9_vertical(&w,&r,&m)<-.30f);
    m.depth_error_m=.60f;
    m.depth_rate_mps=0;
    w.front=(wrist_front_t){0};
    assert(pilot9_vertical(&w,&r,&m)>.30f);
    r.task.wrist_amp_pct=1;
    assert(wrist_assist_request(&w.front,&r.task,&m).amplitude>0);
    r.task.wrist_amp_pct=85;
    r.task.wrist_aggression_set=true;
    for(unsigned mode=0;mode<2;mode++){
        r.task.wrist_variable=mode;
        for(unsigned rate=0;rate<3;rate++){
            r.task.wrist_hz=(float[]){.2f,1.f,1.5f}[rate];
            float previous=100;
            for(unsigned level=0;level<=100;level+=50){
                r.task.wrist_aggression=level;
                assert(water_task_valid(&r.task));
                wrist_front_t a={.stage=WR_OPEN,.elapsed=10,.pull={.close=.2f},
                                 .start_error=.7f};
                wrist_front_step(&a,&r,&m,.005f);
                assert(a.stage==WR_RECOVER && a.recovery_s<previous);
                assert(a.recovery_s>=.64f*fmaxf(1,1.f/r.task.wrist_hz));
                previous=a.recovery_s;
                a.elapsed=previous-.010f;
                wrist_front_step(&a,&r,&m,.005f);
                assert(a.stage==WR_RECOVER);
                a.elapsed=previous;
                wrist_front_step(&a,&r,&m,.005f);
                assert(a.stage==WR_PREPARE);
                a.trend_mps=-.06f;
                wrist_front_step(&a,&r,&m,.005f);
                assert(a.stage==WR_READY && !a.position);
            }
        }
    }
    puts("PASS Pilot9 rise impulse, signed braking, fresh pressure, variable/fixed retry");
}

int main(int argc,char **argv)
{
    (void)argv;
    setvbuf(stdout,NULL,_IONBF,0);
    check_aggression();
    check_variable();
    score_t near_fixed=pool(.26f,70,1,1,1,50,1,false,-1,false);
    score_t near_variable=pool(.26f,70,1,1,1,50,1,argc>1,-1,true);
    assert(near_fixed.strokes==0 && near_variable.strokes==1);
    assert(near_variable.shortest_ms>350 && near_variable.peak_slope<3);
    const unsigned periods[]={100,50,20};
    for(unsigned i=0;i<3;i++){
        score_t original=pool(1.05f,70,1,1,1,periods[i],1,false,-1,false);
        score_t varied=pool(1.05f,70,1,1,1,periods[i],1,argc>1 && i==1,-1,true);
        assert(varied.strokes>original.strokes);
        assert(varied.shortest_ms>=200 && varied.longest_ms<=400);
        assert(varied.longest_ms>varied.shortest_ms && varied.peak_slope<original.peak_slope);
        if(periods[i]==50){
            for(int level=0;level<=100;level+=25){
                score_t tuned=pool(1.05f,70,1,1,1,periods[i],1,false,level,false);
                pool(1.05f,70,1,1,1,periods[i],1,false,level,true);
                if(level==50)assert(original.strokes==tuned.strokes && original.settle==tuned.settle &&
                                    original.overshoot==tuned.overshoot && original.final==tuned.final);
            }
        }
        for(unsigned mode=0;mode<2;mode++){
            pool(1.05f,70,1,0,1,periods[i],1,false,-1,mode);
            pool(.60f,90,.9f,.5f,1,periods[i],.5f,false,-1,mode);
            pool(.80f,50,1,1,1,periods[i],1,false,-1,mode);
        }
    }
    for(unsigned mode=0;mode<2;mode++){
        pool(1.05f,70,1,1,4,100,1,false,-1,mode);
        pool(.85f,70,1,1,1,50,.2f,false,-1,mode);
        pool(.85f,70,1,1,1,20,1.5f,false,-1,mode);
        score_t weak=pool(1.05f,150,.5f,0,1,100,1,false,-1,mode);
        assert(weak.final==1.05f && weak.strokes>3 && weak.trim==70);
    }
    /* Frequent small strokes must not starve the fin-trim estimator. */
    float slowest=0;
    for(int level=0;level<=100;level+=50)
        for(int weight=70;weight<=110;weight+=10)
            for(int k=1;k<=3;k++){
                score_t s=pool(.60f,weight,.9f,.5f,1,20,.5f*k,false,level,true);
                slowest=fmaxf(slowest,s.settle);
            }
    printf("PASS synthetic W4: 15 captures, 5 levels and one insufficient lift each; 45 variable trim cases, slowest %.2fs\n",slowest);
    pilot9=true;
    check_network_assist();
    for(unsigned i=0;i<3;i++){
        for(unsigned mode=0;mode<2;mode++){
            printf("Pilot9 %s ",mode?"variable":"fixed");
            score_t normal=pool(1.05f,70,1,1,1,periods[i],1,false,-1,mode);
            printf("Pilot9 weak %s ",mode?"variable":"fixed");
            score_t weak=pool(.60f,90,.9f,.5f,1,periods[i],.5f,false,-1,mode);
            assert(normal.strokes>=1 && normal.strokes<=3 && normal.settle<30 && normal.tail<.01f);
            assert(weak.strokes>=1 && weak.strokes<=4 && weak.settle<35 && weak.tail<.01f);
            assert(normal.overshoot<.02f && weak.overshoot<.02f);
        }
    }
    puts("PASS Pilot9 W4: 12 fixed/variable lift and trim cases at 10/20/50 Hz pressure");
    return 0;
}
