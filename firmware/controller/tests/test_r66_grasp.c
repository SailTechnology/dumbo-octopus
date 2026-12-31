/* Board code in a vertical synthetic tank. The unilateral support and
 * assumed load transfer do not simulate the wrist-object contact mechanics. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

static water_result_t task(bool release)
{
    water_result_t r={.network=true,.id=WATER_COORD,.wrist=WATER_OPEN,.weight_mn=70,.w4_extra_um=680,
        .plan_id=1,.session=1,.task={.enabled=true,.wait_s=2,.run_s=60,.log_enabled=true,
        .min_hz=.2f,.start_hz=1,.max_hz=1.5f,.a_deg=42,.b_deg=40,.depth_kp=1,
        .depth_ki=.05f,.depth_kd=3.8f,.yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100,
        .wrist_grasp=true,.wrist_reverse=false,.grasp_close_ms=1200,.grasp_release_cm=20,
        .grasp_travel_cm=80,.grasp_auto_release=release}};
    grasp_contact_defaults(&r.task);
    return r;
}

static void check_fast_grasp(void)
{
    water_result_t r=task(false);
    assert(r.task.grasp_dwell_ms==100 && water_task_valid(&r.task));
    grasp_work_t g={.start_m=.30f};
    motion_snapshot_t m={.depth_m=.880f,.depth_sample_ms=1000,.depth_rate_mps=.030f};
    grasp_pressure(&g,&r.task,&m,.2f);
    m.depth_m=.883f;m.depth_sample_ms=1100;m.depth_rate_mps=.011f;
    grasp_pressure(&g,&r.task,&m,.2f);
    assert(g.stage==GR_TOUCH);
    m.depth_sample_ms=1199;m.depth_rate_mps=.007f;
    grasp_pressure(&g,&r.task,&m,.2f);
    assert(g.stage==GR_TOUCH);
    grasp_work_t drifting=g;
    m.depth_sample_ms=1200;m.depth_rate_mps=.012f;
    grasp_pressure(&drifting,&r.task,&m,.2f);
    assert(drifting.stage==GR_SEEK);
    m.depth_rate_mps=.006f;
    grasp_pressure(&g,&r.task,&m,.2f);
    assert(g.stage==GR_CLOSE);
    assert(grasp_close_position(0)==0 && grasp_close_position(1)==1);
    assert(fabsf(grasp_close_position(.375f)-.5f)<1e-6f);
    assert(grasp_close_position(.2f)>2*wrist_cosine(.2f));
    for(int i=1;i<=240;i++){
        float step=grasp_close_position(i/240.f)-grasp_close_position((i-1)/240.f);
        assert(step>=0 && step<=1.f/(.65f*240)+1e-6f);
    }
}

static void check_contact(void)
{
    water_result_t r=task(true);
    motion_snapshot_t m={.depth_m=.3f,.depth_sample_ms=1000,.started_ms=1000};
    grasp_work_t g={0};
    for(unsigned i=1000;i<=62000;i+=5){
        /* Stationary on placement, including a single bad pressure spike. */
        m.depth_sample_ms=i-i%100;
        m.depth_rejected=i>=3500 && i<3600;
        grasp_step(&g,&r,&m,i,.005f);
        assert(!g.position && !r.wrist_strokes && r.wrist_pwm_us==500);
    }
    assert(g.stage==GR_MISSED);
    g=(grasp_work_t){.stage=GR_TOUCH,.sample_ms=2000,.moving_ms=1800,.stable_ms=2000,
                     .start_m=.1f,.contact_m=.3f};
    m.depth_sample_ms=2000;
    for(int i=0;i<300;i++)grasp_step(&g,&r,&m,2000+i,.005f);
    assert(g.stage==GR_TOUCH);
    m.depth_rejected=true;
    grasp_step(&g,&r,&m,2300,.005f);
    assert(g.stage==GR_SEEK && !g.moving_ms);
    m.depth_rejected=false;
    /* Replay the historical 800 ms task with its original thresholds. */
    r.task.grasp_dwell_ms=800;
    r.task.grasp_stop_mm_s=6;
    r.task.grasp_down_mm_s=12;
    r.task.grasp_drift_mm=3;
    /* 10 Hz pressure samples from S3. Velocity changes sign over
     * millimetres of ripple. A steady descent must not count as a stop. */
    const float mm[]={843.3,842.9,841.9,842.0,843.0,845.4,845.4,842.8,841.4,840.2};
    const float vel[]={21.2,2.5,-11.8,-10.2,-1.5,6.2,10.6,4.0,-5.9,-14.5};
    for(unsigned mode=0;mode<3;mode++){
        g=(grasp_work_t){.start_m=.09f};
        for(unsigned i=0;i<10;i++){
            m.depth_sample_ms=1000+100*i;
            m.depth_m=mode==1?.840f+.0005f*i:mm[i]*.001f;
            m.depth_rate_mps=mode==1 && i?.005f:vel[i]*.001f;
            m.depth_rejected=mode==2 && i==5;
            grasp_pressure(&g,&r.task,&m,.2f);
            if(i<9 || mode)assert(grasp_searching(&g));
        }
        if(!mode)assert(g.stage==GR_CLOSE);
    }
    r.task.grasp_lead_cm=5;
    assert(water_task_valid(&r.task));
    /* S2 crossed 20 cm at high speed. Release on that conversion. */
    g=(grasp_work_t){.stage=GR_LIFT,.position=1};
    m=(motion_snapshot_t){.depth_valid=true,.depth_sample_ms=2400,.depth_m=.20629f,.depth_rate_mps=-.16f};
    grasp_step(&g,&r,&m,2400,.005f);
    assert(g.stage==GR_LIFT && !r.grasp_cue && r.wrist_pwm_us==2500);
    assert(m.depth_target_m==.15f);
    for(unsigned i=0;i<7;i++){
        grasp_work_t copy=g;
        motion_snapshot_t bad=m;
        bad.depth_sample_ms=2500;
        bad.depth_m=.18f;
        switch(i){
            case 0: bad.depth_valid=false; break;
            case 1: bad.depth_rejected=true; break;
            case 2: bad.depth_sample_ms=2400; break;
            case 3: bad.depth_sample_ms=2501; break;
            case 4: bad.depth_m=NAN; break;
            case 5: bad.depth_rate_mps=NAN; break;
        }
        grasp_step(&copy,&r,&bad,i==6?2711:2500,.005f);
        assert(copy.stage==GR_LIFT && !r.grasp_cue && r.wrist_pwm_us==2500);
    }
    m.depth_sample_ms=2503;
    m.depth_rate_mps=-.16164f;
    for(unsigned i=0;i<3;i++){
        grasp_work_t copy=g;
        m.depth_m=i==0?.2f:i==1?.16f:.18916f;
        grasp_step(&copy,&r,&m,2503,.005f);
        assert(m.depth_target_m==.20f);
        assert(copy.stage==GR_RELEASE && r.grasp_cue && r.wrist_pwm_us==2500);
        m.depth_m=.26f;
        for(unsigned n=1;n<=241;n++){
            if(n%20==0)m.depth_sample_ms=2503+5*n;
            grasp_step(&copy,&r,&m,2503+5*n,.005f);
            if(n==120)assert(r.grasp_cue && fabsf((float)r.wrist_pwm_us-1500)<=1);
        }
        assert(copy.stage==GR_DONE && !r.grasp_cue && r.wrist_pwm_us==500);
        m.depth_sample_ms=2503;
    }
    r.task.grasp_auto_release=false;
    assert(!water_task_valid(&r.task));
    r.task.grasp_lead_cm=0;
    m.depth_m=.18916f;
    grasp_step(&g,&r,&m,2503,.005f);
    assert(g.stage==GR_LIFT && !r.grasp_cue && r.wrist_pwm_us==2500);
}

static void check_lift_control(void)
{
    water_result_t r=task(false);
    water_work_t w={.grasp={.stage=GR_LIFT,.position=1},.local_since_ms=1000};
    motion_snapshot_t m={.depth_sample_ms=1100,.depth_error_m=.12f};
    m.config.unified_net_weight_n=.07f;
    water_gains(&m.config,&r.task);
    m.unified.ramp=1;
    pilot9_vertical(&w,&r,&m);
    float trim=m.unified.depth_integral_force;
    assert(trim>0);
    pilot9_vertical(&w,&r,&m);
    m.depth_sample_ms+=100;
    m.depth_rejected=true;
    pilot9_vertical(&w,&r,&m);
    m.depth_rejected=false;
    m.depth_sample_ms+=100;
    m.unified.residual[2]=.04f;
    pilot9_vertical(&w,&r,&m);
    assert(m.unified.depth_integral_force==trim);
    m.unified.residual[2]=0;
    m.unified.depth_integral_force=.10f;
    m.depth_sample_ms+=100;
    m.depth_rate_mps=-.15f;
    assert(pilot9_vertical(&w,&r,&m)==0);
    assert(m.unified.depth_integral_force<.10f);
    m.depth_error_m=-.03f;
    assert(pilot9_vertical(&w,&r,&m)<0);
    m.depth_rate_mps=m.depth_error_m=0;
    w.grasp.stage=GR_RELEASE;
    w.grasp.position=.5f;
    assert(fabsf(pilot9_vertical(&w,&r,&m)-.07f-.5f*m.unified.depth_integral_force)<1e-6f);
}

static void check_lift_timing(void)
{
    const water_task_t t=task(false).task;
    float peak=0;
    unsigned relaxed=0;
    for(int fz=160;fz<=320;fz+=10)for(int mz=-12;mz<=12;mz++){
        pilot9_gait_t g;
        assert(pilot9_inverse(0,fz,mz,-1,&g));
        pilot9_gait_t old=g;
        pilot9_limits(&old,&t,.2f,1.5f,42,40,42,false);
        pilot9_limits(&g,&t,.2f,1.5f,42,40,42,true);
        assert(g.a==old.a && g.d==old.d && g.a+fabsf(g.d)<=42);
        float prev[4],now[4],ref[3],out[3];
        assert(pilot9_forward(&g,-1,out) && pilot9_forward(&old,-1,ref));
        assert(out[1]>=ref[1]-.001f && fabsf(out[2])>=fabsf(ref[2])-.001f);
        if(out[1]>ref[1]+.5f)++relaxed;
        assert(pilot9_angles(&g,0,prev));
        for(int j=1;j<=1024;j++){
            assert(pilot9_angles(&g,2*MOTION_PI*j/1024,now));
            assert(water_angles_within(42,now));
            for(unsigned k=0;k<4;k++)peak=fmaxf(peak,fabsf(now[k]-prev[k])*1024*g.f);
            memcpy(prev,now,sizeof prev);
        }
    }
    assert(relaxed && peak<450.1f);
    printf("PASS Pilot9 lift: 425 force/yaw pairs x 1024 phases, peak %.3f deg/s; %u gain >0.5mN\n",peak,relaxed);
}

static void tank_run(unsigned period,bool release,float floor_m,float load_mn,float payload_mn,
                     grasp_stage_t expected,float slip_after)
{
    const float dt=.005f,initial=.25f;
    float d=initial,v=0,sample=d,fin=0;
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    water_result_t r=task(release);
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
    m.depth_m=m.depth_raw_m=d;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    const double q[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&m,1000,true,q,gyro));
    m.output_us[2]=500;
    bool touched=false,negative=false,positive=false;
    float hit=0,close=0,secured=0,lift=0,arrived=0,overshoot=0;
    for(unsigned i=1;i<=18000;i++){
        uint64_t now=1000+5*i,age=(i*5)%period;
        if(!age)sample=d+.0007f*sinf(2*m.phase_rad);
        motion_depth_sample(&m,sample,now-age,age,true);
        float pwm=m.output_us[2],trim=m.unified.depth_integral_force;
        grasp_stage_t prev=w.grasp.stage;
        uint64_t last_sample=w.grasp.sample_ms;
        const char *failure=water_advance(&w,&r,&m,now,true,q,gyro);
        if(failure)printf("Failure %s t=%.3f\n",failure,i*dt);
        assert(!failure);
        water_coord_commit(&w,&r,&m);
        if(w.transient)assert(trim==m.unified.depth_integral_force);
        grasp_stage_t state=w.grasp.stage;
        if(release && prev==GR_LIFT && m.depth_valid && !m.depth_rejected &&
           m.depth_sample_ms>last_sample && now-m.depth_sample_ms<=210)
            assert((state==GR_RELEASE)==(m.depth_m<=.2f));
        if(prev!=state){
            if(state==GR_CLOSE){assert(touched && !close);close=i*dt;}
            if(state==GR_SECURE){secured=i*dt;assert(fabsf(secured-close-1.2f)<.011f);}
            if(state==GR_LIFT){lift=i*dt;assert(secured && lift-secured>=.499f);}
            if(state==GR_RELEASE || state==GR_ARRIVED){
                assert(lift && (release ? state==GR_RELEASE && m.depth_m<=.20f :
                                state==GR_ARRIVED && fabsf(m.depth_m-.20f)<=.0201f));
                arrived=i*dt;
            }
        }
        assert(motion_range(m.output_us[2],500,2500) && fabsf(m.output_us[2]-pwm)<=14);
        if(state==GR_CLOSE)assert(m.output_us[2]>=pwm);
        if(grasp_searching(&w.grasp) || state==GR_MISSED || state==GR_DONE)assert(m.output_us[2]==500);
        if(state==GR_SECURE || state==GR_LIFT || state==GR_ARRIVED)assert(m.output_us[2]==2500);
        if(state==GR_TOUCH || state==GR_CLOSE || state==GR_SECURE ||
           (state==GR_LIFT && m.depth_error_m>.01f))assert(m.unified.target[2]>=0);
        if(state==GR_RELEASE)assert(release && m.output_us[2]<=pwm);
        pilot9_gait_t gait=pilot9_unpack(m.unified.q);
        assert(fabsf(gait.d)+fabsf(gait.c)+fabsf(gait.a)<=42.0001f && !m.unified.forward_request_n);
        if(state==GR_SEEK && m.ramp==1 && m.unified.target[2]<0 && gait.a<-10 &&
           m.unified.wrench[2]<0 && fabsf(m.output_us[1]-1500)>50){
            float angle[4];assert(pilot9_angles(&gait,m.phase_rad,angle));
            assert(fabsf(m.output_us[1]-1500+angle[0]*(1000.f/90))<.01f);
            assert(fabsf(m.output_us[4]-1500+angle[2]*(1000.f/90))<.01f);
            negative=true;
        }
        if(state==GR_LIFT && gait.a>20 && m.unified.wrench[2]>0)positive=true;
        /* Independent signed approximation, not the network's forward fit. */
        float ratio=m.ramp*gait.b/40.f*gait.f;
        fin+=dt/.12f*(.100f*ratio*ratio*gait.a/42.f-fin);
        float carried=state>=GR_SECURE && state<=GR_RELEASE?payload_mn:0;
        if(slip_after && lift && i*dt>=lift+slip_after)carried=0;
        v+=dt*((load_mn+carried)*.001f-fin-(.45f+24.90f*fabsf(v))*v)/5.969f;
        d+=dt*v;
        if(lift)overshoot=fmaxf(overshoot,.2f-d);
        if(d>=floor_m){
            if(!touched)hit=i*dt;
            touched=true;d=floor_m;v=0;
        }
    }
    printf("grasp %ums auto=%d load=%.0f+%.0f slip=%.1f hit=%.2f close=%.2f lift=%.2f at=%.2f end=%s d=%.3f over=%.3f S2=%u\n",
        period,release,load_mn,payload_mn,slip_after,hit,close,lift,arrived,r.wrist_phase,d,overshoot,r.wrist_pwm_us);
    assert(w.grasp.stage==expected && r.wrist_strokes==(expected==GR_MISSED?0u:1u));
    assert(negative && (expected==GR_MISSED || positive));
    if(slip_after)assert(overshoot<.04f);
    if(payload_mn==120 && !slip_after)assert(arrived>0 && arrived<80 && overshoot<.02f);
    if(expected==GR_LIFT && payload_mn==20)assert(!arrived && d>.20f && d<.203f);
    if(expected!=GR_LIFT)assert(fabsf(d-.20f)<.02f);
}

static void tank(unsigned period,bool release,float floor_m,float load_mn,float payload_mn,
                 grasp_stage_t expected)
{
    tank_run(period,release,floor_m,load_mn,payload_mn,expected,0);
}

/* Hold the launch depth independently of the grasp sequencer. A transient
 * vertical velocity kick must produce a signed correction even in cruise. */
static void disturbed_hold(unsigned id,float weight_mn)
{
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    water_result_t r=task(false);
    r.id=id;
    r.task.wrist_grasp=r.task.wrist_reverse=false;
#define CLEAR_CONTACT(k,lo,hi,def) r.task.k=0;
    GRASP_CONTACT_FIELDS(CLEAR_CONTACT)
#undef CLEAR_CONTACT
    r.task.grasp_close_ms=r.task.grasp_release_cm=r.task.grasp_travel_cm=0;
    r.task.forward_pct=40;
    if(id==WATER_FORWARD)r.task.a_deg=35;
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&r.task);
    const unsigned ch[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=ch[j];}
    c.center_us[2]=1500;
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_valid=true;
    m.depth_m=m.depth_raw_m=m.depth_target_m=.5f;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    const double q[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&m,1000,true,q,gyro));
    float d=.5f,sample=d,v=0,fin=0,tail=0;
    bool down=false,up=false;
    for(unsigned i=1;i<=18000;i++){
        unsigned now=1000+5*i,age=now%50;
        if(i==4000)v-=.115f;
        if(i==10000)v+=.115f;
        if(!age)sample=d+.0007f*sinf(2*m.phase_rad);
        motion_depth_sample(&m,sample,now-age,age,true);
        assert(!water_advance(&w,&r,&m,now,true,q,gyro));
        water_coord_commit(&w,&r,&m);
        pilot9_gait_t g=pilot9_unpack(m.unified.q);
        assert(m.output_us[2]==1500 && m.unified.allocation_evaluations==1);
        if(i>4000 && i<5000 && g.a<-8 && m.unified.wrench[2]<0)down=true;
        if(i>10000 && i<11000 && g.a>8 && m.unified.wrench[2]>0)up=true;
        float drive=m.ramp*g.b*g.f/40.f;
        fin+=.005f/.12f*(.100f*drive*drive*g.a/42.f-fin);
        v+=.005f*(.001f*weight_mn-fin-(.45f+24.90f*fabsf(v))*v)/5.969f;
        d+=.005f*v;
        if(i>16000)tail=fmaxf(tail,fabsf(d-.5f));
    }
    printf("Pilot9 #%u weight=%.0f mN down=%d up=%d tail=%.4fm trim=%+.1fmN updates=%u\n",
        id,weight_mn,down,up,tail,1000*r.trim_n,r.trim_updates);
    assert(down && up && tail<.02f && r.trim_updates);
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    check_fast_grasp();
    check_contact();
    check_lift_control();
    check_lift_timing();
    disturbed_hold(WATER_HOLD,-15);
    disturbed_hold(WATER_DIRECT,0);
    disturbed_hold(WATER_FORWARD,70);
    disturbed_hold(WATER_COORD,90);
    const unsigned periods[]={100,50,20};
    for(unsigned i=0;i<3;i++){
        tank(periods[i],false,.65f,70,20,GR_ARRIVED);
        /* The light load converges from below, still >20 cm at 90 s.
         * Being close must not count as crossing in automatic mode. */
        tank(periods[i],true,.65f,70,20,GR_LIFT);
        tank(periods[i],true,2,70,0,GR_MISSED);
    }
    tank(50,true,.65f,70,200,GR_LIFT);
    for(unsigned j=0;j<3;j++){
        tank(periods[j],false,.85f,70,120,GR_ARRIVED);
        tank(periods[j],true,.85f,70,120,GR_DONE);
        tank_run(periods[j],false,.85f,70,120,GR_ARRIVED,30);
    }
    tank(50,false,.65f,0,50,GR_ARRIVED);
    for(unsigned j=0;j<3;j++)tank(periods[j],false,.65f,-15,65,GR_ARRIVED);
    puts("PASS grasp: seek, contact, fast close, hold, lift, optional release, miss and excess load");
    return 0;
}
