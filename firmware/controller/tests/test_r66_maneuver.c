/* Integrated 200 Hz host test: issued commands, never servo feedback. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

typedef struct {
    water_result_t r;
    water_work_t w;
    motion_snapshot_t m;
    unsigned period,now,held,clips;
} run_t;

static run_t make(unsigned id,unsigned wrist,unsigned forward,unsigned period)
{
    run_t a={.r={.id=id,.plan_id=1,.wrist=wrist,.weight_mn=70,.w4_extra_um=wrist==2?680:0,
        .task={.enabled=true,.maneuver=true,.wait_s=20,.run_s=60,.min_hz=.8f,.start_hz=1,.max_hz=1.5f,
        .a_deg=id==WATER_DIRECT && wrist==1?43.75f:45,.b_deg=40,.depth_kp=.68f,.depth_kd=.95f,
        .depth_ki=.13f,.yaw_kp=.085f,.yaw_kd=.0233f,.yaw_pct=100,.forward_pct=forward}},
        .period=period,.now=1000};
    a.w=(water_work_t){.wrist=wrist,.w4_extra_um=a.r.w4_extra_um,.session=1};
    assert(water_task_allowed(&a.r.task,id,wrist,70,a.r.w4_extra_um));
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&a.r.task);
    const unsigned ch[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=ch[j];}
    c.center_us[2]=0;
    motion_begin(&a.m,&c,a.now,1);
    a.m.depth_target_m=a.m.depth_m=.20f;a.m.depth_valid=true;
    a.m.depth_sample_ms=a.m.depth_raw_ms=a.now;
    double q[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&a.m,a.now,true,q,gyro));
    return a;
}

static void tick_depth(run_t *a,float yaw,float rate,unsigned dt,float dz)
{
    motion_snapshot_t *m=&a->m;
    unified_state_t *s=&m->unified;
    const water_task_t *t=&a->r.task;
    double q[]={cos(yaw*MOTION_PI/360),0,0,sin(yaw*MOTION_PI/360)},g[]={0,0,rate*MOTION_PI/180};
    float old[5];
    memcpy(old,m->output_us,sizeof old);
    a->now+=dt;
    unsigned age=(a->now-1000)%a->period;
    motion_depth_sample(m,m->depth_target_m+dz,a->now-age,age,true);
    const char *err=water_advance(&a->w,&a->r,m,a->now,true,q,g);
    if(err)printf("id=%u wrist=%u at=%u deg=%.2f: %s\n",a->r.id,a->r.wrist,a->now,yaw,err);
    assert(!err);
    if(a->r.id==WATER_COORD)water_coord_commit(&a->w,&a->r,m);
    assert(s->flags&WATER_M_ACTIVE);
    assert((s->flags&(U_MODEL_EXTRAPOLATED|U_YAW_GEOMETRY_PRIOR))==(U_MODEL_EXTRAPOLATED|U_YAW_GEOMETRY_PRIOR));
    assert(s->allocation_evaluations>0 && s->allocation_evaluations<=WATER_COORD_MAX_EVAL);
    const float *p=s->q;
    assert(motion_range(p[U_F],t->min_hz,t->max_hz));
    assert(fabsf(p[U_EQ])<=WATER_M_EQ*t->yaw_pct*.01f+.0001f);
    assert(fabsf(p[U_DW]-r66_mnv_dw(p[U_F],p[U_EQ],p[U_W]))<.00001f);
    assert(p[U_DW]*p[U_EQ]<=0 && fabsf(p[U_DW])<=.18001f);
    float side=fabsf(p[U_W])+fabsf(p[U_DW]);
    assert(side<=UNIFIED_SIDE_WARP_LIMIT && p[U_DA]==0);
    assert(p[U_AR]==p[U_BR] && side+2*p[U_AR]<=.90001f);
    for(int sign=-1;sign<=1;sign+=2){
        float warp=p[U_W]+sign*p[U_DW];
        float peak=(1+fabsf(warp)+2*p[U_AR])*unified_stroke_ratio(p,warp,t->stroke_ratio);
        assert(2*MOTION_PI*p[U_F]*fmaxf(p[U_A],p[U_B])*peak<=water_stroke_dps(t)+.003f);
    }
    assert(p[U_A]>=30 && p[U_A]+fabsf(p[U_EQ])<=a->w.coord_limit_deg+.0001f);
    assert(motion_range(p[U_B],30,40));
    if(a->r.id==WATER_DIRECT || !t->forward_pct)assert(p[U_W]==0 && p[U_B]==40);
    for(unsigned j=0;j<4;j++){
        unsigned ch=m->config.channel[j];
        float change=fabsf(roundf(old[ch])-roundf(m->output_us[ch]));
        assert(change*(j%2?.06f:.09f)<=water_step_dps(t)*dt*.001f+.0001f);
    }
    assert(m->output_us[2]==old[2]);
    a->held+=!!(s->flags&U_ALLOCATION_HELD);
    a->clips+=!!(s->flags&U_PWM_CLIPPED);
    assert(fabsf(s->target[2]-s->residual[2]-a->w.effort_scale*water_coord_dot(s->up,s->wrench))<.00001f);
    assert(fabsf(s->target[3]-s->residual[3]-p[U_EQ]/6)<.00001f);
}

static void tick(run_t *a,float yaw,float rate,unsigned dt)
{ tick_depth(a,yaw,rate,dt,0); }

static void anchors(void)
{
    float q[UQ_COUNT]={[U_AP]=-30,[U_A]=45,[U_B]=40},b[6];
    for(unsigned i=0;i<5;++i){
        q[U_F]=r66_grid_hz[i];
        for(int dir=-1;dir<=1;dir++){
            q[U_EQ]=dir*5;q[U_DW]=-.1f*dir;q[U_W]=0;
            assert(r66_mnv_predict(q,b,0));
            for(unsigned j=0;j<6;j++)assert(fabsf(1000*b[j]-r66_predict(0,q[U_F],dir,j))<.0001f);
        }
        q[U_EQ]=q[U_DW]=0;q[U_W]=-.2f;
        assert(r66_mnv_predict(q,b,0));
        assert(fabsf(1000*b[2]-r66_predict(1,q[U_F],0,2))<.0001f);
        assert(fabsf(1000*b[0]-r66_predict(1,q[U_F],0,0))<.0001f);
    }
    q[U_F]=1.1f;q[U_A]=35;
    assert(r66_mnv_predict(q,b,0) && fabsf(1000*b[2]-70.393f)<.001f);
    q[U_F]=1.5f;q[U_B]=35;
    for(int dir=-1;dir<=1;dir++){
        q[U_EQ]=dir*6;q[U_DW]=-.12f*dir;
        assert(r66_mnv_predict(q,b,0));
        assert(fabsf(1000*b[0]-(dir?35.68045f:29.72039f))<.0001f);
        assert(fabsf(1000*b[2]-(dir?98.13919f:98.84339f))<.0001f);
        assert(fabsf(1000*b[5]-dir*3.75543f)<.0001f);
        float timed[6];
        assert(r66_mnv_predict(q,timed,2));
        for(unsigned n=0;n<6;n++){
            float expected=b[n];
#if R66_TIMING_AVAILABLE
            float sign=(n==1 || n==3 || n==5) && dir<0?-1.f:1.f;
            expected+=sign*r66_timing_delta[dir?R66_RK:R66_R][2][4][n];
#endif
            assert(fabsf(timed[n]-expected)<1.e-7f);
        }
    }
    assert(!r66_mnv_predict(q,b,NAN) && !r66_mnv_predict(q,b,2.01f));
    q[U_DW]=.1f;
    assert(!r66_mnv_predict(q,b,0));
    puts("PASS Z/K+/K-/R anchors and family rejection");
}

static float step(unsigned wrist,unsigned id,unsigned pct,unsigned period,bool jitter)
{
    run_t a=make(id,wrist,pct,period);
    unified_state_t *s=&a.m.unified;
    float fx=0;
    for(int i=0;i<3600;i++){
        float yaw=i<600?0:i<1200?-80:i<1800?80:i<2400?(i%2?-179:179):0;
        tick(&a,yaw,0,jitter?(i%2?6:4):5);
        if(i==590 || i==3500){
            if(id==WATER_COORD && pct){
                assert(s->q[U_W]<0 && s->forward_fraction==1);
                assert(s->wrench[0]>.001f);
                fx=1000*s->wrench[0];
            }
        }
        if(i==1199 || i==1799 || i==2399){
            assert(a.w.maneuver_turn && s->target[4]==0);
            assert(s->q[U_W]==0 && s->q[U_B]==40);
            assert(fabsf(s->q[U_EQ]-(i<1200?6:-6))<.001f);
            assert(fabsf(s->q[U_DW]-(i<1200?-.18f:.18f))<.001f);
            assert(s->q[U_F]>1.49f && s->wrench[5]*s->q[U_EQ]>0);
        }
        if(i==2200)assert(!a.r.lift_updates && !a.r.updates);
    }
    assert(!s->yaw_cycle.lost && !a.w.maneuver_turn);
    assert(!a.clips || jitter);
    printf("w%u #%u %u%% %ums jitter=%u predicted Fx=%.2f mN f=%.3f A=%.2f B=%.2f W=%.3f clips=%u held=%u\n",
            wrist,id,pct,period,jitter,fx,s->q[U_F],s->q[U_A],s->q[U_B],s->q[U_W],a.clips,a.held);
    return fx;
}

static void sweep(void)
{
    unsigned count=0;
    for(unsigned mode=1;mode<=3;mode++){
        unsigned wrist=mode==1?1:2;
        run_t a=make(WATER_COORD,wrist,100,100);
        water_task_t *t=&a.r.task;
        t->fast_stroke=t->log_enabled=mode==3;
        if(t->fast_stroke){t->stroke_ratio=2;t->lift_ratio=1.8f;}
        float limit=water_a_limit(wrist,true);
        for(int f=80;f<=150;f++)for(int e=-24;e<=24;e++)
        for(int j=0;j<=30;j++)for(int k=0;k<(mode==3?8:4);k++){
            float q[UQ_COUNT]={[U_F]=f*.01f,[U_AP]=-30,[U_W]=-.01f*j,[U_EQ]=e*.25f,
                               [U_A]=k%2?45:30,[U_B]=k%4<2?40:30,[U_AR]=k>=4?.4f:0},body[6];
            assert(water_coord_project(t,limit,q));
            for(int sign=-1;sign<=1;sign+=2){
                float side=q[U_W]+sign*q[U_DW];
                assert(fabsf(side)+2*q[U_AR]<=.90001f);
                float peak=fmaxf(q[U_A],q[U_B])*(1+fabsf(side)+2*q[U_AR])*unified_stroke_ratio(q,side,t->stroke_ratio);
                assert(2*MOTION_PI*peak*q[U_F]<=water_stroke_dps(t)+.003f);
            }
            assert(q[U_A]+fabsf(q[U_EQ])<=limit+.0001f);
            assert(r66_mnv_predict(q,body,t->stroke_ratio) && body[2]>0 && q[U_EQ]*body[5]>=0);
            ++count;
        }
    }
    printf("PASS %u projected peak-side ZKR envelopes\n",count);
}

static void gates(unsigned id)
{
    run_t a=make(id,2,100,100);
    unified_state_t *s=&a.m.unified;
    for(int i=0;i<900;i++)tick(&a,-21,0,5);
    assert(s->flags&WATER_M_BOOST);
    for(int i=0;i<1250;i++)tick(&a,-30-.02f*i,-4,5);
    assert(s->yaw_cycle.lost && s->yaw_cycle.losses==1 && (s->flags&WATER_M_REVERSE));
    assert(!s->q[U_EQ] && !s->q[U_W] && !a.w.maneuver_floor && !s->target[4]);
    a=make(id,2,100,100);
    a.r.task.max_hz=a.m.config.unified_frequency_max_hz=1.15f;
    a.r.task.yaw_pct=55;
    for(int i=0;i<650;i++)tick(&a,-75,0,5);
    assert(s->q[U_EQ]>3.29f && s->q[U_F]<=1.15f);
    a.m.depth_m=.01f;
    assert(!water_maneuver_budget(&a.m));
    a.m.depth_m=.2f;a.m.depth_error_m=.07f;
    assert(!water_maneuver_budget(&a.m));
    a.m.depth_error_m=0;a.m.depth_rate_mps=.10f;
    assert(!water_maneuver_budget(&a.m));
    a.m.depth_rate_mps=0;a.m.yaw_error_deg=4;s->filtered_yaw_rate_dps=23;
    assert(water_maneuver_demand(&a.w,&a.r,&a.m)<0 && (s->flags&WATER_M_BRAKE));
    double q[]={1,0,0,0},g[]={0,0,0};
    assert(!strcmp(water_advance(&a.w,&a.r,&a.m,a.now+5,false,q,g),"water_sensor"));
    a.r.plan_id=0;
    assert(!strcmp(water_advance(&a.w,&a.r,&a.m,a.now+5,true,q,g),"water_task"));
    assert(!water_task_allowed(&a.r.task,WATER_FORWARD,2,70,680));
    puts("PASS weak, reverse latch, derating, depth, braking, sensor loss, legacy rejection");
}

static void response(void)
{
    for(int dir=-1;dir<=1;dir+=2){
        run_t a=make(WATER_DIRECT,2,100,100);
        motion_snapshot_t *m=&a.m;
        unified_state_t *s=&m->unified;
        a.r.effective=15;
        s->ramp=1;s->q[U_EQ]=dir*4;s->q[U_F]=1.3f;
        m->depth_error_m=.042f;m->yaw_error_deg=dir*14;
        float base=water_maneuver_demand(&a.w,&a.r,m)*dir;
        float floor=a.w.maneuver_floor;
        assert(s->flags&WATER_M_RECOVER);
        for(int beat=0;beat<4;beat++){
            float rate=dir*(beat==3?19.f:4.f);
            for(int i=0;i<154;i++){
                m->body_rpy_deg[2]+=rate*.005f;
                water_maneuver_beat(&a.w,m,rate,.005f,i==153);
            }
            float v=dir*water_maneuver_demand(&a.w,&a.r,m);
            assert(a.w.maneuver_floor==floor);
            if(beat==1 || beat==2)assert(v>base && a.w.turn_assist>0);
            else assert(v==base && !a.w.turn_assist);
        }
        a.w.turn_assist=.2f;m->yaw_error_deg*=-1;
        water_maneuver_demand(&a.w,&a.r,m);
        assert(!a.w.turn_assist);
        m->yaw_error_deg*=-1;a.w.turn_assist=.2f;m->depth_rejected=true;
        water_maneuver_demand(&a.w,&a.r,m);
        assert(!a.w.turn_assist && !a.w.maneuver_floor);
    }
    puts("PASS bidirectional same-rate assist, recovery, crossing and rejection");
}

static float fixed_stroke(float ratio,int turn,bool jitter)
{
    run_t a=make(turn?WATER_DIRECT:WATER_COORD,2,100,20);
    water_task_t *t=&a.r.task;
    t->log_enabled=true;t->fast_stroke=ratio>0;
    t->stroke_ratio=ratio;t->lift_ratio=ratio>0?1.f:0;
    t->min_hz=t->start_hz=t->max_hz=1.5f;
    unified_state_t *s=&a.m.unified;
    float rising=0,falling=0,peak=0,pwm_peak=0;
    for(unsigned i=0;i<1800;i++){
        float old=s->angles_deg[1];
        float previous=roundf(a.m.output_us[0]);
        unsigned dt=jitter?(i%2?4:6):5;
        tick(&a,turn*-65.f,0,dt);
        if(i<1000)continue;
        assert(s->q[U_F]==1.5f);
        float delta=s->angles_deg[1]-old;
        peak=fmaxf(peak,fabsf(delta)*1000/dt);
        pwm_peak=fmaxf(pwm_peak,fabsf(roundf(a.m.output_us[0])-previous)*60/dt);
        if(delta>0)rising+=dt;else falling+=dt;
    }
    if(!jitter)assert(!a.clips);
    if(turn)assert(fabsf(s->q[U_DW]+turn*.18f)<.0001f);
    else assert(fabsf(s->q[U_W]+.30f)<.0001f);
    if(turn<0)assert(rising<falling);else assert(falling<rising);
    printf("1.50 Hz ratio=%.2f turn=%d jitter=%d W=%.3f DW=%.3f B=%.2f peak=%.1f PWM=%.1f dps +/-%0.f/%0.f ms clips=%u\n",
        ratio,turn,jitter,s->q[U_W],s->q[U_DW],s->q[U_B],peak,pwm_peak,rising/6,falling/6,a.clips);
    return peak;
}

static void lift(float ratio)
{
    run_t a=make(WATER_DIRECT,2,100,20);
    water_task_t *t=&a.r.task;
    t->min_hz=t->start_hz=t->max_hz=1.5f;
    t->fast_stroke=t->log_enabled=true;t->stroke_ratio=2;t->lift_ratio=ratio;
    unified_state_t *s=&a.m.unified;
    float rising=0,falling=0;
    for(int i=0;i<2100;i++){
        float before=s->angles_deg[1];
        float dz=.06f*unified_clip((i-200)/200.f,0,1)*unified_clip((1650-i)/200.f,0,1);
        tick_depth(&a,0,0,5,dz);
        if(i<200 || i>1900)assert(!s->q[U_AR]);
        if(i<600 || i>=1400)continue;
        assert(!s->q[U_W] && !s->q[U_DW] && fabsf(1+2*s->q[U_AR]-ratio)<.0001f);
        float delta=200*(s->angles_deg[1]-before);
        rising=fmaxf(rising,delta);falling=fmaxf(falling,-delta);
        float other[4];
        unified_timed_angles(s->q,s->phase+MOTION_PI,other,t->stroke_ratio);
        for(int j=0;j<4;j++)assert(fabsf(other[j]+s->angles_deg[j])<.0003f);
    }
    assert(!a.clips && fabsf(rising-falling)<1 && fabsf(rising/(2*MOTION_PI*1.5f*40)-ratio)<.01f);
    printf("PASS 1.50 Hz symmetric lift %.2f B40 forward/return peaks %.1f/%.1f dps, recovery\n",ratio,rising,falling);
}

static void fast_gates(void)
{
    run_t a=make(WATER_DIRECT,2,100,20);
    water_task_t *t=&a.r.task;
    t->fast_stroke=true;
    assert(!water_task_valid(t));
    t->stroke_ratio=2;t->lift_ratio=1.8f;
    assert(!water_task_valid(t));
    t->log_enabled=true;t->maneuver=false;
    assert(!water_task_valid(t));
    t->maneuver=true;
    assert(fabsf(water_step_dps(t)-909.0909f)<.001f);
    t->stroke_ratio=2.01f;assert(!water_task_valid(t));t->stroke_ratio=2;
    t->lift_ratio=NAN;assert(!water_task_valid(t));t->lift_ratio=1;
    assert(!water_task_allowed(t,WATER_FORWARD,2,70,680));
    assert(water_task_allowed(t,WATER_COORD,2,70,680));
    assert(!water_task_allowed(t,WATER_COORD,1,70,0));
    t->enabled=false;t->maneuver=false;
    double q[]={1,0,0,0},g[]={0,0,0};
    assert(!strcmp(water_advance(&a.w,&a.r,&a.m,a.now+5,true,q,g),"water_task"));
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    anchors();
    fast_gates();response();
    lift(1);lift(1.5f);lift(1.8f);
    sweep();
    for(int turn=-1;turn<=1;turn++){
        float base=fixed_stroke(0,turn,false);
        for(unsigned k=0;k<=2;k++){
            float ratio=1+.5f*k;
            assert(fabsf(fixed_stroke(ratio,turn,false)/base-ratio)<.01f);
        }
        fixed_stroke(2,turn,true);
    }
    for(unsigned wrist=1;wrist<=2;wrist++)for(unsigned j=0;j<2;j++){
        step(wrist,WATER_DIRECT,100,100,j);
        step(wrist,WATER_COORD,0,20,j);
        float a=step(wrist,WATER_COORD,25,20,j);
        float b=step(wrist,WATER_COORD,50,20,j);
        float c=step(wrist,WATER_COORD,80,100,j);
        float d=step(wrist,WATER_COORD,100,50,j);
        assert(a>0 && a<b && b<c && c<d);
    }
    gates(WATER_DIRECT);gates(WATER_COORD);
    return 0;
}
