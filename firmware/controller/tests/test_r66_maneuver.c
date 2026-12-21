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

static void tick(run_t *a,float yaw,float rate,unsigned dt)
{
    motion_snapshot_t *m=&a->m;
    unified_state_t *s=&m->unified;
    const water_task_t *t=&a->r.task;
    double q[]={cos(yaw*MOTION_PI/360),0,0,sin(yaw*MOTION_PI/360)},g[]={0,0,rate*MOTION_PI/180};
    float old[5];
    memcpy(old,m->output_us,sizeof old);
    a->now+=dt;
    unsigned age=(a->now-1000)%a->period;
    motion_depth_sample(m,m->depth_target_m,a->now-age,age,true);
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
    assert(2*MOTION_PI*p[U_F]*fmaxf(p[U_A],p[U_B])*(1+side)<=450.001f);
    assert(p[U_A]>=30 && p[U_A]+fabsf(p[U_EQ])<=a->w.coord_limit_deg+.0001f);
    assert(motion_range(p[U_B],30,40));
    if(a->r.id==WATER_DIRECT || !t->forward_pct)assert(p[U_W]==0 && p[U_B]==40);
    for(unsigned j=0;j<4;j++){
        unsigned ch=m->config.channel[j];
        float change=fabsf(roundf(old[ch])-roundf(m->output_us[ch]));
        assert(change*(j%2?.06f:.09f)<=.46f*dt+.0001f);
    }
    assert(m->output_us[2]==old[2]);
    a->held+=!!(s->flags&U_ALLOCATION_HELD);
    a->clips+=!!(s->flags&U_PWM_CLIPPED);
    assert(fabsf(s->target[2]-s->residual[2]-a->w.effort_scale*water_coord_dot(s->up,s->wrench))<.00001f);
    assert(fabsf(s->target[3]-s->residual[3]-p[U_EQ]/6)<.00001f);
}

static void anchors(void)
{
    float q[UQ_COUNT]={[U_AP]=-30,[U_A]=45,[U_B]=40},b[6];
    for(unsigned i=0;i<5;++i){
        q[U_F]=r66_grid_hz[i];
        for(int dir=-1;dir<=1;dir++){
            q[U_EQ]=dir*5;q[U_DW]=-.1f*dir;q[U_W]=0;
            assert(r66_mnv_predict(q,b));
            for(unsigned j=0;j<6;j++)assert(fabsf(1000*b[j]-r66_predict(0,q[U_F],dir,j))<.0001f);
        }
        q[U_EQ]=q[U_DW]=0;q[U_W]=-.2f;
        assert(r66_mnv_predict(q,b));
        assert(fabsf(1000*b[2]-r66_predict(1,q[U_F],0,2))<.0001f);
        assert(fabsf(1000*b[0]-r66_predict(1,q[U_F],0,0))<.0001f);
    }
    q[U_F]=1.1f;q[U_A]=35;
    assert(r66_mnv_predict(q,b) && fabsf(1000*b[2]-70.393f)<.001f);
    q[U_F]=1.5f;q[U_B]=35;
    for(int dir=-1;dir<=1;dir++){
        q[U_EQ]=dir*6;q[U_DW]=-.12f*dir;
        assert(r66_mnv_predict(q,b));
        assert(fabsf(1000*b[0]-(dir?35.68045f:29.72039f))<.0001f);
        assert(fabsf(1000*b[2]-(dir?98.13919f:98.84339f))<.0001f);
        assert(fabsf(1000*b[5]-dir*3.75543f)<.0001f);
    }
    q[U_DW]=.1f;
    assert(!r66_mnv_predict(q,b));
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
    for(unsigned wrist=1;wrist<=2;wrist++){
        run_t a=make(WATER_COORD,wrist,100,100);
        water_task_t *t=&a.r.task;
        float limit=water_a_limit(wrist,true);
        for(int f=80;f<=150;f++)for(int e=-24;e<=24;e++)
        for(int j=0;j<=30;j++)for(int k=0;k<4;k++){
            float q[UQ_COUNT]={[U_F]=f*.01f,[U_AP]=-30,[U_W]=-.01f*j,[U_EQ]=e*.25f,
                               [U_A]=k%2?45:30,[U_B]=k<2?40:30},body[6];
            assert(water_coord_project(t,limit,q));
            float peak=fmaxf(q[U_A],q[U_B])*(1+fabsf(q[U_DW])+fabsf(q[U_W]));
            assert(2*MOTION_PI*peak*q[U_F]<=450.002f);
            assert(q[U_A]+fabsf(q[U_EQ])<=limit+.0001f);
            assert(r66_mnv_predict(q,body) && body[2]>0 && q[U_EQ]*body[5]>=0);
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

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    anchors();
    sweep();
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
