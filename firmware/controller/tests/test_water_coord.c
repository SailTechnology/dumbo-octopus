/* Host checks on the allocator, not measurements of underwater thrust. */
#include <assert.h>
#include <stdio.h>
#include "r66_wrist_coord.h"

static water_result_t trial(unsigned wrist,float forward)
{
    return (water_result_t){.id=WATER_COORD,.plan_id=1,.wrist=wrist,.weight_mn=70,
        .w4_extra_um=wrist==WATER_OPEN?680:0,.task={.enabled=true,.wait_s=1,.run_s=60,
        .min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=45,.b_deg=40,
        .depth_kp=.68f,.depth_kd=.95f,.depth_ki=.13f,.yaw_kp=.054f,.yaw_kd=.0233f,
        .yaw_pct=100,.forward_pct=forward}};
}

static void check_bounds(const water_result_t *r,const float *q)
{
    const float eps=.0001f;
    assert(motion_range(q[U_F],r->task.min_hz,r->task.max_hz));
    assert(fabsf(q[U_EQ])<=YAW_K_EQ_DEG*r->task.yaw_pct*.01f+eps);
    assert(fabsf(q[U_DW]+.02f*q[U_EQ])<eps);
    assert(fabsf(q[U_FB])+q[U_B]<=40+eps && motion_range(q[U_B],30,r->task.b_deg));
    for(int j=-1;j<=1;j+=2){
        float amp=q[U_A]+j*q[U_DA],offset=q[U_EQ]+j*q[U_RB];
        assert(motion_range(amp,30-eps,r->task.a_deg+eps));
        assert(amp+fabsf(offset)<=water_a_limit(r->wrist,true)+eps);
        float base=1+fabsf(q[U_W]-j*q[U_DW]);
        float speed=2*MOTION_PI*q[U_F]*fmaxf(amp*(base+2*fabsf(q[U_AR])),q[U_B]*(base+2*fabsf(q[U_BR])));
        assert(speed<=450.001f);
    }
    if(!r->task.forward_pct){
        assert(!q[U_DA] && !q[U_FB] && !q[U_RB] && q[U_B]==40);
        assert(fabsf(q[U_A]-fminf(r->task.a_deg,water_a_limit(r->wrist,true)-fabsf(q[U_EQ])))<eps);
    }
}

static void configuration(void)
{
    const r66_plant_t *open=r66_plant(WATER_OPEN),*folded=r66_plant(WATER_FOLDED);
    assert(!r66_plant(0) && !r66_plant(3) && !water_coord_scale(NULL));
    assert(open->prior==R66_PRIOR_OPEN8 && folded->prior==R66_PRIOR_BARE);
    float q[UQ_COUNT],a[6],b[6],support;
    /* Direct 1.10 Hz CFD anchors: all six channels must be in N, N*m. */
    unified_seed(1,q);q[U_F]=1.10f;
    for(int i=0;i<2;i++)for(int j=0;j<2;j++)for(int k=0;k<2;k++){
        q[U_A]=r66_cfd_flap_a[i];q[U_B]=r66_cfd_flap_b[j];q[U_W]=r66_cfd_flap_w[k];
        assert(r66_predict_cfd_core(q,a,&support) && support==R66_CFD_SUPPORT_ANCHOR);
        for(int axis=0;axis<6;axis++)
            assert(fabsf(a[axis]*1000.f-r66_cfd_flap_v[i][j][k][axis])<.00003f);
    }
    unified_seed(1,q);q[U_F]=1;
    for(int i=0;i<=2;i++)assert(!r66_predict_prior(q,(r66_prior_t)i,a,&support));
    assert(r66_predict_prior(q,open->prior,a,&support) && support==R66_CFD_SUPPORT_SEPARABLE);
    assert(r66_predict_prior(q,folded->prior,b,&support) && support==R66_CFD_SUPPORT_SEPARABLE);
    assert(fabsf(a[2]-.06988942f)<1e-6f && fabsf(b[2]-.06988942f)<1e-6f);
    assert(fabsf(a[2]-b[2])<1e-7f);
    assert(fabsf(water_coord_scale(open)*a[2]-.070f)<1e-6f);
    assert(fabsf(water_coord_scale(folded)*b[2]-.070f)<1e-6f);
    q[U_F]=1.5f;
    assert(r66_predict_prior(q,open->prior,a,&support) && support==R66_CFD_SUPPORT_SEPARABLE);
    assert(fabsf(a[2]-.16498349f)<1e-6f);
    assert(fabsf(a[5]+.00052880534f)<1e-8f);
    assert(!r66_cfd_frequency_series(r66_cfd_warp_v,1.5f,b));
    q[U_F]=1;
    for(int i=0;i<2;i++){
        q[U_W]=i?-.20f:0;
        assert(r66_predict_prior(q,open->prior,a,&support));
        q[U_W]+=i?-.00001f:.00001f;
        assert(r66_predict_prior(q,open->prior,b,&support) && support==R66_CFD_SUPPORT_NONE);
        for(unsigned j=0;j<6;j++)assert(fabsf(a[j]-b[j])<.00002f);
    }
    q[U_W]=0;
    q[U_A]=30;
    assert(r66_predict_prior(q,open->prior,a,&support));
    assert(r66_predict_prior(q,folded->prior,b,&support));
    assert(fabsf(a[2]-.08077214f)<1e-6f && fabsf(b[2]-.06462440f)<1e-6f);
    assert(water_coord_scale(open)*a[2]-water_coord_scale(folded)*b[2]>.010f);
    /* Switch only the prior, then only the geometry. */
    r66_plant_t other=*open;other.prior=folded->prior;
    assert(water_coord_scale(&other)==water_coord_scale(folded));
    water_result_t r=trial(WATER_OPEN,0);
    float copy[UQ_COUNT];
    q[U_EQ]=3.75f;memcpy(copy,q,sizeof q);
    assert(water_coord_project(&r.task,open->online_a_deg,q));
    assert(water_coord_project(&r.task,other.online_a_deg,copy));
    assert(!memcmp(q,copy,sizeof q) && q[U_A]==42.25f);
    assert(water_coord_project(&r.task,folded->online_a_deg,copy) && copy[U_A]==43.75f);
    assert(r66_predict_prior(q,other.prior,a,&support));
    assert(r66_predict_prior(q,folded->prior,b,&support) && !memcmp(a,b,sizeof a));
    puts("PASS independent prior, geometry and trim normalization");
}

static void projection(void)
{
    float q[UQ_COUNT],w[6],support;
    unified_seed(1,q);
    assert(!r66_gait_predict(q,0,w,&support) && !r66_gait_predict(q,3,w,&support));
    water_result_t edge=trial(WATER_OPEN,60);
    q[U_EQ]=-.5630081296f;q[U_RB]=-1.0000002384f;q[U_DA]=1.4984874725f;
    assert(water_coord_project(&edge.task,water_a_limit(edge.wrist,true),q));
    assert(fabsf(q[U_EQ]+q[U_RB])+(q[U_A]+q[U_DA])<=46);
    for(unsigned wrist=1;wrist<=2;wrist++){
        water_result_t r=trial(wrist,0);
        for(unsigned prior=20;prior<=150;prior+=65){
            water_result_t fixed=r;
            fixed.task.min_hz=fixed.task.max_hz=1;
            fixed.weight_mn=prior;
            assert(fabsf(prior*.001f+water_balance_limit(&fixed,1)-.150f)<1e-6f);
            assert(fabsf(prior*.001f+water_balance_limit(&fixed,-1)-.020f)<1e-6f);
        }
        for(int i=0;i<=300;i++){
            q[U_F]=1.5f;q[U_EQ]=3.75f*sinf(i*(2*MOTION_PI/300));
            q[U_W]=-.30f;q[U_BR]=-.06f;q[U_AR]=.06f;
            assert(water_coord_project(&r.task,water_a_limit(wrist,true),q));
            check_bounds(&r,q);
            assert(r66_gait_predict(q,wrist,w,&support) && support>=R66_CFD_SUPPORT_NONE);
        }
        assert(q[U_A]==45);
        r.task.forward_pct=100;
        for(int i=0;i<2000;i++){
            q[U_F]=.8f+.7f*(i%16)/15;q[U_A]=45;q[U_B]=40;
            q[U_DA]=(i%5)-2;q[U_EQ]=3.75f*sinf(i*.87f);q[U_RB]=4*cosf(i*.4f);
            q[U_FB]=3*sinf(i);q[U_W]=-.3f;q[U_AP]=-45+30*(i%11)/10.f;
            q[U_BR]=.06f;q[U_AR]=-.06f;
            assert(water_coord_project(&r.task,water_a_limit(wrist,true),q));
            check_bounds(&r,q);
            for(int k=0;k<64;k++){
                float angles[4];unified_angles(q,2*MOTION_PI*k/64,angles);
                assert(water_angles_allowed(wrist,true,angles));
            }
        }
        q[U_FB]=NAN;
        assert(!water_coord_project(&r.task,water_a_limit(wrist,true),q) && !r66_gait_predict(q,wrist,w,&support));
        unified_seed(1,q);
    }
    puts("PASS both wrist boxes, release, differential extremes, speed and model rejection");
}

typedef struct { float x,z,u,request,tail_step;unsigned flags; } response_t;

static response_t solve(unsigned wrist,float forward,float lift,float u,float yaw_deg)
{
    water_result_t r=trial(wrist,forward);
    motion_snapshot_t m={.config=motion_defaults(),.yaw_error_deg=yaw_deg};
    water_work_t work={.wrist=wrist,.plant=r66_plant(wrist)};
    work.coord_limit_deg=work.plant->online_a_deg;
    work.effort_scale=water_coord_scale(work.plant);
    unified_state_t *s=&m.unified;
    unified_seed(1,s->q);
    s->q[U_F]=1;s->target[2]=lift;
    work.depth.demand=u*YAW_K_DRIVE;
    work.depth.hz_goal=unified_clip(sqrtf(lift/.070f),r.task.min_hz,r.task.max_hz);
    float tail_step=0;
    for(unsigned n=0;n<30;n++){
        s->flags=0;
        assert(water_coord_allocate(&work,&r.task,&m));
        assert(s->allocation_evaluations<=WATER_COORD_MAX_EVAL);
        check_bounds(&r,s->goal);
        if(n>=25)for(unsigned j=0;j<UQ_COUNT;j++)
            tail_step=fmaxf(tail_step,fabsf(s->goal[j]-s->q[j]));
        memcpy(s->q,s->goal,sizeof s->q);
        assert(water_coord_observe(&work,&r,&m));
    }
    return (response_t){s->target[4]-s->residual[4],s->target[2]-s->residual[2],
        s->target[3]-s->residual[3],s->target[4],tail_step,s->flags};
}

static void demand_grid(void)
{
    float dx=0,dz=0,off=0,tail=0;
    unsigned count=0;
    for(unsigned w=1;w<=2;w++)for(int k=-2;k<=2;k++)for(int z=45;z<=150;z+=5){
        float lift=z*.001f,u=.4f*k;
        response_t a=solve(w,100,lift,u,0),b=solve(w,100,lift,u,90);
        if(!(a.request>0 && a.x>0 && b.request==0))
            printf("grid fail W%u lift=%.3f u=%.2f: a req/x/u=%.4f/%.4f/%.4f b req/x/u=%.4f/%.4f/%.4f\n",
                   w,lift,u,a.request,a.x,a.u,b.request,b.x,b.u);
        assert(a.request>0 && a.x>0 && b.request==0);
        assert(fabsf(a.u-u)<.0001f && fabsf(b.u-u)<.0001f);
        dx=fmaxf(dx,fabsf(a.x-a.request));
        dz=fmaxf(dz,fmaxf(fabsf(a.z-lift),fabsf(b.z-lift)));
        off=fmaxf(off,fabsf(b.x));
        tail=fmaxf(tail,fmaxf(a.tail_step,b.tail_step));
        ++count;
    }
    printf("%u paired demands: worst dx=%.3f dz=%.3f off90=%.3f mN tail_step=%g\n",
           count,dx*1000,dz*1000,off*1000,tail);
    assert(dx<=.005f && dz<=.00301f && off<=.005f && tail<.0001f);
}

static void demands(void)
{
    for(unsigned wrist=1;wrist<=2;wrist++){
        float last=-1,capacity=solve(wrist,100,.070f,0,0).request;
        assert(capacity>.02f);
        for(int pct=0;pct<=100;pct+=25){
            response_t a=solve(wrist,pct,.070f,0,0);
            printf("W%u %3d%% request=%6.2f Fx=%6.2f Z=%6.2f mN\n",wrist,pct,1000*a.request,1000*a.x,1000*a.z);
            assert(fabsf(a.request-capacity*pct*.01f)<1e-5f && a.x>last);
            assert(fabsf(a.x-a.request)<.003f && fabsf(a.z-.070f)<.003f);
            last=a.x;
        }
        for(int k=-1;k<=1;k+=2){
            response_t a=solve(wrist,100,.070f,k,90);
            printf("W%u 90deg u=%+.2f Fx=%.2f Z=%.2f\n",wrist,a.u,1000*a.x,1000*a.z);
            assert(a.request==0 && fabsf(a.x)<.003f && fabsf(a.u-k)<.0001f);
            assert(fabsf(a.z-.070f)<.003f);
        }
        response_t a=solve(wrist,100,.300f,.7f,12);
        printf("W%u overload request=%.2f Fx=%.2f Z=%.2f u=%.2f limited=%d\n",wrist,1000*a.request,
               1000*a.x,1000*a.z,a.u,!!(a.flags&U_FORCE_LIMITED));
        assert(a.flags&U_FORCE_LIMITED);
        assert((a.flags&U_FORWARD_RESIDUAL) && a.request==0 && fabsf(a.u-.70f)<.0001f);
    }
}

static void dynamic(unsigned wrist,unsigned pct,unsigned hz10,bool jitter)
{
    water_result_t r=trial(wrist,pct);
    if(hz10)r.task.min_hz=r.task.start_hz=r.task.max_hz=hz10*.1f;
    assert(water_task_allowed(&r.task,r.id,wrist,r.weight_mn,r.w4_extra_um));
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&r.task);
    const unsigned channels[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=channels[j];}
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_target_m=m.depth_m=1;m.depth_valid=true;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    double attitude[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&m,1000,true,attitude,gyro));
    water_work_t w={.session=1,.wrist=wrist,.w4_extra_um=r.w4_extra_um};
    float peak=0,pulse_peak=0,span=0,minimum=45,small_b=40,high_b=0;
    unsigned clips=0,held=0;
    float last[4]={0};
    uint64_t elapsed=0;
    static const unsigned dt_ms[]={4,6,3,7,2,8,5,5,1,9,20,21};
    for(unsigned i=1;i<=8000;i++){
        unsigned dt=jitter?dt_ms[i%(sizeof dt_ms/sizeof *dt_ms)]:5;
        elapsed+=dt;
        uint64_t now=1000+elapsed,age=elapsed%50;
        unsigned stage=(i/400)%5;
        float yaw=stage==1?55:stage==2?-55:stage==3?100:0;
        attitude[0]=cos(yaw*MOTION_PI/360);attitude[3]=sin(yaw*MOTION_PI/360);
        float z=i<400?1.f:1+.090f*sinf((elapsed-age)*.001f);
        motion_depth_sample(&m,z,now-age,age,true);
        const char *error=water_advance(&w,&r,&m,now,true,attitude,gyro);
        if(error)printf("tick %u: %s\n",i,error);
        assert(!error);
        water_coord_commit(&w,&r,&m);
        unified_state_t *s=&m.unified;
        check_bounds(&r,s->q);
        if(i==1)assert(fabsf(s->target[2]-.070f)<.00001f);
        if(hz10)assert(fabsf(s->q[U_F]-r.task.start_hz)<.00001f);
        if(i%400==395){
            if(!stage || stage==4)assert(fabsf(s->q[U_EQ])<.01f);
            else assert(s->q[U_EQ]*yaw<0 && fabsf(s->q[U_EQ])>3.7f);
        }
        if(s->flags&U_PWM_CLIPPED)++clips;
        if(s->flags&U_ALLOCATION_HELD)++held;
        minimum=fminf(minimum,s->q[U_A]);
        small_b=fminf(small_b,s->q[U_B]);high_b=fmaxf(high_b,s->q[U_B]);
        span=fmaxf(span,fabsf(s->q[U_AP]+30));
        for(unsigned j=0;j<4;j++){
            float deg=j%2?.06f:.09f;
            float rate=1000.f/fminf(20,dt);
            peak=fmaxf(peak,fabsf(m.logical_us[j]-last[j])*deg*rate);
            pulse_peak=fmaxf(pulse_peak,fabsf(roundf(m.output_us[channels[j]])-roundf(1500-last[j]))*deg*rate);
            last[j]=m.logical_us[j];
        }
    }
    printf("W%u %u%% f=%s%d jitter=%d minA=%.2f B=%.2f..%.2f phase_span=%.1f dps=%.2f rounded=%.2f clip/held=%u/%u\n",
        wrist,pct,hz10?"fixed/10:":"free:",hz10,jitter,minimum,small_b,high_b,span,peak,pulse_peak,clips,held);
    assert(peak<=460.01f && pulse_peak<=460.01f);
    assert(jitter?clips>0:clips==0);
    assert(!strcmp(water_advance(&w,&r,&m,m.updated_ms+MOTION_IMU_MAX_MS+1,true,attitude,gyro),"water_timing"));
    if(!pct)assert(fabsf(minimum-(wrist==WATER_OPEN?42.25f:43.75f))<.001f);
    if(pct && hz10==10)assert(high_b-small_b>.5f && span>1);
    assert(w.plant && w.plant->wrist==wrist);
    w.plant=r66_plant(3-wrist);
    assert(!strcmp(water_advance(&w,&r,&m,m.updated_ms+5,true,attitude,gyro),"water_wrist"));
    w.plant=r66_plant(wrist);
    r.wrist=3-wrist;r.w4_extra_um=r.wrist==WATER_OPEN?680:0;
    assert(!strcmp(water_advance(&w,&r,&m,m.updated_ms+5,true,attitude,gyro),"water_wrist"));
}

/* Values below define a synthetic actuator, NOT an S2 calibration. */
static const r66_wrist_profile_t fixture={.swept_a_deg=42,.close_per_s=1.8f,.open_per_s=.8f,
    .tolerance=.01f,.max_lag=.20f,.max_age_ms=30,.settle_ms=100,.timeout_ms=1200};

static void wrist_faults(void)
{
    water_work_t w={.session=1,.wrist=WATER_OPEN};
    r66_wrist_coord_t c;
    r66_wrist_profile_t invalid=fixture;
    invalid.swept_a_deg=0;
    assert(!r66_wrist_begin(&c,&w,&invalid,1000));
    invalid.swept_a_deg=47.5f;
    assert(!r66_wrist_begin(&c,&w,&invalid,1000));
    assert(r66_wrist_begin(&c,&w,&fixture,1000));
    r66_wrist_feedback_t f={.sample_ms=950};
    assert(!strcmp(r66_wrist_step(&c,1,f,1005),"wrist_feedback"));
    f.sample_ms=1005;
    assert(!strcmp(r66_wrist_step(&c,NAN,f,1005),"wrist_feedback"));
    for(unsigned i=1;i<=240;i++){
        f.sample_ms=1000+5*i;
        assert(!r66_wrist_step(&c,1,f,f.sample_ms));
        assert(!c.command && c.view.endpoint==WATER_OPEN);
    }
    r66_wrist_coord_t stuck=c;
    f.sample_ms=2210;
    assert(!strcmp(r66_wrist_step(&stuck,1,f,2210),"wrist_timeout"));
    f.fins_clear=true;f.sample_ms=2205;
    assert(!r66_wrist_step(&c,1,f,2205) && c.command>0);
    f.fins_clear=false;f.sample_ms=2210;
    assert(!strcmp(r66_wrist_step(&c,1,f,2210),"wrist_sweep"));
    f.fins_clear=true;f.position=.5f;f.sample_ms=2215;
    assert(!strcmp(r66_wrist_step(&c,1,f,2215),"wrist_tracking"));
}

static void combination(unsigned pct)
{
    water_result_t r=trial(WATER_OPEN,pct);
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=r.w4_extra_um};
    r66_wrist_coord_t wrist;
    assert(r66_wrist_begin(&wrist,&w,&fixture,1000));
    motion_config_t cfg=motion_defaults();
    cfg.stabilize=cfg.depth_hold=cfg.autonomous=cfg.unified_bench_frame=true;
    cfg.unified_net_weight_n=.070f;
    water_gains(&cfg,&r.task);
    const unsigned channels[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){cfg.direction[j]=-1;cfg.channel[j]=channels[j];}
    motion_snapshot_t m;
    motion_begin(&m,&cfg,1000,1);
    m.depth_target_m=m.depth_m=1;m.depth_valid=true;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    double attitude[]={1,0,0,0},gyro[]={0,0,0};
    assert(motion_advance(&m,1000,true,attitude,gyro));
    float pos=0;
    unsigned moving=0,holding=0,swaps=0,seen=0,delayed=0,reversals=0;
    int dir=0;
    unsigned phased=0;
    for(unsigned i=1;i<=3000;i++){
        uint64_t now=1000+5*i;
        float target=i<300?0:i<700?1:i<1050?.45f:i<1100?0:i<1350?1:0;
        float old=wrist.command,phase=m.unified.phase;
        if(i>2000)target=.5f+.06f*sinf(phase+.7f);
        pos+=.125f*(old-pos);
        r66_wrist_feedback_t f={now,pos,i>380};
        float yaw=24*sinf(.006f*i);
        attitude[0]=cos(yaw*MOTION_PI/360);attitude[3]=sin(yaw*MOTION_PI/360);
        if(!(i%10))motion_depth_sample(&m,1+.018f*sinf(.004f*i),now,0,true);
        unsigned before=wrist.view.endpoint;
        const char *err=r66_combined_advance(&wrist,target,f,&w,&r,&m,now,true,attitude,gyro);
        if(err)fprintf(stderr,"combination %u at %u: %s\n",pct,i,err);
        assert(!err);
        water_coord_commit(&w,&r,&m);
        assert(m.session_id==1 && r.wrist==WATER_OPEN && w.combined);
        assert(m.output_us[2]==cfg.center_us[2]+cfg.trim_us[2]);
        assert(fabsf(m.unified.phase-fmodf(phase+2*MOTION_PI*m.unified.q[U_F]*.005f,2*MOTION_PI))<.00001f);
        assert(w.plant->wrist==wrist.view.endpoint && w.coord_limit_deg==wrist.view.limit_deg);
        assert(motion_range(wrist.command-old,-.00401f,.00901f));
        assert(water_angles_within(w.coord_limit_deg,m.unified.angles_deg));
        if(wrist.command!=old){
            assert(w.transient && f.fins_clear && w.coord_limit_deg==fixture.swept_a_deg);
            int d=wrist.command>old?1:-1;
            if(i<=2000 && dir && d!=dir)++reversals;
            dir=d;++moving;
        }
        if(w.transient)assert(!w.adaptive.started && !w.adaptive.lift.n && !w.adaptive.yaw.n);
        if(i<=2000 && wrist.phase==WRIST_HOLD){assert(wrist.command==.45f && w.transient);++holding;}
        if(before!=wrist.view.endpoint){
            assert(wrist.phase==WRIST_AT_END && fabsf(pos-target)<=fixture.tolerance);
            ++swaps;
        }
        if(wrist.command==1 && before==WATER_OPEN && wrist.view.endpoint==before)++delayed;
        if(i>=300 && i<=380)assert(wrist.command==0);
        if(i==650)assert(w.plant->prior==R66_PRIOR_BARE && !w.transient);
        if(i==2000)assert(w.plant->prior==R66_PRIOR_OPEN8 && !w.transient && w.adaptive.started);
        if(i>2200){
            assert(wrist.command==target && w.transient && w.coord_limit_deg==fixture.swept_a_deg);
            ++phased;
        }
        if(wrist.phase==WRIST_TRACK && fabsf(m.unified.q[U_EQ])>.1f)++seen;
    }
    assert(moving>500 && holding>30 && swaps==2 && delayed>20 && reversals==3 && seen>50);
    assert(phased==800);
    assert(!strcmp(water_advance(&w,&r,&m,m.updated_ms+5,true,attitude,gyro),"water_wrist"));
    printf("PASS combined %u%%: %u moving, %u intermediate hold, %u switches, %u reversals, %u phased\n",
           pct,moving,holding,swaps,reversals,phased);
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    configuration();wrist_faults();combination(0);combination(100);
    projection();demands();demand_grid();
    for(unsigned wrist=1;wrist<=2;wrist++)for(unsigned pct=0;pct<=100;pct+=100){
        dynamic(wrist,pct,0,false);dynamic(wrist,pct,10,false);dynamic(wrist,pct,15,false);
        dynamic(wrist,pct,15,true);
    }
    return 0;
}
