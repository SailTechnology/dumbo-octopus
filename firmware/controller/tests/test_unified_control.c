#include <assert.h>
#include <stdio.h>
#include <time.h>
#include "motion_control.h"
#include "yaw_probe.h"

static void model_and_motion(void)
{
    float q[UQ_COUNT]={1,0,0,0,0,0,0,0,45,-30,40,0},w[6],angle[4];
    unified_model(q,1,w);
    assert(fabsf(w[0]+.00723997333f)<1e-6f);
    assert(fabsf(w[1]+.00741489872f)<1e-6f);
    assert(fabsf(w[2]-.08849550794f)<1e-6f);
    for(unsigned n=0;n<100;n++) {
        unified_angles(q,n*.062831853f,angle);
        assert(fabsf(angle[0]+angle[2])<1e-5f);
        assert(fabsf(angle[1]+angle[3])<1e-5f);
    }
    q[0]=1.5f;q[8]=60;
    unified_model(q,1,w);assert(fabsf(w[2]-.27771014f)<2e-5f);
    q[U_B]=0;unified_model(q,1,w);for(unsigned i=0;i<6;i++)assert(w[i]==0);
}

static void allocator_checks(void)
{
    motion_config_t c=motion_defaults();unified_allocation_problem_t p={0};
    unified_problem(&p,&c);p.up[2]=1;p.heading[0]=1;
    p.target[0]=0;p.target[1]=-.00098f;p.target[2]=.09f;p.target[3]=0;p.target[4]=.08f;
    float q[UQ_COUNT],again[UQ_COUNT],w[6],r[5];
    unified_allocate(&p,q,w,r);
    printf("allocation z=%g forward=%g moments=%g/%g/%g flags=%u evals=%u f=%g A=%g B=%g\n",
        w[2],w[0],w[3],w[4],w[5],unified_allocate(&p,again,w,r),p.evaluations,q[0],q[8],q[10]);
    for(unsigned i=0;i<UQ_COUNT;i++)assert(q[i]==again[i]);
    for(unsigned n=0;n<300;n++) {
        float angles[4];unified_angles(q,n*.03f,angles);
        for(unsigned i=0;i<4;i++)assert(angles[i]>=p.angle_low[i]-.001f&&angles[i]<=p.angle_high[i]+.001f);
    }
    /* Actual installation spans are part of feasible allocation. */
    for(unsigned i=0;i<5;i++){c.min_us[i]=1400;c.max_us[i]=1600;}
    unified_problem(&p,&c);unified_allocate(&p,q,w,r);
    for(unsigned n=0;n<300;n++) {
        float angles[4];unified_angles(q,n*.03f,angles);
        for(unsigned i=0;i<4;i++)assert(angles[i]>=p.angle_low[i]-.001f&&angles[i]<=p.angle_high[i]+.001f);
    }
}

static void yaw_roll_prior_checks(void)
{
    float q[UQ_COUNT]={1,0,0,0,0,0,0,0,45,-30,40,0},w[6];
    assert(unified_roll_yaw_arm(0)==0);
    assert(fabsf(unified_roll_yaw_arm(12)+unified_roll_yaw_arm(-12))<1e-8f);
    for(unsigned mode=0;mode<2;mode++)for(int sign=-1;sign<=1;sign+=2) {
        q[U_EQ]=sign*12;
        unsigned flags=unified_model(q,mode,w);
        float baseline=-.00466731233f*w[1]+.00001926849f*w[0];
        float tilt=w[5]-baseline;
        assert(flags&U_YAW_GEOMETRY_PRIOR);
        assert(!(flags&U_MODEL_EXTRAPOLATED));
        assert(sign*tilt>.001f);
        assert(fabsf(tilt-unified_roll_yaw_arm(q[U_EQ])*w[2])<1e-7f);
    }
    q[U_B]=0;unified_model(q,1,w);assert(w[5]==0);
    q[U_B]=40;q[U_F]=0;unified_model(q,1,w);assert(w[5]==0);

    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=c.depth_hold=true;
    c.unified_adaptation=false;c.unified_frequency_max_hz=1.5f;
    c.unified_depth_kp=.8f;c.unified_depth_ki=.03f;c.unified_depth_kd=1.5f;
    c.unified_net_weight_n=.09f;
    c.unified_yaw_kp=.0032f;c.unified_yaw_ki=0;c.unified_yaw_kd=.0030f;
    const float rpy[3]={0},rate[3]={0};
    for(int sign=-1;sign<=1;sign+=2) {
        unified_state_t s={0};
        for(unsigned n=0;n<600;n++)
            assert(unified_update(&s,&c,.005f,true,rpy,rate,sign*90,true,0,0,0,0));
        assert(sign*s.q[U_EQ]>4 && fabsf(s.q[U_EQ])<=12.001f);
        assert(sign*s.wrench[5]>.002f);
        assert(fabsf(s.wrench[2]-.09f)<.008f);
        assert(fabsf(s.q[U_B]-40)<.01f && fabsf(s.q[U_DA])<1e-5f);
        assert(!(s.flags&U_MODEL_EXTRAPOLATED));
        unified_allocation_problem_t p={0};unified_problem(&p,&c);
        for(unsigned n=0;n<360;n++) {
            float angles[4];unified_angles(s.q,n*.01745329252f,angles);
            for(unsigned i=0;i<4;i++)
                assert(angles[i]>=p.angle_low[i]-.001f && angles[i]<=p.angle_high[i]+.001f);
        }
        printf("roll yaw prior sign=%d bias=%g DW=%g predicted=%g depth=%g\n",
            sign,s.q[U_EQ],s.q[U_DW],s.wrench[5],s.wrench[2]);
        float scaled[6],y[5];p.scale_z=.8f;
        unified_predict(&p,s.q,scaled,y);
        assert(fabsf(scaled[5]-s.wrench[5]+.2f*unified_roll_yaw_arm(s.q[U_EQ])*s.wrench[2])<1e-7f);
    }
    const float tilted[3]={30,20,0},body[3]={0,10,20};
    assert(fabsf(unified_heading_rate_dps(rpy,body)-20)<1e-5f);
    assert(fabsf(unified_heading_rate_dps(tilted,body)-23.752f)<.002f);
    const float vertical[3]={0,90,0};
    assert(isfinite(unified_heading_rate_dps(vertical,body)));
}

static void integral_and_depth_filter_checks(void)
{
    float v=unified_integral(.02f,.01f,.05f,.005f,.05f,.12f);
    assert(v<.02f && v>.017f); /* saturated-positive windup unwinds */
    v=unified_integral(-.02f,.01f,.05f,.005f,.05f,.12f);
    assert(fabsf(v+.02f)<1e-6f); /* never crosses to the opposite bias */
    v=unified_integral(0,-.01f,-.05f,.005f,.05f,.12f);
    assert(v==0);
    v=unified_integral(.02f,-.01f,0,.005f,.05f,.12f);
    assert(fabsf(v-.01f)<1e-6f);
    v=unified_integral(.119f,.01f,0,.005f,.05f,.12f);
    assert(fabsf(v-.12f)<1e-6f);

    motion_snapshot_t m={0};m.config=motion_defaults();m.config.controller_id=3;
    m.depth_target_m=1.0f;m.depth_m=m.depth_raw_m=1.0f;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    motion_depth_sample(&m,1.0f,1000,0,true);
    assert(m.depth_valid&&!m.depth_rejected&&m.depth_rejections==0);
    motion_depth_sample(&m,1.01f,1020,0,true);
    assert(m.depth_valid&&!m.depth_rejected&&m.depth_sample_ms==1020&&m.depth_rate_mps>0);
    motion_depth_sample(&m,-4.258f,1040,0,true);
    assert(m.depth_rejected&&m.depth_valid&&m.depth_rejections==1);
    assert(fabsf(m.depth_m-1.01f)<1e-6f&&fabsf(m.depth_raw_m+4.258f)<1e-6f);
    assert(fabsf(m.depth_error_m-.01f)<1e-6f&&m.depth_rate_mps==0);
    motion_depth_sample(&m,-4.258f,1040,0,true);
    assert(m.depth_rejections==1);
    motion_depth_sample(&m,-4.258f,1270,0,true);
    assert(m.depth_valid&&m.depth_rejections==2);
    motion_depth_sample(&m,-4.258f,1271,0,true);
    assert(!m.depth_valid);
    motion_depth_sample(&m,NAN,1300,0,true);
    assert(!m.depth_valid);
    printf("depth filter raw=%g held=%g rejections=%u\n",m.depth_raw_m,m.depth_m,m.depth_rejections);
}

static void priority_envelope_and_roll_checks(void)
{
    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=c.depth_hold=true;
    c.unified_adaptation=false;c.unified_frequency_max_hz=1.2f;c.unified_attitude_band_deg=15;
    unified_state_t s={0};unified_reset(&s,&c);
    const float rpy0[3]={0},rate0[3]={0};
    for(unsigned n=0;n<200;n++)
        assert(unified_update(&s,&c,.005f,true,rpy0,rate0,0,true,0,0,0,0));
    assert(fabsf(s.q[U_B]-40)<.01f&&fabsf(s.q[U_DA])<1e-5f);
    assert(s.q[U_F]>=.75f&&s.q[U_F]<=1.2001f&&s.q[U_A]>=30&&s.q[U_A]<=60);
    assert(!(s.flags&U_MODEL_EXTRAPOLATED));
    assert(s.allocation_evaluations<=80);
    assert(fabsf(s.wrench[2]-c.unified_net_weight_n)<.005f);
    printf("R66 hover envelope f=%g A=%g B=%g evals=%u flags=%u\n",
        s.q[U_F],s.q[U_A],s.q[U_B],s.allocation_evaluations,s.flags);

    float roll20[3]={20,0,0},fast100[3]={100,0,0};
    assert(unified_update(&s,&c,.005f,true,roll20,fast100,0,true,0,0,0,0));
    assert(s.roll_braking&&(s.flags&U_ROLL_BRAKING)&&s.roll_arm_speed_mps>.06f);
    assert(s.roll_stop_deg>0&&s.target[0]<0&&fabsf(s.target[0])<=.0025f);
    /* A pose step needs one bounded allocation interval to change the gait. */
    for(unsigned n=0;n<20;n++)
        assert(unified_update(&s,&c,.005f,true,roll20,fast100,0,true,0,0,0,0));
    float world_up=s.up[0]*s.wrench[0]+s.up[1]*s.wrench[1]+s.up[2]*s.wrench[2];
    printf("roll braking vertical predicted=%g target=%g residual=%g yaw=%g EQ=%g\n",
        world_up,s.target[2],s.residual[2],s.wrench[5],s.q[U_EQ]);
    assert(fabsf(world_up-s.target[2])<.006f);
    assert(fabsf(s.q[U_B]-40)<.01f&&fabsf(s.q[U_DA])<1e-5f);

    c.forward_force_n=.12f;unified_reset(&s,&c);
    for(unsigned n=0;n<600;n++)
        assert(unified_update(&s,&c,.005f,true,rpy0,rate0,0,true,0,0,0,0));
    assert(s.wrench[0]>.09f&&fabsf(s.wrench[2]-c.unified_net_weight_n)<.006f);
    assert(fabsf(s.wrench[5])<.0006f&&s.q[U_B]>=39.99f&&s.q[U_B]<=50.01f);
    assert(!(s.flags&U_FORWARD_RESIDUAL));
    printf("forward demand 0.12 -> %g N, yaw residual M=%g, B=%g flags=%u\n",
        s.wrench[0],s.wrench[5],s.q[U_B],s.flags);

    c.forward_force_n=.27f;unified_reset(&s,&c);
    for(unsigned n=0;n<600;n++)
        assert(unified_update(&s,&c,.005f,true,rpy0,rate0,0,true,0,0,0,0));
    assert(s.wrench[0]>.18f&&s.q[U_B]<=50.01f);
    assert((s.flags&U_FORWARD_RESIDUAL)!=0);
    printf("forward demand 0.27 -> %g N (B capped %g), residual flag set\n",s.wrench[0],s.q[U_B]);

    /* Attitude is soft: a large roll error must not stop mission output or
     * make the motion snapshot report a hard saturation by itself. */
    c.forward_force_n=0;const float roll10=10*MOTION_PI/180;
    double q[4]={cosf(roll10),sinf(roll10),0,0},gyro[3]={100*MOTION_PI/180,0,0};
    motion_snapshot_t m;motion_begin(&m,&c,0,1);m.depth_valid=true;m.depth_m=m.depth_target_m=1;
    for(unsigned n=1;n<=200;n++)assert(motion_advance(&m,n*5,true,q,gyro));
    assert(m.unified.roll_braking&&!(m.saturated));
    assert((m.unified.flags&U_ATTITUDE_RESIDUAL)!=0);
    printf("soft attitude roll=%g rate=%g saturated=%d flags=%u\n",
        m.body_rpy_deg[0],m.body_rate_dps[0],m.saturated,m.unified.flags);
}

static void startup_ramp_checks(void)
{
    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=c.depth_hold=true;
    c.unified_adaptation=false;c.unified_frequency_max_hz=1.2f;c.unified_attitude_band_deg=15;
    double q[4]={1,0,0,0},g[3]={0};motion_snapshot_t m;motion_begin(&m,&c,0,1);
    m.depth_valid=true;m.depth_target_m=m.depth_m=1;m.depth_error_m=0;
    unsigned previous[5]={1500,1500,1500,1500,1500};
    float max_pwm_step=0,max_f_step=0,previous_f=NAN,previous_qf=NAN;
    for(unsigned n=1;n<=200;n++) {
        assert(motion_advance(&m,n*5,true,q,g));
        float step=0;for(unsigned i=0;i<5;i++){
            step=fmaxf(step,fabsf((float)m.output_us[i]-(float)previous[i]));previous[i]=(unsigned)m.output_us[i];
        }
        max_pwm_step=fmaxf(max_pwm_step,step);
        if(n>1)max_f_step=fmaxf(max_f_step,fabsf(m.current_frequency_hz-previous_f));
        if(!isnan(previous_qf))max_f_step=fmaxf(max_f_step,fabsf(m.unified.q[U_F]-previous_qf));
        previous_f=m.current_frequency_hz;
        previous_qf=m.unified.q[U_F];
        if(n==1)assert(m.ramp<.05f);
        if(n==160)assert(m.ramp>.99f);
    }
    printf("startup ramp max 5ms PWM step=%g us, max f step=%g Hz\n",max_pwm_step,max_f_step);
    assert(max_pwm_step<350&&max_f_step<.02f);
    assert(fabsf(m.unified.q[U_B]-40)<.05f&&fabsf(m.unified.q[U_DA])<1e-5f);
    assert(!(m.unified.flags&U_MODEL_EXTRAPOLATED));
}

static void live_depth_path(void)
{
    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=c.depth_hold=true;c.unified_adaptation=false;
    double quat[4]={1,0,0,0},gyro[3]={0};motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);m.depth_valid=true;m.depth_target_m=1;m.depth_m=1;m.depth_error_m=0;
    assert(motion_advance(&m,1020,true,quat,gyro));
    float baseline=m.unified.wrench[2],q0=m.unified.q[0];
    m.depth_error_m=.20f;m.depth_m=1.20f;
    for(unsigned n=2;n<25;n++)assert(motion_advance(&m,1000+20*n,true,quat,gyro));
    printf("depth PWM path baseline=%g demand=%g force=%g f=%g->%g A=%g B=%g flags=%u\n",baseline,m.unified.target[2],m.unified.wrench[2],q0,m.current_frequency_hz,m.unified.q[U_A],m.unified.q[U_B],m.unified.flags);
    assert(m.unified.target[2]>.16f);
    assert(m.unified.wrench[2]>baseline+.03f);
    bool moving=false;for(unsigned i=0;i<4;i++){assert(m.output_us[i]>=500&&m.output_us[i]<=2500);moving=moving||fabsf(m.output_us[i]-1500)>100;}
    assert(moving);
    float old_target=m.unified.target[2];m.depth_rate_mps=.03f;
    for(unsigned n=25;n<35;n++)assert(motion_advance(&m,1000+20*n,true,quat,gyro));
    assert(m.unified.target[2]>=old_target);
    motion_snapshot_t r;motion_begin(&r,&c,3000,2);r.depth_valid=true;
    r.depth_target_m=1.0f;r.depth_m=1.10f;r.depth_error_m=.10f;
    for(unsigned n=1;n<=12;n++)assert(motion_advance(&r,3000+20*n,true,quat,gyro));
    float rate_target=r.unified.target[2];r.depth_rate_mps=.03f;
    for(unsigned n=13;n<=20;n++)assert(motion_advance(&r,3000+20*n,true,quat,gyro));
    assert(r.unified.target[2]>rate_target+.02f);
    c.forward_force_n=.20f;m.config=c;
    for(unsigned n=35;n<45;n++)assert(motion_advance(&m,1000+20*n,true,quat,gyro));
    assert(m.unified.target[4]==.20f && m.unified.allocations>4);
}

static void heading_hold_path(void)
{
    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=true;
    c.unified_adaptation=false;c.unified_yaw_kp=.02f;c.unified_yaw_kd=.01f;
    const float yaw=30*.01745329252f;
    double q[4]={cosf(yaw*.5f),0,0,sinf(yaw*.5f)},gyro[3]={0,0,20};
    motion_snapshot_t m;motion_begin(&m,&c,2000,1);m.depth_valid=true;
    assert(motion_advance(&m,2020,true,q,gyro));
    assert(fabsf(m.target_yaw_deg-30)<.05f);
    assert(m.yaw_error_deg<.05f);
    assert(m.unified.target[3]<-.005f);
    printf("heading lock target=%g error=%g demand=%g flags=%u\n",
        m.target_yaw_deg,m.yaw_error_deg,m.unified.target[3],m.unified.flags);
}

static void hover_heading_hold_checks(void)
{
    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=c.depth_hold=true;
    c.unified_adaptation=false;c.unified_frequency_max_hz=1.5f;
    c.unified_depth_kp=.8f;c.unified_depth_ki=.03f;c.unified_depth_kd=1.5f;
    c.unified_net_weight_n=.09f;
    c.unified_yaw_kp=.0014f;c.unified_yaw_ki=0;c.unified_yaw_kd=.0015f;
    const float errors[]={-180,-179,-120,-90,-30,0,30,90,120,179,180};
    for(unsigned i=0;i<sizeof errors/sizeof *errors;i++) {
        unified_state_t s={0};
        float feedback=unified_yaw_feedback(&s,errors[i]);
        assert(fabsf(feedback)<=1 && feedback*errors[i]>=0);
        if(fabsf(errors[i])>=90)assert(fabsf(feedback)>.999f);
        if(fabsf(errors[i])<=90)
            assert(fabsf(feedback-sinf(errors[i]*.01745329252f))<1e-6f);
    }
    unified_state_t wrap={0};
    assert(unified_yaw_feedback(&wrap,179)>.999f);
    assert(unified_yaw_feedback(&wrap,-179)>.999f);
    assert(unified_yaw_feedback(&wrap,-174)<-.999f);
    assert(unified_yaw_feedback(&wrap,179)<-.999f);
    assert(unified_yaw_feedback(&wrap,174)>.999f);
    unified_reset(&wrap,&c);assert(wrap.yaw_feedback==0);
    assert(unified_yaw_feedback(&wrap,-180)<-.999f);
    assert(unified_yaw_feedback(&wrap,360)==0);

    const float rpy[3]={0},zero_rate[3]={0};
    for(int sign=-1;sign<=1;sign+=2) {
        unified_state_t s={0};
        for(unsigned n=0;n<400;n++)
            assert(unified_update(&s,&c,.005f,true,rpy,zero_rate,sign*179,true,0,0,0,0));
        assert(fabsf(s.target[3]-sign*c.unified_yaw_kp)<1e-6f);
        assert(sign*s.wrench[5]>.0002f);
        assert(fabsf(s.q[U_B]-40)<.01f && fabsf(s.q[U_DA])<1e-5f);
        printf("hover heading error=%d target=%g predicted yaw=%g residual=%g\n",
            sign*179,s.target[3],s.wrench[5],s.residual[3]);
    }
    for(int sign=-1;sign<=1;sign+=2) {
        unified_state_t s={0};float rate[3]={0,0,sign*30};
        for(unsigned n=0;n<400;n++)
            assert(unified_update(&s,&c,.005f,true,rpy,rate,0,true,0,0,0,0));
        assert(sign*s.target[3]<0);
        assert(fabsf(s.target[3]+sign*c.unified_yaw_kd*30*.01745329252f)<3e-6f);
    }
    unified_state_t ripple={0};
    for(unsigned n=0;n<400;n++) {
        float rate[3]={0,0,n%2?50:-50};
        assert(unified_update(&ripple,&c,.005f,true,rpy,rate,0,true,0,0,0,0));
    }
    assert(fabsf(ripple.filtered_yaw_rate_dps)<1);
    assert(fabsf(ripple.target[3])<.00003f);

    /* The real motion path captures heading once and retains it after a turn. */
    const float start=42*.01745329252f,turned=12*.01745329252f;
    double q[4]={cosf(start*.5f),0,0,sinf(start*.5f)},gyro[3]={0};
    motion_snapshot_t m;motion_begin(&m,&c,1000,1);m.depth_valid=true;
    m.depth_m=m.depth_target_m=1;
    assert(motion_advance(&m,1005,true,q,gyro));
    assert(m.heading_valid && fabsf(m.target_yaw_deg-42)<.01f);
    q[0]=cosf(turned*.5f);q[3]=sinf(turned*.5f);
    for(unsigned n=2;n<=100;n++)assert(motion_advance(&m,1000+5*n,true,q,gyro));
    assert(fabsf(m.target_yaw_deg-42)<.01f && fabsf(m.yaw_error_deg-30)<.01f);
    assert(m.unified.target[3]>.00069f && m.unified.target[3]<.00071f);
}

static void yaw_transition_and_warp_checks(void)
{
    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=c.depth_hold=true;
    c.unified_adaptation=false;c.unified_yaw_ki=0;
    const float rpy[3]={30,20,0},rate[3]={0,10,20};
    const float thrust[]={-.12f,-.030001f,-.03f,-.00002f,0,.00002f,.03f,.030001f,.12f};
    float reference=0;
    for(unsigned i=0;i<sizeof thrust/sizeof *thrust;i++) {
        c.forward_force_n=thrust[i];unified_state_t s={0};
        for(unsigned n=0;n<400;n++) {
            float error=n%2?179:-179;
            assert(unified_update(&s,&c,.005f,true,rpy,rate,error,true,0,0,0,0));
            assert(fabsf(s.q[U_W])+fabsf(s.q[U_DW])<=UNIFIED_SIDE_WARP_LIMIT+1e-6f);
        }
        if(i==0)reference=s.target[3];
        assert(fabsf(s.target[3]-reference)<1e-7f);
        assert(s.yaw_feedback<-.999f);
        assert(fabsf(s.filtered_yaw_rate_dps-unified_heading_rate_dps(rpy,rate))<.02f);
    }
    c.forward_force_n=0;unified_allocation_problem_t a={0},b={0};
    unified_problem(&a,&c);c.forward_force_n=.00002f;unified_problem(&b,&c);
    for(unsigned i=0;i<UQ_COUNT;i++) {
        assert(fabsf(a.low[i]-b.low[i])<.02f);
        assert(fabsf(a.high[i]-b.high[i])<.02f);
    }
    c.forward_force_n=.03f;unified_problem(&a,&c);
    c.forward_force_n=.030001f;unified_problem(&b,&c);
    assert(fabsf(a.high[U_B]-b.high[U_B])<.001f);
    c.yaw_rate_dps=.00002f;unified_problem(&a,&c);
    for(unsigned i=0;i<UQ_COUNT;i++)assert(a.low[i]==b.low[i] && a.high[i]==b.high[i]);

    c.forward_force_n=.12f;unified_problem(&a,&c);
    for(int wi=-10;wi<=10;wi++)for(int di=-10;di<=10;di++) {
        float q[UQ_COUNT],again[UQ_COUNT];memcpy(q,a.start,sizeof q);
        q[U_W]=wi*.08f;q[U_DW]=di*.08f;unified_project(&a,q);
        assert(fabsf(q[U_W]+q[U_DW])<=UNIFIED_SIDE_WARP_LIMIT+1e-6f);
        assert(fabsf(q[U_W]-q[U_DW])<=UNIFIED_SIDE_WARP_LIMIT+1e-6f);
        memcpy(again,q,sizeof again);unified_project(&a,again);
        for(unsigned i=0;i<UQ_COUNT;i++)assert(fabsf(q[i]-again[i])<1e-5f);
        unified_allocation_problem_t local=a;unified_local_bounds(&local,q);
        for(int sign=-1;sign<=1;sign+=2) {
            memcpy(again,q,sizeof again);again[U_W]=sign;again[U_DW]=-sign;
            unified_project(&local,again);
            for(unsigned i=0;i<UQ_COUNT;i++)
                assert(again[i]>=local.low[i]-1e-5f && again[i]<=local.high[i]+1e-5f);
            assert(fabsf(again[U_W])+fabsf(again[U_DW])<=UNIFIED_SIDE_WARP_LIMIT+1e-6f);
        }
    }
    /* Abrupt live thrust changes still interpolate between feasible endpoints. */
    unified_state_t s={0};
    for(unsigned n=0;n<600;n++) {
        c.forward_force_n=n<200?.12f:n<400?-.12f:0;
        assert(unified_update(&s,&c,.005f,true,rpy,rate,120,true,0,0,0,0));
        assert(fabsf(s.q[U_W])+fabsf(s.q[U_DW])<=UNIFIED_SIDE_WARP_LIMIT+1e-6f);
    }
    float invalid[3]={NAN,0,0};
    assert(!unified_update(&s,&c,.005f,true,invalid,rate,0,true,0,0,0,0));
    assert(!unified_update(&s,&c,.005f,true,rpy,invalid,0,true,0,0,0,0));
    assert(!unified_update(&s,&c,.005f,true,rpy,rate,NAN,true,0,0,0,0));
    float q[UQ_COUNT],w[6];memcpy(q,a.start,sizeof q);q[U_W]=.45f;q[U_DW]=.10f;
    assert(unified_model(q,c.gait_mode,w)&U_MODEL_EXTRAPOLATED);
    printf("PASS identical heading feedback across thrust modes, antipode noise, continuous bounds, 441 global/local warp projections and live transitions\n");
}

static void eq_prior_comparison_checks(void)
{
    motion_config_t c=motion_defaults(),baseline=c;
    c.controller_id=3;c.stabilize=c.depth_hold=true;c.unified_adaptation=false;
    c.unified_yaw_kp=.0032f;c.unified_yaw_ki=0;c.unified_yaw_kd=.003f;
    c.unified_frequency_max_hz=1.5f;c.unified_net_weight_n=.09f;
    baseline=c;c.unified_yaw_disable_eq=true;
    assert(!parameter_live_compatible(&c,&baseline));
    unified_allocation_problem_t p={0};unified_problem(&p,&c);
    p.angle_low[0]=-.5f;p.angle_high[0]=.5f;
    for(int sign=-1;sign<=1;sign+=2) {
        float q[UQ_COUNT];memcpy(q,p.start,sizeof q);q[U_RB]=sign*5;
        unified_project(&p,q);
        assert(q[U_EQ]==0 && fabsf(q[U_RB])<=.5f);
        assert(q[U_A]==0 && q[U_DA]==0);
    }
    const float rpy[3]={0},rate[3]={0};
    for(int sign=-1;sign<=1;sign+=2) {
        unified_state_t s={0};
        for(unsigned n=0;n<600;n++)
            assert(unified_update(&s,&c,.005f,true,rpy,rate,sign*90,true,0,0,0,0));
        assert(s.q[U_EQ]==0);
        assert(sign*s.q[U_DW]>.099f);
        assert(sign*s.target[3]>.0031f && sign*s.wrench[5]>0);
        assert(sign*s.residual[3]>.0003f && (s.flags&U_YAW_RESIDUAL));
        assert(fabsf(s.wrench[2]-.09f)<.008f);
        printf("EQ disabled sign=%d EQ=%g DW=%g target=%g proxy yaw=%g residual=%g\n",
            sign,s.q[U_EQ],s.q[U_DW],s.target[3],s.wrench[5],s.residual[3]);
    }
}

static void gait_identification_checks(void)
{
    motion_config_t c=motion_defaults();c.controller_id=3;c.stabilize=true;
    c.depth_hold=false;c.unified_adaptation=false;c.unified_identification_mode=U_IDENTIFICATION_FIXED;
    assert(motion_config_valid(&c));
    motion_config_t live=c;c.unified_identification_gait[U_DW]=.05f;
    assert(!parameter_live_compatible(&c,&live));
    const float rate[3]={0};unified_state_t a={0},b={0};
    for(unsigned n=0;n<240;n++) {
        float rpy_a[3]={0,0,0},rpy_b[3]={7,-5,0};
        assert(unified_update(&a,&c,.005f,true,rpy_a,rate,90,false,0,0,0,0));
        assert(unified_update(&b,&c,.005f,true,rpy_b,rate,-175,false,0,0,0,0));
    }
    assert(a.flags&U_IDENTIFICATION);
    for(unsigned i=0;i<UQ_COUNT;i++) {
        assert(fabsf(a.q[i]-c.unified_identification_gait[i])<1e-5f);
        assert(fabsf(a.q[i]-b.q[i])<1e-5f);
    }
    assert(!(a.flags&(U_YAW_RESIDUAL|U_ATTITUDE_RESIDUAL|U_ESTIMATOR_UNEXCITED)));
    assert(a.yaw_integral_moment==0&&!a.roll_braking);

    c.unified_identification_mode=U_IDENTIFICATION_DEPTH;c.depth_hold=true;
    c.unified_frequency_max_hz=1.5f;c.unified_identification_gait[U_F]=1.0f;
    c.unified_identification_gait[U_DW]=.05f;c.unified_identification_gait[U_EQ]=-6;
    assert(motion_config_valid(&c));
    unified_state_t s={0};float max_step=0,last_f=c.unified_identification_gait[U_F];
    for(unsigned n=0;n<500;n++) {
        assert(unified_update(&s,&c,.005f,true,(float[3]){0},rate,135,true,.08f,0,0,0));
        max_step=fmaxf(max_step,fabsf(s.q[U_F]-last_f));last_f=s.q[U_F];
        for(unsigned i=0;i<UQ_COUNT;i++)if(i!=U_F)
            assert(fabsf(s.q[i]-c.unified_identification_gait[i])<1e-5f);
        assert(fabsf(s.q[U_W])+fabsf(s.q[U_DW])<=UNIFIED_SIDE_WARP_LIMIT+1e-6f);
    }
    assert(s.flags&U_IDENTIFICATION);
    assert(s.q[U_F]>c.unified_identification_gait[U_F]);
    assert(max_step<=.0051f);
    assert(!(s.flags&(U_YAW_RESIDUAL|U_ATTITUDE_RESIDUAL|U_ESTIMATOR_UNEXCITED)));
    assert(s.estimator.count==0 && s.estimator.updates==0);
    assert(s.yaw_integral_moment==0 && s.attitude_integral[0]==0 && s.attitude_integral[1]==0);
    motion_config_t capped=c;capped.unified_frequency_max_hz=1.05f;
    assert(motion_config_valid(&capped) && parameter_live_compatible(&c,&capped));
    unified_state_t recapped=s;recapped.q[U_F]=recapped.goal[U_F]=1.4f;
    recapped.accumulator=UNIFIED_ALLOCATION_S;
    for(unsigned n=0;n<80;n++) {
        assert(unified_update(&recapped,&capped,.005f,true,(float[3]){0},rate,0,true,1,0,0,0));
        assert(recapped.goal[U_F]<=capped.unified_frequency_max_hz+1e-6f);
    }
    assert(recapped.q[U_F]<=capped.unified_frequency_max_hz+1e-6f);
    recapped=s;recapped.q[U_F]=recapped.goal[U_F]=1.4f;
    recapped.accumulator=UNIFIED_ALLOCATION_S;recapped.depth_held=true;
    assert(unified_update(&recapped,&capped,.005f,true,(float[3]){0},rate,0,true,1,0,0,0));
    assert(recapped.goal[U_F]<=capped.unified_frequency_max_hz+1e-6f);
    float phase=s.phase;
    float expected=fmodf(phase+6.28318530718f*s.q[U_F]*.005f,6.28318530718f);
    s.depth_held=true;
    assert(unified_update(&s,&c,.005f,true,(float[3]){0},rate,0,true,.08f,0,0,0));
    assert(fabsf(remainderf(s.phase-expected,6.28318530718f))<.001f);
    float integral=s.depth_integral_force;
    for(unsigned n=0;n<60;n++)
        assert(unified_update(&s,&c,.005f,true,(float[3]){0},rate,0,true,.08f,0,0,0));
    assert(s.depth_integral_force==integral && (s.flags&U_DEPTH_HELD));
    float held_frequency=s.q[U_F];phase=s.phase;
    assert(unified_update(&s,&c,.005f,false,(float[3]){0},rate,0,true,0,0,0,0));
    assert(s.phase==phase && s.q[U_F]==held_frequency && (s.flags&U_IMU_HELD));
    unified_state_t invalid={0};
    assert(!unified_update(&invalid,&c,.005f,true,(float[3]){0},rate,0,false,0,0,0,0));
    c.unified_identification_gait[U_DW]=.46f;
    assert(!motion_config_valid(&c));
    c.unified_identification_gait[U_DW]=.05f;
    c.unified_yaw_disable_eq=true;
    assert(!motion_config_valid(&c));
    c.unified_yaw_disable_eq=false;
    motion_config_t good=c;
    for(unsigned i=0;i<UQ_COUNT;i++) {
        c=good;c.unified_identification_gait[i]=NAN;assert(!motion_config_valid(&c));
        c=good;c.unified_identification_gait[i]=INFINITY;assert(!motion_config_valid(&c));
    }
    c=good;c.forward_force_n=.001f;assert(!motion_config_valid(&c));
    c=good;c.yaw_rate_dps=1;assert(!motion_config_valid(&c));
    c=good;c.unified_adaptation=true;assert(!motion_config_valid(&c));
    c=good;c.depth_hold=false;assert(!motion_config_valid(&c));
    c=good;c.unified_identification_gait[U_W]=.42f;assert(!motion_config_valid(&c));
    c=good;c.max_us[c.channel[0]]=c.center_us[c.channel[0]]+100;
    assert(!motion_config_valid(&c));
    c=good;
    for(int sign=-1;sign<=1;sign+=2) {
        c.unified_identification_mode=U_IDENTIFICATION_FIXED;c.depth_hold=false;
        c.unified_identification_gait[U_DW]=sign*.05f;
        c.unified_identification_gait[U_EQ]=sign*6;
        assert(motion_config_valid(&c));unified_state_t fixed={0};
        for(unsigned n=0;n<200;n++) {
            assert(unified_update(&fixed,&c,.005f,true,(float[3]){0},rate,sign*179,false,0,0,0,0));
            for(unsigned i=0;i<UQ_COUNT;i++)
                assert(fixed.q[i]==c.unified_identification_gait[i]);
        }
        assert(fixed.ramp==1 && fixed.estimator.updates==0);
    }
    c.unified_yaw_disable_eq=false;c.unified_identification_mode=0;
    assert(motion_config_valid(&c));
    puts("PASS fixed-gait and depth-frequency identification, isolated yaw/attitude inputs, locked gait shape and rejection gates");
}

static void depth_attitude_closed_loop(void)
{
    motion_config_t c=motion_defaults();c.stabilize=c.depth_hold=true;c.unified_adaptation=false;
    const float rpy[3]={0},rate[3]={0};
    /* Stress the loop with about 15 g of net negative buoyancy instead of a
     * near-prior load; the model prior deliberately remains unchanged. */
    const float net_actual=.015f*9.80665f;
    const float scales[2]={.85f,1.15f};
    for(unsigned case_index=0;case_index<2;case_index++) {
        const float scale=scales[case_index];
        unified_state_t s={0};unified_reset(&s,&c);
        float depth=1.20f,velocity=0,peak_tilt_force=0;
        for(unsigned n=1;n<=1500;n++) {
            assert(unified_update(&s,&c,.02f,true,rpy,rate,0,true,depth-1.0f,velocity,0,0));
            float finforce=scale*s.wrench[2];
            float drag=c.unified_vertical_drag*velocity*fabsf(velocity);
            velocity+=(net_actual-finforce-drag)/c.unified_mass_kg*.02f;
            depth+=velocity*.02f;
        }
        assert(fabsf(depth-1.0f)<.04f&&fabsf(velocity)<.04f);

        /* Small roll/pitch stays inside the soft band: passive buoyancy does
         * the righting, while the fin controller does not chase the attitude. */
        for(unsigned n=0;n<300;n++) {
            float tilted[3]={7*sinf(n*.02f),5*sinf(n*.017f),12*sinf(n*.011f)};
            assert(unified_update(&s,&c,.02f,true,tilted,rate,0,true,depth-1.0f,velocity,0,0));
            peak_tilt_force=fmaxf(peak_tilt_force,fabsf(s.target[0])+fabsf(s.target[1]));
        }
        assert(peak_tilt_force<.0005f);
        /* Outside the soft band a bounded attitude request is still allowed. */
        float large[3]={30,-25,0};
        for(unsigned n=0;n<100;n++)assert(unified_update(&s,&c,.02f,true,large,rate,0,true,depth-1.0f,velocity,0,0));
        float bounded_request=fabsf(s.target[0])+fabsf(s.target[1]);
        assert(bounded_request>.001f&&bounded_request<.004f);
        printf("depth closed loop z=%g vz=%g tilt demand=%g force-scale=%g net-bias=%g\n",
            depth,velocity,bounded_request,scale,net_actual-c.unified_net_weight_n);
    }
}

static void estimator_checks(void)
{
    motion_config_t c=motion_defaults();c.unified_adaptation=true;unified_state_t s={0};
    unified_reset(&s,&c);s.up[2]=1;
    float rate[3]={0};
    /* Correlated force/load with no excitation must not become CG truth. */
    for(unsigned i=0;i<1500;i++)unified_estimator_sample(&s,&c,.02f,rate,0,true);
    assert(!s.estimator.physical_cg_identifiable);
    assert(s.estimator.theta[2]==1 && s.estimator.sigma[2]==.35f);
    assert(!s.estimator.vertical_identifiable);
    printf("unexcited estimator updates=%u scale=%g load=%g sigma=%g/%g\n",s.estimator.updates,s.estimator.theta[3],s.estimator.theta[4],s.estimator.sigma[3],s.estimator.sigma[4]);
}

static void signed_frame_checks(void)
{
    motion_config_t c=motion_defaults();
    assert(!c.unified_bench_frame&&!c.unified_heading_gate&&!c.unified_yaw_disable_dw);
    c.stabilize=c.depth_hold=true;c.controller_id=3;c.unified_bench_frame=true;
    c.unified_net_weight_n=.09f;c.unified_frequency_max_hz=1.5f;
    assert(!motion_config_valid(&c));
    const int order[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){c.direction[i]=-1;c.channel[i]=order[i];}
    assert(motion_config_valid(&c));
    motion_config_t bad=c;
    for(unsigned i=0;i<4;i++) {
        int ch=c.channel[i];
        bad=c;bad.direction[i]=1;assert(!motion_config_valid(&bad));
        bad=c;bad.channel[i]=2;assert(!motion_config_valid(&bad));
        bad=c;bad.pwm_half_span_us[i]=990;assert(!motion_config_valid(&bad));
        bad=c;bad.trim_us[ch]=1;assert(!motion_config_valid(&bad));
        bad=c;bad.center_us[ch]=1501;assert(!motion_config_valid(&bad));
        bad=c;bad.min_us[ch]=900;assert(!motion_config_valid(&bad));
        bad=c;bad.max_us[ch]=2100;assert(!motion_config_valid(&bad));
    }
    bad=c;bad.gait_mode=0;assert(!motion_config_valid(&bad));
    bad=c;bad.flap_total_deg=118;assert(!motion_config_valid(&bad));
    bad=c;bad.unified_frequency_max_hz=.7f;assert(!motion_config_valid(&bad));
    bad=c;bad.depth_hold=false;assert(!motion_config_valid(&bad));
    bad=c;bad.unified_bench_frame=false;assert(!parameter_live_compatible(&c,&bad));
    bad=c;bad.unified_heading_gate=true;assert(!parameter_live_compatible(&c,&bad));
    bad=c;bad.unified_yaw_disable_dw=true;assert(!parameter_live_compatible(&c,&bad));
    bad.unified_yaw_disable_eq=true;assert(!motion_config_valid(&bad));
    bad=c;bad.unified_identification_mode=U_IDENTIFICATION_DEPTH;
    bad.unified_yaw_disable_dw=true;bad.unified_identification_gait[U_DW]=.01f;
    assert(!motion_config_valid(&bad));
    bad.unified_identification_gait[U_DW]=0;assert(motion_config_valid(&bad));
    bad.unified_heading_gate=true;assert(!motion_config_valid(&bad));

    float q[UQ_COUNT]={1,-.30f,0,0,0,0,0,0,45,-30,40,0},w[6],old[6];
    unified_model_in_frame(q,1,true,w);unified_model(q,1,old);
    assert(fabsf(w[0]-.033867362f)<1e-6f && fabsf(old[0]+.059170338f)<1e-6f);
    float rate[3]={0},rpy[3]={0};
    unified_state_t s={0};unified_reset(&s,&c);
    memcpy(s.q,q,sizeof q);c.unified_adaptation=true;
    unified_estimator_sample(&s,&c,.05f,rate,0,true);
    assert(s.estimator.count==1 && fabsf(s.estimator.sum_w[0]-w[0])<1e-7f);
    c.unified_adaptation=false;
    /* A mixed waveform checks that second harmonic timing and phase are not negated. */
    const float mixed[UQ_COUNT]={1,.14f,.12f,-.08f,-.11f,5,-4,3,45,-30,40,0};
    const float ref[UQ_COUNT]={1,-.14f,.12f,.08f,-.11f,-5,4,-3,45,-30,40,0};
    unified_model_in_frame(mixed,1,true,w);unified_model(ref,1,old);
    for(int axis=0;axis<3;axis++)assert(fabsf(w[axis]-old[axis])<1e-7f);
    for(int i=0;i<200;i++) {
        float a[4],b[4];unified_angles(mixed,i*.0314159265f,a);
        unified_angles(ref,i*.0314159265f+MOTION_PI,b);
        for(int j=0;j<4;j++)assert(fabsf(a[j]+b[j])<.0001f);
    }
    c.unified_identification_mode=U_IDENTIFICATION_DEPTH;
    memcpy(c.unified_identification_gait,mixed,sizeof mixed);
    assert(motion_config_valid(&c));
    memset(&s,0,sizeof s);
    for(int i=0;i<300;i++){
        assert(unified_update(&s,&c,.005f,true,rpy,rate,170,true,.005f,0,0,0));
        float t[UQ_COUNT];memcpy(t,ref,sizeof t);t[U_F]=s.q[U_F];unified_model(t,1,old);
        for(int j=0;j<3;j++)assert(fabsf(s.wrench[j]-old[j])<1e-6f);
    }
    c.unified_identification_mode=0;c.unified_heading_gate=true;
    c.forward_force_n=.12f;c.unified_yaw_disable_dw=true;
    assert(unified_forward_fraction(0)==1 && fabsf(unified_forward_fraction(45)-.5f)<1e-5f);
    assert(unified_forward_fraction(-90)==0 && unified_forward_fraction(180)==0);
    for(int ch=0;ch<2;ch++)for(int sign=-1;sign<=1;sign+=2) {
        c.unified_yaw_disable_dw=ch==0;c.unified_yaw_disable_eq=ch==1;
        assert(motion_config_valid(&c));
        memset(&s,0,sizeof s);
        for(int i=0;i<600;i++) {
            float error=(i%2?179:-179)*sign;
            assert(unified_update(&s,&c,.005f,true,rpy,rate,error,true,0,0,0,0));
            assert(s.target[4]==0 && s.forward_request_n==.12f && s.forward_fraction==0);
            assert(s.q[ch==0?U_DW:U_EQ]==0 && s.q[U_B]==40);
            assert(fabsf(s.q[U_W])+fabsf(s.q[U_DW])<=.45001f);
            assert(fabsf(s.target[3])>.001f && fabsf(s.target[2]-.09f)<1e-6f);
            unified_model_in_frame(s.q,1,true,w);
            for(int j=0;j<6;j++)assert(fabsf(s.wrench[j]-w[j])<1e-6f);
        }
        assert(fabsf(s.q[ch==0?U_EQ:U_DW])>.01f);
        for(int i=0;i<300;i++)assert(unified_update(&s,&c,.005f,true,rpy,rate,0,true,0,0,0,0));
        assert(s.target[4]==.12f && s.forward_fraction==1);
    }
    puts("PASS opt-in force frame, calibrated wiring gates, adaptive and ID path, separate active drives and heading gate");
}

/* A deliberately simple first-order rate plant. Its gain, lag and drift
 * are test fixtures, NOT values inferred from the existing tank data. */
static void yaw_plant_checks(void)
{
    for(unsigned dw=0;dw<2;dw++)for(unsigned forward=0;forward<2;forward++){
        float mean[2]={0};
        for(unsigned trim=0;trim<2;trim++){
            motion_config_t c=motion_defaults();
            c.controller_id=3;c.stabilize=c.depth_hold=c.unified_bench_frame=c.unified_heading_gate=true;
            c.unified_yaw_autotrim=trim;c.unified_adaptation=false;
            c.unified_yaw_disable_dw=!dw;c.unified_yaw_disable_eq=dw;
            c.unified_yaw_response_dps=dw?-12:12;c.forward_force_n=forward?.06f:0;
            c.unified_net_weight_n=.09f;c.unified_frequency_max_hz=1.5f;
            const int order[4]={1,0,4,3};
            for(unsigned i=0;i<4;i++){c.channel[i]=order[i];c.direction[i]=-1;}
            assert(motion_config_valid(&c));
            unified_state_t s={0};
            float heading=-179,rate=0,dt=.005f;
            for(unsigned k=0;k<12000;k++){
                float rpy[3]={0,0,heading},gyro[3]={0,0,rate};
                assert(unified_update(&s,&c,dt,true,rpy,gyro,-heading,true,0,0,0,0));
                float response=c.unified_yaw_response_dps*s.q[yaw_axis(&c)]/yaw_unit(&c);
                rate+=(response+2-rate)*dt/.4f;
                heading=remainderf(heading+rate*dt,360);
                if(k>=10000)mean[trim]+=fabsf(heading)/2000;
                if(k==1800)assert(heading>-130 && heading<-35);
                if(k>=7000)assert(fabsf(heading)<8);
                if(k<800)assert(s.forward_fraction==0);
                assert(fabsf(s.yaw_cycle.bias_dps)<=3.0001f);
            }
            printf("synthetic %s forward=%u trim=%u final10_mean_abs_deg=%.4f bias=%.4f updates=%u\n",
                dw?"DW":"EQ",forward,trim,mean[trim],s.yaw_cycle.bias_dps,s.yaw_cycle.updates);
            if(trim)assert(s.yaw_cycle.updates>0);
            else assert(!s.yaw_cycle.updates);
        }
        assert(mean[1]<.5f*mean[0]);
    }
}

static void cycle_yaw_checks(void)
{
    motion_config_t c=motion_defaults();
    c.controller_id=3;c.stabilize=c.depth_hold=true;
    c.unified_bench_frame=c.unified_heading_gate=true;
    c.unified_frequency_max_hz=1.5f;c.unified_net_weight_n=.09f;c.unified_adaptation=false;
    const int order[4]={1,0,4,3};
    for(unsigned i=0;i<4;i++){c.channel[i]=order[i];c.direction[i]=-1;}
    assert(c.unified_yaw_response_dps==0 && !c.unified_yaw_autotrim);
    c.unified_yaw_autotrim=true;assert(!motion_config_valid(&c));
    c.unified_yaw_response_dps=-10;assert(!motion_config_valid(&c));
    c.unified_yaw_disable_eq=true;assert(motion_config_valid(&c));
    motion_config_t bad=c;bad.unified_yaw_response_dps=-2;
    assert(!motion_config_valid(&bad) && !parameter_live_compatible(&bad,&c));
    bad=c;bad.unified_heading_gate=false;assert(!motion_config_valid(&bad));
    bad=c;bad.unified_bench_frame=false;assert(!motion_config_valid(&bad));
    for(int eq=0;eq<2;eq++)for(int sign=-1;sign<=1;sign+=2) {
        c.unified_yaw_disable_eq=!eq;c.unified_yaw_disable_dw=eq;
        c.unified_yaw_response_dps=sign*10;c.forward_force_n=.12f;
        unified_state_t s={0};float level[3]={0};
        for(int j=0;j<1800;j++){
            assert(unified_update(&s,&c,.005f,true,level,level,75,true,0,0,0,0));
            assert(fabsf(s.q[eq?U_DW:U_EQ])<1e-5f);
            assert(fabsf(s.q[yaw_axis(&c)])<=yaw_unit(&c)+1e-5f);
            assert(fabsf(s.q[U_W])+fabsf(s.q[U_DW])<=.45001f);
            assert(s.target[3]==0 && s.residual[3]==0 && s.yaw_integral_moment==0);
        }
        assert(s.q[yaw_axis(&c)]*sign>.99f*yaw_unit(&c));
        assert(s.yaw_cycle.state==YC_STALLED && s.forward_fraction==0 && s.yaw_cycle.updates==0);
        for(int j=0;j<100;j++)
            assert(unified_update(&s,&c,.005f,true,level,level,j%2?-179:179,true,0,0,0,0));
        assert(s.q[yaw_axis(&c)]*sign>.99f*yaw_unit(&c));
        float brake[3]={0,0,25};
        for(int j=0;j<240;j++)
            assert(unified_update(&s,&c,.005f,true,level,brake,0,true,0,0,0,0));
        assert(s.q[yaw_axis(&c)]*sign<0);
    }
    c.forward_force_n=0;
    yaw_cycle_t v={0};float q[UQ_COUNT]={1,0,0,0,0,0,0,0,45,-30,40,0};
    for(int j=0;j<=4000;j++) {
        float heading=remainderf(178+.01f*j,360);
        yaw_cycle_sample(&v,&c,(j%200)*.0314159265f,q,.005f,heading,2,0,true,true);
        if(j<800)assert(v.updates==0);
    }
    assert(v.updates>=5 && v.bias_dps>1.4f && v.bias_dps<=2.5f);
    float bias=v.bias_dps;
    for(int j=0;j<1600;j++)
        yaw_cycle_sample(&v,&c,(j%200)*.0314159265f,q,.005f,.01f*j,-20,0,true,true);
    assert(v.bias_dps==bias && v.state==YC_REJECT);
    v.sensor_rejected=true;yaw_cycle_sample(&v,&c,0,q,.005f,0,0,0,true,true);
    assert(!v.open && v.state==YC_WAIT);
    c.forward_force_n=.12f;yaw_cycle_sample(&v,&c,0,q,.005f,0,0,0,true,true);
    assert(v.bias_dps==0);
    puts("PASS bounded cycle trim, two yaw channels, both polarities, stall and braking");
}

static void recovery_checks(void)
{
    yaw_cycle_t a={.direction=1,.directed=true,.elapsed=1,.command_time=1,
                   .effective_n=.12f,.start_n=.12f,.forward_n=.27f};
    yaw_check_authority(&a,12,0,25);
    assert(a.weak_cycles==1 && !a.lost);
    a.direction=-1;a.command_time=-1;
    yaw_check_authority(&a,12,0,-25);
    assert(a.weak_cycles==1 && !a.lost);
    yaw_check_authority(&a,12,0,-25);
    assert(a.lost && a.losses==1 && a.capped && fabsf(a.limit_n-.06f)<1e-6f);
    assert(yaw_recovery_gate(&a,-25,1,true)==0 && a.recovery==YR_HOLD);
    yaw_check_authority(&a,12,-6,-18);
    assert(a.lost && a.response_seen);
    a.directed=false;
    yaw_check_authority(&a,12,0,-18);
    yaw_check_authority(&a,12,0,-8);
    assert(a.lost && !a.response_seen);
    yaw_discard(&a);
    assert(a.lost && a.capped && !a.weak_cycles && !a.locked_cycles);
    a.directed=true;
    yaw_check_authority(&a,3,-2,-13);
    assert(a.lost && a.response_seen);
    yaw_check_authority(&a,12,-6,-7);
    assert(a.lost && a.response_seen);
    a.directed=false;
    yaw_check_authority(&a,12,-1,-6);
    assert(a.lost && a.losses==1 && !a.response_seen);
    assert(yaw_recovery_gate(&a,0,1,true)==0);
    /* A settled pair after the opt-in probe is the only re-entry path. */
    motion_config_t armed=motion_defaults();
    armed.unified_yaw_recovery=armed.unified_yaw_recheck=true;
    armed.unified_yaw_response_dps=12;armed.forward_force_n=a.forward_n;
    float actual[UQ_COUNT]={0};
    a.effective_n=0;
    a.check=(yaw_recheck_t){.state=YQ_SETTLE,.step=12,.ratio=.6f};
    for(int i=0;i<=600;i++)
        yaw_cycle_sample(&a,&armed,(i%200)*.03f,actual,.005f,0,0,0,true,true);
    assert(!a.lost && a.check.state==YQ_PASS);
    assert(yaw_recovery_gate(&a,13,1,false)==0);
    assert(yaw_recovery_gate(&a,13,1,true)==.2f);
    for(int i=0;i<4;i++)assert(yaw_recovery_gate(&a,0,1,true)<=.06f/.27f+1e-6f);
    assert(a.recovery==YR_TRACK);
    a.clean=true;a.directed=false;a.start_n=a.effective_n=.12f;
    for(int i=0;i<3;i++)yaw_check_authority(&a,3,0,0);
    assert(fabsf(a.limit_n-.06f)<1e-6f);
    yaw_check_authority(&a,3,0,0);
    assert(fabsf(a.limit_n-.065f)<1e-6f);
    a.check.ratio=1;
    for(int i=0;i<4;i++)yaw_check_authority(&a,3,0,0);
    assert(fabsf(a.limit_n-.075f)<1e-6f);
    for(int i=0;i<64;i++)yaw_check_authority(&a,3,0,0);
    assert(fabsf(a.limit_n-.096f)<1e-6f);
    assert(yaw_recovery_gate(&a,90,1,true)==0);
    assert(yaw_recovery_gate(&a,86,1,true)==0);
    assert(yaw_recovery_gate(&a,85,1,true)==.2f);
    assert(yaw_recovery_gate(&a,86,1,true)>0 && a.recovery==YR_RESUME);
    assert(yaw_recovery_gate(&a,-90,1,true)==0);
    for(int eq=0;eq<2;eq++)for(int sign=-1;sign<=1;sign+=2){
        motion_config_t c=motion_defaults();
        c.controller_id=3;c.stabilize=c.depth_hold=true;c.unified_adaptation=false;
        c.unified_bench_frame=c.unified_heading_gate=c.unified_yaw_recovery=true;
        c.unified_cruise_refine=true;c.unified_frequency_max_hz=1.5f;c.unified_net_weight_n=.09f;
        c.unified_yaw_disable_eq=!eq;c.unified_yaw_disable_dw=eq;
        c.unified_yaw_response_dps=sign*12;c.forward_force_n=.27f;
        const unsigned map[4]={1,0,4,3};
        for(unsigned j=0;j<4;j++){c.channel[j]=map[j];c.direction[j]=-1;}
        assert(motion_config_valid(&c));
        unified_state_t s={0};float level[3]={0};
        bool shaped=false;
        for(int j=0;j<1800;j++){
            assert(unified_update(&s,&c,.005f,true,level,level,j%2?179:-179,true,0,0,0,0));
            assert(s.forward_fraction==0 && !s.yaw_cycle.refined);
            assert(fabsf(s.goal[yaw_axis(&c)]-s.yaw_cycle.command)<1e-5f);
            assert(s.allocation_evaluations<=80);
            shaped|=s.yaw_cycle.recovery==YR_SHAPE;
        }
        assert(shaped && s.yaw_cycle.lost && s.yaw_cycle.losses==1 && !s.yaw_cycle.capped);
        assert(s.q[yaw_axis(&c)]*sign<-.99f*yaw_unit(&c));
        assert(unified_update(&s,&c,.005f,false,level,level,0,true,0,0,0,0));
        s.yaw_cycle.sensor_rejected=true;
        c.forward_force_n=.12f;
        for(int j=0;j<240;j++)
            assert(unified_update(&s,&c,.005f,true,level,level,0,true,0,0,0,0));
        assert(s.yaw_cycle.lost && !s.yaw_cycle.weak_cycles && !s.yaw_cycle.response_seen);
        s.yaw_cycle.sensor_rejected=false;
        for(int j=0;j<900;j++)
            assert(unified_update(&s,&c,.005f,true,level,level,0,true,0,0,0,0));
        assert(s.yaw_cycle.lost && s.target[4]==0);
    }
    puts("PASS recovery latch, reversal, rechecked re-entry, cap, dropout and antipode");
}

static void recheck_checks(void)
{
    yaw_recheck_t t={.state=YQ_WAIT,.usable=true};
    const float signs[6]={1,-1,1,-1,-1,1};
    for(int i=0;i<2;i++)assert(!yaw_recheck_cycle(&t,0,0,0,1));
    assert(t.state==YQ_RUN);
    yaw_recheck_t initial=t;
    for(unsigned i=0;i<12;i++){
        float u=signs[i/2]*4;
        assert(yaw_recheck_drive(&t,-12)==u);
        assert(!yaw_recheck_cycle(&t,u,.8f*u,0,i%2?.8f:1.1f));
    }
    assert(t.state==YQ_SETTLE && t.step==12 && fabsf(t.ratio-.8f)<1e-5f);
    assert(yaw_recheck_drive(&t,12)==0);
    assert(!yaw_recheck_cycle(&t,0,0,0,1) && yaw_recheck_cycle(&t,0,0,0,1));
    assert(t.state==YQ_PASS);
    yaw_recheck_interrupt(&t,YF_REPEAT);
    assert(t.state==YQ_FAIL && t.reason==YF_REPEAT);
    for(int k=0;k<3;k++){
        t=initial;
        for(int i=0;i<12;i++){
            float u=signs[i/2]*4;
            float rate=k==0?0:k==1?-u:i<8?u:1;
            assert(!yaw_recheck_cycle(&t,u,rate,0,1));
        }
        assert(t.state==YQ_FAIL && t.reason==YF_RESPONSE);
    }
    t=initial;t.step=12;
    assert(!yaw_recheck_cycle(&t,0,0,0,1) && t.reason==YF_WINDOW);
    for(unsigned state=YQ_WAIT;state<=YQ_SETTLE;state++){
        t=initial;t.state=state;yaw_recheck_time(&t,31);
        assert(t.state==YQ_FAIL && t.reason==YF_TIMEOUT);
    }
    motion_config_t c=motion_defaults();
    c.unified_yaw_recheck=true;c.unified_yaw_response_dps=12;
    c.forward_force_n=.12f;
    for(unsigned k=0;k<4;k++){
        yaw_cycle_t v={.check=initial,.lost=true,.forward_n=.12f};
        float q[UQ_COUNT]={0};
        if(k==0)v.check.state=YQ_WAIT;
        if(k<2)v.forward_n=.27f;
        yaw_cycle_sample(&v,&c,0,q,.005f,0,0,0,k!=2,k!=3);
        assert(v.lost && v.check.state==YQ_FAIL);
        assert(v.check.reason==(k<2?YF_GEAR:k==2?YF_INPUT:YF_BOUNDS));
    }
    puts("PASS recheck signed plateaus, braking, expiry, reversal, sensor and gear aborts");
}

static void probe_checks(void)
{
    unified_allocation_problem_t p={0};
    float q[UQ_COUNT]={0},residual[5]={0},wrench[6]={0};
    p.target[2]=.10f;p.target[4]=.27f;
    assert(!yaw_cruise_refine(&p,q,residual,wrench,0) && !p.evaluations);
    p.target[2]=.14f;p.target[4]=.20f;
    assert(!yaw_cruise_refine(&p,q,residual,wrench,0) && !p.evaluations);
    for(unsigned id=1;id<=2;id++){
        yaw_probe_result_t r={.session=id};
        yaw_probe_work_t w={0};
        for(unsigned i=0;i<YAW_PROBE_CYCLES;i++){
            float x=(yaw_probe_reverse(&r)?-1:1)*yaw_probe_level(i);
            w.x[2][i]=x;w.y[i]=1-9*x;
        }
        yaw_probe_fit(&r,&w);
        assert(r.state==YP_ESTIMATE && fabsf(r.response+9)<.01f && r.lag==.5f);
        w.y[16]*=-1;
        yaw_probe_fit(&r,&w);
        assert(r.state==YP_REJECT && !r.response && r.train_rms<.01f && r.test_rms>2);
    }
    yaw_probe_result_t r={.session=7,.previous_session=6,.state=YP_ESTIMATE,.response=-9,.previous_response=-10};
    yaw_probe_pair(&r);assert(r.paired_response==-9.5f);
    r.previous_session=5;yaw_probe_pair(&r);assert(!r.paired_response);
    r.previous_session=6;r.response=9;yaw_probe_pair(&r);assert(!r.paired_response);
    r.response=-12.1f;yaw_probe_pair(&r);assert(!r.paired_response);
    r.response=-12;yaw_probe_pair(&r);assert(r.paired_response==-11);
    assert(!yaw_probe_abort(&r,YP_SENSOR));yaw_probe_pair(&r);assert(!r.paired_response);
    yaw_probe_result_t first={.session=7,.response=10,.lag=.28f,.mean_hz=1,.state=YP_ESTIMATE,.axis=U_EQ};
    yaw_probe_result_t next={.session=8,.profile=YP_SHORT,.step=8,.response=10,.mean_hz=1,.axis=U_EQ,.state=YP_ESTIMATE};
    yaw_probe_previous(&next,&first);assert(!next.previous_session);
    first.profile=YP_SHORT;first.axis=U_DW;yaw_probe_previous(&next,&first);assert(!next.previous_session);
    first.axis=U_EQ;yaw_probe_previous(&next,&first);assert(next.previous_session==7);
    next.prediction_rms=2.01f;yaw_probe_pair(&next);assert(!next.paired_response);
    next.prediction_rms=1;next.mean_hz=1.06f;yaw_probe_pair(&next);assert(!next.paired_response);
    next.mean_hz=1;yaw_probe_pair(&next);assert(next.paired_response==10);
    next.profile=YP_NEUTRAL;yaw_probe_pair(&next);assert(!next.paired_response);
    puts("PASS probe polarity, independent tail, adjacency and signed consistency");
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    clock_t start=clock();model_and_motion();allocator_checks();yaw_roll_prior_checks();integral_and_depth_filter_checks();
    priority_envelope_and_roll_checks();startup_ramp_checks();live_depth_path();heading_hold_path();
    hover_heading_hold_checks();yaw_transition_and_warp_checks();eq_prior_comparison_checks();
    depth_attitude_closed_loop();gait_identification_checks();estimator_checks();
    signed_frame_checks();
    cycle_yaw_checks();
    recovery_checks();
    recheck_checks();
    probe_checks();
    yaw_plant_checks();
    printf("PASS unified model, depth outlier filter, saturation-safe integral, R66 envelope, soft-attitude priority, forward allocation, startup ramp, heading hold, hover yaw direction and damping, antipode hysteresis, depth closed loop, estimator observability; %.3fs host CPU\n",(double)(clock()-start)/CLOCKS_PER_SEC);
    return 0;
}
