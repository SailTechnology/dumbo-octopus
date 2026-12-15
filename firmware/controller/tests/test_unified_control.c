#include <assert.h>
#include <stdio.h>
#include <time.h>
#include "motion_control.h"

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
    assert(unified_hover_hold(&c));
    const float errors[]={-180,-179,-120,-90,-30,0,30,90,120,179,180};
    for(unsigned i=0;i<sizeof errors/sizeof *errors;i++) {
        unified_state_t s={0};
        float feedback=unified_hover_yaw_feedback(&s,errors[i]);
        assert(fabsf(feedback)<=1 && feedback*errors[i]>=0);
        if(fabsf(errors[i])>=90)assert(fabsf(feedback)>.999f);
        if(fabsf(errors[i])<=90)
            assert(fabsf(feedback-sinf(errors[i]*.01745329252f))<1e-6f);
    }
    unified_state_t wrap={0};
    assert(unified_hover_yaw_feedback(&wrap,179)>.999f);
    assert(unified_hover_yaw_feedback(&wrap,-179)>.999f);
    assert(unified_hover_yaw_feedback(&wrap,-174)<-.999f);
    assert(unified_hover_yaw_feedback(&wrap,179)<-.999f);
    assert(unified_hover_yaw_feedback(&wrap,174)>.999f);
    unified_reset(&wrap,&c);assert(wrap.hover_yaw_feedback==0);
    assert(unified_hover_yaw_feedback(&wrap,-180)<-.999f);
    assert(unified_hover_yaw_feedback(&wrap,360)==0);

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

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    clock_t start=clock();model_and_motion();allocator_checks();yaw_roll_prior_checks();integral_and_depth_filter_checks();
    priority_envelope_and_roll_checks();startup_ramp_checks();live_depth_path();heading_hold_path();
    hover_heading_hold_checks();depth_attitude_closed_loop();estimator_checks();
    printf("PASS unified model, depth outlier filter, saturation-safe integral, R66 envelope, soft-attitude priority, forward allocation, startup ramp, heading hold, hover yaw direction and damping, antipode hysteresis, depth closed loop, estimator observability; %.3fs host CPU\n",(double)(clock()-start)/CLOCKS_PER_SEC);
    return 0;
}
