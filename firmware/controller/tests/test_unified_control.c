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
    assert(m.unified.target[2]>old_target+.02f);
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

        /* Full roll/pitch geometry remains active while the allocator tracks a
         * level attitude; this is not a planar vertical-only controller. */
        for(unsigned n=0;n<300;n++) {
            float tilted[3]={7*sinf(n*.02f),5*sinf(n*.017f),12*sinf(n*.011f)};
            assert(unified_update(&s,&c,.02f,true,tilted,rate,0,true,depth-1.0f,velocity,0,0));
            peak_tilt_force=fmaxf(peak_tilt_force,fabsf(s.target[0])+fabsf(s.target[1]));
        }
        assert(peak_tilt_force>.001f);
        printf("depth closed loop z=%g vz=%g tilt demand=%g force-scale=%g net-bias=%g\n",
            depth,velocity,peak_tilt_force,scale,net_actual-c.unified_net_weight_n);
    }
}

static void estimator_checks(void)
{
    motion_config_t c=motion_defaults();unified_state_t s={0};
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
    clock_t start=clock();model_and_motion();allocator_checks();live_depth_path();heading_hold_path();
    depth_attitude_closed_loop();estimator_checks();
    printf("PASS unified model, mirrored gait, deterministic physical allocation, live PWM, heading hold, depth closed loop, estimator observability; %.3fs host CPU\n",(double)(clock()-start)/CLOCKS_PER_SEC);
    return 0;
}
