/* Behavioural requirements for WP4, executed entirely on the host. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "motion_control.h"

static unsigned checks,frames;
static double max_legacy_deg;
static void near(double a,double b,double tolerance) {assert(isfinite(a)&&isfinite(b)&&fabs(a-b)<=tolerance);}
static wp4_tables_t tables;
static wp4_calibration_t calibration;
static wp4_observation_t empty_observation;
static wp4_reference_t reference;
static wp4_controller_t controller;
static void initialize(wp4_mode_t mode,bool feedback) {
    tables=wp4_default_tables();
    if(!feedback) for(unsigned m=0;m<4;m++) for(unsigned j=0;j<3;j++) tables.mode[m].enable[j]=false;
    motion_config_t legacy=motion_defaults();
    assert(wp4_nominal_calibration(&legacy,&calibration));
    assert(wp4_init(&controller,&tables,&calibration));
    assert(!controller.active && !controller.sample.valid);
    assert(wp4_begin(&controller,mode,0));
    memset(&empty_observation,0,sizeof(empty_observation)); memset(&reference,0,sizeof(reference));
}
static void advance_to(double end) {
    while(controller.updated_s<end-1e-9) {
        double t=fmin(end,controller.updated_s+.02);
        assert(wp4_tick(&controller,t,&empty_observation,&reference));
    }
}
static void legacy_parity(void) {
    const double slopes[]={1000.0/90,1000.0/60,1000.0/90,1000.0/60};
    for(unsigned i=0;i<18003;i++) {
        motion_config_t c=motion_defaults();
        c.twist_us=(i%3)?500:20; c.amplitude_us=(i%3)?620:30;
        c.bias_us=(float)((int)(i%21)-10)*2;
        for(unsigned j=0;j<4;j++) {c.phase_deg[j]=(float)((int)(i%19)-9)*j;c.logical_gain[j]=(i%7==0 && j==2)?-.8f:1;}
        float corr[3]={(float)((int)(i%9)-4),-3,2},logical[4];
        float phase=(float)(2*FIN_PI*(i%6001)/6000.0);
        generator_mix(&c,phase,c.amplitude_us,corr,logical);
        fin_joints_t q;
        assert(generator_wp4_legacy_angles(&c,phase,c.amplitude_us,corr,slopes,&q));
        for(unsigned j=0;j<4;j++) {
            double error=fabs(q.q[j]-logical[j]/slopes[j]);
            max_legacy_deg=fmax(max_legacy_deg,error); assert(error<5e-5);
        }
    }
    checks++;
}
static void validation(void) {
    initialize(WP4_M2,false);
    assert(!calibration.measured && !calibration.mapping_confirmed && calibration.channel[4]==4);
    wp4_calibration_t bad=calibration; bad.channel[4]=0; assert(!wp4_calibration_valid(&bad));
    bad=calibration;bad.us_per_deg[1]=NAN;assert(!wp4_calibration_valid(&bad));
    motion_config_t old=motion_defaults(); old.channel[0]=4;
    assert(wp4_nominal_calibration(&old,&bad)); assert(bad.channel[4]==0);
    wp4_params_t p=controller.to;
    p.frequency_hz=1.500001; assert(!wp4_queue_params(&controller,WP4_M2,&p));
    p=controller.to;p.a_deg=80;p.a_bias_deg=11;assert(!wp4_params_valid(&p));
    p=controller.to;p.b_deg=59;p.b_bias_deg=2;assert(!wp4_params_valid(&p));
    p=controller.to;p.common_warp=.7;p.differential_warp=.4;assert(!wp4_params_valid(&p));
    p=controller.to;p.arm_hold_deg=NAN;assert(!wp4_params_valid(&p));
    tables.startup_s=NAN;assert(!wp4_tables_valid(&tables));
    assert(!wp4_request_mode(&controller,(wp4_mode_t)-1));
    checks++;
}
static void startup_and_schedule(void) {
    initialize(WP4_M2,false);
    assert(wp4_tick(&controller,0,&empty_observation,&reference));
    for(unsigned j=0;j<5;j++) near(controller.sample.pwm_us[j],1500,1e-12);
    advance_to(.5);near(controller.sample.startup_fraction,.5,1e-9);
    wp4_params_t p=controller.to;p.frequency_hz=1.2;p.a_deg=50;p.b_deg=42;p.common_warp=-.1;p.a_bias_deg=5;
    assert(wp4_queue_params(&controller,WP4_M2,&p));
    advance_to(1.32);near(controller.to.frequency_hz,.75,1e-12);near(controller.phase_cycles,.99,1e-9);
    double before=controller.phase_cycles;
    advance_to(1.34);near(controller.phase_cycles,before+.015,1e-9);near(controller.to.frequency_hz,1.2,1e-12);
    near(controller.sample.blend_fraction,0,1e-12);assert(controller.updates==1);
    for(unsigned i=0;i<120;i++) {
        double phase=controller.phase_cycles,hz=controller.hz,dt=.02;
        double ramp=fmin(dt,fabs(controller.to.frequency_hz-hz)/.25);
        double expected=hz*ramp+.125*ramp*ramp+(hz+.25*ramp)*(dt-ramp);
        advance_to(controller.updated_s+dt);
        near(controller.phase_cycles-phase,expected,1e-9);
        assert(fabs(controller.hz-hz)<=.0050000001);
    }
    assert(!controller.sample.predicted_valid && (controller.sample.reasons&WP4_OUTSIDE_MODEL));
    assert(!controller.sample.hardware_ready);
    wp4_stop(&controller,false);double stopped=controller.phase_cycles;
    assert(!wp4_tick(&controller,4,&empty_observation,&reference));near(controller.phase_cycles,stopped,0);
    /* Half-beat option shares exactly the same clock. */
    initialize(WP4_M2,false);tables.startup_s=0;tables.update_cycles=.5;
    wp4_stop(&controller,false);assert(wp4_init(&controller,&tables,&calibration));assert(wp4_begin(&controller,WP4_M2,0));
    p=controller.to;p.common_warp=0;assert(wp4_queue_params(&controller,WP4_M2,&p));
    advance_to(.66);near(controller.to.common_warp,.14,1e-12);
    advance_to(.68);near(controller.to.common_warp,0,1e-12);near(controller.phase_cycles,.51,1e-9);
    checks++;
}
static void wrist_and_transitions(void) {
    initialize(WP4_M1,false);
    tables.mode[0].trim.arm_hold_deg=-10;
    tables.mode[2].trim.arm_open_deg=0;tables.mode[2].trim.arm_closed_deg=20;
    tables.mode[3].trim.arm_hold_deg=15;
    assert(wp4_init(&controller,&tables,&calibration));assert(wp4_begin(&controller,WP4_M1,0));
    controller.bank[0].integral[0]=.00123;controller.bank[2].integral[2]=.00012;
    advance_to(1.2);double clock=controller.phase_cycles;
    assert(wp4_request_mode(&controller,WP4_M3));near(controller.phase_cycles,clock,0);
    advance_to(1.34);assert(controller.state==WP4_CONTRACTING);
    double start=controller.arm_started_s;
    near(controller.sample.command_deg[4],-10,1e-7);
    assert(wp4_request_mode(&controller,WP4_M4));advance_to(2.9);
    assert(controller.mode==WP4_M3 && controller.arm_started_s==start);
    near(controller.bank[0].integral[0],.00123,0);
    near(controller.bank[2].integral[2],.00012,0);
    advance_to(4.1);assert(controller.mode==WP4_M4 && controller.state==WP4_CONTRACTING);
    advance_to(6.2);assert(controller.state==WP4_RUNNING);near(controller.sample.command_deg[4],15,1e-8);
    assert(wp4_request_mode(&controller,WP4_M1));advance_to(6.7);assert(controller.state==WP4_EXPANDING);
    advance_to(8.8);assert(controller.state==WP4_RUNNING);near(controller.sample.command_deg[4],-10,1e-8);
    near(controller.bank[0].integral[0],.00123,0);
    wp4_params_t arm=tables.mode[2].trim;double q,v,a;
    generator_wp4_arm(&arm,0,.75,0,&q,&v,&a);near(q,0,0);near(v,0,0);
    generator_wp4_arm(&arm,.2,.75,0,&q,&v,&a);near(q,20,1e-12);near(v,0,1e-12);
    generator_wp4_arm(&arm,1,.75,0,&q,&v,&a);near(q,0,1e-12);
    checks++;
}
static void allocator_requirements(void) {
    initialize(WP4_M4,true);
    wp4_model_t isolated=tables.model[0];
    for(unsigned r=0;r<6;r++) for(unsigned c=0;c<8;c++)
        if(!((r==2&&(c==0||c==1))||(r==0&&c==3)||(r==5&&c==4))) isolated.derivative[r][c]=0;
    bool only_z[]={true,false,false};double target[6],base[6];uint32_t reasons=0;
    wp4_params_t p=tables.mode[3].trim;
    assert(wp4_predict(&tables,&isolated,&p,base));memcpy(target,base,sizeof(base));
    target[2]-=.002;wp4_allocate(&tables,&isolated,target,only_z,&p,&reasons);
    assert(p.frequency_hz<.75);near(p.b_deg,40,1e-9);
    p=tables.mode[3].trim;target[2]=base[2]+.012;reasons=0;
    wp4_allocate(&tables,&isolated,target,only_z,&p,&reasons);
    near(p.frequency_hz,.9,1e-12);assert(p.b_deg>40 && (reasons&WP4_LIMIT_FREQUENCY));
    p=tables.mode[3].trim;target[2]=base[2]-.013;reasons=0;
    wp4_allocate(&tables,&isolated,target,only_z,&p,&reasons);
    near(p.frequency_hz,.6,1e-12);assert(p.b_deg<40);
    assert(isolated.b_up[2]>isolated.b_down[2]);
    p=tables.mode[3].trim;p.common_warp=.1;assert(wp4_predict(&tables,&tables.model[0],&p,target));
    p.common_warp=.2;assert(wp4_predict(&tables,&tables.model[0],&p,base));assert(base[0]<target[0]);
    checks++;
}
static void loss_and_antiwindup(void) {
    initialize(WP4_M4,true);
    wp4_observation_t o={.motion_valid=true,.imu_valid=true};
    wp4_reference_t r={.z_m=100,.vx_relative_m_s=100,.yaw_rad=2};
    for(unsigned i=1;i<=500;i++) {
        double t=i*.02;o.motion_time_s=o.imu_time_s=t;
        assert(wp4_tick(&controller,t,&o,&r));
    }
    near(controller.bank[3].integral[0],0,1e-12);near(controller.bank[3].integral[1],0,1e-12);
    assert(controller.to.frequency_hz<=.9 && controller.to.b_deg<=45);
    assert(controller.sample.target[3]==0 && controller.sample.target[4]==0);
    controller.bank[3].integral[0]=.005;controller.bank[3].integral[1]=.001;
    wp4_params_t held=controller.to;
    o.motion_valid=false;o.z_m=NAN;o.vz_m_s=NAN;o.vx_relative_m_s=NAN;
    for(unsigned i=501;i<=900;i++) {
        double t=i*.02;o.imu_time_s=t;o.yaw_rad=.1;
        assert(wp4_tick(&controller,t,&o,&r));
    }
    near(controller.bank[3].integral[0],.005,0);near(controller.bank[3].integral[1],.001,0);
    near(controller.to.frequency_hz,held.frequency_hz,0);near(controller.to.common_warp,held.common_warp,0);
    assert(controller.sample.reasons&WP4_LOST_MOTION);assert(!(controller.sample.reasons&WP4_LOST_IMU));
    /* A valid flag does not revive stale/future data. */
    o.motion_valid=true;o.motion_time_s=0;o.z_m=o.vz_m_s=o.vx_relative_m_s=0;
    o.imu_time_s=18.02;assert(wp4_tick(&controller,18.02,&o,&r));assert(controller.sample.reasons&WP4_LOST_MOTION);
    o.motion_time_s=19;assert(!wp4_tick(&controller,18.04,&o,&r));assert(controller.state==WP4_FAULT);
    /* Physical PWM limits also suppress integration. */
    initialize(WP4_M4,true);
    for(unsigned j=0;j<5;j++) {calibration.min_us[j]=1490;calibration.max_us[j]=1510;}
    assert(wp4_init(&controller,&tables,&calibration));assert(wp4_begin(&controller,WP4_M4,0));
    r.z_m=.01;r.vx_relative_m_s=.001;r.yaw_rad=.01;
    for(unsigned i=1;i<=300;i++) {
        double t=i*.02;o.motion_time_s=o.imu_time_s=t;
        assert(wp4_tick(&controller,t,&o,&r));
    }
    for(unsigned j=0;j<3;j++) near(controller.bank[3].integral[j],0,0);
    assert(controller.sample.reasons&WP4_LIMIT_PWM);
    checks++;
}
static void faults_and_recovery(void) {
    initialize(WP4_M2,false);advance_to(.1);
    assert(!wp4_tick(&controller,.099,&empty_observation,&reference));assert(!controller.sample.valid);
    assert(!wp4_tick(&controller,.12,&empty_observation,&reference));
    assert(wp4_begin(&controller,WP4_M2,.2));
    assert(!wp4_tick(&controller,.4,&empty_observation,&reference));
    initialize(WP4_M2,false);wp4_observation_t o={.motion_valid=true,.z_m=NAN};
    assert(!wp4_tick(&controller,.02,&o,&reference));
    initialize(WP4_M1,true);wp4_reference_t r={.vz_m_s=1e300};
    o=(wp4_observation_t){.motion_valid=true,.imu_valid=true};
    bool fault=false;
    for(unsigned i=1;i<=80;i++) {
        double t=i*.02;o.motion_time_s=o.imu_time_s=t;
        if(!wp4_tick(&controller,t,&o,&r)) {fault=true;break;}
    }
    assert(fault && !controller.sample.valid);
    checks++;
}
static void integration_and_unwind(void) {
    initialize(WP4_M4,true);
    controller.tables.mode[3].enable[1]=controller.tables.mode[3].enable[2]=false;
    wp4_model_t *m=&controller.tables.model[0];
    wp4_params_t p=controller.to;double w[6];assert(wp4_predict(&tables,m,&p,w));
    controller.tables.mode[3].net_weight_g=(w[2]-.04*.001)/.00980665;
    wp4_observation_t o={.motion_valid=true,.imu_valid=true,.z_m=-.001};
    wp4_reference_t r={0};
    assert(wp4_control_update(&controller,&o,&r,true,true,1,false,&p));
    near(controller.bank[3].integral[0],.0000008,1e-12);
    controller.bank[3].integral[0]=.04;controller.hz=.9;p.frequency_hz=.9;p.b_deg=45;o.z_m=.01;
    assert(wp4_control_update(&controller,&o,&r,true,true,1,false,&p));
    assert(controller.bank[3].integral[0]<.04);
    double saved=controller.bank[3].integral[0];
    assert(wp4_control_update(&controller,&o,&r,true,true,1,true,&p));
    near(controller.bank[3].integral[0],saved,0);
    /* Passive axes stay passive even when the actual IMU shows a tilt. */
    o.roll_rad=.1;o.pitch_rad=.1;
    assert(wp4_control_update(&controller,&o,&r,true,true,1,false,&p));
    near(controller.sample.target[3],0,0);near(controller.sample.target[4],0,0);
    checks++;
}
static void json_number(FILE *f,double v) {if(isfinite(v)) fprintf(f,"%.12g",v);else fputs("null",f);}
static void json_array(FILE *f,const double *v,unsigned n) {
    fputc('[',f);for(unsigned i=0;i<n;i++){if(i)fputc(',',f);json_number(f,v[i]);}fputc(']',f);
}
static void log_sample(void *user,const wp4_sample_t *s) {
    FILE *f=(FILE *)user;frames++;
    fprintf(f,"{\"time_s\":%.8f,\"mode\":%u,\"requested_mode\":%u,\"state\":%u,\"phase_cycles\":%.12g,\"phase_hz\":%.12g,\"reasons\":%u,\"updates\":%u,\"target_valid\":%s,\"predicted_valid\":%s,\"hardware_ready\":false,\"target_SI\":",s->time_s,s->mode,s->requested_mode,s->state,s->phase_cycles,s->phase_hz,s->reasons,s->update_count,s->target_valid?"true":"false",s->predicted_valid?"true":"false");
    json_array(f,s->target,6);fputs(",\"predicted_SI\":",f);json_array(f,s->predicted,6);
    fputs(",\"residual_SI\":",f);json_array(f,s->residual,6);fputs(",\"integral_SI\":",f);json_array(f,s->integral,3);
    fputs(",\"command_deg\":",f);json_array(f,s->command_deg,5);fputs(",\"pwm_us\":",f);json_array(f,s->pwm_us,5);
    double p[]={s->selected.frequency_hz,s->selected.a_deg,s->selected.b_deg,s->selected.a_bias_deg,
        s->selected.b_bias_deg,s->selected.common_warp,s->selected.differential_warp};
    fputs(",\"selected_f_A_B_Abias_Bbias_warp_dwarp\":",f);json_array(f,p,7);
    double obs[]={s->observation.motion_time_s,s->observation.imu_time_s,s->observation.z_m,s->observation.vz_m_s,
        s->observation.vx_relative_m_s,s->observation.roll_rad,s->observation.pitch_rad,s->observation.yaw_rad,s->observation.yaw_rate_rad_s};
    fprintf(f,",\"motion_valid\":%s,\"imu_valid\":%s,\"observation_tmotion_timu_z_vz_vx_roll_pitch_yaw_rate\":",s->observation.motion_valid?"true":"false",s->observation.imu_valid?"true":"false");json_array(f,obs,9);fputs("}\n",f);
}
static void replay(const char *path) {
    initialize(WP4_M2,true);FILE *f=fopen(path,"wb");assert(f);
    controller.logger=log_sample;controller.logger_user=f;
    wp4_observation_t o={.motion_valid=true,.imu_valid=true};
    for(unsigned i=1;i<=1600;i++) {
        double t=i*.02;o.motion_time_s=fmax(0,t-.75);o.imu_time_s=t;
        o.z_m=.03*sin(.3*t);o.vz_m_s=.009*cos(.3*t);o.vx_relative_m_s=.004*sin(.1*t);
        o.yaw_rad=.05*sin(.2*t);o.yaw_rate_rad_s=.01*cos(.2*t);o.motion_valid=!(t>10&&t<18);
        if(i==350) assert(wp4_request_mode(&controller,WP4_M3));
        if(i==800) assert(wp4_request_mode(&controller,WP4_M4));
        if(i==1200) assert(wp4_request_mode(&controller,WP4_M1));
        assert(wp4_tick(&controller,t,&o,&reference));
    }
    assert(fclose(f)==0);checks++;
}
int main(int argc,char **argv) {
    assert(argc==2);legacy_parity();validation();startup_and_schedule();wrist_and_transitions();
    allocator_requirements();loss_and_antiwindup();faults_and_recovery();integration_and_unwind();replay(argv[1]);
    tables=wp4_default_tables();double prediction[6];wp4_params_t p=tables.mode[3].trim;p.b_deg=43;p.frequency_hz=.82;
    assert(wp4_predict(&tables,&tables.model[0],&p,prediction));
    printf("{\"passed\":true,\"requirement_groups\":%u,\"legacy_points\":18003,\"legacy_max_error_deg\":%.12g,\"replay_frames\":%u,\"prediction_reference\":",checks,max_legacy_deg,frames);
    json_array(stdout,prediction,6);puts("}");return 0;
}
