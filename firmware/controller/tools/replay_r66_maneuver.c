/* Host-only companion to replay_r66_maneuver.py and replay_r66_160.py. No device IO. */
#include <stdio.h>
#include "r66_wrist_assist.h"

#define REPLAY_FAST_RATIO 2.f
#define REPLAY_LIFT_RATIO 1.5f

/* For water trials movement_log.c saves the controller's body RPY/rates.
 * Its raw gyro and sensor quaternion are a different logger snapshot.
 * Encode the former as the inputs to motion_body with an identity mount. */
static void body_input(const double deg[3],const double dps[3],double q[4],double gyro[3])
{
    double a=deg[0]*MOTION_PI/360,b=deg[1]*MOTION_PI/360,d=deg[2]*MOTION_PI/360;
    q[0]=cos(a)*cos(b)*cos(d)+sin(a)*sin(b)*sin(d);
    q[1]=sin(a)*cos(b)*cos(d)-cos(a)*sin(b)*sin(d);
    q[2]=cos(a)*sin(b)*cos(d)+sin(a)*cos(b)*sin(d);
    q[3]=cos(a)*cos(b)*sin(d)-sin(a)*sin(b)*cos(d);
    for(unsigned j=0;j<3;j++)gyro[j]=dps[j]*MOTION_PI/180;
}

int main(int argc,char **argv)
{
    if(argc==2 && !strcmp(argv[1],"--contract")){
        puts(WATER_MANEUVER_ID "\n" WATER_PROTOCOL "\n" WATER_CLEARANCE_SHA256 "\n"
             R66_REFERENCE_SHA256 "\n" R66_GEOMETRY_SHA256 "\n" R66_MOTION_SHA256 "\n" WATER_TASK_SHA256);
        return 0;
    }
    if(argc==2 && !strcmp(argv[1],"--pool-contract")){
        water_task_t normal={.maneuver=true,.stroke_ratio=0.f,.lift_ratio=0.f};
        water_task_t fast={.maneuver=true,.fast_stroke=true,.stroke_ratio=REPLAY_FAST_RATIO,
                           .lift_ratio=REPLAY_LIFT_RATIO};
        printf("{\"fast_id\":\"" WATER_FAST_ID "\",\"paired_sha\":\"" R66_MNV_CFD_SHA "\","
               "\"imu_ms\":%u,\"depth_ms\":%u,\"stroke_ratio\":[%g,%g],"
               "\"lift_ratio\":[%g,%g],\"plan_dps\":[%.17g,%.17g],\"step_dps\":[%.17g,%.17g]}\n",
               MOTION_IMU_MAX_MS,MOTION_DEPTH_MAX_MS,normal.stroke_ratio,fast.stroke_ratio,
               normal.lift_ratio,fast.lift_ratio,water_stroke_dps(&normal),water_stroke_dps(&fast),
               water_step_dps(&normal),water_step_dps(&fast));
        return 0;
    }
    bool fast=argc==2 && !strcmp(argv[1],"--fast-stroke");
    bool assist=argc==2 && !strcmp(argv[1],"--wrist-assist");
    bool pool=fast || assist || (argc==2 && !strcmp(argv[1],"--pool-160"));
    if(argc!=1 && !pool)return 2;
    water_result_t r={0};
    water_task_t *t=&r.task;
    unsigned maneuver,origin;
    if(scanf("%u%u%u%u%u%u%u%u%d",&r.id,&maneuver,&origin,&r.session,&r.plan_id,
             &r.wrist,&r.weight_mn,&r.w4_extra_um,&t->ballast_g)!=9)return 2;
    t->enabled=t->log_enabled=true;
    t->maneuver=maneuver!=0;
    t->fast_stroke=fast;
    t->stroke_ratio=fast?REPLAY_FAST_RATIO:0.f;
    t->lift_ratio=fast?REPLAY_LIFT_RATIO:0.f;
#define READ_FIELD(k,lo,hi) if(scanf("%f",&t->k)!=1)return 2;
    WATER_TASK_FIELDS(READ_FIELD)
#undef READ_FIELD
    if(!r.plan_id || !water_task_allowed(t,r.id,r.wrist,r.weight_mn,r.w4_extra_um))return 3;
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.inertial_assist=false;
    c.unified_net_weight_n=r.weight_mn/1000.f;
    water_gains(&c,t);
    const unsigned ch[]={1,0,4,3}; /* Checked against both motion_mapping events. */
    for(unsigned j=0;j<4;j++){c.direction[j]=-1;c.channel[j]=ch[j];}
    c.center_us[2]=0;
    if(!motion_config_valid(&c) || !water_config(&c))return 3;
    motion_snapshot_t m;
    motion_begin(&m,&c,origin-5,r.session);
    water_work_t w={.session=r.session,.wrist=r.wrist,.w4_extra_um=r.w4_extra_um};
    /* Synthetic empty actuator only. The archive has no wrist telemetry. */
    const r66_wrist_profile_t fixture=r66_wrist_preview_profile(300,1600);
    r66_wrist_assist_t wrist={0};
    float position=0;
    if(assist && (!t->maneuver || r.id!=WATER_COORD ||
       !r66_wrist_assist_begin(&wrist,&w,&fixture,m.updated_ms)))return 3;
    printf("ms,seq,hz,depth_goal_hz,yaw_cmd,eq_deg,dw,warp,a_deg,b_deg,da_deg,rb_deg,fb_deg,"
         "a_peak_deg,b_peak_deg,a_limit_deg,pwm0_us,pwm1_us,pwm2_us,pwm3_us,pwm4_us,"
         "saturated,flags,trim_mn,yaw_bias_dps,forward_fraction,forward_target_n,"
         "turn,floor_hz,trim_updates,lift_updates,yaw_updates,yaw_lost%s%s\n",
         pool?",phase_rad,ar,br,ap_deg,stroke_ratio,lift_ratio,ratio_plus,ratio_minus,pwm_clip_mask":"",
         assist?",depth_error_m,v_down_mps,up_eq_mn,gap_eq_mn,assist_phase,assist_blocks,confirm_frames,"
                "wrist_cmd,virtual_position,last_endpoint,transient,pulses":"");
    for(;;){
        unsigned seq,n,flags,alloc,imu_age,pressure_ms,rejections;
        double deg[3],dps[3],q[4],gyro[3];
        int fields=scanf("%u%u%u%u%u%u%u%lf%lf%lf%lf%lf%lf%f%f%f%f%f%f",
            &seq,&n,&flags,&alloc,&imu_age,&pressure_ms,&rejections,
            &deg[0],&deg[1],&deg[2],&dps[0],&dps[1],&dps[2],&m.target_yaw_deg,
            &m.depth_m,&m.depth_target_m,&m.depth_error_m,&m.depth_rate_mps,&m.depth_raw_m);
        if(fields==EOF)break;
        if(fields!=19)return 4;
        if(!n || n>MOTION_IMU_MAX_MS/5){
            fprintf(stderr,"seq=%u: invalid hold of %u control ticks\n",seq,n);return 4;
        }
        body_input(deg,dps,q,gyro);
        m.heading_valid=isfinite(m.target_yaw_deg);
        /* Restore the board's accepted conversion and rejection state, not
         * a new pressure conversion at every 5 ms tick. Raw time isn't logged. */
        m.depth_sample_ms=pressure_ms;
        if(!(flags&128))m.depth_raw_ms=pressure_ms;
        else if(!m.depth_rejected)m.depth_raw_ms=m.updated_ms+5;
        m.depth_rejected=(flags&128)!=0;
        m.depth_rejections=rejections;
        for(unsigned i=0;i<n;i++){
            uint64_t now=m.updated_ms+5;
            unsigned ms=(unsigned)(now-origin);
            bool fresh=(flags&4) && (uint64_t)imu_age+5*i<=MOTION_IMU_MAX_MS;
            m.depth_valid=(flags&64) && now>=pressure_ms && now-pressure_ms<=MOTION_DEPTH_MAX_MS;
            if(!(alloc&U_IMU_HELD))w.gyro_clip_ms=0;
            else if(!w.gyro_clip_ms)w.gyro_clip_ms=now;
            else if(now-w.gyro_clip_ms>MOTION_IMU_MAX_MS)fresh=false;
            if(!fresh || !m.depth_valid){
                fprintf(stderr,"seq=%u ms=%u: invalid or expired %s input\n",
                        seq,ms,!fresh?"IMU":"depth");return 5;
            }
            unified_state_t *s=&m.unified;
            s->yaw_cycle.sensor_rejected=!fresh || w.gyro_clip_ms!=0;
            const char *err;
            if(assist){
                position+=.125f*(wrist.wrist.command-position);
                r66_wrist_feedback_t feedback={now,position,true};
                r66_wrist_permit_t permit={.empty_confirmed=true,.power_ok=true};
                err=r66_wrist_assist_advance(&wrist,permit,feedback,&w,&r,&m,now,fresh,q,gyro);
            }else err=water_advance(&w,&r,&m,now,fresh,q,gyro);
            if(err){fprintf(stderr,"seq=%u ms=%u: %s\n",seq,ms,err);return 5;}
            float limit=assist?w.coord_limit_deg:water_a_limit(r.wrist,r.id!=WATER_FORWARD);
            if(((s->flags&WATER_M_ACTIVE)!=0)!=t->maneuver){
                fprintf(stderr,"seq=%u ms=%u: maneuver flag mismatch\n",seq,ms);return 5;
            }
            for(unsigned j=0;j<3;j++)
                if(fabs(motion_wrap_deg(m.body_rpy_deg[j]-deg[j]))>.001 ||
                   fabs(m.body_rate_dps[j]-dps[j])>.001)return 6;
            uint16_t us[5];
            for(unsigned j=0;j<5;j++)us[j]=(uint16_t)lroundf(m.output_us[j]);
            if(!water_pulses_within(limit,&c,us))return 7;
            /* Simulated successful write, as in the host coordination tests. */
            if(r.id==WATER_COORD)water_coord_commit(&w,&r,&m);
            const float *g=s->q;
            float a=fmaxf(g[U_A]-g[U_DA]+fabsf(g[U_EQ]-g[U_RB]),
                          g[U_A]+g[U_DA]+fabsf(g[U_EQ]+g[U_RB]));
            float b=g[U_B]+fabsf(g[U_FB]);
            if(!motion_range(a,0,limit+.0001f) || !motion_range(b,0,40.0001f)){
                fprintf(stderr,"seq=%u ms=%u: envelope A=%g B=%g\n",seq,ms,a,b);return 7;
            }
            /* Preserve exact float values for the pool speed audit without
             * changing the legacy CSV's 8-digit output. */
            int p=pool?17:8;
            printf("%u,%u,%.*g,%.8g,%.8g,%.*g,%.*g,%.*g,%.*g,%.*g,%.8g,%.8g,%.8g,"
                   "%.8g,%.8g,%g,%u,%u,%u,%u,%u,%d,%u,%.8g,%.8g,%.8g,%.8g,%d,%.8g,%u,%u,%u,%d",
                   ms,seq,p,m.current_frequency_hz,w.depth.hz_goal,s->yaw_cycle.command,
                   p,g[U_EQ],p,g[U_DW],p,g[U_W],p,g[U_A],p,g[U_B],g[U_DA],g[U_RB],g[U_FB],
                   a,b,limit,us[0],us[1],us[2],us[3],us[4],m.saturated,s->flags,
                   1000*s->depth_integral_force,s->yaw_cycle.bias_dps,s->forward_fraction,
                   s->target[4],w.maneuver_turn,w.maneuver_floor,r.trim_updates,r.lift_updates,r.updates,
                   s->yaw_cycle.lost);
            if(pool){
                float plus=unified_side_timing(g,0,t->stroke_ratio).ratio;
                float minus=unified_side_timing(g,1,t->stroke_ratio).ratio;
                if(fabsf(g[U_DW]-r66_mnv_dw(g[U_F],g[U_EQ],g[U_W]))>.00001f){
                    fprintf(stderr,"seq=%u ms=%u: DW mismatch\n",seq,ms);return 7;
                }
                /* U_PWM_CLIPPED can remain set until the next allocation.
                 * Compare pre-limit and issued logical pulses before rounding. */
                float angles[4];
                unified_timed_angles(g,s->phase,angles,t->stroke_ratio);
                unsigned clipped=0;
                for(unsigned j=0;j<4;j++){
                    float scale=c.pwm_half_span_us[j]/(j%2?c.flap_total_deg*.5f:90.f);
                    if(angles[j]!=s->angles_deg[j]){
                        fprintf(stderr,"seq=%u ms=%u: timed angle mismatch\n",seq,ms);return 7;
                    }
                    if(s->ramp*angles[j]*scale!=m.logical_us[j])clipped|=1u<<ch[j];
                }
                if(clipped && !(s->flags&U_PWM_CLIPPED)){
                    fprintf(stderr,"seq=%u ms=%u: unflagged pulse change\n",seq,ms);return 7;
                }
                printf(",%.9g,%.17g,%.17g,%.9g,%g,%g,%.17g,%.17g,%u",s->phase,g[U_AR],g[U_BR],g[U_AP],
                       t->stroke_ratio,t->lift_ratio,plus,minus,clipped);
            }
            if(assist)printf(",%.8g,%.8g,%.8g,%.8g,%u,%u,%u,%.8g,%.8g,%u,%d,%u",
                m.depth_error_m,m.depth_rate_mps,1000*s->target[2],1000*w.capacity_error,
                (unsigned)wrist.phase,wrist.blocks,wrist.samples,wrist.wrist.command,position,
                wrist.wrist.view.endpoint,w.transient,wrist.pulses);
            putchar('\n');
        }
    }
    return m.ticks?0:8;
}
