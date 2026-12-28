/* Browser/host only. No board, PWM transport, filesystem or clock imports.
 * Run the actual V1 #16 zero-surge control step against a synthetic 1-D plant. */
#include "r66_wrist_assist.h"

enum { TICKS=4000, STEP_MS=5 };
typedef struct {
    float error_cm,down_cm_s,command,position,hz,phase,blocks,strokes,fin_mn,wrist_mn;
} wrist_row_t;
static wrist_row_t trace[TICKS+1];

const wrist_row_t *wrist_trace(void) { return trace; }

/* As in test_r66_maneuver_loop, the plant sees the issued stroke, never the
 * allocator demand. Use only the upright, symmetric, zero-forward slice. */
static float fin_force(const unified_state_t *s)
{
    const float *q=s->q;
    float hz=fminf(q[U_F],1.25f);
    float scale=s->ramp*q[U_A]/45*q[U_B]/40*q[U_F]/hz;
    return .001f*scale*scale*r66_predict(0,hz,0,2);
}

int wrist_simulate(int enabled,float offset_cm,float load_mn,float fin_gain,float wrist_gain,
        float return_factor,float mass_kg,float enter_cm,float reset_cm,float brake_cm_s,
        unsigned confirm_ms,float close_ms,unsigned hold_ms,float open_ms,unsigned interval_ms,
        unsigned max_strokes,float kp,float ki,float kd)
{
    if((enabled!=0 && enabled!=1) || !motion_range(offset_cm,-20,30) ||
       !motion_range(load_mn,40,130) || !motion_range(fin_gain,.5f,1.3f) ||
       !motion_range(wrist_gain,0,3) || !motion_range(return_factor,0,4) ||
       !motion_range(mass_kg,.5f,3) || !motion_range(close_ms,250,1500) ||
       !motion_range(open_ms,300,4000))return -1;
    r66_wrist_depth_t t={enter_cm/100,reset_cm/100,brake_cm_s/100,confirm_ms,
                         hold_ms,interval_ms,max_strokes};
    r66_wrist_profile_t profile=r66_wrist_preview_profile(close_ms,open_ms);
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=680};
    water_result_t r={.id=WATER_COORD,.plan_id=1,.session=1,.wrist=WATER_OPEN,
        .weight_mn=70,.w4_extra_um=680,.task={.enabled=true,.log_enabled=true,.maneuver=true,
            .wait_s=1,.run_s=20,.min_hz=.8f,.start_hz=1,.max_hz=1.5f,.a_deg=45,.b_deg=40,
            .depth_kp=kp,.depth_ki=ki,.depth_kd=kd,.yaw_kp=.054f,.yaw_kd=.0233f,.yaw_pct=100}};
    if(!water_task_allowed(&r.task,r.id,r.wrist,70,680))return -1;
    r66_wrist_assist_t a={0};
    if(!r66_wrist_assist_configure(&a,&w,&profile,t,1000))return -1;
    motion_config_t c=motion_defaults();
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_net_weight_n=.070f;
    water_gains(&c,&r.task);
    const unsigned ch[]={1,0,4,3};
    for(unsigned j=0;j<4;j++){c.channel[j]=ch[j];c.direction[j]=-1;}
    c.center_us[2]=0;
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    const double q[]={1,0,0,0},gyro[]={0,0,0};
    const float dt=.001f*STEP_MS,goal=.45f;
    float depth=goal+offset_cm/100,v=0,position=0,lift=0;
    m.heading_valid=m.depth_valid=true;
    m.depth_target_m=goal;
    m.depth_m=m.depth_raw_m=depth;
    m.depth_sample_ms=m.depth_raw_ms=m.started_ms;
    trace[0]=(wrist_row_t){.error_cm=offset_cm,.hz=1};
    const r66_wrist_permit_t permit={.empty_confirmed=true,.power_ok=true,.deadline_ms=21000};
    for(unsigned i=1;i<=TICKS;i++){
        unsigned now=1000+STEP_MS*i,age=(now-1000)%20;
        motion_depth_sample(&m,depth,now-age,age,true);
        r66_wrist_feedback_t f={now,position,true};
        const char *err=enabled?r66_wrist_assist_advance(&a,permit,f,&w,&r,&m,now,true,q,gyro):
                                water_advance(&w,&r,&m,now,true,q,gyro);
        if(err || m.output_us[2]!=0)return -2;
        water_coord_commit(&w,&r,&m);
        float speed=.125f*(a.wrist.command-position)/dt;
        position+=dt*speed;
        /* Illustrative quadratic drag for one normalized stroke. At gain 1
         * and speed 2/s this is 80 mN. Recovery always enters with its sign. */
        float wrist=.020f*wrist_gain*speed*fabsf(speed)*(speed<0?return_factor:1);
        lift+=dt/.12f*(fin_gain*fin_force(&m.unified)-lift);
        v+=dt*(.001f*load_mn-lift-wrist-(.45f+3.5f*fabsf(v))*v)/mass_kg;
        depth+=v*dt;
        if(!motion_range(depth,0,10))return -3;
        trace[i]=(wrist_row_t){100*(depth-goal),100*v,a.wrist.command,position,m.current_frequency_hz,
            a.phase,a.blocks,a.pulses,1000*lift,1000*wrist};
    }
    return TICKS+1;
}
