/* Offline command limits only. No physical speed or clearance measurements. */
#include <assert.h>
#include <stdio.h>
#include "r66_water.h"

static void trajectory(unsigned wrist,unsigned id)
{
    bool online=id==WATER_DIRECT;
    float peak=0,quantized=0,excursion[2]={0};
    unsigned long count=0;
    const float dt=.005f;
    for(int f=80;f<=150;f++){
        float hz=.01f*f;
        for(int j=0;j<360;j++){
            for(int k=-6;k<=6;++k){
                if(!online && id!=WATER_PAIR && k)continue;
                for(int direction=-1;direction<=1;direction+=2){
                    float angle[2][4];
                    for(int t=0;t<=1;t++){
                        float q[UQ_COUNT]={0};
                        q[U_A]=water_amplitude(wrist,id);
                        q[U_B]=40;q[U_AP]=-30;
                        if(id==WATER_FORWARD)
                            q[U_W]=water_warp(wrist,unified_clip(hz+direction*.5f*dt*t,.8f,1.5f));
                        if(online || id==WATER_PAIR){
                            float drive=unified_clip(k*.125f+t*direction*dt*2.5f,-YAW_K_DRIVE,YAW_K_DRIVE);
                            q[U_EQ]=5*drive;q[U_DW]=-.1f*drive;
                            if(online && wrist==WATER_OPEN)q[U_A]=fminf(45,water_a_limit(wrist,true)-fabsf(q[U_EQ]));
                        }
                        unified_angles(q,2*MOTION_PI*(j/360.f+hz*dt*t),angle[t]);
                        assert(water_angles_allowed(wrist,online,angle[t]));
                    }
                    for(int i=0;i<4;i++){
                        float step=i%2?.06f:.09f;
                        float a=angle[0][i],b=angle[1][i];
                        float x=roundf(1500-a/step),y=roundf(1500-b/step);
                        peak=fmaxf(peak,fabsf(b-a)/dt);
                        quantized=fmaxf(quantized,step*fabsf(y-x)/dt);
                        excursion[i%2]=fmaxf(excursion[i%2],fabsf(a));
                        assert(fabsf((1500-x)*step-a)<.05f);
                    }
                    ++count;
                }
            }
        }
    }
    printf("wrist %u id %u pairs %lu max_A %.3f max_B %.3f deg_s %.3f rounded_us_deg_s %.3f\n",
           wrist,id,count,excursion[0],excursion[1],peak,quantized);
    assert(peak<=460 && quantized<=460);
}

static void ceiling(unsigned wrist,unsigned id)
{
    const double quat[]={1,0,0,0},gyro[]={0,0,0};
    motion_config_t c=motion_defaults();
    water_gains(&c,NULL);
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_frequency_max_hz=1.5f;
    c.unified_net_weight_n=.095f;
    unsigned order[]={1,0,4,3};
    for(int i=0;i<4;i++){c.channel[i]=order[i];c.direction[i]=-1;}
    assert(motion_config_valid(&c) && water_config(&c));
    c.center_us[2]=100;assert(!water_config(&c));
    c.center_us[2]=2600;assert(!water_config(&c));
    c.center_us[2]=0;assert(water_config(&c));
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_target_m=m.depth_m=1;m.depth_valid=true;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    assert(motion_advance(&m,1000,true,quat,gyro));
    water_work_t w={.session=1,.wrist=wrist};
    water_result_t r={.wrist=wrist,.id=id};
    for(unsigned i=1;i<=1400;i++){
        uint64_t now=1000+5*i;
        motion_depth_sample(&m,1+fminf(.070f,.0002f*i),now,0,true);
        if(id==WATER_PAIR){
            m.unified.probe_active=true;
            m.unified.probe_level=(i/170)%2?1:-1;
        }
        assert(!water_advance(&w,&r,&m,now,true,quat,gyro));
        assert(m.current_frequency_hz<=1.5f);
        assert(m.output_us[2]==c.center_us[2]+c.trim_us[2]);
    }
    assert(m.current_frequency_hz==1.5f);
}

static void trim_guard(void)
{
    motion_snapshot_t m={.depth_sample_ms=1000,.depth_error_m=.010f,.depth_rate_mps=.008f};
    m.unified.ramp=1;m.config.unified_net_weight_n=.070f;
    water_work_t w={.wrist=WATER_FOLDED,.count=4,.sample_ms={700,800,900,1000}};
    w.depth.elapsed=1;w.depth.count=10;w.depth.dz=.009f;w.depth.vz=.011f;
    for(int i=0;i<10;i++)w.depth.stamp[i]=.1f*(i+1);
    const float dt=.10f,t=.08f,lo=.045f,hi=.15f;
    assert(fabsf(water_start_trim(&w,&m,dt,t,lo,hi)-.006f)<1.e-7f);
    assert(water_start_trim(&w,&m,dt,lo+.001f,lo,hi)<.00101f);
    assert(!water_start_trim(&w,&m,dt,lo,lo,hi));
    assert(!water_start_trim(&w,&m,dt,hi,lo,hi));
    assert(!water_start_trim(&w,&m,0,t,lo,hi));
    assert(!water_start_trim(&w,&m,.20f,t,lo,hi));
    m.unified.depth_integral_force=-.023f;
    assert(!water_start_trim(&w,&m,dt,t,lo,hi));
    m.unified.depth_integral_force=0;
    w.wrist=WATER_OPEN;assert(!water_start_trim(&w,&m,dt,t,lo,hi));w.wrist=WATER_FOLDED;
    w.depth.elapsed=1.6f;assert(!water_start_trim(&w,&m,dt,t,lo,hi));w.depth.elapsed=1;
    w.depth.stamp[9]=w.depth.stamp[8];assert(!water_start_trim(&w,&m,dt,t,lo,hi));w.depth.stamp[9]=1;
    m.depth_rejected=true;assert(!water_start_trim(&w,&m,dt,t,lo,hi));m.depth_rejected=false;
    m.depth_rejections=1;assert(!water_start_trim(&w,&m,dt,t,lo,hi));m.depth_rejections=0;
    m.body_rpy_deg[1]=-15;assert(!water_start_trim(&w,&m,dt,t,lo,hi));m.body_rpy_deg[1]=0;
    m.depth_error_m=-.005f;assert(!water_start_trim(&w,&m,dt,t,lo,hi));
    m.depth_error_m=w.depth.dz=0;assert(!water_start_trim(&w,&m,dt,t,lo,hi));
}

static void pressure_updates(unsigned period)
{
    const double quat[]={1,0,0,0},gyro[]={0,0,0};
    motion_config_t c=motion_defaults();
    water_gains(&c,NULL);
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_frequency_max_hz=1.5f;c.unified_net_weight_n=.070f;
    unsigned order[]={1,0,4,3};
    for(int i=0;i<4;i++){c.channel[i]=order[i];c.direction[i]=-1;}
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_target_m=m.depth_m=1;m.depth_valid=true;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    assert(motion_advance(&m,1000,true,quat,gyro));
    water_work_t w={.session=1,.wrist=WATER_FOLDED};
    water_result_t r={.wrist=WATER_FOLDED,.id=WATER_ZERO};
    unsigned changes=0;
    for(unsigned t=5;t<=2400;t+=5){
        unsigned stamp=1000+t-t%period;
        float dz=.008f*fminf(1,(stamp-1000)*.001f);
        motion_depth_sample(&m,1+dz,stamp,t%period,true);
        float old=r.trim_n,last=w.depth.count?w.depth.stamp[w.depth.count-1]:0;
        assert(!water_advance(&w,&r,&m,1000+t,true,quat,gyro));
        if(old!=r.trim_n){
            assert(w.depth.stamp[w.depth.count-1]>last);
            if(r.trim_n<old){assert(t>=800 && t<1605);changes++;}
        }
        assert(r.trim_n>=-.02401f && r.trim_n<=.040f);
    }
    assert(changes>0);
    motion_depth_sample(&m,1,3400,251,true);
    assert(!m.depth_valid);
    assert(!strcmp(water_advance(&w,&r,&m,3405,true,quat,gyro),"water_sensor"));
}

static void lock_guard(void)
{
    /* Stay below the old 10 degree guard. Exercise both signs, held
     * corrections, reversals, truncated beats and actual return to band. */
    for(int sign=-1;sign<=1;sign+=2)for(int mode=0;mode<=6;mode++){
        motion_snapshot_t m={0};
        water_work_t w={0};
        water_result_t r={.anchor=10,.gain=10,.lag=.28f,.reference_hz=1};
        m.unified.q[U_F]=1;m.unified.ramp=1;
        m.yaw_error_deg=sign*8;
        m.unified.q[U_EQ]=sign*.6f*YAW_K_EQ_DEG;
        for(int tick=1;tick<=800;tick++){
            m.unified.phase=(tick%200)*2*MOTION_PI/200;
            if(mode==1)m.yaw_error_deg=sign*5;
            if(mode==2)m.unified.q[U_EQ]=sign*.1f*YAW_K_EQ_DEG;
            if(mode==3)m.yaw_error_deg=sign*(tick==495?4:8);
            if(mode==4)m.unified.q[U_EQ]=sign*(tick==495?-.6f:.6f)*YAW_K_EQ_DEG;
            if(mode==5 && tick==495)w.duration=0;
            float rate=mode==6?sign*1.f:0;
            m.body_rpy_deg[2]+=.005f*rate;
            bool ok=water_observe(&w,&r,&m,.005f,rate);
            assert(ok==(mode!=0 || tick<800));
            assert(r.gain==10 && !r.updates);
        }
    }
    puts("PASS K4Y sustained off-band effort and interruption guards");
}

static unsigned slowest_ms;
static void probe(float hz,float phase0,float tau,unsigned session,float gain)
{
    motion_snapshot_t m={.imu_valid=true,.heading_valid=true,.depth_valid=true};
    m.unified.ramp=1;m.unified.q[U_F]=hz;
    m.unified.phase=phase0*2*MOTION_PI;
    yaw_probe_result_t r={.axis=YAW_AXIS_K,.profile=YP_SHORT,.state=YP_ARMED,.session=session};
    yaw_probe_work_t w={0};
    float rate=0,yaw=0,level=0;
    int sign=yaw_probe_reverse(&r)?-1:1;
    const int pattern[]={0,0,1,1,-1,-1,-1,1,0,0,0};
    for(int i=1;i<3800 && r.state<YP_ESTIMATE;++i){
        m.updated_ms=5*i;
        m.unified.phase=fmodf(m.unified.phase+2*MOTION_PI*.005f*hz,2*MOTION_PI);
        level+=unified_clip(m.unified.probe_level-level,-.0125f/YAW_K_DRIVE,.0125f/YAW_K_DRIVE);
        m.unified.q[U_EQ]=level*YAW_K_EQ_DEG;m.unified.q[U_DW]=level*YAW_K_DW;
        rate+=.005f/(tau+.005f)*(gain*level-rate);
        yaw+=.005f*rate;
        m.body_rate_dps[2]=rate;m.body_rpy_deg[2]=yaw;
        float phase=m.unified.phase;
        unsigned step=r.step;
        assert(yaw_probe_tick(&w,&r,&m,.005f,true));
        assert(phase==m.unified.phase);
        assert(r.step<=10 && m.unified.probe_level==sign*pattern[r.step]);
        if(m.updated_ms<7000)assert(!level && !m.unified.probe_level);
        if(step!=r.step)assert(phase>=.1f*2*MOTION_PI && phase<.108f*2*MOTION_PI);
    }
    assert(m.updated_ms<19000 && r.step==10 && !level && !m.unified.probe_level);
    if(m.updated_ms>slowest_ms)slowest_ms=m.updated_ms;
    if(!gain)assert(r.state==YP_REJECT && !r.response);
    else assert(r.state==YP_ESTIMATE && r.lag==tau && fabsf(r.response-gain)<.1f);
    r.previous_session=r.session-1;r.previous_response=gain;
    r.previous_lag=tau;r.previous_hz=hz;r.stop_revision=1;
    yaw_probe_pair(&r);
    assert(water_pair_ready(&r)==(gain>0));
    r.step=8;assert(!water_pair_ready(&r));
}

static void support_guards(void)
{
    const float p=.07f;
    for(int mn=60;mn<=95;mn++){
        float prior=.001f*mn;
        for(int j=-40;j<=40;j++){
            float t=.001f*j;
            if(t>prior*.50f)continue;
            float req=water_support_target(.070f,prior,t);
            assert(isfinite(req) && req>=.029999f && req<=.140001f);
            if(j>0)assert(fabsf(req*(1-t/prior)-.070f)<1e-6f);
            else assert(fabsf(req-(.070f+t))<1e-6f);
        }
    }
    for(int fail=0;fail<14;fail++){
        water_work_t w={.wrist=WATER_OPEN,.count=9};
        motion_snapshot_t m={0};
        m.config.unified_net_weight_n=p;
        m.depth_sample_ms=2100;
        w.sample_ms[0]=1750;
        w.depth.elapsed=1.7f;w.depth.count=10;
        for(int j=0;j<10;j++)w.depth.stamp[j]=.1f*(j+1);
        m.depth_error_m=w.depth.dz=.056f;m.depth_rate_mps=w.depth.vz=.025f;
        m.unified.ramp=1;
        water_support_observe(&w,&m,.1f);
        assert(!w.support_low && w.sinking==1);
        assert(!water_open_trim(&w,&m,.1f,.12f,.04f,.15f));
        float dt=.1f;
        switch(fail){
        case 1:w.wrist=WATER_FOLDED;break;
        case 2:w.depth.elapsed=1.19f;break;
        case 3:w.depth.elapsed=3.50f;break;
        case 4:w.depth.count=9;break;
        case 5:m.depth_rejected=true;break;
        case 6:m.depth_rejections=1;break;
        case 7:dt=.21f;break;
        case 8:m.body_rpy_deg[0]=120;break;
        case 9:m.body_rpy_deg[1]=-15;break;
        case 10:w.depth.dz=.050f;break;
        case 11:m.depth_error_m=.050f;break;
        case 12:w.depth.vz=.01f;break;
        case 13:m.depth_rate_mps=.01f;break;
        }
        water_support_observe(&w,&m,dt);
        if(fail && fail!=8){
            assert(!w.support_low);
            if(fail!=1)assert(!w.sinking);
            continue;
        }
        assert(w.support_low);
        float add=water_open_trim(&w,&m,.1f,.12f,.04f,.15f);
        assert(fabsf(add-.0025f)<1.e-7f);
        assert(!water_open_trim(&w,&m,.1f,.15f,.04f,.15f));
        assert(water_open_trim(&w,&m,.1f,.149f,.04f,.15f)<.0005f);
        w.depth.elapsed=2.6f;
        assert(!water_open_trim(&w,&m,.1f,.12f,.04f,.15f));
        w.depth.elapsed=1.9f;
        m.unified.depth_integral_force=-.001f;
        assert(!water_open_trim(&w,&m,.1f,.12f,.04f,.15f));
    }
}

static void support_replay(unsigned period,unsigned prior,bool sinking)
{
    const double quat[]={1,0,0,0},gyro[]={0,0,0};
    motion_config_t c=motion_defaults();
    water_gains(&c,NULL);
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_frequency_max_hz=1.5f;c.unified_net_weight_n=prior/1000.f;
    unsigned order[]={1,0,4,3};
    for(int i=0;i<4;i++){c.channel[i]=order[i];c.direction[i]=-1;}
    motion_snapshot_t m;
    motion_begin(&m,&c,1000,1);
    m.depth_target_m=m.depth_m=1;m.depth_valid=true;
    m.depth_sample_ms=m.depth_raw_ms=1000;
    assert(motion_advance(&m,1000,true,quat,gyro));
    water_work_t w={.session=1,.wrist=WATER_OPEN,.w4_extra_um=520};
    water_result_t r={.wrist=WATER_OPEN,.id=WATER_ZERO,.w4_extra_um=520};
    unsigned activated=0;
    for(unsigned t=5;t<=13000;t+=5){
        unsigned stamp=1000+t-t%period;
        float dz=fminf(.065f,(sinking?.029f:.008f)*(stamp-1000)*.001f);
        motion_depth_sample(&m,1+dz,stamp,t%period,true);
        float old=r.trim_n,last=w.depth.count?w.depth.stamp[w.depth.count-1]:0;
        assert(!water_advance(&w,&r,&m,1000+t,true,quat,gyro));
        assert(w.support_low==!!(m.unified.flags&WATER_SUPPORT_LOW));
        if(w.support_low){
            if(!activated)activated=t;
            if(old!=r.trim_n)assert(w.depth.stamp[9]>last);
            assert(r.trim_n<=.5f*c.unified_net_weight_n);
        }
        if(activated)assert(w.support_low);
        assert(r.trim_n<=.04f && r.trim_n>=-.04f);
        assert(m.current_frequency_hz>=.8f && m.current_frequency_hz<=1.5f);
        assert(water_angles_allowed(WATER_OPEN,false,m.unified.angles_deg));
    }
    if(sinking)assert(activated>=1200 && activated<3500);
    else assert(!activated);
}

static void test_support(void)
{
    support_guards();
    unsigned period[]={100,50,20};
    for(int i=0;i<3;i++)for(unsigned p=60;p<=95;p+=5){
        support_replay(period[i],p,true);
        support_replay(period[i],p,false);
    }
    puts("PASS K4S support thresholds and pressure across 48 replays");
}

static void test_recovery(void)
{
    yaw_probe_work_t y={0};
    for(unsigned mask=0;mask<64;mask++){
        yaw_probe_result_t p={.profile=YP_NEUTRAL,.peak_tilt=110,.peak_pitch=mask&8?15.01f:15,
            .peak_depth=mask&4?.04001f:.04f,.peak_speed=mask&16?.05001f:.05f,
            .min_hz=1,.max_hz=mask&32?1.16f:1.14f};
        float drift=mask&1?-3.01f:3;
        y.y[0]=mask&2?3.01f:3;
        assert(yaw_probe_baseline_mask(&p,&y,drift)==mask);
        p.profile=YP_SHORT;
        assert(yaw_probe_baseline_mask(&p,&y,drift)==(mask&31));
    }
    water_work_t w={.wrist=WATER_OPEN,.count=6};
    motion_snapshot_t m={.depth_error_m=.06f,.depth_sample_ms=3100};
    m.unified.ramp=1;
    w.sample_ms[0]=2800;
    w.depth.elapsed=3.2f;w.depth.count=10;w.depth.dz=.055f;
    for(int i=0;i<10;i++)w.depth.stamp[i]=2+.1f*i;
    for(unsigned id=10;id<=14;id++)for(int j=60;j<=160;j++){
        float target=.001f*j;
        float add=water_recover(&w,&m,id,target,.15f);
        if((id!=12 && id!=14) || target>=.95f*.15f)assert(add==0);
        else{
            assert(add>0 && add<=.014f);
            assert(2*add+target<=.95f*.15f+.000001f);
            if(j==80)assert(add==.014f);
        }
    }
    for(int i=0;i<15;i++){
        water_work_t a=w;
        motion_snapshot_t s=m;
        switch(i){
        case 0:a.wrist=WATER_FOLDED;break;
        case 1:a.depth.elapsed=2.6f;break;
        case 2:a.depth.elapsed=4.8f;break;
        case 3:a.count=3;break;
        case 4:a.depth.count=9;break;
        case 5:s.unified.ramp=.9f;break;
        case 6:s.depth_rejected=true;break;
        case 7:s.depth_rejections=1;break;
        case 8:a.depth.stamp[9]=a.depth.stamp[8];break;
        case 9:a.depth.stamp[0]=1;break;
        case 10:s.depth_sample_ms=3079;break;
        case 11:s.body_rpy_deg[0]=-110;break;
        case 12:s.body_rpy_deg[1]=-15;break;
        case 13:s.depth_error_m=.030f;break;
        case 14:a.depth.vz=-.04f;break;
        }
        assert((water_recover(&a,&s,WATER_PAIR,.1f,.15f)>0)==(i==11));
    }
    puts("PASS K4R recovery bounds and 64 baseline masks");
}

static void band_guard(void)
{
    const double quat[]={1,0,0,0},gyro[]={0,0,0};
    motion_config_t c=motion_defaults();
    water_gains(&c,NULL);
    c.stabilize=c.depth_hold=c.autonomous=c.unified_bench_frame=true;
    c.unified_frequency_max_hz=1.5f;c.unified_net_weight_n=.070f;
    unsigned order[]={1,0,4,3};
    for(int i=0;i<4;i++){c.channel[i]=order[i];c.direction[i]=-1;}
    for(unsigned wrist=1;wrist<=2;wrist++){
        motion_snapshot_t m;
        motion_begin(&m,&c,1000,1);
        m.depth_target_m=m.depth_m=1;m.depth_valid=true;
        m.depth_sample_ms=m.depth_raw_ms=1000;
        assert(motion_advance(&m,1000,true,quat,gyro));
        water_work_t w={.session=1,.wrist=wrist,.support_low=wrist==WATER_OPEN};
        water_result_t r={.wrist=wrist,.id=WATER_LOCK,.source_session=42,
            .anchor=10,.gain=10,.lag=.28f,.reference_hz=1};
        w.depth.next=100; /* Hold the allocator at 1 Hz; isolate the handoff. */
        for(unsigned t=5;t<=4550;t+=5){
            uint64_t now=1000+t;
            motion_depth_sample(&m,1,now,0,true);
            if(wrist==WATER_OPEN){
                m.depth_rejected=t==3700;
                w.depth.hz_goal=t==3950?1.2f:1;
            }
            assert(!water_advance(&w,&r,&m,now,true,quat,gyro));
            if(wrist==WATER_OPEN){
                if(t==3700 || t==3950)assert(!w.local_since_ms);
                assert(w.locked==(t>=4455));
            }else if(t>=3510)assert(w.locked);
        }
        for(int sign=-1;sign<=1;sign+=2){
            motion_snapshot_t a=m;
            water_work_t b=w;
            water_result_t result=r;
            result.reference_hz=1-sign*.149f;
            b.depth.hz_goal=1+sign*.01f;
            motion_depth_sample(&a,1,5555,0,true);
            const char *stop=water_advance(&b,&result,&a,5555,true,quat,gyro);
            assert(stop && !strcmp(stop,"water_yaw_band"));
            assert(!memcmp(a.output_us,m.output_us,sizeof a.output_us) && a.ticks==m.ticks);
        }
        if(wrist==WATER_OPEN){
            w.locked=false;w.local_since_ms=0;
            r.reference_hz=1.3f;
            for(unsigned t=4555;t<=7000;t+=5){
                motion_depth_sample(&m,1,1000+t,0,true);
                const char *stop=water_advance(&w,&r,&m,1000+t,true,quat,gyro);
                assert(t<7000?!stop:(stop && !strcmp(stop,"water_yaw_band")));
                assert(!w.locked && !w.depth.drive);
            }
        }
    }
    puts("PASS K4B dwell, reset, deadline and both output band edges");
}

int main(void)
{
    trajectory(WATER_OPEN,WATER_DIRECT);
    trajectory(WATER_FOLDED,WATER_DIRECT);
    band_guard();
    test_recovery();
    test_support();
    trim_guard();
    lock_guard();
    pressure_updates(100);pressure_updates(50);pressure_updates(20);
    puts("PASS K4T trim guards and 10/20/50 Hz pressure replay");
    for(unsigned wrist=1;wrist<=2;wrist++)for(unsigned id=WATER_HOLD;id<=WATER_PAIR;id++){
        trajectory(wrist,id);
        ceiling(wrist,id);
    }
    yaw_probe_result_t legacy={.axis=U_EQ,.profile=YP_SHORT};
    assert(yaw_probe_length(&legacy)==8);
    const float hz[]={.80f,.95f,1,1.25f,1.5f};
    for(unsigned f=0;f<5;f++)for(int p=0;p<20;p++)
        for(unsigned session=2;session<=3;session++)for(int g=-1;g<=1;g++){
            probe(hz[f],.05f*p,.28f,session,10*g);
            probe(hz[f],.05f*p,.33f,session,10*g);
        }
    printf("K4 1200 cases latest end %u ms\n",slowest_ms);
    puts("PASS both wrist envelopes, 1.5 Hz control and high-frequency K probe");
    return 0;
}
