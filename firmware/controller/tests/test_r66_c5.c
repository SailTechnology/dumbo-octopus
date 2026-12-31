#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "r66_water.h"

static void check_case(float x,float z,float m,float beta)
{
    pilot9_gait_t g;
    float force[3],angles[4];
    assert(c5_inverse(x,z,m,beta,&g));
    assert(c5_forward(&g,force));
    float rate=fmaxf(fmaxf(g.r0,g.rp),fmaxf(g.l0,g.lp));
    assert(2*MOTION_PI*g.f*fmaxf(fabsf(g.a),g.b)*rate<=C5_RATE_DPS);
    assert(fabsf(g.a)+fabsf(g.c)+fabsf(g.d)<=C5_MAX_DEG);
    for(unsigned k=0;k<64;k++){
        assert(pilot9_angles(&g,2*MOTION_PI*k/64,angles));
        assert(water_c5_angles(angles));
    }
    assert(isfinite(force[0])&&isfinite(force[1])&&isfinite(force[2]));
}

static void check_adaptive(void)
{
    r66_coord_adaptive_t a={.started=true,.synced=true,.last_ms=1000};
    r66_coord_sample_t sample={.now_ms=1005,.pressure_ms=1005,.effort_n=.47f,.yaw_u=1.01f,
        .depth_ok=true,.yaw_ok=true,.valid=true,.network=true,.independent_axes=true};
    r66_coord_adapt_step(&a,&sample);
    assert(a.beat.bad_yaw && !a.beat.bad_depth && a.beat.samples==1);
    a.beat=(r66_coord_beat_t){0};
    sample.pressure_ms=sample.now_ms=1010;
    sample.effort_n=NAN;sample.yaw_u=.7f;
    r66_coord_adapt_step(&a,&sample);
    assert(!a.beat.bad_yaw && a.beat.bad_depth && a.beat.drive>0);

    water_result_t r={.id=WATER_COORD,.network=true,.weight_mn=70,.task={.c5=true}};
    water_work_t w={.local_since_ms=1000,.capacity_error=.025f};
    motion_snapshot_t m={.depth_sample_ms=1100,.depth_error_m=.04f,.unified={.ramp=1},
        .config={.unified_depth_kp=1.8f,.unified_depth_ki=.04f,.unified_depth_kd=4,.unified_net_weight_n=.07f}};
    pilot9_update_trim(&w,&r,&m);
    assert(!m.unified.depth_integral_force);
    m.depth_sample_ms+=100;m.depth_error_m=-.04f;
    pilot9_update_trim(&w,&r,&m);
    assert(m.unified.depth_integral_force<0);
    float trim=m.unified.depth_integral_force;
    m.depth_sample_ms+=100;m.unified.flags=U_PWM_CLIPPED;
    pilot9_update_trim(&w,&r,&m);
    assert(m.unified.depth_integral_force==trim);
    water_full_stroke(&r.task,1);
    m.depth_rate_mps=-.3f;w.front.trend_mps=-.3f;w.transient=true;
    assert(pilot9_vertical(&w,&r,&m)==0);
    w.transient=false;m.depth_error_m=.012f;
    assert(pilot9_vertical(&w,&r,&m)==0);
    m.depth_error_m=-.04f;
    assert(pilot9_vertical(&w,&r,&m)<0);
}

int main(void)
{
    check_adaptive();
    pilot9_gait_t g;
    float force[3];
    assert(c5_inverse(60,140,4,.5f,&g));
    assert(fabsf(g.f-1.142209f)<.002f && fabsf(g.a-18.98407f)<.02f &&
           fabsf(g.b-53.99659f)<.02f && fabsf(g.c-7.72642f)<.02f &&
           fabsf(g.d+1.77085f)<.02f);
    assert(c5_forward(&g,force));
    assert(fabsf(force[0]-60.6565f)<.4f && fabsf(force[1]-140.1422f)<.4f &&
           fabsf(force[2]-4.0139f)<.08f);
    pilot9_gait_t mirror;
    assert(c5_inverse(60,140,-4,.5f,&mirror));
    assert(mirror.f==g.f && mirror.a==g.a && mirror.b==g.b && mirror.c==g.c && mirror.d==-g.d);
    assert(mirror.r0==g.l0 && mirror.rp==g.lp && mirror.l0==g.r0 && mirror.lp==g.rp);
    assert(c5_forward(&mirror,force) && fabsf(force[2]+4.0139f)<.08f);
    assert(c5_inverse(0,480,0,.5f,&g) && c5_forward(&g,force));
    assert(fabsf(g.f-1.438494f)<.002f && fabsf(force[1]-475.0375f)<.4f);
    assert(!c5_inverse(0,480.01f,0,.5f,&g) && !c5_inverse(0,-320.01f,0,.5f,&g));
    assert(c5_inverse(0,0,0,0,&g) && !g.a && !g.b && !g.c && !g.d);
    assert(!c5_inverse(NAN,0,0,0,&g) && !c5_inverse(0,0,0,1.01f,&g));
    for(int x=-200;x<=200;x+=200)
        for(int z=-320;z<=480;z+=160)
            for(int m=-14;m<=14;m+=14){
                pilot9_gait_t prev;
                assert(c5_inverse(x,z,m,0,&prev));
                for(int pct=0;pct<=100;pct++){
                    float beta=pct*.01f;
                    check_case(x,z,m,beta);
                    assert(c5_inverse(x,z,m,beta,&g));
                    assert(g.f<=prev.f+1.e-6f && fabsf(g.a)>=fabsf(prev.a)-1.e-5f);
                    prev=g;
                }
            }
    for(float beta=0;beta<=1.001f;beta+=.25f)
        for(float x=-199;x<=199;x+=37)
            for(float z=-319;z<=480;z+=53)
                for(float m=-13;m<=13;m+=4.3f)check_case(x,z,m,beta);
    puts("PASS C5 OPEN inverse, forward, angle envelope");
    return 0;
}
