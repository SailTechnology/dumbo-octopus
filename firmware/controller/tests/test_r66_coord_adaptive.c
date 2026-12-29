/* Host only. Inputs below are synthetic feedback, never board commands. */
#include "r66_coord_adaptive.h"
#include <assert.h>
#include <stdio.h>

enum {
    INVALID=1, Z_LIMIT=2, Y_LIMIT=4, REPEAT=8, TIMING=16, BAD_RATE=32,
    BAD_EFFORT=64, NO_HEADING=128, OLD_PRESSURE=256, BAD_DEPTH=512,
    REWIND=1024, FUTURE_PRESSURE=2048
};

typedef struct {
    r66_coord_adaptive_t a;
    uint64_t ms;
    float yaw, omega, z, v, lift;
    unsigned period;
} trace_t;

static void prior(const trace_t *t)
{
    r66_coord_estimate_t e=r66_coord_estimate(&t->a);
    assert(e.lift_scale==1 && e.yaw_gain_dps==15 && e.yaw_bias_dps==0);
    assert(e.lift_updates==0 && e.yaw_updates==0 && e.bias_updates==0);
}

static void sample(trace_t *t,float f,float u,float balance,bool end,unsigned fault)
{
    uint64_t stamp=t->ms-t->ms%t->period;
    r66_coord_sample_t s={.now_ms=t->ms,.pressure_ms=stamp,.effort_n=f,.yaw_u=u,
        .heading_deg=remainderf(t->yaw,360),.yaw_rate_dps=t->omega,.depth_error_m=t->z,
        .balance_n=balance,.beat_end=end,.valid=!(fault&INVALID),
        .depth_ok=!(fault&Z_LIMIT),.yaw_ok=!(fault&Y_LIMIT)};
    if(fault&REPEAT)s.pressure_ms=t->a.pressure_ms;
    if(fault&TIMING)s.now_ms=t->a.last_ms;
    if(fault&REWIND)s.now_ms=t->a.last_ms-1;
    if(fault&FUTURE_PRESSURE)s.pressure_ms=t->ms+1;
    if(fault&BAD_RATE)s.yaw_rate_dps=NAN;
    if(fault&BAD_EFFORT)s.effort_n=INFINITY;
    if(fault&NO_HEADING)s.heading_deg=0;
    if(fault&OLD_PRESSURE)s.pressure_ms=stamp>=200?stamp-200:0;
    if(fault&BAD_DEPTH)s.depth_error_m=NAN;
    r66_coord_estimate_t old=r66_coord_estimate(&t->a);
    r66_coord_adapt_step(&t->a,&s);
    r66_coord_estimate_t e=r66_coord_estimate(&t->a);
    assert(fabsf(e.lift_scale-1)<=.20001f && fabsf(e.lift_scale-old.lift_scale)<=.04001f);
    assert(e.yaw_gain_dps>=12 && e.yaw_gain_dps<=18 && fabsf(e.yaw_gain_dps-old.yaw_gain_dps)<=1.0001f);
    assert(fabsf(e.yaw_bias_dps)<=3 && fabsf(e.yaw_bias_dps-old.yaw_bias_dps)<=.3001f);
    assert(e.yaw_confidence>=0 && e.yaw_confidence<=1 && e.lift_confidence>=0 && e.lift_confidence<=1);
    assert(fabsf(e.trim_delta_n)<=.006601f);
    if(!end){
        assert(e.trim_delta_n==0 && e.trim_updates==old.trim_updates);
        assert(e.lift_updates==old.lift_updates && e.yaw_updates==old.yaw_updates &&
            e.bias_updates==old.bias_updates);
    }
}

/* One-second cycles and a nominal yaw lag. A held depth or a prescribed
 * drift can be replayed independently of the heave dynamics. */
static void beat(trace_t *t,float u,float response,float bias,float drift,unsigned fault)
{
    for(int i=1;i<=200;i++){
        t->ms+=5;
        t->omega+=.005f/.35f*(response*u+bias-t->omega);
        t->yaw+=.005f*t->omega;
        if(t->ms%t->period==0)t->z+=.001f*t->period*drift;
        unsigned mask=i==100?fault:fault&(REPEAT|NO_HEADING);
        sample(t,.070f,u,.070f,i==200,mask);
    }
}

static void hold_and_trim(void)
{
    trace_t t={.period=100,.z=.02f};
    for(unsigned i=0;i<20;i++)beat(&t,0,15,0,0,0);
    prior(&t);
    assert(!t.a.estimate.trim_updates);
    for(int sign=-1;sign<=1;sign+=2){
        t=(trace_t){.period=100};
        beat(&t,0,15,0,0,0);
        beat(&t,0,15,0,sign*.012f,0);
        assert(!t.a.estimate.trim_updates);
        beat(&t,0,15,0,sign*.012f,0);
        assert(t.a.estimate.trim_updates==1 && sign*t.a.estimate.trim_delta_n>0);
        for(unsigned i=0;i<8;i++)beat(&t,0,15,0,sign*.012f,0);
        prior(&t);
        assert(t.a.estimate.lift_confidence==0);
        unsigned n=t.a.estimate.trim_updates;
        beat(&t,0,15,0,sign*.012f,REPEAT);
        beat(&t,0,15,0,sign*.012f,0);
        assert(t.a.estimate.trim_updates==n && t.a.estimate.trim_delta_n==0);
    }
    const unsigned faults[]={Z_LIMIT,INVALID,REPEAT,TIMING,REWIND,BAD_EFFORT,
        OLD_PRESSURE,BAD_DEPTH,FUTURE_PRESSURE};
    for(unsigned j=0;j<sizeof faults/sizeof *faults;j++){
        t=(trace_t){.period=50};
        for(int i=0;i<12;i++)beat(&t,0,15,0,.01f,i%2?0:faults[j]);
        assert(!t.a.estimate.trim_updates);
        prior(&t);
    }
    puts("PASS static depth, one-shot bounded trim, constant-effort identifiability and pressure faults");
}

static void turns(void)
{
    trace_t t={.period=20,.yaw=179};
    for(int i=0;i<30;i++)beat(&t,.4f,11,.8f,0,0);
    prior(&t);
    for(int i=0;i<13;i++)beat(&t,0,11,.8f,0,0);
    for(int i=0;i<2;i++)beat(&t,-.55f,11,.8f,0,0);
    prior(&t);
    for(int i=0;i<2;i++)beat(&t,.55f,11,.8f,0,0);
    r66_coord_estimate_t e=r66_coord_estimate(&t.a);
    assert(e.yaw_updates==1 && e.yaw_gain_dps<15 && e.yaw_confidence>.99f);
    assert(e.bias_updates==1 && e.yaw_bias_dps>0 && e.yaw_bias_dps<.3f);
    for(int i=0;i<15;i++)beat(&t,.4f,21,-1,0,0);
    for(int i=0;i<6;i++)beat(&t,i%2?.6f:-.6f,21,-1,0,Y_LIMIT);
    assert(t.a.estimate.yaw_updates==1 && t.a.estimate.yaw_gain_dps==e.yaw_gain_dps &&
        t.a.estimate.yaw_bias_dps==e.yaw_bias_dps && t.a.estimate.yaw_confidence==0);
    const unsigned faults[]={INVALID,Y_LIMIT,TIMING,REWIND,BAD_RATE,BAD_EFFORT,NO_HEADING};
    for(unsigned j=0;j<sizeof faults/sizeof *faults;j++){
        t=(trace_t){.period=100};
        for(int i=0;i<20;i++)beat(&t,i%4<2?.55f:-.55f,20,-1,0,i%4==2?faults[j]:0);
        prior(&t);
    }
    t=(trace_t){.period=50};
    for(int i=0;i<20;i++)beat(&t,i%4<2?.5f:-.5f,-15,0,0,0);
    for(int i=0;i<20;i++)beat(&t,i%4<2?.5f:-.5f,0,0,0,0);
    for(int i=0;i<20;i++)beat(&t,i%4<2?.04f:-.04f,20,0,0,0);
    prior(&t);
    t=(trace_t){.period=50};
    for(int i=0;i<24;i++)beat(&t,i%8<4?.25f:-.25f,9,0,0,NO_HEADING);
    prior(&t);
    t=(trace_t){.period=20,.yaw=179};
    for(int i=0;i<48;i++)beat(&t,i%4<2?.6f:-.6f,21,-1,0,Z_LIMIT);
    printf("strong response gain=%.4f bias=%.4f\n",t.a.estimate.yaw_gain_dps,t.a.estimate.yaw_bias_dps);
    assert(t.a.estimate.yaw_gain_dps==18 && fabsf(t.a.estimate.yaw_bias_dps+1)<.12f);
    puts("PASS wrap, two-sided response, intercept, weak/reversed/expired evidence, hold after learning");
}

static void fit_guards(void)
{
    trace_t t={0};
    for(int i=0;i<36;i++){
        float f=.055f+.001f*i;
        r66_coord_response(&t.a,false,f,.7f*(f-.070f));
        float x=i%4<2?.55f:-.55f;
        r66_coord_response(&t.a,true,x,17*x+(i%2?2.f:-2.f));
    }
    prior(&t); /* monotonic effort and inconsistent yaw residuals */
    t=(trace_t){0};
    for(int i=0;i<24;i++){
        float f=i%4<2?.063f:.077f;
        r66_coord_response(&t.a,false,f,.6f*(f-.070f));
    }
    prior(&t); /* Small load excursions alone cannot identify the gain. */
    t=(trace_t){0};
    for(int i=0;i<24;i++){
        float f=i%4<2?.056f:.084f;
        r66_coord_response(&t.a,false,f,.6f*(f-.070f));
    }
    assert(t.a.estimate.lift_scale<1 && t.a.estimate.lift_updates>=2);
    r66_coord_estimate_t e=r66_coord_estimate(&t.a);
    for(int i=0;i<24;i++)r66_coord_response(&t.a,false,.070f,0);
    assert(t.a.estimate.lift_scale==e.lift_scale && t.a.estimate.lift_updates==e.lift_updates);
    assert(!t.a.estimate.lift_confidence);
    t=(trace_t){0};
    prior(&t);
    for(int i=0;i<12;i++)r66_coord_response(&t.a,true,0,0);
    for(int i=0;i<4;i++){
        float x=i<2?.5f:-.5f;
        r66_coord_response(&t.a,true,x,12*x+1);
    }
    assert(t.a.estimate.yaw_updates==1 && t.a.estimate.bias_updates==1);
    for(int i=0;i<24;i++)r66_coord_response(&t.a,true,0,0);
    assert(t.a.estimate.yaw_updates==1 && !t.a.estimate.yaw_confidence);
    puts("PASS no learning from monotonic ramps or noisy turns, sliding support and session reset");
}

/* Simplified nominal plant with a force lag, velocity drag and pressure
 * sampled independently of the control clock. No accelerometer truth input. */
static trace_t heave(float scale,unsigned period,unsigned cycle_ms,unsigned fault)
{
    trace_t t={.period=period,.lift=.070f};
    float z=0;
    for(int i=0;i<32;i++){
        float f=.070f+.016f*cosf(6.2831853f*i/5);
        for(unsigned j=5;j<=cycle_ms;j+=5){
            t.ms+=5;
            t.lift+=.005f/.12f*(f-t.lift);
            t.v+=.005f*(scale*(.070f-t.lift)-(.31f+3.5f*fabsf(t.v))*t.v);
            z+=.005f*t.v;
            if(t.ms%period==0)t.z=z+.00025f*sinf(12.56637f*j/cycle_ms);
            sample(&t,f,0,.070f,j==cycle_ms,j==250 && i%5==2?fault:0);
        }
    }
    return t;
}

static void scales(void)
{
    const unsigned periods[]={100,50,20},cycles[]={1250,1000,670};
    for(int j=0;j<3;j++)for(int k=0;k<3;k++){
        trace_t low=heave(.65f,periods[j],cycles[k],0),high=heave(1.35f,periods[j],cycles[k],0);
        trace_t nominal=heave(1,periods[j],cycles[k],0);
        r66_coord_estimate_t a=r66_coord_estimate(&low.a),b=r66_coord_estimate(&high.a);
        r66_coord_estimate_t c=r66_coord_estimate(&nominal.a);
        printf("pressure=%u ms cycle=%u ms, scale %.3f (%u) / %.3f (%u) / %.3f (%u)\n",
            periods[j],cycles[k],a.lift_scale,a.lift_updates,c.lift_scale,c.lift_updates,b.lift_scale,b.lift_updates);
        assert(a.lift_updates && a.lift_scale<1 && b.lift_updates && b.lift_scale>1);
        assert(c.lift_scale==1 && !c.lift_updates && c.lift_confidence>=.9f);
    }
    const unsigned faults[]={INVALID,Z_LIMIT,BAD_DEPTH,OLD_PRESSURE,TIMING,BAD_EFFORT};
    for(unsigned i=0;i<sizeof faults/sizeof *faults;i++){
        trace_t t=heave(.65f,50,1000,faults[i]);
        prior(&t);
    }
    puts("PASS finite vertical excitation, response sign and rejected histories");
}

static void signed_low_frequency(void)
{
    for(unsigned fault=0;fault<=2;fault++){
        r66_coord_adaptive_t a={0};
        for(unsigned i=1;i<=4000;i++){
            r66_coord_sample_t s={.now_ms=1000+5*i,.pressure_ms=1000+100*(i/20),
                .effort_n=-.015f,.balance_n=.07f,.network=fault!=1,.wrist_assist=true,
                .beat_end=i%1000==0,.valid=true,.depth_ok=fault!=2 || i%1000!=410,.yaw_ok=true};
            r66_coord_adapt_step(&a,&s);
            if(!s.beat_end)assert(a.estimate.trim_delta_n==0);
        }
        assert(!a.estimate.lift_updates && !a.estimate.yaw_updates);
        if(!fault){
            assert(a.estimate.trim_updates==2 && a.estimate.trim_delta_n<0);
            assert(fabsf(a.estimate.trim_delta_n)<=.01921f);
        }else assert(!a.estimate.trim_updates);
    }
    puts("PASS Pilot9 0.2 Hz signed trim, rejected pressure and legacy isolation");
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    printf("per-run state: %zu bytes\n",sizeof(r66_coord_adaptive_t));
    hold_and_trim();
    turns();
    fit_guards();
    scales();
    signed_low_frequency();
    return 0;
}
