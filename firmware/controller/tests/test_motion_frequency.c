/* Analytic phase/rate invariants; no hardware or hydrodynamic claim. */
#include <assert.h>
#include <stdio.h>
#include "motion_control.h"
static const double q[4]={1,0,0,0},gyro[3]={0,0,0};
static float phase_error(float actual,double cycles)
{
    double difference=actual-fmod(cycles*2*MOTION_PI,2*MOTION_PI);
    return (float)fabs(remainder(difference,2*MOTION_PI));
}
int main(void)
{
    motion_config_t c=motion_defaults();motion_snapshot_t s;
    c.frequency_slew_hz_s=0;assert(!motion_config_valid(&c));
    c.frequency_slew_hz_s=NAN;assert(!motion_config_valid(&c));
    c=motion_defaults();motion_begin(&s,&c,0,1);
    assert(motion_set_frequency(&s,1));
    for(unsigned k=1;k<=120;k++) {
        s.deadline_ms=k*20+800;
        assert(motion_advance(&s,k*20,true,q,gyro));
        double t=k*.02,cycles=t<=2?.5*t+.125*t*t:1.5+(t-2);
        assert(phase_error(s.phase_rad,cycles)<.0001f);
        assert(fabs(s.current_frequency_hz-fmin(1,.5+.25*t))<.00001);
    }
    /* Reverse without resetting phase, ramp, clock or PWM; descend to lower bound. */
    float phase=s.phase_rad,ramp=s.ramp,pulses[5];memcpy(pulses,s.output_us,sizeof(pulses));
    uint64_t start=s.started_ms,end=s.end_ms,deadline=s.deadline_ms,updated=s.updated_ms;
    assert(motion_set_frequency(&s,.1f));
    assert(s.phase_rad==phase && s.ramp==ramp && s.current_frequency_hz==1);
    assert(s.started_ms==start && s.end_ms==end && s.deadline_ms==deadline && s.updated_ms==updated);
    assert(!memcmp(pulses,s.output_us,sizeof(pulses)));
    for(unsigned k=1;k<=200;k++) {
        s.deadline_ms=2400+k*20+800;
        assert(motion_advance(&s,2400+k*20,true,q,gyro));
        double t=k*.02,cycles=t<=3.6?t-.125*t*t:1.98+.1*(t-3.6);
        assert(phase_error(s.phase_rad,1.9+cycles)<.0001f);
        assert(fabs(s.current_frequency_hz-fmax(.1,1-.25*t))<.00001);
    }
    /* Reach a new target inside one 20 ms step: analytic clipped-ramp integral. */
    motion_begin(&s,&c,0,2);assert(motion_set_frequency(&s,.503f));
    assert(motion_advance(&s,20,true,q,gyro));
    assert(fabsf(s.current_frequency_hz-.503f)<.000001f);
    assert(phase_error(s.phase_rad,.010042)<.000002f);
    /* Fast retargeting and irregular ticks preserve limits and finite outputs. */
    for(unsigned k=0;k<250;k++) {
        const unsigned dt=7+(k%4)*19;
        float previous=s.current_frequency_hz;
        memcpy(pulses,s.output_us,sizeof(pulses));phase=s.phase_rad;
        assert(motion_set_frequency(&s,k%2?.1f:1.5f));assert(s.phase_rad==phase);
        s.deadline_ms=s.updated_ms+dt+800;
        assert(motion_advance(&s,s.updated_ms+dt,true,q,gyro));
        assert(fabsf(s.current_frequency_hz-previous)<=c.frequency_slew_hz_s*dt*.001f+.000001f);
        for(unsigned i=0;i<5;i++) {
            assert(motion_range(s.output_us[i],1400,1600));
            assert(fabsf(s.output_us[i]-pulses[i])<=c.slew_us_s*dt*.001f+.001f);
        }
    }
    phase=s.phase_rad;
    const float invalid[]={NAN,INFINITY,-INFINITY,0,.099f,1.501f};
    for(unsigned i=0;i<sizeof(invalid)/sizeof(*invalid);i++)assert(!motion_set_frequency(&s,invalid[i]));
    assert(s.phase_rad==phase);
    s.active=false;assert(!motion_set_frequency(&s,.5f));
    puts("PASS variable frequency: analytic up/down phase, fractional tick, reversal, rate/PWM bounds, finite inputs and no clock reset");
    return 0;
}
