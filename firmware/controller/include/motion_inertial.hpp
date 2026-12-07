#pragma once
#include "strapdown.hpp"

/* Same double strapdown/bias propagation as navigation.cpp's aided branch.
 * A local origin and zero initial velocity are assumptions at explicit start,
 * not measured water depth or a zero-velocity update during motion. */
class MotionInertial {
public:
    Strapdown ins;
    bool valid=false, window_ready=false;
    double mean_az=0, elapsed=0;
    void reset(const double q[4], const double bias[3], double gravity,
               const double accel[3], const double gyro[3]) {
        ins.reset(q,bias,gravity,accel,gyro);
        Strapdown::rotate(q,accel,ins.acceleration);ins.acceleration[2]-=gravity;
        valid=true; window_ready=false; mean_az=elapsed=duration=sum=0;
        head=count=0;
    }
    void invalidate() { valid=false; window_ready=false; }
    void update(const double accel[3], const double gyro[3], const double bias[3], double dt) {
        if(!valid)return;
        if(!std::isfinite(dt) || dt<=0 || dt>.01) { invalidate();return; }
        const double before=ins.acceleration[2];
        ins.updateWithBias(accel,gyro,bias,dt);
        for(unsigned i=0;i<3;i++)if(!std::isfinite(ins.acceleration[i]) ||
            !std::isfinite(ins.velocity[i]) || !std::isfinite(ins.position[i])) { invalidate();return; }
        if(count==capacity) { invalidate();return; }
        const unsigned tail=(head+count)%capacity;
        const double a=.5*(before+ins.acceleration[2]);
        samples[tail]={a,dt}; ++count; duration+=dt;sum+=a*dt;elapsed+=dt;
        while(duration>1 && count) {
            Sample &old=samples[head];
            const double remove=std::fmin(old.dt,duration-1);
            sum-=old.a*remove;duration-=remove;old.dt-=remove;
            if(old.dt<1e-12) { head=(head+1)%capacity;--count; }
            else break;
        }
        mean_az=duration>0?sum/duration:0;
        window_ready=elapsed>=1-1e-9;
    }
private:
    struct Sample { double a,dt; };
    static constexpr unsigned capacity=1200;
    Sample samples[capacity];
    unsigned head=0,count=0;
    double duration=0,sum=0;
};
