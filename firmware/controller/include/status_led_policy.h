#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct { uint8_t rgb[3]; const char *state; } status_indicator_t;

static inline status_indicator_t battery_indicator(bool valid,float cell1,float cell2,uint64_t ms,uint8_t peak)
{
    status_indicator_t o={{0,0,0},"battery_unknown"};
    if(!valid) { o.rgb[0]=o.rgb[1]=ms%2000<180?peak:0; return o; }
    float cell=cell1<cell2?cell1:cell2;
    if(cell<=3.8f) {o.state="battery_low";o.rgb[0]=ms%500<250?peak:0;}
    else if(cell<4.0f) {o.state="battery_mid";o.rgb[0]=peak;o.rgb[1]=peak/2;}
    else {o.state="battery_good";o.rgb[1]=peak;}
    return o;
}

static inline status_indicator_t movement_indicator(bool fault,bool ota,bool enabled,
    bool generator,bool stabilize,float phase,uint64_t ms,uint8_t peak)
{
    status_indicator_t o={{0,0,0},"idle"};
    if(fault){o.state="motion_fault";o.rgb[0]=ms%400<200?peak:0;}
    else if(ota){o.state="updating";o.rgb[0]=o.rgb[1]=o.rgb[2]=ms%800<400?peak:0;}
    else if(generator){
        o.state=stabilize?"attitude_assist":"fin_generator";
        uint8_t level=phase<3.1415927f?peak:peak/5;
        o.rgb[1]=level;if(!stabilize)o.rgb[2]=level;
    }
    else if(enabled){o.state="servo_manual";o.rgb[0]=peak/2;o.rgb[2]=peak;}
    else {unsigned t=ms%2000; o.rgb[2]=2+(peak-2)*(t<1000?t:2000-t)/1000;}
    return o;
}
