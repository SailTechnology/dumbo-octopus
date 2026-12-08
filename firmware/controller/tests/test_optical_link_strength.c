#include "optical_link_strength.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static float model(float gain,float ambient,bool clipped) {
    ol_strength_t s;ol_strength_init(&s);
    for(unsigned i=0;i<160;i++) {
        double t=i*.0005;
        int32_t raw=(int32_t)(1000000+gain*sin(2*3.141592653589793*137*t)+ambient*cos(2*3.141592653589793*100*t));
        ol_strength_feed(&s,1000000+i*500,raw,clipped&&i==70);
    }
    float score;bool valid=ol_strength_result(&s,&score);assert(valid==!clipped);return score;
}
int main(void) {
    assert(model(0,0,false)==0);
    assert(model(0,100000,false)<1);
    float a=model(2000,0,false),b=model(4000,100000,false);
    assert(a>1000&&fabsf(b/a-2)<.01f);
    assert(model(4000,100000,true)==0);
    ol_strength_t s;ol_strength_init(&s);float value;
    for(unsigned i=0;i<20;i++)ol_strength_feed(&s,1000000+500*i,123,false);
    assert(!ol_strength_result(&s,&value));
    ol_strength_feed(&s,1,123,false);assert(!ol_strength_result(&s,&value));
    puts("PASS fast strength: DC/100Hz rejection, amplitude ranking, clipping and insufficient data");
}
