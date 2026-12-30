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

int main(void)
{
    pilot9_gait_t g;
    float force[3];
    assert(c5_inverse(60,140,4,.5f,&g));
    assert(fabsf(g.f-1.407623f)<.002f && fabsf(g.a-15.49994f)<.02f &&
           fabsf(g.b-48.94892f)<.02f && fabsf(g.c-10.80390f)<.02f &&
           fabsf(g.d+1.81963f)<.02f);
    assert(c5_forward(&g,force));
    assert(fabsf(force[0]-60.8823f)<.4f && fabsf(force[1]-140.5170f)<.4f &&
           fabsf(force[2]-4.0155f)<.08f);
    pilot9_gait_t mirror;
    assert(c5_inverse(60,140,-4,.5f,&mirror));
    assert(mirror.f==g.f && mirror.a==g.a && mirror.b==g.b && mirror.c==g.c && mirror.d==-g.d);
    assert(mirror.r0==g.l0 && mirror.rp==g.lp && mirror.l0==g.r0 && mirror.lp==g.rp);
    assert(c5_forward(&mirror,force) && fabsf(force[2]+4.0155f)<.08f);
    assert(c5_inverse(0,0,0,0,&g) && !g.a && !g.b && !g.c && !g.d);
    assert(!c5_inverse(NAN,0,0,0,&g) && !c5_inverse(0,0,0,1.01f,&g));
    for(int x=-200;x<=200;x+=200)
        for(int z=-320;z<=320;z+=320)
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
            for(float z=-319;z<=319;z+=53)
                for(float m=-13;m<=13;m+=4.3f)check_case(x,z,m,beta);
    puts("PASS C5 OPEN inverse, forward, angle envelope");
    return 0;
}
