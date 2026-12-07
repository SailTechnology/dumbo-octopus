/* Synthetic geometry only. No production calibration or actuation. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pool_position.h"

static const unsigned ids[]={1,2,3,5,6,7};
static const pool_fix_limits_t limits={1000,0.01,0.04}; /* test limits only */
static const uint32_t epoch=7;
static const uint64_t stamp=3425600;

static pool_map_t fixture_map(void) {
    pool_map_t m={0};
    const double x[]={.85,2.35,3.85,3.85,2.35,.85};
    for (unsigned i=0;i<6;i++) {
        const double z=(ids[i]==2 || ids[i]==6) ? .90 : .60;
        m.lights[ids[i]-1]=(pool_light_t){true,{x[i],i<3?0:2.30,z}};
    }
    double s=sqrt(.5);
    m.eyes[0]=(pool_eye_t){true,{.04,-.06,.03},{s,s,0,0}};
    m.eyes[1]=(pool_eye_t){true,{.04,.06,.03},{s,-s,0,0}};
    return m;
}

/* Independent forward fixture: explicit inverse yaw and a quarter turn of
 * each eye, rather than the solver's quaternion/normal-equation routines. */
static void observations(const pool_map_t *m, const double p[3], double yaw, pool_ray_t r[6]) {
    for (unsigned i=0;i<6;i++) {
        unsigned e=i<3 ? 0 : 1;
        const double *l=m->lights[ids[i]-1].world_m, *lever=m->eyes[e].center_body_m;
        double dx=l[0]-p[0], dy=l[1]-p[1], c=cos(yaw), s=sin(yaw);
        double x=c*dx+s*dy-lever[0], y=-s*dx+c*dy-lever[1], z=l[2]-p[2]-lever[2];
        double range=sqrt(x*x+y*y+z*z), sign=e ? -1. : 1.;
        r[i]=(pool_ray_t){e,ids[i],epoch,stamp+i*100,{x/range,sign*z/range,-sign*y/range}};
        assert(r[i].eye_direction[2]>0);
    }
}

static void check_positions(void) {
    pool_map_t m=fixture_map();
    const double heights[]={.35,.50,.55,.60,.65}, headings[]={-.24,0,.32};
    for (size_t i=0;i<sizeof heights/sizeof *heights;i++) {
        for (size_t h=0;h<sizeof headings/sizeof *headings;h++) {
            double yaw=headings[h], p[]={2.17,1.08,heights[i]};
            double q[]={cos(.5*yaw),0,0,sin(.5*yaw)};
            pool_ray_t rays[6]; observations(&m,p,yaw,rays);
            pool_fix_t fix;
            assert(pool_solve_position(&m,q,epoch,stamp,rays,6,&limits,&fix)==POOL_FIX_OK && fix.valid);
            for (int j=0;j<3;j++) assert(fabs(fix.position_m[j]-p[j])<1e-11);
            assert(fix.rcond>limits.min_rcond && fix.max_error_rad<1e-11);
            pool_ray_t pair[]={rays[1],rays[3]};
            assert(pool_solve_position(&m,q,epoch,stamp,pair,2,&limits,&fix)==POOL_FIX_OK);
            for (int j=0;j<3;j++) assert(fabs(fix.position_m[j]-p[j])<1e-11);
        }
    }
}

static void check_rejections(void) {
    pool_map_t m=fixture_map(); double q[]={1,0,0,0}, p[]={2.30,1.15,.55};
    pool_ray_t base[6], r[6]; observations(&m,p,0,base);
    pool_fix_t fix;
#define RESTORE() memcpy(r,base,sizeof r)
#define REJECT(n,reason) do { \
    fix.valid=true; fix.position_m[2]=88.; \
    assert(pool_solve_position(&m,q,epoch,stamp,r,n,&limits,&fix)==(reason)); \
    assert(!fix.valid && fix.position_m[2]==0); \
} while(0)
    RESTORE(); REJECT(1,POOL_FIX_TOO_FEW);
    r[1]=r[0]; REJECT(2,POOL_FIX_DUPLICATE);
    r[1].eye=1; REJECT(2,POOL_FIX_TOO_FEW);
    RESTORE(); r[3].light_id=4; REJECT(6,POOL_FIX_INPUT);
    RESTORE(); r[3].epoch++; REJECT(6,POOL_FIX_TIMING);
    RESTORE(); r[3].center_us+=1001; REJECT(6,POOL_FIX_TIMING);
    RESTORE(); r[0].center_us-=700; REJECT(6,POOL_FIX_TIMING);
    RESTORE(); r[1].eye_direction[0]=NAN; REJECT(6,POOL_FIX_INPUT);
    RESTORE(); m.eyes[1].calibrated=false; REJECT(6,POOL_FIX_INPUT);
    m.eyes[1].calibrated=true;
    RESTORE(); r[0].light_id=3; r[2].light_id=1;
    pool_fix_status_t swapped=pool_solve_position(&m,q,epoch,stamp,r,6,&limits,&fix);
    assert((swapped==POOL_FIX_BEHIND || swapped==POOL_FIX_RESIDUAL) && !fix.valid);
    RESTORE();
    double *d=r[1].eye_direction, x=d[0], z=d[2];
    d[0]=cos(.19)*x+sin(.19)*z; d[2]=-sin(.19)*x+cos(.19)*z;
    REJECT(6,POOL_FIX_RESIDUAL); /* forward ranges, one incompatible bearing */
    RESTORE(); r[1]=r[3];
    for (int i=0;i<2;i++) {
        r[i].eye_direction[0]=.001; r[i].eye_direction[1]=0;
        r[i].eye_direction[2]=sqrt(1.-1e-6);
    }
    REJECT(2,POOL_FIX_GEOMETRY); /* opposite eyes, almost antiparallel */
    r[1].eye=r[0].eye; REJECT(2,POOL_FIX_GEOMETRY); /* parallel */
    RESTORE();
    for (unsigned i=0;i<6;i++) for (int j=0;j<3;j++)
        m.lights[ids[i]-1].world_m[j]=2*m.eyes[r[i].eye].center_body_m[j]-m.lights[ids[i]-1].world_m[j];
    REJECT(6,POOL_FIX_BEHIND); /* exact intersection, but on the reverse rays */
#undef REJECT
#undef RESTORE
}

int main(void) {
    check_positions();
    check_rejections();
    puts("pool_position: 15 six-light and 15 two-light fixes, input/timing/geometry rejection: PASS");
    return 0;
}
