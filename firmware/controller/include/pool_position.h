#ifndef OCTOPUS_POOL_POSITION_H
#define OCTOPUS_POOL_POSITION_H
/* Metric IMU-origin fix from calibrated, quality-gated bearings. No I/O.
 * All directions must describe the same pose (or a stationary fixture).
 * A time-span limit cannot compensate motion within a demodulation window. */
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { POOL_EYES = 2, POOL_MAP_IDS = 8, POOL_MAX_RAYS = POOL_EYES * POOL_MAP_IDS };
typedef struct { bool known; double world_m[3]; } pool_light_t;
typedef struct {
    bool calibrated;
    double center_body_m[3], q_body_eye[4]; /* wxyz, eye to body */
} pool_eye_t;
typedef struct {
    pool_light_t lights[POOL_MAP_IDS]; /* index = physical ID - 1, not decoder slot - 1 */
    pool_eye_t eyes[POOL_EYES];
} pool_map_t;
typedef struct {
    unsigned eye, light_id;
    uint32_t epoch;
    uint64_t center_us;
    double eye_direction[3]; /* calibrated unit ray, +z faces the light */
} pool_ray_t;
typedef struct {
    uint64_t max_span_us; /* incl. timestamp of pool-frame attitude */
    double min_rcond, max_error_rad;
} pool_fix_limits_t;
typedef struct {
    bool valid;
    double position_m[3], rcond, max_error_rad;
} pool_fix_t;
typedef enum { POOL_FIX_OK, POOL_FIX_INPUT, POOL_FIX_TOO_FEW, POOL_FIX_TIMING,
               POOL_FIX_DUPLICATE, POOL_FIX_GEOMETRY, POOL_FIX_BEHIND, POOL_FIX_RESIDUAL } pool_fix_status_t;

static inline double pool_dot3(const double a[3], const double b[3]) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}
static inline bool pool_unit_quat(const double q[4]) {
    return q && fabs(pool_dot3(q,q) + q[3]*q[3] - 1.) < 1e-5;
}
static inline void pool_rotate3(const double q[4], const double v[3], double out[3]) {
    double x=q[1], y=q[2], z=q[3];
    double tx=2*(y*v[2]-z*v[1]), ty=2*(z*v[0]-x*v[2]), tz=2*(x*v[1]-y*v[0]);
    out[0]=v[0]+q[0]*tx+y*tz-z*ty;
    out[1]=v[1]+q[0]*ty+z*tx-x*tz;
    out[2]=v[2]+q[0]*tz+x*ty-y*tx;
}
static inline double pool_norm1_symmetric(double m[3][3]) {
    double n=0;
    for (int i=0;i<3;i++) n=fmax(n,fabs(m[i][0])+fabs(m[i][1])+fabs(m[i][2]));
    return n;
}

static inline pool_fix_status_t pool_solve_position(const pool_map_t *map,
        const double q_world_body[4], uint32_t epoch, uint64_t attitude_us,
        const pool_ray_t *rays, size_t n, const pool_fix_limits_t *lim, pool_fix_t *out) {
    if (!out) return POOL_FIX_INPUT;
    *out=(pool_fix_t){0};
    if (!map || !rays || !lim || !pool_unit_quat(q_world_body) || n>POOL_MAX_RAYS ||
        !(lim->min_rcond>0 && lim->min_rcond<=1 && lim->max_error_rad>0 &&
          lim->max_error_rad<1.5707963267948966)) return POOL_FIX_INPUT;
    if (n<2) return POOL_FIX_TOO_FEW;
    bool seen[POOL_EYES][POOL_MAP_IDS]={{false}};
    unsigned ids=0;
    uint64_t lo=attitude_us, hi=attitude_us;
    double directions[POOL_MAX_RAYS][3], origins[POOL_MAX_RAYS][3];
    double a[3][3]={{0}}, b[3]={0};
    for (size_t k=0;k<n;k++) {
        const pool_ray_t *r=&rays[k];
        if (r->eye>=POOL_EYES || r->light_id<1 || r->light_id>POOL_MAP_IDS ||
            !(r->eye_direction[2]>0) || !(fabs(pool_dot3(r->eye_direction,r->eye_direction)-1)<1e-5))
            return POOL_FIX_INPUT;
        unsigned j=r->light_id-1;
        const pool_eye_t *eye=&map->eyes[r->eye];
        const pool_light_t *light=&map->lights[j];
        if (!light->known || !eye->calibrated || !pool_unit_quat(eye->q_body_eye)) return POOL_FIX_INPUT;
        if (seen[r->eye][j]) return POOL_FIX_DUPLICATE;
        seen[r->eye][j]=true;
        ids |= 1u<<j;
        if (r->center_us<lo) lo=r->center_us;
        if (r->center_us>hi) hi=r->center_us;
        if (r->epoch!=epoch || hi-lo>lim->max_span_us) return POOL_FIX_TIMING;
        double db[3], lever[3], *d=directions[k], *origin=origins[k];
        pool_rotate3(eye->q_body_eye,r->eye_direction,db);
        pool_rotate3(q_world_body,db,d);
        pool_rotate3(q_world_body,eye->center_body_m,lever);
        double norm=sqrt(pool_dot3(d,d));
        for (int i=0;i<3;i++) {
            d[i]/=norm;
            origin[i]=light->world_m[i]-lever[i];
            if (!isfinite(origin[i])) return POOL_FIX_INPUT;
        }
        /* Eliminate the unknown range: P = I - d*d^T,  P*p = P*(L-R*r). */
        for (int i=0;i<3;i++) for (int h=0;h<3;h++) {
            double p=(i==h ? 1. : 0.)-d[i]*d[h];
            a[i][h]+=p;
            b[i]+=p*origin[h];
        }
    }
    if (!(ids & (ids-1u))) return POOL_FIX_TOO_FEW;
    /* For a symmetric 3x3 system its adjugate gives both the solution and
     * a reciprocal condition number without a heap or matrix dependency. */
    double x=a[0][0], y=a[1][1], z=a[2][2], u=a[0][1], v=a[0][2], w=a[1][2];
    double adj[3][3]={{y*z-w*w,v*w-u*z,u*w-v*y},
                      {v*w-u*z,x*z-v*v,u*v-x*w},
                      {u*w-v*y,u*v-x*w,x*y-u*u}};
    double det=pool_dot3(a[0],adj[0]), scale=pool_norm1_symmetric(a)*pool_norm1_symmetric(adj);
    if (!(scale>0 && det>0 && det/scale>=lim->min_rcond)) return POOL_FIX_GEOMETRY;
    pool_fix_t fix={0};
    fix.rcond=det/scale;
    for (int i=0;i<3;i++) {
        fix.position_m[i]=pool_dot3(adj[i],b)/det;
        if (!isfinite(fix.position_m[i])) return POOL_FIX_INPUT;
    }
    for (size_t k=0;k<n;k++) {
        double delta[3], perp[3], *d=directions[k];
        for (int i=0;i<3;i++) delta[i]=origins[k][i]-fix.position_m[i];
        double range=pool_dot3(d,delta);
        if (!(range>0)) return POOL_FIX_BEHIND;
        for (int i=0;i<3;i++) perp[i]=delta[i]-range*d[i];
        double angle=atan2(sqrt(pool_dot3(perp,perp)),range);
        if (!(angle<=lim->max_error_rad)) return POOL_FIX_RESIDUAL;
        fix.max_error_rad=fmax(fix.max_error_rad,angle);
    }
    fix.valid=true;
    *out=fix;
    return POOL_FIX_OK;
}
#endif
