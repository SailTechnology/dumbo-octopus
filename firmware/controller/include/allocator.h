#pragma once
#include "motion_model.h"
#include "parameter_types.h"

typedef struct {
    float up[3],heading[3];
    float target[5]; /* roll/pitch moments, world-up force, yaw moment, heading force */
    float scale_z,scale_f,low[UQ_COUNT],high[UQ_COUNT],angle_low[4],angle_high[4];
    unsigned mode,evaluations;
    bool bench_frame,rate_yaw;
    float range[5],attitude_tolerance,start[UQ_COUNT];
} unified_allocation_problem_t;

enum { U_IDENTIFICATION_OFF, U_IDENTIFICATION_FIXED, U_IDENTIFICATION_DEPTH };

static inline void unified_project(const unified_allocation_problem_t *p,float q[UQ_COUNT])
{
    for(unsigned i=0;i<UQ_COUNT;i++)q[i]=unified_clip(q[i],p->low[i],p->high[i]);
    /* W +/- DW share one per-side budget. Preserve differential authority
     * within the current local box before reducing the common component. */
    float nearest_w=unified_clip(0,p->low[U_W],p->high[U_W]);
    float dw_limit=fmaxf(0,UNIFIED_SIDE_WARP_LIMIT-fabsf(nearest_w));
    q[U_DW]=unified_clip(q[U_DW],fmaxf(p->low[U_DW],-dw_limit),fminf(p->high[U_DW],dw_limit));
    float w_limit=fmaxf(0,UNIFIED_SIDE_WARP_LIMIT-fabsf(q[U_DW]));
    q[U_W]=unified_clip(q[U_W],fmaxf(p->low[U_W],-w_limit),fminf(p->high[U_W],w_limit));
    if(p->low[U_EQ]==0 && p->high[U_EQ]==0) {
        float rb_low=fmaxf(p->angle_low[2],-p->angle_high[0]);
        float rb_high=fminf(p->angle_high[2],-p->angle_low[0]);
        q[U_RB]=unified_clip(q[U_RB],rb_low,rb_high);
    }
    float ab[2]={q[U_EQ]-q[U_RB],q[U_EQ]+q[U_RB]};
    float aa[2]={q[U_A]-q[U_DA],q[U_A]+q[U_DA]};
    for(unsigned i=0;i<2;i++) {
        ab[i]=unified_clip(ab[i],p->angle_low[2*i],p->angle_high[2*i]);
        aa[i]=unified_clip(aa[i],0,fmaxf(0,fminf(ab[i]-p->angle_low[2*i],p->angle_high[2*i]-ab[i])));
    }
    if(p->low[U_DA]==0 && p->high[U_DA]==0)aa[0]=aa[1]=fminf(aa[0],aa[1]);
    q[U_EQ]=.5f*(ab[0]+ab[1]);q[U_RB]=.5f*(ab[1]-ab[0]);
    q[U_A]=.5f*(aa[0]+aa[1]);q[U_DA]=.5f*(aa[1]-aa[0]);
    float lo=fmaxf(p->angle_low[1],-p->angle_high[3]);
    float hi=fminf(p->angle_high[1],-p->angle_low[3]);
    q[U_FB]=unified_clip(q[U_FB],lo,hi);
    q[U_B]=unified_clip(q[U_B],0,fmaxf(0,fminf(fminf(q[U_FB]-p->angle_low[1],p->angle_high[1]-q[U_FB]),
        fminf(-q[U_FB]-p->angle_low[3],p->angle_high[3]+q[U_FB]))));
}

static inline void unified_seed(float max_f,float q[UQ_COUNT])
{
    const float base[UQ_COUNT]={.87f,0,0,0,0,0,0,0,45,-30,40,0};
    memcpy(q,base,sizeof base);
    q[U_F]=fminf(max_f,q[U_F]);
}

static inline void unified_problem(unified_allocation_problem_t *p,const motion_config_t *c)
{
    const float low[UQ_COUNT]={0,-.45f,-.15f,-.30f,-.15f,-90,-90,-60,0,-90,0,-90};
    const float high[UQ_COUNT]={1.5f,.45f,.15f,.30f,.15f,90,90,60,90,90,60,90};
    memcpy(p->low,low,sizeof low);memcpy(p->high,high,sizeof high);
    p->high[U_F]=c->unified_frequency_max_hz;
    if(c->depth_hold) {
        /* R66 only measures B=40 and equal A amplitudes. Narrower hardware
         * spans still win in unified_project and remain marked extrapolated. */
        p->high[U_F]=fminf(1.5f,p->high[U_F]);
        p->low[U_F]=fminf(.75f,p->high[U_F]);
        p->high[U_EQ]=12;p->low[U_EQ]=-12;
        p->high[U_RB]=15;p->low[U_RB]=-15;
        p->high[U_FB]=8;p->low[U_FB]=-8;
        p->high[U_A]=60;p->low[U_A]=30;
        /* Hold inside the measured R66 family when hovering. Only the forward
         * experiment widens B to meet its larger thrust request; it stays an
         * explicitly flagged model extension. */
        /* The corrected branch uses the measured B=40 family, not the old
         * direction-dependent B extension for high forward demands. */
        float b_extension=c->unified_bench_frame?0:10*unified_clip((fabsf(c->forward_force_n)-.03f)/.09f,0,1);
        p->low[U_B]=40-(c->forward_force_n<0?b_extension:0);
        p->high[U_B]=40+(c->forward_force_n>0?b_extension:0);
        p->high[U_DA]=p->low[U_DA]=0;
        /* Blend from the hover envelope to the forward envelope without
         * changing the yaw law when thrust or heading-rate commands cross zero. */
        float forward=unified_clip(fabsf(c->forward_force_n)/.12f,0,1);
        float dw=.10f+.20f*forward,rb=5+10*forward,fb=3+5*forward;
        p->low[U_DW]=-dw;p->high[U_DW]=dw;
        p->low[U_EQ]=-UNIFIED_YAW_ROLL_LIMIT_DEG;p->high[U_EQ]=UNIFIED_YAW_ROLL_LIMIT_DEG;
        p->low[U_RB]=-rb;p->high[U_RB]=rb;
        p->low[U_FB]=-fb;p->high[U_FB]=fb;
        p->low[U_AP]=-45-45*forward;p->high[U_AP]=-15+105*forward;
    }
    /* The optional stopped-state comparison cannot claim the unmeasured EQ
     * yaw moment. DW and the remaining moment model are still proxy values. */
    if(c->unified_yaw_disable_eq)p->low[U_EQ]=p->high[U_EQ]=0;
    if(c->unified_yaw_disable_dw)p->low[U_DW]=p->high[U_DW]=0;
    p->bench_frame=c->unified_bench_frame;
    p->rate_yaw=c->unified_yaw_response_dps!=0;
    p->mode=c->gait_mode;p->scale_z=p->scale_f=1;p->evaluations=0;
    /* Attitude is a soft, last-priority objective: its angle band is applied
     * in the target calculation, not as a large moment-error deadband here. */
    p->attitude_tolerance=.0002f;
    for(unsigned i=0;i<4;i++) {
        unsigned ch=c->channel[i];float center=c->center_us[ch]+c->trim_us[ch];
        float span=fminf(c->pwm_half_span_us[i],fminf(center-c->min_us[ch],c->max_us[ch]-center));
        float degrees=i%2?fminf(60,c->flap_total_deg*.5f):90;
        p->angle_low[i]=-degrees*span/c->pwm_half_span_us[i];p->angle_high[i]=-p->angle_low[i];
    }
    unified_seed(p->high[U_F],p->start);
    unified_project(p,p->start);
}

/* Pin the measured gait family for controlled comparisons. Reject an
 * unreachable request instead of silently changing the experimental input. */
static inline bool unified_identification_problem(unified_allocation_problem_t *p,
                                                   const motion_config_t *c)
{
    if(c->unified_identification_mode!=U_IDENTIFICATION_FIXED &&
       c->unified_identification_mode!=U_IDENTIFICATION_DEPTH)return false;
    bool depth=c->unified_identification_mode==U_IDENTIFICATION_DEPTH;
    if(!c->stabilize || c->controller_id!=3 || c->depth_hold!=depth ||
       c->forward_force_n!=0 || c->yaw_rate_dps!=0 || c->unified_adaptation)return false;
    const float low[UQ_COUNT]={.75f,-.45f,-.15f,-.30f,-.15f,-12,-15,-8,30,-90,40,0};
    const float high[UQ_COUNT]={1.5f,.45f,.15f,.30f,.15f,12,15,8,60,90,40,0};
    const float *q=c->unified_identification_gait;
    for(unsigned i=0;i<UQ_COUNT;i++)
        if(!isfinite(q[i]) || q[i]<low[i] || q[i]>high[i])return false;
    if(!isfinite(c->unified_frequency_max_hz) || q[U_F]>c->unified_frequency_max_hz ||
       (c->unified_yaw_disable_eq && q[U_EQ]!=0) ||
       (c->unified_yaw_disable_dw && q[U_DW]!=0) ||
       fabsf(q[U_W])+fabsf(q[U_DW])>UNIFIED_SIDE_WARP_LIMIT+1e-7f)return false;
    unified_problem(p,c);
    memcpy(p->low,q,sizeof p->low);memcpy(p->high,q,sizeof p->high);
    memcpy(p->start,q,sizeof p->start);
    if(depth) {
        p->low[U_F]=.75f;
        p->high[U_F]=fminf(1.5f,c->unified_frequency_max_hz);
    }
    float projected[UQ_COUNT];memcpy(projected,q,sizeof projected);
    unified_project(p,projected);
    for(unsigned i=0;i<UQ_COUNT;i++)if(fabsf(projected[i]-q[i])>1e-4f)return false;
    memset(p->target,0,sizeof p->target);memset(p->range,0,sizeof p->range);
    p->range[2]=depth?.14f*p->high[U_F]*p->high[U_F]:0;
    return true;
}

/* Constrain the solver itself so its residuals refer to reachable steps.
 * The generator interpolates each step over the next allocation interval. */
static inline void unified_local_bounds(unified_allocation_problem_t *p,const float q[UQ_COUNT])
{
    const float step[UQ_COUNT]={.10f,.045f,.02f,.045f,.02f,1.2f,1.5f,.8f,3,4.5f,2,2};
    memcpy(p->start,q,sizeof p->start);
    unified_project(p,p->start);
    for(unsigned i=0;i<UQ_COUNT;i++) {
        float center=unified_clip(p->start[i],p->low[i],p->high[i]);
        p->low[i]=fmaxf(p->low[i],center-step[i]);
        p->high[i]=fminf(p->high[i],center+step[i]);
    }
}

static inline unsigned unified_predict(unified_allocation_problem_t *p,const float q[UQ_COUNT],float w[6],float y[5])
{
    unsigned flags=unified_model_in_frame(q,p->mode,p->bench_frame,w);++p->evaluations;
    /* The observable vertical scale applies to the force and its geometric
     * lever moments. Forward gain stays at its prior without velocity sensing. */
    float z0=w[2];w[0]*=p->scale_f;w[1]*=p->scale_f;w[2]*=p->scale_z;
    w[3]+=(p->scale_z-1)*(-.00001926849f-.074f*q[U_DW])*z0;
    w[4]+=(p->scale_z-1)*.0046673123f*z0;
    w[5]+=(p->scale_z-1)*unified_roll_yaw_arm(q[U_EQ])*z0;
    /* With a measured signed channel the rate loop owns yaw directly.
     * Keep the unvalidated Mz prior for diagnostics, never optimize it too. */
    y[0]=w[3];y[1]=w[4];y[2]=0;y[3]=p->rate_yaw?0:w[5];y[4]=0;
    for(unsigned j=0;j<3;j++){y[2]+=p->up[j]*w[j];y[4]+=p->heading[j]*w[j];}
    return flags;
}

static inline float unified_attitude_error(const unified_allocation_problem_t *p,const float y[5])
{
    float r=fmaxf(0,fabsf(y[0]-p->target[0])-p->attitude_tolerance)/p->range[0];
    float s=fmaxf(0,fabsf(y[1]-p->target[1])-p->attitude_tolerance)/p->range[1];
    return .5f*(r*r+s*s);
}
/* The hull is underactuated in roll/pitch. Keep depth, heading and forward
 * force dominant; attitude damping is a small soft term, never a hard bound. */
#define UNIFIED_WEIGHT_Z 20.0f
#define UNIFIED_WEIGHT_YAW 12.0f
#define UNIFIED_WEIGHT_FORWARD 4.0f
#define UNIFIED_WEIGHT_ATTITUDE .25f
static inline float unified_allocation_cost(const unified_allocation_problem_t *p,const float y[5])
{
    float ez=(y[2]-p->target[2])/p->range[2];
    float ey=(y[3]-p->target[3])/p->range[3];
    float ef=(y[4]-p->target[4])/p->range[4];
    return UNIFIED_WEIGHT_Z*ez*ez+UNIFIED_WEIGHT_YAW*ey*ey+
        UNIFIED_WEIGHT_FORWARD*ef*ef+UNIFIED_WEIGHT_ATTITUDE*unified_attitude_error(p,y);
}

static inline unsigned unified_result(unified_allocation_problem_t *p,const float q[UQ_COUNT],
                                      float achieved[6],float residual[5])
{
    float y[5];
    unsigned flags=unified_predict(p,q,achieved,y);
    for(unsigned i=0;i<5;i++)residual[i]=p->target[i]-y[i];
    if(unified_attitude_error(p,y)>.25f)flags|=U_ATTITUDE_RESIDUAL;
    if(fabsf(residual[2])>.003f)flags|=U_DEPTH_RESIDUAL;
    if(fabsf(residual[3])>fmaxf(.0003f,.10f*p->range[3]))flags|=U_YAW_RESIDUAL;
    if(fabsf(residual[4])>fmaxf(.010f,.10f*p->range[4]))flags|=U_FORWARD_RESIDUAL;
    return flags;
}

static inline bool unified_solve5m(float a[5][5],const float b[5],float x[5])
{
    float m[5][6];
    for(unsigned i=0;i<5;i++)for(unsigned j=0;j<6;j++)m[i][j]=j<5?a[i][j]:b[i];
    for(unsigned i=0;i<5;i++) {
        unsigned piv=i;
        for(unsigned j=i+1;j<5;j++)if(fabsf(m[j][i])>fabsf(m[piv][i]))piv=j;
        if(fabsf(m[piv][i])<1e-12f)return false;
        for(unsigned k=0;k<6;k++){float t=m[i][k];m[i][k]=m[piv][k];m[piv][k]=t;}
        float d=m[i][i];for(unsigned k=0;k<6;k++)m[i][k]/=d;
        for(unsigned j=0;j<5;j++)if(j!=i){float r=m[j][i];for(unsigned k=0;k<6;k++)m[j][k]-=r*m[i][k];}
    }
    for(unsigned i=0;i<5;i++){x[i]=m[i][5];if(!isfinite(x[i]))return false;}
    return true;
}

/* Damped Gauss-Newton warm start inside a small gait box. The Jacobian is
 * sampled once; four bounded line-search passes keep the cost predictable
 * and make the allocation deterministic without a global-optimality claim. */
static inline unsigned unified_allocate(unified_allocation_problem_t *p,float q[UQ_COUNT],float achieved[6],float residual[5])
{
    float y[5],w[6],miny[5],maxy[5];
    memcpy(q,p->start,sizeof p->start);unified_predict(p,q,w,y);
    for(unsigned i=0;i<5;i++){miny[i]=y[i];maxy[i]=y[i];}
    /* All parameter columns are differentiated. The same probes establish
     * unitless channel ranges and feed deterministic Newton candidates. */
    float jac[5][UQ_COUNT];memset(jac,0,sizeof jac);
    for(unsigned col=0;col<UQ_COUNT;col++) {
        if(p->high[col]==p->low[col])continue;
        float a[UQ_COUNT],b[UQ_COUNT],ya[5],yb[5];memcpy(a,q,sizeof a);memcpy(b,q,sizeof b);
        a[col]=p->low[col];b[col]=p->high[col];unified_project(p,a);unified_project(p,b);
        unified_predict(p,a,w,ya);unified_predict(p,b,w,yb);
        for(unsigned row=0;row<5;row++) {
            miny[row]=fminf(miny[row],fminf(ya[row],yb[row]));maxy[row]=fmaxf(maxy[row],fmaxf(ya[row],yb[row]));
            jac[row][col]=(yb[row]-ya[row])/fmaxf(1e-6f,p->high[col]-p->low[col]);
        }
    }
    for(unsigned i=0;i<5;i++)p->range[i]=fmaxf(maxy[i]-miny[i],i==2||i==4?.005f:.0002f);
    const float weight[5]={UNIFIED_WEIGHT_ATTITUDE,UNIFIED_WEIGHT_ATTITUDE,
        UNIFIED_WEIGHT_Z,UNIFIED_WEIGHT_YAW,UNIFIED_WEIGHT_FORWARD};
    float jn[5][UQ_COUNT];
    for(unsigned row=0;row<5;row++)for(unsigned col=0;col<UQ_COUNT;col++)
        jn[row][col]=jac[row][col]*(p->high[col]-p->low[col])/p->range[row];
    unified_predict(p,q,w,y);float cost=unified_allocation_cost(p,y);
    for(unsigned pass=0;pass<4;pass++) {
        float sw[5],rw[5],a[5][5],b[5]={0};memset(a,0,sizeof a);
        for(unsigned row=0;row<5;row++) {
            sw[row]=sqrtf(weight[row]);
            rw[row]=sw[row]*(y[row]-p->target[row])/p->range[row];
        }
        for(unsigned i=0;i<5;i++)for(unsigned j=0;j<5;j++)for(unsigned col=0;col<UQ_COUNT;col++)
            a[i][j]+=sw[i]*jn[i][col]*sw[j]*jn[j][col];
        for(unsigned i=0;i<5;i++){a[i][i]+=1e-3f;b[i]=-rw[i];}
        float z[5];if(!unified_solve5m(a,b,z))break;
        float du[UQ_COUNT];
        for(unsigned col=0;col<UQ_COUNT;col++) {
            du[col]=0;
            for(unsigned row=0;row<5;row++)du[col]+=sw[row]*jn[row][col]*z[row];
            if(fabsf(du[col])>1)du[col]=copysignf(1,du[col]);
        }
        bool improved=false;
        for(unsigned line=0;line<4;line++) {
            float candidate[UQ_COUNT],scale=1.0f/(1u<<line);
            for(unsigned col=0;col<UQ_COUNT;col++)
                candidate[col]=q[col]+scale*du[col]*(p->high[col]-p->low[col]);
            unified_project(p,candidate);float yc[5];unified_predict(p,candidate,w,yc);
            float value=unified_allocation_cost(p,yc);
            if(value<cost){cost=value;memcpy(q,candidate,sizeof(float)*UQ_COUNT);memcpy(y,yc,sizeof(float)*5);improved=true;}
        }
        if(!improved)break;
    }
    for(unsigned col=0;col<UQ_COUNT;col++)for(int sign=-1;sign<=1;sign+=2) {
        if(p->high[col]==p->low[col])continue;
        float candidate[UQ_COUNT];memcpy(candidate,q,sizeof(float)*UQ_COUNT);
        candidate[col]=sign<0?p->low[col]:p->high[col];
        if(candidate[col]==q[col])continue;
        unified_project(p,candidate);float yc[5];unified_predict(p,candidate,w,yc);
        float value=unified_allocation_cost(p,yc);
        if(value<cost){cost=value;memcpy(q,candidate,sizeof(float)*UQ_COUNT);memcpy(y,yc,sizeof(float)*5);}
    }
    return unified_result(p,q,achieved,residual);
}
