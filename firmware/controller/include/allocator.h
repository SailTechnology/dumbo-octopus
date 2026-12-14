#pragma once
#include "motion_model.h"
#include "parameter_types.h"

typedef struct {
    float up[3],heading[3];
    float target[5]; /* roll/pitch moments, world-up force, yaw moment, heading force */
    float scale_z,scale_f,low[UQ_COUNT],high[UQ_COUNT],angle_low[4],angle_high[4];
    unsigned mode,evaluations;
    float range[5],bound[3],attitude_tolerance;
} unified_allocation_problem_t;

static inline void unified_project(const unified_allocation_problem_t *p,float q[UQ_COUNT])
{
    for(unsigned i=0;i<UQ_COUNT;i++)q[i]=unified_clip(q[i],p->low[i],p->high[i]);
    float ab[2]={q[U_EQ]-q[U_RB],q[U_EQ]+q[U_RB]};
    float aa[2]={q[U_A]-q[U_DA],q[U_A]+q[U_DA]};
    for(unsigned i=0;i<2;i++) {
        ab[i]=unified_clip(ab[i],p->angle_low[2*i],p->angle_high[2*i]);
        aa[i]=unified_clip(aa[i],0,fmaxf(0,fminf(ab[i]-p->angle_low[2*i],p->angle_high[2*i]-ab[i])));
    }
    q[U_EQ]=.5f*(ab[0]+ab[1]);q[U_RB]=.5f*(ab[1]-ab[0]);
    q[U_A]=.5f*(aa[0]+aa[1]);q[U_DA]=.5f*(aa[1]-aa[0]);
    float lo=fmaxf(p->angle_low[1],-p->angle_high[3]);
    float hi=fminf(p->angle_high[1],-p->angle_low[3]);
    q[U_FB]=unified_clip(q[U_FB],lo,hi);
    q[U_B]=unified_clip(q[U_B],0,fmaxf(0,fminf(fminf(q[U_FB]-p->angle_low[1],p->angle_high[1]-q[U_FB]),
        fminf(-q[U_FB]-p->angle_low[3],p->angle_high[3]+q[U_FB]))));
}

static inline void unified_problem(unified_allocation_problem_t *p,const motion_config_t *c)
{
    const float low[UQ_COUNT]={0,-.45f,-.15f,-.30f,-.15f,-90,-90,-60,0,-90,0,-90};
    const float high[UQ_COUNT]={1.5f,.45f,.15f,.30f,.15f,90,90,60,90,90,60,90};
    memcpy(p->low,low,sizeof low);memcpy(p->high,high,sizeof high);
    p->high[U_F]=c->unified_frequency_max_hz;
    p->mode=c->gait_mode;p->scale_z=p->scale_f=1;p->evaluations=0;
    p->attitude_tolerance=(c->unified_mass_kg*9.80665f*.0047925075f+c->unified_attitude_kp)*
        c->unified_attitude_band_deg*.01745329252f;
    for(unsigned i=0;i<4;i++) {
        unsigned ch=c->channel[i];float center=c->center_us[ch]+c->trim_us[ch];
        float span=fminf(c->pwm_half_span_us[i],fminf(center-c->min_us[ch],c->max_us[ch]-center));
        float degrees=i%2?fminf(60,c->flap_total_deg*.5f):90;
        p->angle_low[i]=-degrees*span/c->pwm_half_span_us[i];p->angle_high[i]=-p->angle_low[i];
    }
}

static inline unsigned unified_predict(unified_allocation_problem_t *p,const float q[UQ_COUNT],float w[6],float y[5])
{
    unsigned flags=unified_model(q,p->mode,w);++p->evaluations;
    /* The observable vertical scale applies to the force and its geometric
     * lever moments. Forward gain stays at its prior without velocity sensing. */
    float z0=w[2];w[0]*=p->scale_f;w[1]*=p->scale_f;w[2]*=p->scale_z;
    w[3]+=(p->scale_z-1)*(-.00001926849f-.074f*q[U_DW])*z0;
    w[4]+=(p->scale_z-1)*.0046673123f*z0;
    y[0]=w[3];y[1]=w[4];y[2]=0;y[3]=w[5];y[4]=0;
    for(unsigned j=0;j<3;j++){y[2]+=p->up[j]*w[j];y[4]+=p->heading[j]*w[j];}
    return flags;
}

static inline float unified_attitude_error(const unified_allocation_problem_t *p,const float y[5])
{
    float r=fmaxf(0,fabsf(y[0]-p->target[0])-p->attitude_tolerance)/p->range[0];
    float s=fmaxf(0,fabsf(y[1]-p->target[1])-p->attitude_tolerance)/p->range[1];
    return r*r+s*s;
}
static inline float unified_allocation_cost(const unified_allocation_problem_t *p,const float y[5],unsigned stage)
{
    float attitude=unified_attitude_error(p,y),z=fabsf(y[2]-p->target[2]),yaw=fabsf(y[3]-p->target[3]);
    if(stage && attitude>p->bound[0]+1e-7f)return INFINITY;
    if(stage>1 && z>p->bound[1]+1e-7f)return INFINITY;
    if(stage>2 && yaw>p->bound[2]+1e-7f)return INFINITY;
    if(stage==0)return attitude;
    unsigned row=stage==1?2:stage==2?3:4;
    float e=(y[row]-p->target[row])/p->range[row];return e*e;
}

static inline void unified_seed(unsigned n,float max_f,float q[UQ_COUNT])
{
    const float base[UQ_COUNT]={.87f,0,0,0,0,0,0,0,45,-30,40,0};memcpy(q,base,sizeof base);
    if(!n)return;
    --n;
    q[U_F]=(n%3+1)*max_f/3;n/=3;
    q[U_W]=((int)(n%3)-1)*.45f;n/=3;
    q[U_A]=n%2?60:45;q[U_B]=n%2?60:40;
    q[U_AP]=q[U_W]==0?-30:(q[U_W]>0?90:-90);
    q[U_AR]=q[U_BR]=q[U_W]>0?.15f:q[U_W]<0?-.15f:0;
    q[U_RB]=q[U_W]>0?15:q[U_W]<0?-15:0;
}

/* Fixed starts and a bounded number of evaluations. Earlier objective bounds
 * come from each completed level, never from the error at an initial guess.
 * This is deterministic numerical allocation, not a proof of global optimality. */
static inline unsigned unified_allocate(unified_allocation_problem_t *p,float q[UQ_COUNT],float achieved[6],float residual[5])
{
    float y[5],w[6],best[UQ_COUNT],miny[5],maxy[5];
    unified_seed(0,p->high[U_F],q);unified_project(p,q);unified_predict(p,q,w,y);
    for(unsigned i=0;i<5;i++){miny[i]=y[i];maxy[i]=y[i];}
    /* All parameter columns are differentiated. The same probes establish
     * unitless channel ranges and feed deterministic Newton candidates. */
    float jac[5][UQ_COUNT];
    for(unsigned col=0;col<UQ_COUNT;col++) {
        float a[UQ_COUNT],b[UQ_COUNT],ya[5],yb[5];memcpy(a,q,sizeof a);memcpy(b,q,sizeof b);
        a[col]=p->low[col];b[col]=p->high[col];unified_project(p,a);unified_project(p,b);
        unified_predict(p,a,w,ya);unified_predict(p,b,w,yb);
        for(unsigned row=0;row<5;row++) {
            miny[row]=fminf(miny[row],fminf(ya[row],yb[row]));maxy[row]=fmaxf(maxy[row],fmaxf(ya[row],yb[row]));
            jac[row][col]=(yb[row]-ya[row])/fmaxf(1e-6f,p->high[col]-p->low[col]);
        }
    }
    for(unsigned i=0;i<5;i++)p->range[i]=fmaxf(maxy[i]-miny[i],i==2||i==4?.005f:.0002f);
    for(unsigned stage=0;stage<4;stage++) {
        unified_predict(p,q,w,y);float cost=unified_allocation_cost(p,y,stage);
        memcpy(best,q,sizeof best);
        for(unsigned n=0;n<19;n++) {
            float candidate[UQ_COUNT];unified_seed(n,p->high[U_F],candidate);unified_project(p,candidate);
            unified_predict(p,candidate,w,y);float value=unified_allocation_cost(p,y,stage);
            if(value<cost){cost=value;memcpy(best,candidate,sizeof best);}
        }
        /* Newton directions use the full parameter Jacobian as well as
         * coordinate probes, which makes coupled force changes reachable. */
        for(unsigned pass=0;pass<5;pass++) {
            unified_predict(p,best,w,y);
            for(unsigned row=0;row<5;row++) {
                if((stage==0 && row>1)||(stage && row!=(stage==1?2:stage==2?3:4)))continue;
                float denom=1e-12f;
                for(unsigned col=0;col<UQ_COUNT;col++) {
                    float width=p->high[col]-p->low[col];denom+=jac[row][col]*jac[row][col]*width*width;
                }
                for(unsigned line=0;line<3;line++) {
                    float candidate[UQ_COUNT],factor=(p->target[row]-y[row])/(denom*(1u<<line));
                    for(unsigned col=0;col<UQ_COUNT;col++) {
                        float width=p->high[col]-p->low[col];candidate[col]=best[col]+factor*jac[row][col]*width*width;
                    }
                    unified_project(p,candidate);float yc[5];unified_predict(p,candidate,w,yc);
                    float value=unified_allocation_cost(p,yc,stage);
                    if(value<cost){cost=value;memcpy(best,candidate,sizeof best);}
                }
            }
            for(unsigned col=0;col<UQ_COUNT;col++)for(int sign=-1;sign<=1;sign+=2) {
                float candidate[UQ_COUNT];memcpy(candidate,best,sizeof candidate);
                candidate[col]+=sign*(p->high[col]-p->low[col])*(.25f/(1u<<pass));
                unified_project(p,candidate);unified_predict(p,candidate,w,y);
                float value=unified_allocation_cost(p,y,stage);
                if(value<cost){cost=value;memcpy(best,candidate,sizeof best);}
            }
        }
        memcpy(q,best,sizeof best);unified_predict(p,q,w,y);
        if(stage==0)p->bound[0]=unified_attitude_error(p,y)+.03f*.03f;
        if(stage==1)p->bound[1]=fabsf(y[2]-p->target[2])+.002f;
        if(stage==2)p->bound[2]=fabsf(y[3]-p->target[3])+.03f*p->range[3];
    }
    unsigned flags=unified_predict(p,q,achieved,y);
    for(unsigned i=0;i<5;i++)residual[i]=p->target[i]-y[i];
    if(unified_attitude_error(p,y)>.05f*.05f)flags|=U_ATTITUDE_RESIDUAL;
    if(fabsf(residual[2])>.002f)flags|=U_DEPTH_RESIDUAL;
    if(fabsf(residual[3])>.03f*p->range[3])flags|=U_YAW_RESIDUAL;
    if(fabsf(residual[4])>.03f*p->range[4])flags|=U_FORWARD_RESIDUAL;
    return flags;
}
