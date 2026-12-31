#pragma once
#include "water_task.h"
#include "r66_pilot9_model.h"
#include "r66_c5.h"
#include "r66_c4.h"

/* Keep the 1.9.6 field contract: grasp uses C4 at both endpoints,
 * full strokes use W480 only at OPEN. No inferred mechanical feedback. */
typedef enum { R66_LEGACY, R66_W480, R66_C4 } r66_policy_t;

static inline bool r66_tracks_wrist(const water_task_t *t)
{ return t->grasp_c4 || (t->c5 && t->wrist_assist); }

static inline r66_policy_t r66_policy(const water_task_t *t,bool folded)
{
    if(t->grasp_c4 || (t->c5 && t->wrist_assist && folded))return R66_C4;
    return t->c5?R66_W480:R66_LEGACY;
}

static inline const char *r66_policy_id(r66_policy_t model)
{ return model==R66_C4?WATER_C4_ID:model==R66_W480?WATER_C5_ID:"sq35-nine-v1"; }

static inline const char *r66_policy_sha(r66_policy_t model)
{ return model==R66_C4?C4_SHA:model==R66_W480?C5_SHA:PILOT9_SHA; }

static inline bool r66_allocate(const water_task_t *t,bool folded,float wrist,
        float x,float z,float m,pilot9_gait_t *goal)
{
    switch(r66_policy(t,folded)){
    case R66_C4:{
        c4_goal_t v;
        unsigned beta=t->grasp_c4?t->grasp_beta_pct:t->c5_beta_pct;
        if(!c4_allocate(x,z,m,folded?1:0,.01f*beta,&v))return false;
        *goal=v.q;
        return true;
    }
    case R66_W480:return wrist==1 && c5_inverse(x,z,m,.01f*t->c5_beta_pct,goal);
    default:return pilot9_inverse(x,z,m,wrist,goal);
    }
}

static inline bool r66_proxy(r66_policy_t model,bool folded,float wrist,
        const pilot9_gait_t *g,float force[3])
{
    switch(model){
    case R66_C4:return c4_forward(g,folded,force);
    case R66_W480:return c5_forward(g,force);
    default:return pilot9_forward(g,wrist,force);
    }
}
