#pragma once
#include <stdbool.h>
#include <stddef.h>

enum { WATER_FOLDED=1, WATER_OPEN=2 };
#define WATER_W4_EXTRA_MAX_UM 680u

/* The physical configuration, its clearance and the available dataset
 * are different things. Bind them here, never by casting a wrist to an index. */
typedef enum { R66_PRIOR_OPEN8=8, R66_PRIOR_BARE=9 } r66_prior_t;
typedef struct {
    unsigned wrist,extra_um;
    float original_a_deg,online_a_deg;
    r66_prior_t prior;
} r66_plant_t;

/* The last confirmed endpoint supplies only a provisional force prior during
 * motion. The independently qualified swept envelope may be narrower. */
typedef struct {
    unsigned endpoint;
    float limit_deg;
    bool transient;
} r66_plant_view_t;

static inline const r66_plant_t *r66_plant(unsigned wrist)
{
    static const r66_plant_t folded={WATER_FOLDED,0,47.5f,47.5f,R66_PRIOR_BARE};
    static const r66_plant_t open={WATER_OPEN,WATER_W4_EXTRA_MAX_UM,37.5f,46.f,R66_PRIOR_OPEN8};
    return wrist==WATER_OPEN?&open:wrist==WATER_FOLDED?&folded:NULL;
}

static inline bool water_clearance_valid(unsigned wrist,unsigned extra_um)
{
    const r66_plant_t *p=r66_plant(wrist);
    return p && (p->extra_um?extra_um>0 && extra_um<=p->extra_um:extra_um==0);
}

static inline float water_a_limit(unsigned wrist,bool online)
{
    const r66_plant_t *p=r66_plant(wrist);
    return p?(online?p->online_a_deg:p->original_a_deg):0;
}
