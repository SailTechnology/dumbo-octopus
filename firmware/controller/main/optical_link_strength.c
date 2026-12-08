#include "optical_link_strength.h"
#include <math.h>
#include <string.h>

void ol_strength_init(ol_strength_t *s){memset(s,0,sizeof(*s));}
void ol_strength_window(ol_strength_t *s) {
    s->samples=s->differences=0;s->sum=s->square=0;s->clipped=false;s->first_us=0;
}
void ol_strength_feed(ol_strength_t *s,uint64_t us,int32_t raw,bool clipped) {
    if(s->filled && us<=s->last_us){ol_strength_init(s);return;}
    if(!s->samples)s->first_us=us;
    s->samples++;s->last_us=us;s->clipped|=clipped;
    if(us>=10000) {
        const uint64_t target=us-10000;
        for(unsigned k=1;k<s->filled;k++) {
            unsigned right=(s->pos+OL_STRENGTH_RING-k)%OL_STRENGTH_RING;
            unsigned left=(right+OL_STRENGTH_RING-1)%OL_STRENGTH_RING;
            if(s->us[left]<=target && target<=s->us[right]) {
                const uint64_t span=s->us[right]-s->us[left];
                if(span && span<=2000) {
                    double old=s->value[left]+(double)(s->value[right]-s->value[left])*(target-s->us[left])/span;
                    double d=(double)raw-old;s->sum+=d;s->square+=d*d;s->differences++;
                }
                break;
            }
        }
    }
    s->us[s->pos]=us;s->value[s->pos]=raw;s->pos=(s->pos+1)%OL_STRENGTH_RING;
    if(s->filled<OL_STRENGTH_RING)s->filled++;
}
bool ol_strength_result(const ol_strength_t *s,float *strength) {
    *strength=0;
    if(s->clipped || s->samples<96 || s->differences<64 || s->last_us-s->first_us<60000)return false;
    double mean=s->sum/s->differences;
    double variance=s->square/s->differences-mean*mean;
    *strength=(float)sqrt(fmax(0.,variance)*.5);
    return isfinite(*strength);
}
