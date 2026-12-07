#include "optical_link_decoder.h"
#include <math.h>

static void clear_phases(ol_decoder_t *d) {
    memset(d->phase,0,sizeof(d->phase));
    for(unsigned i=0;i<4;i++) d->phase[i].bucket=-1;
}
void ol_decoder_init(ol_decoder_t *d,unsigned bitrate,bool equalize,float minimum_amplitude) {
    memset(d,0,sizeof(*d));
    d->bitrate=ol_rate_valid(bitrate)?bitrate:50;
    d->bit_us=1000000u/d->bitrate;
    d->equalize=equalize;
    d->minimum_amplitude=isfinite(minimum_amplitude)&&minimum_amplitude>0?minimum_amplitude:64;
    clear_phases(d);
}
void ol_decoder_gap(ol_decoder_t *d) {
    d->initialized=d->counter_valid=false;
    clear_phases(d);
}

static bool header_fit(ol_phase_t *p,uint8_t sync,float minimum) {
    const unsigned pattern=(0x55u<<8)|sync;
    double sums[2]={0},sum2=0;unsigned count[2]={0};
    for(unsigned i=0;i<16;i++) {
        unsigned b=(pattern>>(15-i))&1u;
        sums[b]+=p->header[(p->hpos+i)&15];++count[b];
    }
    double low=sums[0]/count[0],high=sums[1]/count[1],contrast=high-low;
    if(fabs(contrast)<2*minimum)return false;
    for(unsigned i=0;i<16;i++) {
        unsigned b=(pattern>>(15-i))&1u;
        double residual=p->header[(p->hpos+i)&15]-(b?high:low);
        sum2+=residual*residual;
        if(fabs(residual)>fabs(contrast)*.65)return false;
    }
    double error=sqrt(sum2/16)/fabs(contrast);
    if(error>.22)return false;
    p->midpoint=(float)((low+high)*.5);
    p->contrast=(float)contrast;p->error=(float)error;
    memset(p->bytes,0,sizeof(p->bytes));p->bytes[0]=0x55;p->bytes[1]=sync;
    p->bits=16;p->synced=true;
    return true;
}

static bool symbol(ol_decoder_t *d,ol_phase_t *p,float value,uint64_t end_us,ol_decoded_t *out) {
    p->header[p->hpos]=value;p->hpos=(p->hpos+1)&15;
    if(p->hcount<16)++p->hcount;
    if(p->synced) {
        unsigned b=(value-p->midpoint)*p->contrast>0;
        p->bytes[p->bits/8]|=(uint8_t)(b<<(7-p->bits%8));
        if(++p->bits==OL_FRAME_BITS) {
            p->synced=false;
            ol_packet_t packet;
            if(!ol_decode(p->bytes,&packet)){++d->crc_failures;return false;}
            uint16_t crc=ol_get16(p->bytes+9);
            if(d->packets && crc==d->last_crc && end_us>=d->last_packet_us &&
                end_us-d->last_packet_us<2*d->bit_us){++d->duplicates;return false;}
            ++d->packets;d->last_crc=crc;d->last_packet_us=end_us;
            memset(out,0,sizeof(*out));out->packet=packet;
            out->start_us=p->start_us;out->end_us=end_us;
            out->amplitude_counts=fabsf(p->contrast)*.5f;
            out->header_error=p->error;out->inverted=p->contrast>0;
            memcpy(out->wire,p->bytes,sizeof(out->wire));
            return true;
        }
    } else if(p->hcount==16) {
        if(header_fit(p,OL_SYNC_LIVE,d->minimum_amplitude) ||
           header_fit(p,OL_SYNC_TEST,d->minimum_amplitude)) {
            ++d->header_candidates;
            p->start_us=end_us-16ULL*d->bit_us;
        }
    }
    return false;
}

bool ol_decoder_feed(ol_decoder_t *d,uint64_t us,int32_t raw,uint8_t counter,ol_decoded_t *out) {
    ++d->samples;
    bool gap=false;
    if(d->counter_valid && (uint8_t)(counter-d->last_counter)!=1){++d->counter_gaps;gap=true;}
    if(d->initialized && (us<=d->last_us || us-d->last_us>2000)){++d->timing_gaps;gap=true;}
    if(gap)ol_decoder_gap(d);
    d->last_counter=counter;d->counter_valid=true;
    if(!d->initialized) {
        d->last_y=d->last_v=raw;d->last_us=us;d->initialized=true;
        return false;
    }
    double value=raw;
    if(d->equalize) {
        /* Optional nominal RC inverse, based on 220k/4.7nF + 1k/3.3uF.
         * It amplifies noise and is NOT a measured transfer calibration.
         * Actual read timestamps are used; gaps invalidate all candidates. */
        double dt=(us-d->last_us)*1e-6;
        double a=exp(-dt/.001034),b=exp(-dt/.0033);
        double v=(raw-b*d->last_y)/(1-b);
        value=(v-a*d->last_v)/(1-a);
        d->last_v=v;
    }
    d->last_y=raw;d->last_us=us;
    if(!isfinite(value)){ol_decoder_gap(d);return false;}
    bool decoded=false;
    for(unsigned i=0;i<4;i++) {
        ol_phase_t *p=&d->phase[i];
        uint64_t offset=(uint64_t)i*d->bit_us/4;
        if(us<offset)continue;
        int64_t bucket=(int64_t)((us-offset)/d->bit_us);
        if(p->bucket<0)p->bucket=bucket;
        if(bucket!=p->bucket) {
            if(bucket!=p->bucket+1 || !p->count) {
                p->synced=false;p->hcount=p->hpos=0;
            } else {
                ol_decoded_t candidate;
                uint64_t end=(uint64_t)bucket*d->bit_us+offset;
                if(symbol(d,p,(float)(p->sum/p->count),end,&candidate) && !decoded) {
                    *out=candidate;decoded=true;
                }
            }
            p->bucket=bucket;p->sum=0;p->count=0;
        }
        p->sum+=value;++p->count;
    }
    return decoded;
}
