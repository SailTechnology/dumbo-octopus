#include "optical_link_decoder.h"
#include <math.h>

enum { NORMAL_INTERVAL_US = 2000, MAX_SHORT_GAP_US = 4000, MIN_CONVERSION_US = 400, NOMINAL_CONVERSION_US = 500 };
enum { MIN_TOLERANT_BIT_US = 8000, BACKGROUND_PERIOD_US = 10000, PHASE_TABLE_SIZE = 64 };

static float sine_phase(unsigned phase) {
    static const float quarter[17]={
        0.f,.09801714f,.19509032f,.29028468f,.38268343f,.47139674f,
        .55557023f,.63439328f,.70710678f,.77301045f,.83146961f,.88192126f,
        .92387953f,.95694034f,.98078528f,.99518473f,1.f
    };
    unsigned half=phase&31u;
    float value=quarter[half<=16?half:32-half];
    return phase&32u?-value:value;
}

/* The free-running ADC counter marks conversions. I2C read completion moves
 * around that clock. Track only their relative phase to predict ambient light
 * at the conversion; raw data and published packet times stay on board time. */
static uint64_t conversion_time(ol_decoder_t *d,uint64_t us,uint64_t dt,unsigned step) {
    if(d->initialized && step && dt<=MAX_SHORT_GAP_US) {
        const float offset=d->conversion_offset_us+step*d->conversion_period_us-(float)dt;
        if(fabsf(offset)<2*NOMINAL_CONVERSION_US) {
            d->conversion_period_us-=.00012f*offset/step;
            d->conversion_offset_us=.97f*offset;
            return (uint64_t)((int64_t)us+(int)d->conversion_offset_us);
        }
    }
    d->conversion_offset_us=0;
    return us;
}

/* Fit the measured 100 Hz background and its first two harmonics in receiver
 * time. Updating by timestamp keeps skipped conversions out of the estimate.
 * Keep DC in the returned signal so long runs of equal bits remain visible. */
static float reject_background(ol_decoder_t *d,uint64_t us,int32_t input) {
    const float phase=(float)(us%BACKGROUND_PERIOD_US)*(PHASE_TABLE_SIZE/(float)BACKGROUND_PERIOD_US);
    const unsigned index=(unsigned)phase;
    const float fraction=phase-index;
    const float sin0=sine_phase(index),cos0=sine_phase(index+16);
    const float sine=sin0+fraction*(sine_phase(index+1)-sin0);
    const float cosine=cos0+fraction*(sine_phase(index+17)-cos0);
    const float sin2=2.f*sine*cosine,cos2=cosine*cosine-sine*sine;
    const float basis[6]={cosine,sine,cos2,sin2,
        cos2*cosine-sin2*sine,sin2*cosine+cos2*sine};
    if(!d->background_ready) {
        d->background_dc=input;
        d->background_ready=true;
    }
    float periodic=0;
    for(unsigned i=0;i<6;i++)periodic+=d->background_coeff[i]*basis[i];
    const float error=(float)input-d->background_dc-periodic;
    d->background_dc+=.004f*error;
    for(unsigned i=0;i<6;i++)d->background_coeff[i]+=.008f*error*basis[i];
    return (float)input-periodic;
}

static void clear_phases(ol_decoder_t *d) {
    memset(d->phase,0,sizeof(d->phase));
    for(unsigned i=0;i<d->phase_count;i++) d->phase[i].bucket=-1;
}
void ol_decoder_init(ol_decoder_t *d,unsigned bitrate,bool equalize,float minimum_amplitude) {
    ol_decoder_init_crc(d,bitrate,equalize,minimum_amplitude,16);
}
void ol_decoder_init_crc(ol_decoder_t *d,unsigned bitrate,bool equalize,float minimum_amplitude,unsigned crc_bits) {
    memset(d,0,sizeof(*d));
    d->bitrate=ol_rate_valid(bitrate)?bitrate:50;
    d->crc_bits=ol_crc_bits_valid(d->bitrate,crc_bits)?crc_bits:16;
    d->bit_us=1000000u/d->bitrate;
    d->conversion_period_us=NOMINAL_CONVERSION_US;
    const bool center_window=d->bit_us>=MIN_TOLERANT_BIT_US;
    d->phase_count=center_window?OL_MAX_PHASES:4;
    d->phase_step_us=d->bit_us/d->phase_count;
    /* Use the middle of each candidate symbol at slower rates. The edges
     * carry more of the neighboring symbol when the light or ADC settles. */
    d->window_begin_us=center_window?d->bit_us/8:0;
    d->window_end_us=d->bit_us-d->window_begin_us;
    d->equalize=equalize;
    d->minimum_amplitude=isfinite(minimum_amplitude)&&minimum_amplitude>0?minimum_amplitude:64;
    clear_phases(d);
}
void ol_decoder_gap(ol_decoder_t *d) {
    if(d->initialized)++d->resets;
    if(d->initialized && d->bitrate==OL_POOL_RATE)memset(&d->pool,0,sizeof(d->pool));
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
        const unsigned bytes=ol_frame_bytes(d->bitrate);
        if(++p->bits==bytes*8) {
            p->synced=false;
            ol_packet_t packet;
            const bool valid=d->bitrate==OL_POOL_RATE?ol_pool_decode(p->bytes,&packet):ol_decode(p->bytes,&packet);
            if(!valid){++d->crc_failures;return false;}
            uint16_t crc=ol_get16(p->bytes+bytes-2);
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
        if(header_fit(p,ol_sync(d->bitrate,false),d->minimum_amplitude) ||
           header_fit(p,ol_sync(d->bitrate,true),d->minimum_amplitude)) {
            ++d->header_candidates;
            p->start_us=end_us-16ULL*d->bit_us;
        }
    }
    return false;
}

bool ol_decoder_feed(ol_decoder_t *d,uint64_t us,int32_t raw,uint8_t counter,ol_decoded_t *out) {
    ++d->samples;
    if(d->bitrate==OL_POOL_RATE)return ol_pool_receiver_feed(d,us,raw,counter,out);
    const uint8_t step=d->counter_valid?(uint8_t)(counter-d->last_counter):1;
    const uint64_t dt=d->initialized && us>d->last_us?us-d->last_us:0;
    const bool counter_gap=step!=1;
    const bool timing_gap=d->initialized && (!dt || dt>NORMAL_INTERVAL_US);
    if(counter_gap)++d->counter_gaps;
    if(timing_gap)++d->timing_gaps;
    const bool gap=counter_gap || timing_gap;
    if(gap) {
        /* One conversion interval also elapses between consecutive valid
         * reads. Bound missing coverage separately from total elapsed time.
         * A whole empty symbol still discards the candidate below. */
        const bool pool=d->bitrate==OL_POOL_RATE;
        const unsigned missing_budget=pool?d->bit_us/2:d->bit_us/4;
        const unsigned observed_interval=step>1?MIN_CONVERSION_US:0;
        if((d->bit_us>=MIN_TOLERANT_BIT_US || pool) && dt && dt<=missing_budget+observed_interval &&
           dt<=MAX_SHORT_GAP_US && step && (uint64_t)(step-1u)*MIN_CONVERSION_US<=dt) {
            ++d->short_gaps;
        } else {
            ol_decoder_gap(d);
        }
    }
    d->last_counter=counter;d->counter_valid=true;
    const bool cancel_hum=d->bitrate<=100 || d->bitrate==OL_POOL_RATE;
    const float sample=cancel_hum?reject_background(d,conversion_time(d,us,dt,step),raw):(float)raw;
    if(!d->initialized || (gap && d->equalize)) {
        /* The inverse filter needs adjacent readings. Restart its state
         * without clearing surviving packet candidates or inventing samples. */
        d->last_y=d->last_v=sample;d->last_us=us;d->initialized=true;
        return false;
    }
    double value=sample;
    if(d->equalize) {
        /* Optional nominal RC inverse, based on 220k/4.7nF + 1k/3.3uF.
         * It amplifies noise and is NOT a measured transfer calibration.
         * Use actual read timestamps. */
        double seconds=dt*1e-6;
        double a=exp(-seconds/.001034),b=exp(-seconds/.0033);
        double v=(sample-b*d->last_y)/(1-b);
        value=(v-a*d->last_v)/(1-a);
        d->last_v=v;
    }
    d->last_y=sample;d->last_us=us;
    if(!isfinite(value)){ol_decoder_gap(d);return false;}
    bool decoded=false;
    /* Share the timestamp division across all phase candidates. */
    const uint64_t symbol_index=us/d->bit_us;
    const unsigned symbol_pos=(unsigned)(us-symbol_index*d->bit_us);
    for(unsigned i=0;i<d->phase_count;i++) {
        ol_phase_t *p=&d->phase[i];
        const unsigned offset=i*d->phase_step_us;
        const bool previous=symbol_pos<offset;
        if(!symbol_index && previous)continue;
        const int64_t bucket=(int64_t)symbol_index-previous;
        const unsigned phase_pos=symbol_pos+(previous?d->bit_us:0)-offset;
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
        if(phase_pos>=d->window_begin_us && phase_pos<d->window_end_us) {
            p->sum+=value;++p->count;
        }
    }
    return decoded;
}
