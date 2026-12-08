#include "optical_link_decoder.h"
#include <math.h>

enum { BIT_US = 2500, PERIOD_US = 10000, WINDOW_MASK = OL_POOL_WINDOW - 1 };
_Static_assert((OL_POOL_WINDOW & WINDOW_MASK)==0,"power-of-two filter window");
_Static_assert(2*OL_POOL_PHASES<=32,"candidate phase mask capacity");

/* Linear interpolation followed by a norm correction gives a unit phasor.
 * The ADC worker has only about 0.51 ms between conversions. */
static float sine64(unsigned i) {
    static const float quarter[] = {
        0,.09801714f,.19509032f,.29028468f,.38268343f,.47139674f,.55557023f,.63439328f,
        .70710678f,.77301045f,.83146961f,.88192126f,.92387953f,.95694034f,.98078528f,.99518473f,1
    };
    unsigned q=i&31u;
    float v=quarter[q<=16?q:32-q];
    return (i&32u)?-v:v;
}

static void harmonics(uint16_t angle,unsigned order,float *c,float *s) {
    const unsigned i=angle>>10;
    const float fraction=(angle&1023u)/1024.f;
    float x=sine64(i+16), y=sine64(i);
    x+=fraction*(sine64(i+17)-x);
    y+=fraction*(sine64(i+1)-y);
    const float scale=1.5f-.5f*(x*x+y*y);
    x*=scale;y*=scale;
    c[0]=1;s[0]=0;
    for(unsigned k=1;k<=order;k++) {
        c[k]=c[k-1]*x-s[k-1]*y;
        s[k]=s[k-1]*x+c[k-1]*y;
    }
}

static void accumulate(ol_pool_receiver_t *r,const ol_pool_sample_t *v,float sign) {
    float c[17],s[17];
    harmonics(v->angle,2*OL_POOL_HARMONICS,c,s);
    float signed_value=sign*v->value;
    r->target[0]+=signed_value;
    for(unsigned k=1;k<=2*OL_POOL_HARMONICS;k++) {
        r->cos_sum[k]+=sign*c[k];
        r->sin_sum[k]+=sign*s[k];
    }
    for(unsigned k=1;k<=OL_POOL_HARMONICS;k++) {
        r->target[k]+=signed_value*c[k];
        r->target[k+OL_POOL_HARMONICS]+=signed_value*s[k];
    }
}

/* A rolling least-squares fit. Trig product identities reduce the 17 x 17
 * Gram matrix to 32 sums even with missing ADC conversions. Updating one
 * coefficient per observation spreads the solve across acquisition slots. */
static void fit_one(ol_pool_receiver_t *r) {
    const unsigned h=OL_POOL_HARMONICS;
    unsigned row=r->fit_index++;
    if(r->fit_index==2*h+1)r->fit_index=0;
    float dot=0,diag;
    if(row==0) {
        for(unsigned j=1;j<=h;j++)dot+=r->cos_sum[j]*r->coeff[j]+r->sin_sum[j]*r->coeff[h+j];
        r->coeff[0]=(r->target[0]-dot)/r->valid_samples;
        return;
    }
    const bool sine=row>h;
    const unsigned k=sine?row-h:row;
    const float count=r->valid_samples;
    r->cos_sum[0]=count;
    diag=.5f*(count+(sine?-r->cos_sum[2*k]:r->cos_sum[2*k]));
    if(diag<count*.1f)return;
    dot=(sine?r->sin_sum[k]:r->cos_sum[k])*r->coeff[0];
    for(unsigned j=1;j<=h;j++) {
        unsigned diff=k>=j?k-j:j-k;
        float sd=k>=j?r->sin_sum[diff]:-r->sin_sum[diff];
        float cc=.5f*(r->cos_sum[diff]+r->cos_sum[k+j]);
        float ss=.5f*(r->cos_sum[diff]-r->cos_sum[k+j]);
        float sc=.5f*(r->sin_sum[k+j]+sd);
        float cs=.5f*(r->sin_sum[k+j]-sd);
        dot+=(sine?sc:cc)*r->coeff[j]+(sine?ss:cs)*r->coeff[h+j];
    }
    r->coeff[row]+=(r->target[row]-dot)/diag;
}

static float subtract_background(const ol_pool_receiver_t *r,const ol_pool_sample_t *v) {
    float c[9],s[9];
    harmonics(v->angle,OL_POOL_HARMONICS,c,s);
    /* Fit DC jointly with the harmonics, but keep it in the returned signal.
     * Subtracting the moving DC estimate removes long equal-bit runs from
     * the optical payload and moves its threshold relative to its header. */
    float estimate=0;
    for(unsigned k=1;k<=OL_POOL_HARMONICS;k++)
        estimate+=r->coeff[k]*c[k]+r->coeff[k+OL_POOL_HARMONICS]*s[k];
    return v->value-estimate;
}

/* Several timing phases can decode the same physical frame. Do not publish
 * the first CRC match and then another, different word from the same slot.
 * Allow 20 ms for the second filter bank and neighbouring clock phases. */
static void stage_candidate(ol_decoder_t *d,const ol_pool_phase_t *p,uint64_t end,
                            const uint8_t *wire,float gain,float error,unsigned trial) {
    ol_pool_receiver_t *r=&d->pool;
    if(!r->candidate_count) {
        r->candidate_end_us=end;r->candidate_due_us=d->last_us+20000;
        r->candidate_overflow=false;
    }
    const uint64_t delta=end>=r->candidate_end_us?end-r->candidate_end_us:r->candidate_end_us-end;
    if(delta>2*BIT_US)return;
    const unsigned phase=(unsigned)(((const char*)p-(const char*)r->phase)/sizeof(ol_pool_phase_t));
    unsigned slot=0;
    while(slot<r->candidate_count && memcmp(wire,r->candidates[slot].wire,OL_POOL_FRAME_BYTES))slot++;
    if(slot==r->candidate_count) {
        if(slot==4){r->candidate_overflow=true;return;}
        memset(&r->candidates[slot],0,sizeof(r->candidates[slot]));
        memcpy(r->candidates[slot].wire,wire,OL_POOL_FRAME_BYTES);
        r->candidates[slot].error=INFINITY;r->candidate_count++;
    }
    ol_pool_candidate_t *c=&r->candidates[slot];
    const uint32_t vote=1u<<phase;
    if(c->phase_mask&vote)d->duplicates++;
    c->phase_mask|=vote;
    const float normalized=sqrtf(error/16.f)/fabsf(gain);
    if(normalized<c->error) {
        c->end_us=end;c->error=normalized;c->amplitude=.5f*fabsf(gain);c->inverted=gain>0;
        c->threshold_rescue=trial!=0;c->header_rescue=normalized>.28f;
    }
}

/* CRC8 has fewer check bits. Use the transmitted sequence and fixed cadence
 * to reject isolated matches without adding wire bytes or predicting XY.
 * Initial acquisition/reacquisition discards the first candidate and requires
 * its successor. Once acquired, a single freshly decoded frame can publish;
 * bounded skipped slots are allowed. All coordinates remain received values. */
static bool crc8_continuity(ol_decoder_t *d,uint64_t end,uint8_t sequence) {
    ol_pool_receiver_t *r=&d->pool;
    const uint64_t period=ol_period_ms_for_crc(OL_POOL_RATE,8)*1000u,tolerance=2*BIT_US;
    bool accept=false;
    if(r->crc8_confirmed && d->packets && end>d->last_packet_us) {
        uint64_t dt=end-d->last_packet_us,steps=(dt+period/2)/period;
        if(steps && steps<=31) {
            uint64_t expected=steps*period,error=dt>expected?dt-expected:expected-dt;
            accept=error<=tolerance && ((sequence-r->crc8_last_sequence)&31u)==steps;
        }
    }
    if(!accept && r->crc8_pending_valid && end>r->crc8_pending_end_us) {
        uint64_t dt=end-r->crc8_pending_end_us;
        accept=dt>=period-tolerance && dt<=period+tolerance && ((sequence-r->crc8_pending_sequence)&31u)==1;
    }
    r->crc8_pending_valid=true;r->crc8_pending_end_us=end;r->crc8_pending_sequence=sequence;
    if(accept){r->crc8_last_sequence=sequence;r->crc8_confirmed=true;}
    else d->pool_continuity_rejects++;
    return accept;
}
static bool finish_candidate(ol_decoder_t *d,uint64_t now,ol_decoded_t *out) {
    ol_pool_receiver_t *r=&d->pool;
    if(!r->candidate_count || now<r->candidate_due_us)return false;
    unsigned best=0,votes=0;bool tied=false;
    for(unsigned i=0;i<r->candidate_count;i++) {
        unsigned n=0;for(uint32_t bits=r->candidates[i].phase_mask;bits;bits>>=1)n+=bits&1u;
        if(n>votes){best=i;votes=n;tied=false;}else if(n==votes)tied=true;
    }
    const bool reject=r->candidate_overflow || tied || votes<2;
    ol_pool_candidate_t candidate=r->candidates[best];
    r->candidate_count=0;r->candidate_overflow=false;
    if(reject){d->pool_vote_rejects++;return false;}
    ol_packet_t packet;
    if(!ol_pool_decode_crc(candidate.wire,&packet,d->crc_bits))return false;
    if(d->crc_bits==8 && !crc8_continuity(d,candidate.end_us,packet.sequence))return false;
    d->last_packet_us=candidate.end_us;d->last_crc=ol_get16(candidate.wire+6);d->packets++;
    if(candidate.threshold_rescue)d->pool_threshold_rescues++;
    if(candidate.header_rescue)d->pool_header_rescues++;
    *out=(ol_decoded_t){.packet=packet,.start_us=candidate.end_us-ol_frame_bytes_for_crc(OL_POOL_RATE,d->crc_bits)*8*BIT_US,.end_us=candidate.end_us,
        .inverted=candidate.inverted,.header_error=candidate.error,.amplitude_counts=candidate.amplitude};
    memcpy(out->wire,candidate.wire,OL_POOL_FRAME_BYTES);
    return true;
}

static bool packet_at(ol_decoder_t *d,const ol_pool_phase_t *p,uint64_t end,ol_decoded_t *out) {
    (void)out;
    uint64_t separation=end>=d->last_packet_us?end-d->last_packet_us:d->last_packet_us-end;
    const unsigned frame_bits=ol_frame_bytes_for_crc(OL_POOL_RATE,d->crc_bits)*8;
    if(d->packets && separation<(frame_bits-2)*BIT_US)return false;
    if(d->crc_bits==8 && d->pool.crc8_pending_valid) {
        uint64_t previous=d->pool.crc8_pending_end_us;
        if((end>=previous?end-previous:previous-end)<(frame_bits-2)*BIT_US)return false;
    }
    /* Both frame types begin with 0x55. Reject improbable preambles before
     * fitting both rails or assembling a 64-bit word. */
    const unsigned pos=(p->pos+64-frame_bits)&63u;
    float even=0,odd=0;
    for(unsigned i=0;i<8;i+=2) {
        even+=p->levels[(pos+i)&63];odd+=p->levels[(pos+i+1)&63];
    }
    if(fabsf(odd-even)<6*d->minimum_amplitude)return false;
    const float middle=(odd+even)*.125f;
    unsigned mistakes=0;
    for(unsigned i=0;i<8;i++) {
        bool bit=(p->levels[(pos+i)&63]-middle)*(odd-even)>0;
        mistakes+=bit!=(bool)(i&1u);
    }
    if(mistakes>1)return false;
    for(unsigned test=0;test<=1;test++) {
        const unsigned header=0x5500u|ol_sync_for_crc(OL_POOL_RATE,test,d->crc_bits);
        float sum[2]={0};unsigned count[2]={0};
        for(unsigned i=0;i<16;i++) {
            unsigned bit=(header>>(15-i))&1u;
            sum[bit]+=p->levels[(pos+i)&63];count[bit]++;
        }
        float low=sum[0]/count[0],high=sum[1]/count[1],gain=high-low;
        if(fabsf(gain)<2*d->minimum_amplitude)continue;
        float error=0,mid=.5f*(low+high);
        for(unsigned i=0;i<16;i++) {
            float level=p->levels[(pos+i)&63];
            bool bit=(header>>(15-i))&1u;
            float delta=level-(bit?high:low);error+=delta*delta;
        }
        /* The rolling background fit can leave a small rail offset. A valid
         * 16-bit header must not be rejected solely by the old RMS shape gate.
         * Try bounded thresholds only after the midpoint fails. Every trial
         * must independently match all header bits and pass the original CRC
         * and XY limits. Never infer payload bits from sequence or position. */
        if(!isfinite(error))continue;
        /* All 16 observed header bits bound a feasible decision interval.
         * Sample its interior, rather than tune offsets to a known payload. */
        float lower=-INFINITY,upper=INFINITY;
        for(unsigned i=0;i<16;i++) {
            const float level=(p->levels[(pos+i)&63]-mid)/gain;
            if((header>>(15-i))&1u){if(level<upper)upper=level;}
            else if(level>lower)lower=level;
        }
        if(!isfinite(lower) || !isfinite(upper) || lower>=upper)continue;
        const float offsets[]={0.f,.5f*(lower+upper),.75f*lower+.25f*upper,
            .25f*lower+.75f*upper,.875f*lower+.125f*upper,.125f*lower+.875f*upper};
        uint8_t wire[OL_FRAME_BYTES]={0};
        bool accepted=false,ambiguous=false;
        unsigned selected_trial=0;
        for(unsigned trial=0;trial<sizeof(offsets)/sizeof(offsets[0]);trial++) {
            const float threshold=mid+offsets[trial]*gain;
            bool header_ok=true;
            for(unsigned i=0;i<16;i++) {
                bool bit=(header>>(15-i))&1u;
                if(((p->levels[(pos+i)&63]-threshold)*gain>0)!=bit){header_ok=false;break;}
            }
            if(!header_ok)continue;
            d->header_candidates++;
            uint8_t trial_wire[OL_FRAME_BYTES]={0x55,(uint8_t)header};
            for(unsigned i=16;i<frame_bits;i++) {
                if((p->levels[(pos+i)&63]-threshold)*gain>0)trial_wire[i/8]|=0x80u>>(i&7u);
            }
            ol_packet_t trial_packet;
            if(!ol_pool_decode_crc(trial_wire,&trial_packet,d->crc_bits)){d->crc_failures++;continue;}
            if(accepted && memcmp(wire,trial_wire,OL_POOL_FRAME_BYTES)){ambiguous=true;break;}
            if(!accepted)selected_trial=trial;
            memcpy(wire,trial_wire,OL_POOL_FRAME_BYTES);accepted=true;
            if(trial==0)break;
        }
        if(ambiguous){d->pool_ambiguous_candidates++;continue;}
        if(!accepted)continue;
        stage_candidate(d,p,end,wire,gain,error,selected_trial);
        return false;
    }
    return false;
}

static bool add_symbol(ol_decoder_t *d,ol_pool_phase_t *p,float level,uint64_t end,ol_decoded_t *out) {
    if(d->equalize) {
        /* Five-tap regularized inverse of the two nominal RC poles at the
         * symbol rate. Averaging first limits high-frequency noise gain. */
        const float measured=level;
        level=2.711f*level-2.413f*p->previous[0]+.911f*p->previous[1]-.293f*p->previous[2]+.075f*p->previous[3];
        memmove(p->previous+1,p->previous,3*sizeof(float));
        p->previous[0]=measured;
        if(p->history<4){p->history++;return false;}
    }
    p->levels[p->pos]=level;
    p->pos=(p->pos+1)&63u;
    if(p->filled<64)p->filled++;
    return p->filled>=ol_frame_bytes_for_crc(OL_POOL_RATE,d->crc_bits)*8 && packet_at(d,p,end,out);
}

/* Integrate the linear segment between two observed samples over the part of
 * a symbol being measured. Uneven I2C reads then give the same weighting to
 * early and late light. Short gaps can cross two symbol boundaries. Longer
 * outages invalidate the phase history and must acquire a fresh header. */
static float integrate(uint64_t from,float value,float slope,uint64_t left,uint64_t right) {
    if(left<from)left=from;
    if(right<=left)return 0;
    float a=(float)(left-from),b=(float)(right-from);
    return (float)(right-left)*(value+.5f*slope*(a+b));
}

static bool feed_clean(ol_decoder_t *d,unsigned bank,uint64_t us,float value,ol_decoded_t *out) {
    ol_pool_receiver_t *r=&d->pool;
    uint64_t from=r->previous_clean_us[bank];
    float previous=r->previous_clean[bank];
    r->previous_clean_us[bank]=us;r->previous_clean[bank]=value;
    if(!from || us<=from || us-from>2*BIT_US+1000) {
        for(unsigned i=0;i<OL_POOL_PHASES;i++) {
            ol_pool_phase_t *p=&r->phase[bank][i];p->started=false;p->filled=p->history=0;p->sum=0;
        }
        return false;
    }
    float slope=(value-previous)/(float)(us-from);
    uint64_t index=us/BIT_US;
    unsigned within=us-index*BIT_US;
    bool decoded=false;
    for(unsigned i=0;i<OL_POOL_PHASES;i++) {
        ol_pool_phase_t *p=&r->phase[bank][i];
        unsigned offset=i*(BIT_US/OL_POOL_PHASES);
        bool earlier=within<offset;
        if(earlier && !index)continue;
        uint64_t bucket=index-earlier;
        uint64_t begin=bucket*BIT_US+offset;
        while(p->started && p->bucket<bucket) {
            const uint64_t boundary=(p->bucket+1)*BIT_US+offset;
            p->sum+=integrate(from,previous,slope,boundary-BIT_US+BIT_US/4,boundary);
            ol_decoded_t candidate;
            if(add_symbol(d,p,p->sum/(BIT_US-BIT_US/4),boundary,&candidate) && !decoded){
                *out=candidate;decoded=true;
            }
            p->sum=0;p->bucket++;
        }
        p->bucket=bucket;p->started=true;
        p->sum+=integrate(from,previous,slope,begin+BIT_US/4,us);
    }
    return decoded;
}

bool ol_pool_receiver_feed(ol_decoder_t *d,uint64_t us,int32_t raw,uint8_t counter,ol_decoded_t *out) {
    ol_pool_receiver_t *r=&d->pool;
    unsigned step=d->counter_valid?(uint8_t)(counter-d->last_counter):1;
    uint64_t dt=d->initialized && us>d->last_us?us-d->last_us:0;
    if(d->initialized) {
        if(step!=1)d->counter_gaps++;
        if(!dt || dt>2000)d->timing_gaps++;
        if(!step || !dt || dt>10000 || (step-1)*400>dt) {
            ol_decoder_gap(d);step=1;
        } else if(step!=1 || dt>2000)d->short_gaps++;
    }
    if(!d->initialized) {
        r->baseline=raw;r->period_us=500.f;r->ref_us=us;r->ref_count=1;
        d->initialized=true;
    } else {
        const float phase_error=r->read_offset_us+step*r->period_us-(float)dt;
        r->read_offset_us=fabsf(phase_error)<1000?.995f*phase_error:0;
    }
    d->last_counter=counter;d->counter_valid=true;d->last_us=us;
    const unsigned first=r->index+1;
    r->index+=step;
    const unsigned span=r->index-r->ref_count;
    if(span>=(r->ref_count==1?32u:2048u) && ((r->index&31u)<step || span>=4096)) {
        float measured=(float)(us-r->ref_us)/span;
        if(measured>=400 && measured<=650)r->period_us+=.25f*(measured-r->period_us);
        if(span>=4096){r->ref_count=r->index;r->ref_us=us;}
    }
    r->angle_us+=step*r->period_us;
    while(r->angle_us>=PERIOD_US)r->angle_us-=PERIOD_US;
    for(unsigned k=0;k<step;k++) {
        ol_pool_sample_t *slot=&r->ring[(first+k)&WINDOW_MASK];
        if(slot->us){accumulate(r,slot,-1.f);r->valid_samples--;}
        slot->us=0;
        if(k+1==step) {
            slot->us=(uint64_t)((int64_t)us+(int)r->read_offset_us);
            slot->value=(float)(raw-r->baseline);
            slot->angle=(uint16_t)(r->angle_us*(65536.f/PERIOD_US));
            if(slot->us){accumulate(r,slot,1.f);r->valid_samples++;}
        }
    }
    if(r->valid_samples<64)return false;
    fit_one(r);
    bool decoded=false;
    /* The fitted coefficients are between zero and 16 observations old.
     * Try both ends of that lag on independent symbol histories; accept a
     * single CRC-valid frame at its physical time across both histories. */
    for(unsigned bank=0;bank<2;bank++) {
        unsigned delay=OL_POOL_WINDOW/2+bank*2*OL_POOL_HARMONICS;
        if(r->index<delay)continue;
        for(unsigned k=0;k<step;k++) {
            const ol_pool_sample_t *v=&r->ring[(first+k-delay)&WINDOW_MASK];
            if(v->us) {
                ol_decoded_t candidate;
                if(feed_clean(d,bank,v->us,subtract_background(r,v),&candidate) && !decoded){*out=candidate;decoded=true;}
            }
        }
    }
    return finish_candidate(d,us,out);
}
