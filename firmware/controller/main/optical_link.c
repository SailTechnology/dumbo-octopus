#include "optical_link.h"
#include "optical_link_decoder.h"
#include "optical_link_strength.h"
#include "optical_eye.h"
#include "ota_update.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "cJSON.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Producers use short critical sections; only the ADC producer touches dec.
 * HTTP handlers must be registered on the same serial HTTP server. */
typedef struct { uint64_t seq,board_us,sensor_us; uint32_t dt,flags;
    float accel[3],gyro[3],raw_accel[3],raw_gyro[3],q[4]; } imu_row;
typedef struct { uint64_t board_us; uint32_t seq; int32_t pressure,temp;
    uint32_t d1,d2,reserved; } depth_row;
typedef struct { uint64_t start_us,end_us; float amplitude,error;
    uint16_t source_ms,x_mm,y_mm; uint8_t sequence,test,inverted,wire[11];
    uint32_t decode_delay_us; } packet_row;
_Static_assert(sizeof(optical_link_raw_record_t)==16 && sizeof(imu_row)==96 &&
               sizeof(depth_row)==32 && sizeof(packet_row)==48, "record ABI");
_Static_assert(__BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__, "little endian required");
enum { IDLE, SCANNING, LOCKING, DELAY, RECORDING, FROZEN };
enum { SCAN_CHANNELS=8, SCAN_MIN_PACKETS=2, SCAN_SETTLE_US=20000, SCAN_IO_TIMEOUT_US=2000000 };
enum { RESCAN_CAPACITY=64 };
enum { RESCAN_SWITCHED, RESCAN_HELD, RESCAN_NO_SIGNAL, RESCAN_INTERRUPTED, RESCAN_PROBED, RESCAN_REJECTED };
enum { SCAN_FULL, SCAN_FAST_ALL, SCAN_FAST_ONE, SCAN_VERIFY };
typedef struct {
    uint64_t begin,end;
    float amplitude[SCAN_CHANNELS];
    float strength[SCAN_CHANNELS];
    uint32_t packets[SCAN_CHANNELS];
    uint8_t qualified_mask,probed_mask,previous_route,selected_route,outcome,from_loss,kind;
} rescan_row;
typedef struct {
    uint32_t samples,packets,rails,gaps,timing_gaps;
    uint32_t short_gaps,decoder_resets,header_candidates,crc_failures;
    double amplitude_sum,error_sum;
    float strength;
    uint32_t probe_samples;
    uint64_t begin,end;
    bool qualified,probe_valid;
    char result[40];
} scan_row;
typedef struct {
    uint32_t id,generation,phase,delay,duration,rate,crc_bits;
    uint8_t eye,channel,scan_index,scanned;
    bool equalize,ready,restored,decoding,auto_select,switch_pending,locked,reset_decoder;
    bool rescanning,scan_entry_pending,rescan_from_loss;
    bool interleaved,reference_valid;
    uint8_t scan_stage,scan_origin,probe_cursor,verified_mask;
    float strength_current,strength_reference,amplitude_current,amplitude_reference;
    uint8_t previous_route,rescan_outcome;
    uint32_t rescan_interval,switch_margin,rescan_count,route_packets;
    uint64_t next_rescan,rescan_begin,rescan_total_us,route_last_us;
    float min_amp;
    uint64_t begin,end,first_raw,last_raw,accepted,locked_us,frozen_us,setup_deadline,switch_deadline;
    uint64_t scan_window,verify_window,scan_start,scan_deadline;
    scan_row scan[SCAN_CHANNELS];
    uint32_t nr,ni,nd,np,raw_cap,imu_cap,depth_cap,packet_cap;
    uint32_t raw_overflow,imu_overflow,depth_overflow,packet_overflow;
    uint32_t flag_gap,flag_timing,flag_rail,decoder_gap,decoder_timing,short_gaps,decoder_resets;
    uint32_t crc_fail,duplicates,header_candidates;
    uint32_t pool_threshold_rescues,pool_header_rescues,pool_ambiguous_candidates,pool_vote_rejects,pool_continuity_rejects;
    uint32_t decoder_calls,decoder_max_us;
    uint64_t decoder_total_us;
    uint32_t imu_unmapped,imu_discontinuities,depth_discontinuities,packet_discontinuities;
    packet_row last_packet; char reason[64];
} run_t;
static run_t s;
static uint32_t next_id, next_generation;
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
static optical_link_raw_record_t *raw_rows;
static imu_row *imu_rows;
static depth_row *depth_rows;
static packet_row *packet_rows;
static rescan_row *rescan_rows;
static ol_decoder_t dec;
static ol_strength_t strength_meter;

static bool live(unsigned phase){return phase==SCANNING || phase==LOCKING || phase==DELAY || phase==RECORDING;}
static uint32_t new_generation(void){uint32_t n=++next_generation;return n?n:++next_generation;}
static uint64_t packet_period_us(unsigned rate){return (uint64_t)ol_period_ms_for_crc(rate,s.crc_bits)*1000u;}
static void save_rescan_locked(uint64_t now,unsigned outcome) {
    if(!s.rescanning)return;
    if(now>s.end)now=s.end;
    if(s.rescan_count<RESCAN_CAPACITY) {
        rescan_row *r=&rescan_rows[s.rescan_count];memset(r,0,sizeof(*r));
        r->begin=s.rescan_begin;r->end=now;r->previous_route=s.previous_route;
        r->from_loss=s.rescan_from_loss;
        r->kind=s.scan_origin;
        r->selected_route=outcome==RESCAN_INTERRUPTED?255:s.eye*4+s.channel;r->outcome=outcome;
        for(unsigned i=0;i<SCAN_CHANNELS;i++) {
            r->packets[i]=s.scan[i].packets;
            r->amplitude[i]=s.scan[i].packets?s.scan[i].amplitude_sum/s.scan[i].packets:0;
            r->strength[i]=s.scan[i].strength;
            if(s.scan[i].probe_valid)r->probed_mask|=1u<<i;
            if(s.scan[i].qualified)r->qualified_mask|=1u<<i;
        }
        s.rescan_count++;
    }
    if(now>=s.rescan_begin)s.rescan_total_us+=now-s.rescan_begin;
    s.rescanning=false;
}
static void freeze_locked(const char *reason) {
    if (!live(s.phase)) return;
    if(s.phase==SCANNING && !s.scan[s.scan_index].result[0]) {
        snprintf(s.scan[s.scan_index].result,sizeof(s.scan[0].result),"interrupted");
        s.scan[s.scan_index].end=(uint64_t)esp_timer_get_time();
    }
    s.frozen_us=(uint64_t)esp_timer_get_time();
    save_rescan_locked(s.frozen_us,RESCAN_INTERRUPTED);
    s.phase=FROZEN;
    snprintf(s.reason,sizeof(s.reason),"%s",reason?reason:"stopped");
}
static bool fast_scanning(void){return s.scan_stage==SCAN_FAST_ALL || s.scan_stage==SCAN_FAST_ONE;}
static void select_route_locked(unsigned route,unsigned outcome) {
    s.eye=route/4;s.channel=route%4;s.phase=LOCKING;s.rescan_outcome=outcome;
}
static bool next_verification_locked(void) {
    int best=-1;
    for(unsigned i=0;i<SCAN_CHANNELS;i++) {
        const scan_row *p=&s.scan[i];
        if(!(s.verified_mask&(1u<<i)) && p->probe_valid && !p->rails && p->strength>s.min_amp &&
           (best<0 || p->strength>s.scan[best].strength))best=(int)i;
    }
    if(best<0) {
        if(s.rescanning)select_route_locked(s.previous_route,RESCAN_NO_SIGNAL);
        else freeze_locked("no_qualified_channel");
        return false;
    }
    s.verified_mask|=1u<<best;s.scan_stage=SCAN_VERIFY;s.scan_index=(unsigned)best;
    s.eye=(unsigned)best/4;s.channel=(unsigned)best%4;
    s.scan[best].packets=0;s.scan[best].amplitude_sum=s.scan[best].error_sum=0;
    return true;
}
/* A route may change only after the ADC worker has acknowledged restoration.
 * That handshake also prevents a delayed sample/ready callback from the old
 * route being attributed to the next quadrant. */
static void next_scan_locked(uint64_t now) {
    if(!s.switch_pending || !s.restored || s.decoding)return;
    s.switch_pending=false;s.ready=false;s.scan_start=s.scan_deadline=0;
    if(s.scan_entry_pending) {
        s.scan_entry_pending=false;s.scanned=0;s.eye=s.scan_index/4;s.channel=s.scan_index%4;
    } else if(s.scan_stage==SCAN_VERIFY) {
        const scan_row *p=&s.scan[s.scan_index];
        if(p->qualified) {
            unsigned best=s.scan_index;
            if(s.rescanning && s.scan_origin==SCAN_FAST_ONE && s.amplitude_reference>0 &&
               p->amplitude_sum/p->packets<=s.amplitude_reference*(1.f+s.switch_margin/100.f))
                select_route_locked(s.previous_route,RESCAN_HELD);
            else select_route_locked(best,s.rescanning && best==s.previous_route?RESCAN_HELD:RESCAN_SWITCHED);
        } else if(s.scan_origin==SCAN_FAST_ONE)select_route_locked(s.previous_route,RESCAN_REJECTED);
        else (void)next_verification_locked();
    } else if(s.scan_stage==SCAN_FAST_ONE) {
        s.scanned=1;const scan_row *p=&s.scan[s.scan_index];
        if(p->probe_valid && !p->rails && p->strength>s.min_amp &&
           (!s.reference_valid || p->strength>s.strength_reference*(1.f+s.switch_margin/100.f)))
            (void)next_verification_locked();
        else select_route_locked(s.previous_route,RESCAN_PROBED);
    } else if(++s.scanned<SCAN_CHANNELS) {
        s.scan_index=s.scanned;s.eye=s.scan_index/4;s.channel=s.scan_index%4;
    } else if(s.scan_stage==SCAN_FAST_ALL) {
        (void)next_verification_locked();
    } else {
        int best=-1;
        for(unsigned i=0;i<SCAN_CHANNELS;i++) {
            const scan_row *p=&s.scan[i];
            if(p->qualified && (best<0 || p->amplitude_sum/p->packets>
                s.scan[best].amplitude_sum/s.scan[best].packets))best=(int)i;
        }
        if(s.rescanning) {
            const scan_row *old=&s.scan[s.previous_route];
            s.rescan_outcome=RESCAN_SWITCHED;
            if(best<0){best=s.previous_route;s.rescan_outcome=RESCAN_NO_SIGNAL;}
            else if(old->qualified && s.scan[best].amplitude_sum/s.scan[best].packets<=
                    old->amplitude_sum/old->packets*(1.f+s.switch_margin/100.f)) {
                best=s.previous_route;s.rescan_outcome=RESCAN_HELD;
            } else if(best==s.previous_route)s.rescan_outcome=RESCAN_HELD;
        }
        if(best<0){freeze_locked("no_qualified_channel");return;}
        s.eye=(unsigned)best/4;s.channel=(unsigned)best%4;s.phase=LOCKING;
    }
    if(!live(s.phase))return;
    s.scan_window=fast_scanning()?OL_STRENGTH_WINDOW_US:s.verify_window;
    s.generation=new_generation();s.reset_decoder=true;s.setup_deadline=now+SCAN_IO_TIMEOUT_US;
}
static void finish_scan_locked(uint64_t now,const char *failure) {
    if(s.switch_pending)return;
    scan_row *p=&s.scan[s.scan_index];p->end=now;
    if(fast_scanning()) {
        p->probe_samples=p->samples;
        p->probe_valid=!failure && !p->rails && ol_strength_result(&strength_meter,&p->strength);
        p->qualified=false;
        snprintf(p->result,sizeof(p->result),"%s",failure?failure:p->rails?"saturated":p->probe_valid?"strength_only":"insufficient_samples");
    } else {
        p->qualified=!failure && !p->rails && p->packets>=SCAN_MIN_PACKETS;
        snprintf(p->result,sizeof(p->result),"%s",failure?failure:p->rails?"saturated":p->qualified?"qualified":"no_crc_signal");
    }
    s.ready=false;s.switch_pending=true;s.switch_deadline=now+SCAN_IO_TIMEOUT_US;
    next_scan_locked(now);
}
static void finish_verified_locked(uint64_t now) {
    if(s.phase==SCANNING && s.scan_stage==SCAN_VERIFY && !s.switch_pending &&
       s.scan[s.scan_index].packets>=SCAN_MIN_PACKETS && !s.scan[s.scan_index].rails)
        finish_scan_locked(now,NULL);
}
static void begin_rescan_locked(uint64_t now,bool lost) {
    if(s.rescan_count>=RESCAN_CAPACITY){freeze_locked("rescan_history_capacity");return;}
    s.previous_route=s.eye*4+s.channel;s.rescanning=true;s.rescan_from_loss=lost;
    s.rescan_begin=now;s.scan_entry_pending=true;s.locked=false;s.ready=false;
    s.switch_pending=true;s.switch_deadline=now+SCAN_IO_TIMEOUT_US;
    s.strength_reference=s.strength_current;s.amplitude_reference=s.amplitude_current;
    s.reference_valid=s.route_packets>0;
    s.scan_stage=s.interleaved?(lost?SCAN_FAST_ALL:SCAN_FAST_ONE):SCAN_FULL;
    s.scan_origin=s.scan_stage;s.verified_mask=0;
    s.scanned=0;s.scan_index=0;s.scan_start=s.scan_deadline=0;
    if(s.scan_stage==SCAN_FAST_ONE){s.probe_cursor=s.probe_cursor%7+1;s.scan_index=s.previous_route^s.probe_cursor;}
    memset(s.scan,0,sizeof(s.scan));s.phase=SCANNING;
    /* Keep the old generation until the ADC acknowledges its restoration. */
}
static void advance_locked(uint64_t now) {
    if (!live(s.phase)) return;
    /* Rescans are inside the original wall-clock recording interval. */
    if(s.end && now>=s.end){freeze_locked("completed");return;}
    if(s.phase==SCANNING) {
        if(s.switch_pending) {
            next_scan_locked(now);
            if(s.switch_pending && now>=s.switch_deadline)freeze_locked("scan_restore_timeout");
        } else if(!s.decoding) {
            if(!s.ready && now>=s.setup_deadline)finish_scan_locked(now,"setup_timeout");
            else if(s.ready && now>=s.scan_deadline)finish_scan_locked(now,NULL);
        }
        return;
    }
    if(s.phase==LOCKING){if(now>=s.setup_deadline)freeze_locked("sampler_not_ready");return;}
    if(now>=s.begin)s.phase=RECORDING;
    if(s.phase==RECORDING && s.ready && !s.decoding && s.auto_select && s.rescan_interval) {
        uint64_t last=s.route_last_us?s.route_last_us:(s.locked_us>s.begin?s.locked_us:s.begin);
        uint64_t loss_wait=3*packet_period_us(s.rate);
        if(loss_wait<1000000)loss_wait=1000000;
        bool lost=now>=last && now-last>=loss_wait;
        if(now>=s.next_rescan || lost)begin_rescan_locked(now,lost);
    }
}
bool optical_link_busy(void) { bool b;portENTER_CRITICAL(&mux);b=s.phase!=IDLE;portEXIT_CRITICAL(&mux);return b; }
void optical_link_tick(uint64_t now) {portENTER_CRITICAL(&mux);advance_locked(now);portEXIT_CRITICAL(&mux);}
bool optical_link_sampling_request(uint32_t *generation,uint8_t *eye,uint8_t *channel) {
    bool b;portENTER_CRITICAL(&mux);advance_locked((uint64_t)esp_timer_get_time());
    b=live(s.phase)&&!s.switch_pending;if(b){s.restored=false;if(generation)*generation=s.generation;if(eye)*eye=s.eye;if(channel)*channel=s.channel;}
    portEXIT_CRITICAL(&mux);return b;
}
void optical_link_sampler_ready(uint32_t generation,bool ready,const char *reason) {
    portENTER_CRITICAL(&mux);
    if(s.phase!=IDLE && generation==s.generation) {
        uint64_t now=(uint64_t)esp_timer_get_time();
        advance_locked(now);
        if(generation!=s.generation){portEXIT_CRITICAL(&mux);return;}
        if(ready && live(s.phase) && !s.switch_pending && !s.ready) {
            s.ready=true;
            if(s.phase==SCANNING) {
                s.scan_start=now+SCAN_SETTLE_US;s.scan_deadline=s.scan_start+s.scan_window;
                s.scan[s.scan_index].begin=s.scan_start;
            } else if(s.phase==LOCKING) {
                s.locked=true;s.locked_us=now;s.route_packets=0;s.route_last_us=0;
                s.strength_current=s.amplitude_current=0;
                if(s.rescanning) {
                    if(s.eye*4+s.channel!=s.previous_route)s.probe_cursor=0;
                    save_rescan_locked(now,s.rescan_outcome);s.phase=RECORDING;
                    s.next_rescan=now+(uint64_t)s.rescan_interval*1000000;
                } else {
                    s.begin=now+(uint64_t)s.delay*1000000;
                    s.end=s.begin+(uint64_t)s.duration*1000000;s.phase=s.delay?DELAY:RECORDING;
                    s.next_rescan=s.begin+(uint64_t)s.rescan_interval*1000000;
                }
                s.reset_decoder=true;
            }
        } else if(!ready && reason && !strcmp(reason,"standard_restored")) {
            s.ready=false;s.restored=true;
            if(s.phase==SCANNING)next_scan_locked(now);
            else s.switch_pending=false;
        } else if(!ready && live(s.phase)) {
            if(s.phase==SCANNING)finish_scan_locked(now,reason?reason:"sampler_failed");
            else freeze_locked(reason?reason:"sampler_failed");
        }
    }
    portEXIT_CRITICAL(&mux);
}
void optical_link_abort(const char *reason) {portENTER_CRITICAL(&mux);freeze_locked(reason?reason:"aborted");portEXIT_CRITICAL(&mux);}

void optical_link_raw(uint32_t generation,uint64_t us,int32_t raw,uint8_t counter,uint8_t flags) {
    bool do_decode=false,scanning=false,warming=false,reset=false,strength_only=false;
    unsigned rate=0,crc_bits=16;bool equalize=false,strength_enabled=false;float amp=0;
    portENTER_CRITICAL(&mux);advance_locked((uint64_t)esp_timer_get_time());
    if((s.phase==RECORDING || (s.phase==SCANNING && s.rescanning)) && s.ready &&
       !s.switch_pending && generation==s.generation && us>=s.begin && us<s.end) {
        if(s.nr>=s.raw_cap){s.raw_overflow++;freeze_locked("raw_capacity");}
        else if(s.decoding){s.raw_overflow++;freeze_locked("concurrent_raw_producer");}
        else {
            raw_rows[s.nr++]=(optical_link_raw_record_t){us,raw,s.eye,s.channel,counter,(uint8_t)(flags|(s.rescanning?8:0))};
            if(s.nr==1)s.first_raw=us;
            s.last_raw=us;
            if(flags&1)s.flag_gap++;
            if(flags&2)s.flag_timing++;
            if(flags&4)s.flag_rail++;
        }
    }
    if(s.phase==SCANNING && s.ready && !s.switch_pending && generation==s.generation && us>=s.scan_start && us<s.scan_deadline) {
        if(s.decoding)freeze_locked("concurrent_raw_producer");
        else {
            scan_row *p=&s.scan[s.scan_index];p->samples++;
            if(flags&1)p->gaps++;
            if(flags&2)p->timing_gaps++;
            if(flags&4)p->rails++;
            s.decoding=true;scanning=true;strength_only=fast_scanning();do_decode=!strength_only;
        }
    } else if(s.phase==DELAY && s.rate==OL_POOL_RATE && s.ready && generation==s.generation && us<s.begin) {
        if(s.decoding)freeze_locked("concurrent_raw_producer");
        else {s.decoding=true;warming=do_decode=true;}
    } else if(s.phase==RECORDING && s.ready && generation==s.generation && us>=s.begin && us<s.end) {
        s.decoding=true;do_decode=true;
    }
    if(do_decode || strength_only){reset=s.reset_decoder;s.reset_decoder=false;rate=s.rate;crc_bits=s.crc_bits;equalize=s.equalize;amp=s.min_amp;strength_enabled=s.interleaved;}
    portEXIT_CRITICAL(&mux);
    if(!do_decode && !strength_only)return;
    if(reset){ol_decoder_init_crc(&dec,rate,equalize,amp,crc_bits);ol_strength_init(&strength_meter);}
    if(strength_enabled)ol_strength_feed(&strength_meter,us,raw,(flags&4)!=0);
    if(strength_only){portENTER_CRITICAL(&mux);s.decoding=false;portEXIT_CRITICAL(&mux);return;}
    float strength=0;bool strength_valid=false;
    if(strength_enabled && !scanning && strength_meter.last_us-strength_meter.first_us>=OL_STRENGTH_WINDOW_US) {
        strength_valid=ol_strength_result(&strength_meter,&strength);ol_strength_window(&strength_meter);
    }
    /* The decoder has the actual timestamp and counter. Only rail-clipped
     * samples are discarded here. */
    if(flags&4)ol_decoder_gap(&dec);
    uint64_t decode_started_us=(uint64_t)esp_timer_get_time();
    ol_decoded_t frame;bool valid=!(flags&4) && ol_decoder_feed(&dec,us,raw,counter,&frame);
    uint64_t decoded_at_us=(uint64_t)esp_timer_get_time();
    portENTER_CRITICAL(&mux);
    if(warming){s.decoding=false;portEXIT_CRITICAL(&mux);return;}
    if(!scanning && strength_valid)s.strength_current=s.strength_current>0?.75f*s.strength_current+.25f*strength:strength;
    if(scanning) {
        if(generation==s.generation) {
            scan_row *p=&s.scan[s.scan_index];
            p->short_gaps=dec.short_gaps;p->decoder_resets=dec.resets;
            p->header_candidates=dec.header_candidates;p->crc_failures=dec.crc_failures;
            if(valid) {
                p->packets++;
                p->amplitude_sum+=frame.amplitude_counts;p->error_sum+=frame.header_error;
            }
        }
        if(!s.rescanning){s.decoding=false;finish_verified_locked(decoded_at_us);portEXIT_CRITICAL(&mux);return;}
    }
    s.decoder_gap=dec.counter_gaps;s.decoder_timing=dec.timing_gaps;s.crc_fail=dec.crc_failures;
    s.short_gaps=dec.short_gaps;s.decoder_resets=dec.resets;
    s.duplicates=dec.duplicates;s.header_candidates=dec.header_candidates;
    s.pool_threshold_rescues=dec.pool_threshold_rescues;s.pool_header_rescues=dec.pool_header_rescues;
    s.pool_ambiguous_candidates=dec.pool_ambiguous_candidates;
    s.pool_vote_rejects=dec.pool_vote_rejects;
    s.pool_continuity_rejects=dec.pool_continuity_rejects;
    uint64_t decode_us=decoded_at_us-decode_started_us;
    s.decoder_calls++;s.decoder_total_us+=decode_us;
    if(decode_us>s.decoder_max_us)s.decoder_max_us=decode_us>UINT32_MAX?UINT32_MAX:(uint32_t)decode_us;
    uint64_t ready_us=valid && rate==OL_POOL_RATE?decoded_at_us:0;
    if(valid && generation==s.generation &&
       (rate==OL_POOL_RATE?(ready_us>=s.begin && ready_us<s.end && ready_us>=frame.end_us):frame.end_us>=s.begin)) {
        packet_row p={0};p.start_us=frame.start_us;p.end_us=frame.end_us;
        if(rate==OL_POOL_RATE)p.decode_delay_us=(uint32_t)(ready_us-frame.end_us);
        p.amplitude=frame.amplitude_counts;p.error=frame.header_error;p.source_ms=frame.packet.source_ms;
        p.x_mm=frame.packet.x_mm;p.y_mm=frame.packet.y_mm;p.sequence=frame.packet.sequence;
        p.test=frame.packet.test;p.inverted=frame.inverted;memcpy(p.wire,frame.wire,OL_FRAME_BYTES);
        const unsigned sequence_mask=rate==OL_POOL_RATE?31u:255u;
        if(s.np && (((unsigned)p.sequence-s.last_packet.sequence)&sequence_mask)!=1)s.packet_discontinuities++;
        s.last_packet=p;if(s.np<s.packet_cap)packet_rows[s.np++]=p;else s.packet_overflow++;
        if(!scanning){s.route_packets++;s.route_last_us=decoded_at_us;
            s.amplitude_current=s.amplitude_current>0?.75f*s.amplitude_current+.25f*frame.amplitude_counts:frame.amplitude_counts;}
    }
    s.decoding=false;if(scanning)finish_verified_locked(decoded_at_us);portEXIT_CRITICAL(&mux);
}
void optical_link_imu(const navigation_frame_t *r) {
    if(!r)return;
    uint64_t t=(r->flags&NAV_FRAME_TIMEBASE_READY)&&r->board_time_us?r->board_time_us:r->fifo_read_us;
    portENTER_CRITICAL(&mux);advance_locked((uint64_t)esp_timer_get_time());
    if(live(s.phase) && s.end && t>=s.begin && t<s.end) {
        if(s.ni>=s.imu_cap)s.imu_overflow++;
        else {if(!(r->flags&NAV_FRAME_TIMEBASE_READY)||!r->board_time_us)s.imu_unmapped++;
            if(s.ni && r->seq!=imu_rows[s.ni-1].seq+1)s.imu_discontinuities++;
            imu_row *o=&imu_rows[s.ni++];o->seq=r->seq;o->board_us=r->board_time_us;o->sensor_us=r->sensor_time_us;o->dt=r->dt_us;o->flags=r->flags;
            memcpy(o->accel,r->accel_mps2,12);memcpy(o->gyro,r->gyro_rps,12);memcpy(o->raw_accel,r->raw_accel_mps2,12);memcpy(o->raw_gyro,r->raw_gyro_rps,12);memcpy(o->q,r->attitude_quaternion,16);}
    }portEXIT_CRITICAL(&mux);
}
void optical_link_depth(uint64_t us,uint32_t seq,int32_t pressure,int32_t temp,uint32_t d1,uint32_t d2) {
    portENTER_CRITICAL(&mux);advance_locked((uint64_t)esp_timer_get_time());
    if(live(s.phase) && s.end && us>=s.begin && us<s.end) {
        if(s.nd>=s.depth_cap)s.depth_overflow++;
        else {if(s.nd && seq!=depth_rows[s.nd-1].seq+1)s.depth_discontinuities++;depth_rows[s.nd++]=(depth_row){us,seq,pressure,temp,d1,d2,0};}
    }portEXIT_CRITICAL(&mux);
}

static const char *start_run(uint32_t delay,uint32_t duration,uint32_t eye,uint32_t channel,
                             uint32_t rate,bool eq,float amp,bool auto_select,uint32_t rescan_interval,uint32_t switch_margin,bool interleaved,unsigned crc_bits) {
    void *arena;size_t bytes;
    if(ota_update_is_busy())return "OTA active";
    if(!ota_update_boot_confirmed())return "boot not confirmed";
    if(optical_link_busy())return "previous session retained";
    optical_snapshot_t eyes;optical_eye_get(&eyes);
    if(!eyes.started||eyes.paused||eyes.eyes[0].capture_kind||eyes.eyes[1].capture_kind)return "optical sampler unavailable or calibrating";
    if(!navigation_pool_borrow(&arena,&bytes))return "navigation pool unavailable or prior record retained";
    size_t nr=2100u*duration,ni=848u*duration+2,nd=52u*duration+2;
    size_t used=nr*sizeof(*raw_rows)+ni*sizeof(*imu_rows)+nd*sizeof(*depth_rows)+RESCAN_CAPACITY*sizeof(*rescan_rows);
    if(bytes<used+sizeof(*packet_rows)){navigation_pool_release();return "insufficient pool";}
    raw_rows=arena;imu_rows=(imu_row *)(raw_rows+nr);depth_rows=(depth_row *)(imu_rows+ni);
    rescan_rows=(rescan_row *)(depth_rows+nd);packet_rows=(packet_row *)(rescan_rows+RESCAN_CAPACITY);
    ol_decoder_init_crc(&dec,rate,eq,amp,crc_bits);
    uint64_t now=(uint64_t)esp_timer_get_time();
    portENTER_CRITICAL(&mux);
    memset(&s,0,sizeof(s));s.id=++next_id;if(!s.id)s.id=++next_id;
    s.generation=new_generation();
    s.phase=auto_select?SCANNING:LOCKING;s.restored=true;s.delay=delay;s.duration=duration;
    s.eye=eye;s.channel=channel;s.rate=rate;s.crc_bits=crc_bits;s.equalize=eq;s.min_amp=amp;s.auto_select=auto_select;
    s.rescan_interval=rescan_interval;s.switch_margin=switch_margin;
    s.interleaved=interleaved;s.scan_stage=interleaved?SCAN_FAST_ALL:SCAN_FULL;s.scan_origin=s.scan_stage;
    s.accepted=now;s.setup_deadline=now+SCAN_IO_TIMEOUT_US;s.reset_decoder=true;
    /* Three complete packet periods allow two CRC packets at any start phase.
     * Reserve another 100 ms for phase fit and sampling jitter, plus settling. */
    s.verify_window=3*packet_period_us(rate)+100000;
    if(rate==OL_POOL_RATE)s.verify_window+=350000;
    s.scan_window=interleaved?OL_STRENGTH_WINDOW_US:s.verify_window;
    s.raw_cap=nr;s.imu_cap=ni;s.depth_cap=nd;s.packet_cap=(bytes-used)/sizeof(*packet_rows);
    portEXIT_CRITICAL(&mux);return NULL;
}

static run_t snapshot(void){run_t copy;portENTER_CRITICAL(&mux);copy=s;portEXIT_CRITICAL(&mux);return copy;}
static esp_err_t fail(httpd_req_t *r,const char *code,const char *msg){httpd_resp_set_status(r,code);return httpd_resp_sendstr(r,msg);}
static esp_err_t status(httpd_req_t *r) {
    optical_link_tick((uint64_t)esp_timer_get_time());run_t x=snapshot();char device[13];navigation_device_id(device);
    cJSON *o=cJSON_CreateObject();if(!o)return httpd_resp_send_500(r);
#define NUM(k,v) cJSON_AddNumberToObject(o,k,(double)(v))
    cJSON_AddStringToObject(o,"protocol","optical_link_v1");cJSON_AddStringToObject(o,"device_id",device);
    NUM("boot_id",navigation_board_boot_id());NUM("session_id",x.id);NUM("generation",x.generation);
    const char *states[]={"idle","scanning","locking","countdown","recording","frozen"};
    cJSON_AddStringToObject(o,"state",states[x.phase]);
    cJSON_AddStringToObject(o,"scope","PSRAM volatile; power loss erases recording");
    cJSON_AddStringToObject(o,"reason",x.reason);cJSON_AddBoolToObject(o,"sampler_ready",x.ready);cJSON_AddBoolToObject(o,"sampler_restored",x.restored);
    cJSON_AddBoolToObject(o,"decoder_inflight",x.decoding);NUM("delay_s",x.delay);NUM("duration_s",x.duration);NUM("eye",x.eye);NUM("channel",x.channel);NUM("bitrate",x.rate);
    cJSON_AddBoolToObject(o,"equalize",x.equalize);NUM("min_amplitude_counts",x.min_amp);NUM("begin_us",x.begin);NUM("end_us",x.end);
    cJSON_AddBoolToObject(o,"auto_select_supported",true);cJSON_AddBoolToObject(o,"auto_select",x.auto_select);
    cJSON_AddBoolToObject(o,"channel_locked",x.locked);cJSON_AddBoolToObject(o,"scan_restore_pending",x.switch_pending);
    cJSON_AddBoolToObject(o,"periodic_rescan_supported",true);cJSON_AddBoolToObject(o,"rescan_active",x.rescanning);
    cJSON_AddBoolToObject(o,"fast_scan_supported",true);
    cJSON_AddBoolToObject(o,"crc8_supported",true);NUM("crc_bits",x.crc_bits);
    if(x.rate){NUM("frame_bytes",ol_frame_bytes_for_crc(x.rate,x.crc_bits));NUM("packet_period_ms",ol_period_ms_for_crc(x.rate,x.crc_bits));}
    cJSON_AddStringToObject(o,"scan_mode",x.interleaved?"interleaved":"full");
    const char *scan_stages[]={"full_crc_scan","strength_sweep","strength_probe","candidate_verification"};
    cJSON_AddStringToObject(o,"scan_stage",scan_stages[x.scan_stage]);
    NUM("fast_probe_ms",OL_STRENGTH_WINDOW_US/1000);NUM("verify_window_ms",x.verify_window/1000);
    NUM("current_strength",x.strength_current);NUM("probe_reference_strength",x.strength_reference);
    NUM("scan_channels_target",x.scan_origin==SCAN_FAST_ONE?1:8);
    NUM("rescan_interval_s",x.rescan_interval);NUM("switch_margin_pct",x.switch_margin);
    NUM("rescan_count",x.rescan_count);NUM("next_rescan_us",x.next_rescan);NUM("rescan_total_us",x.rescan_total_us);
    cJSON_AddStringToObject(o,"decoder_counters_scope","since_current_route_configuration");
    NUM("accepted_us",x.accepted);NUM("locked_us",x.locked_us);NUM("frozen_us",x.frozen_us);
    NUM("scan_channels_completed",x.scanned);NUM("scan_channel_index",x.scan_index);
    NUM("scan_min_packets",SCAN_MIN_PACKETS);NUM("scan_window_ms",x.scan_window/1000);NUM("scan_settle_ms",SCAN_SETTLE_US/1000);
    NUM("scan_deadline_us",x.scan_deadline);
    uint64_t now=x.phase==FROZEN?x.frozen_us:(uint64_t)esp_timer_get_time();
    uint64_t last=x.route_last_us?x.route_last_us:(x.locked_us>x.begin?x.locked_us:x.begin);
    bool lost=x.locked && now>=x.begin && now>=last && now-last>3*packet_period_us(x.rate);
    cJSON_AddBoolToObject(o,"signal_lost",lost);
    cJSON_AddBoolToObject(o,"current_packet_available",x.locked && x.ready && x.route_packets && !lost && !x.rescanning);
    if(x.rate) {
        uint64_t budget=(x.auto_select?SCAN_CHANNELS*(x.verify_window+SCAN_SETTLE_US+2ULL*SCAN_IO_TIMEOUT_US+
            (x.interleaved?OL_STRENGTH_WINDOW_US+SCAN_SETTLE_US+2ULL*SCAN_IO_TIMEOUT_US:0)):0)+
            SCAN_IO_TIMEOUT_US+(x.delay+x.duration)*1000000ULL+15000000;
        NUM("recommended_tx_lease_s",(budget+999999)/1000000);
    }
    cJSON *history=cJSON_AddArrayToObject(o,"rescan_history");
    if(!history){cJSON_Delete(o);return httpd_resp_send_500(r);}
    for(unsigned i=0;i<x.rescan_count;i++) {
        /* Completed rows are immutable until this session is released. */
        const rescan_row *p=&rescan_rows[i];cJSON *row=cJSON_CreateObject();
        if(!row){cJSON_Delete(o);return httpd_resp_send_500(r);}cJSON_AddItemToArray(history,row);
        cJSON_AddNumberToObject(row,"begin_us",p->begin);cJSON_AddNumberToObject(row,"end_us",p->end);
        cJSON_AddNumberToObject(row,"previous_route",p->previous_route);
        cJSON_AddNumberToObject(row,"selected_route",p->selected_route);
        const char *result=p->outcome==RESCAN_SWITCHED?"switched":p->outcome==RESCAN_HELD?"held_by_margin":
                           p->outcome==RESCAN_NO_SIGNAL?"no_qualified_signal":p->outcome==RESCAN_PROBED?"probe_kept_route":
                           p->outcome==RESCAN_REJECTED?"candidate_rejected":"interrupted";
        cJSON_AddStringToObject(row,"result",result);cJSON_AddStringToObject(row,"trigger",p->from_loss?"signal_loss":"periodic");
        cJSON_AddStringToObject(row,"kind",scan_stages[p->kind]);
        cJSON *routes=cJSON_AddArrayToObject(row,"routes");
        if(!routes){cJSON_Delete(o);return httpd_resp_send_500(r);}
        for(unsigned j=0;j<SCAN_CHANNELS;j++) {
            cJSON *route=cJSON_CreateObject();if(!route){cJSON_Delete(o);return httpd_resp_send_500(r);}
            cJSON_AddItemToArray(routes,route);cJSON_AddNumberToObject(route,"route",j);
            cJSON_AddNumberToObject(route,"packets",p->packets[j]);cJSON_AddNumberToObject(route,"amplitude_counts",p->amplitude[j]);
            cJSON_AddBoolToObject(route,"qualified",(p->qualified_mask&(1u<<j))!=0);
            cJSON_AddNumberToObject(route,"probe_strength",p->strength[j]);
            cJSON_AddBoolToObject(route,"probe_valid",(p->probed_mask&(1u<<j))!=0);
        }
    }
    cJSON *scans=cJSON_AddArrayToObject(o,"scan_results");
    if(!scans){cJSON_Delete(o);return httpd_resp_send_500(r);}
    if(x.auto_select)for(unsigned i=0;i<SCAN_CHANNELS;i++) {
        const scan_row *p=&x.scan[i];cJSON *row=cJSON_CreateObject();
        if(!row){cJSON_Delete(o);return httpd_resp_send_500(r);}
        cJSON_AddItemToArray(scans,row);
        cJSON_AddNumberToObject(row,"eye",i/4);cJSON_AddNumberToObject(row,"channel",i%4);
        cJSON_AddStringToObject(row,"result",p->result[0]?p->result:(i==x.scan_index&&x.phase==SCANNING?"scanning":"pending"));
        cJSON_AddBoolToObject(row,"qualified",p->qualified);
        cJSON_AddBoolToObject(row,"selected",x.locked && x.eye==i/4 && x.channel==i%4);
        cJSON_AddNumberToObject(row,"begin_us",(double)p->begin);cJSON_AddNumberToObject(row,"end_us",(double)p->end);
        cJSON_AddNumberToObject(row,"samples",p->samples);cJSON_AddNumberToObject(row,"packets",p->packets);
        cJSON_AddNumberToObject(row,"probe_samples",p->probe_samples);cJSON_AddNumberToObject(row,"probe_strength",p->strength);
        cJSON_AddBoolToObject(row,"probe_valid",p->probe_valid);
        cJSON_AddNumberToObject(row,"near_rail_flags",p->rails);cJSON_AddNumberToObject(row,"counter_gap_flags",p->gaps);
        cJSON_AddNumberToObject(row,"timing_gap_flags",p->timing_gaps);
        cJSON_AddNumberToObject(row,"decoder_short_gaps",p->short_gaps);
        cJSON_AddNumberToObject(row,"decoder_resets",p->decoder_resets);
        cJSON_AddNumberToObject(row,"header_candidates",p->header_candidates);
        cJSON_AddNumberToObject(row,"crc_failures",p->crc_failures);
        cJSON_AddNumberToObject(row,"amplitude_counts",p->packets?p->amplitude_sum/p->packets:0);
        cJSON_AddNumberToObject(row,"header_error",p->packets?p->error_sum/p->packets:0);
    }
    cJSON_AddBoolToObject(o,"pool_xy_supported",true);
    cJSON_AddBoolToObject(o,"packet_ready_time_available",x.rate==OL_POOL_RATE);
    cJSON_AddBoolToObject(o,"source_time_available",x.rate!=OL_POOL_RATE);
    NUM("raw_count",x.nr);NUM("imu_count",x.ni);NUM("depth_count",x.nd);NUM("packets_count",x.np);
    NUM("raw_size",sizeof(optical_link_raw_record_t));NUM("imu_size",sizeof(imu_row));NUM("depth_size",sizeof(depth_row));NUM("packets_size",sizeof(packet_row));
    NUM("raw_overflow",x.raw_overflow);NUM("imu_overflow",x.imu_overflow);NUM("depth_overflow",x.depth_overflow);NUM("packets_overflow",x.packet_overflow);
    NUM("counter_gap_flags",x.flag_gap);NUM("timing_gap_flags",x.flag_timing);NUM("near_rail_flags",x.flag_rail);
    NUM("decoder_counter_gaps",x.decoder_gap);NUM("decoder_timing_gaps",x.decoder_timing);
    NUM("decoder_short_gaps",x.short_gaps);NUM("decoder_resets",x.decoder_resets);
    NUM("crc_failures",x.crc_fail);NUM("duplicates",x.duplicates);NUM("header_candidates",x.header_candidates);
    NUM("pool_threshold_rescues",x.pool_threshold_rescues);NUM("pool_header_rescues",x.pool_header_rescues);
    NUM("pool_ambiguous_candidates",x.pool_ambiguous_candidates);
    NUM("pool_vote_rejects",x.pool_vote_rejects);
    NUM("pool_continuity_rejects",x.pool_continuity_rejects);
    NUM("decoder_calls",x.decoder_calls);NUM("decoder_total_us",x.decoder_total_us);NUM("decoder_max_us",x.decoder_max_us);
    NUM("decoder_mean_us",x.decoder_calls?(double)x.decoder_total_us/x.decoder_calls:0);
    NUM("imu_unmapped",x.imu_unmapped);NUM("imu_discontinuities",x.imu_discontinuities);NUM("depth_discontinuities",x.depth_discontinuities);NUM("packet_discontinuities",x.packet_discontinuities);
    NUM("first_raw_us",x.first_raw);NUM("last_raw_us",x.last_raw);
    NUM("real_sample_rate_hz",x.nr>1 && x.last_raw>x.first_raw ? (double)(x.nr-1)*1000000.0/(double)(x.last_raw-x.first_raw):0);
    if(x.np){cJSON *p=cJSON_AddObjectToObject(o,"last_packet");cJSON_AddNumberToObject(p,"sequence",x.last_packet.sequence);
        if(x.rate!=OL_POOL_RATE)cJSON_AddNumberToObject(p,"source_ms16",x.last_packet.source_ms);
        cJSON_AddNumberToObject(p,"x_cm",x.last_packet.x_mm/10.0);cJSON_AddNumberToObject(p,"y_cm",x.last_packet.y_mm/10.0);
        cJSON_AddBoolToObject(p,"test",x.last_packet.test);cJSON_AddNumberToObject(p,"start_us",x.last_packet.start_us);cJSON_AddNumberToObject(p,"end_us",x.last_packet.end_us);
        if(x.rate==OL_POOL_RATE)cJSON_AddNumberToObject(p,"ready_us",x.last_packet.end_us+x.last_packet.decode_delay_us);}
#undef NUM
    char *json=cJSON_PrintUnformatted(o);cJSON_Delete(o);if(!json)return httpd_resp_send_500(r);
    httpd_resp_set_type(r,"application/json");httpd_resp_set_hdr(r,"Cache-Control","no-store");esp_err_t err=httpd_resp_sendstr(r,json);free(json);return err;
}
static bool u32(const cJSON *x,uint32_t lo,uint32_t hi,uint32_t *v){if(!cJSON_IsNumber(x)||!isfinite(x->valuedouble)||x->valuedouble<lo||x->valuedouble>hi||floor(x->valuedouble)!=x->valuedouble)return false;*v=(uint32_t)x->valuedouble;return true;}
static bool keys_ok(const cJSON *o,const char *const *keys,size_t n) {
    if(!cJSON_IsObject(o))return false;
    for(const cJSON *a=o->child;a;a=a->next){bool found=false;if(!a->string)return false;
        for(size_t i=0;i<n;i++)if(!strcmp(a->string,keys[i]))found=true;
        if(!found)return false;
        for(const cJSON *b=a->next;b;b=b->next)if(b->string&&!strcmp(a->string,b->string))return false;
    }return true;
}
static esp_err_t post(httpd_req_t *req) {
    char buf[512],device[13];if(!req->content_len||req->content_len>=sizeof(buf))return fail(req,"400 Bad Request","invalid body size");
    size_t n=0;while(n<req->content_len){int k=httpd_req_recv(req,buf+n,req->content_len-n);if(k<=0)return ESP_FAIL;n+=k;}buf[n]=0;
    if(memchr(buf,0,n))return fail(req,"400 Bad Request","invalid body");
    cJSON *o=cJSON_ParseWithOpts(buf,NULL,true);const char *const keys[]={"action","device_id","boot_id","session_id","delay_s","duration_s","eye","channel","bitrate","equalize","min_amplitude_counts","auto_select","rescan_interval_s","switch_margin_pct","scan_mode","crc_bits"};
    if(!o||!keys_ok(o,keys,sizeof(keys)/sizeof(*keys))){cJSON_Delete(o);return fail(req,"400 Bad Request","invalid fields");}
    const cJSON *a=cJSON_GetObjectItemCaseSensitive(o,"action"),*d=cJSON_GetObjectItemCaseSensitive(o,"device_id");uint32_t boot,id;
    navigation_device_id(device);run_t x=snapshot();
    if(!cJSON_IsString(a)||!cJSON_IsString(d)||!device[0]||strcmp(d->valuestring,device)||
       !u32(cJSON_GetObjectItemCaseSensitive(o,"boot_id"),1,UINT32_MAX,&boot)||boot!=navigation_board_boot_id()||
       !u32(cJSON_GetObjectItemCaseSensitive(o,"session_id"),0,UINT32_MAX,&id)||id!=x.id) {cJSON_Delete(o);return fail(req,"409 Conflict","identity or session mismatch");}
    const char *err=NULL;bool bad=false;
    if(!strcmp(a->valuestring,"start")){
        uint32_t delay=30,duration=60,eye=0,channel=0,rate=50;bool eq=false,auto_select=true;float amp=64;
        const cJSON *v;
#define OPTIONAL_INT(name,target,lo,hi) do{v=cJSON_GetObjectItemCaseSensitive(o,name);if(v&&!u32(v,lo,hi,&target))bad=true;}while(0)
        OPTIONAL_INT("delay_s",delay,0,120);OPTIONAL_INT("duration_s",duration,1,60);OPTIONAL_INT("bitrate",rate,1,500);
#undef OPTIONAL_INT
        eq=rate==OL_POOL_RATE;
        uint32_t crc_bits=rate==OL_POOL_RATE?8:16;
        v=cJSON_GetObjectItemCaseSensitive(o,"crc_bits");
        if(v&&!u32(v,8,16,&crc_bits))bad=true;
        if(!ol_crc_bits_valid(rate,crc_bits))bad=true;
        const cJSON *eye_arg=cJSON_GetObjectItemCaseSensitive(o,"eye"),*channel_arg=cJSON_GetObjectItemCaseSensitive(o,"channel");
        if(eye_arg||channel_arg) {
            auto_select=false;
            if(!u32(eye_arg,0,1,&eye)||!u32(channel_arg,0,3,&channel))bad=true;
        }
        v=cJSON_GetObjectItemCaseSensitive(o,"auto_select");
        if(v){if(!cJSON_IsBool(v))bad=true;else auto_select=cJSON_IsTrue(v);}
        if((auto_select&&(eye_arg||channel_arg))||(!auto_select&&(!eye_arg||!channel_arg))||!ol_rate_valid(rate))bad=true;
        bool interleaved=auto_select && rate==OL_POOL_RATE;
        v=cJSON_GetObjectItemCaseSensitive(o,"scan_mode");
        if(v) {
            if(!cJSON_IsString(v))bad=true;
            else if(!strcmp(v->valuestring,"full"))interleaved=false;
            else if(!strcmp(v->valuestring,"interleaved"))interleaved=true;
            else bad=true;
        }
        if(interleaved && (!auto_select || rate!=OL_POOL_RATE))bad=true;
        uint32_t rescan_interval=auto_select && rate==OL_POOL_RATE?(interleaved?2:10):0,switch_margin=20;
        v=cJSON_GetObjectItemCaseSensitive(o,"rescan_interval_s");if(v&&!u32(v,0,3600,&rescan_interval))bad=true;
        v=cJSON_GetObjectItemCaseSensitive(o,"switch_margin_pct");if(v&&!u32(v,0,100,&switch_margin))bad=true;
        if(rescan_interval && !auto_select)bad=true;
        v=cJSON_GetObjectItemCaseSensitive(o,"equalize");if(v){if(!cJSON_IsBool(v))bad=true;else eq=cJSON_IsTrue(v);}
        v=cJSON_GetObjectItemCaseSensitive(o,"min_amplitude_counts");if(v){if(!cJSON_IsNumber(v)||!isfinite(v->valuedouble)||v->valuedouble<=0||v->valuedouble>3.4e38)bad=true;else {amp=(float)v->valuedouble;if(!isfinite(amp)||amp<=0)bad=true;}}
        if(!bad)err=start_run(delay,duration,eye,channel,rate,eq,amp,auto_select,rescan_interval,switch_margin,interleaved,crc_bits);
    } else if(!strcmp(a->valuestring,"stop")||!strcmp(a->valuestring,"release")){
        const char *const control_keys[]={"action","device_id","boot_id","session_id"};
        if(!keys_ok(o,control_keys,4))bad=true;
        else if(!strcmp(a->valuestring,"stop")){portENTER_CRITICAL(&mux);if(live(s.phase))freeze_locked("operator_stop");else err="not active";portEXIT_CRITICAL(&mux);}
        else {portENTER_CRITICAL(&mux);if(s.phase!=FROZEN||!s.restored||s.decoding)err="not frozen or ADC not restored";
            else {uint32_t previous=s.id;memset(&s,0,sizeof(s));s.id=previous;}portEXIT_CRITICAL(&mux);if(!err)navigation_pool_release();}
    } else bad=true;
    cJSON_Delete(o);if(bad)return fail(req,"400 Bad Request","invalid action parameters");if(err)return fail(req,"409 Conflict",err);return status(req);
}
static bool parse_num(const char *p,uint32_t *v){if(!*p)return false;uint64_t n=0;for(;*p;p++){if(*p<'0'||*p>'9')return false;n=n*10+(*p-'0');if(n>UINT32_MAX)return false;}*v=n;return true;}
static esp_err_t get(httpd_req_t *r) {
    if(!httpd_req_get_url_query_len(r))return status(r);
    char q[192],part[16]="",device_query[13]="";uint32_t boot=0,id=0,offset=0,limit=0;unsigned mask=0;
    if(httpd_req_get_url_query_str(r,q,sizeof(q))!=ESP_OK)return fail(r,"400 Bad Request","invalid query");
    char *p=q;while(*p){char *next=strchr(p,'&');if(next)*next++=0;char *eq=strchr(p,'=');if(!eq||strchr(eq+1,'='))return fail(r,"400 Bad Request","invalid query");*eq++=0;
        unsigned bit=0;if(!strcmp(p,"part")){bit=1;if(strlen(eq)>=sizeof(part))return fail(r,"400 Bad Request","invalid part");strcpy(part,eq);}
        else if(!strcmp(p,"boot_id")){bit=2;if(!parse_num(eq,&boot))return fail(r,"400 Bad Request","invalid boot");}
        else if(!strcmp(p,"session_id")){bit=4;if(!parse_num(eq,&id))return fail(r,"400 Bad Request","invalid session");}
        else if(!strcmp(p,"offset")){bit=8;if(!parse_num(eq,&offset))return fail(r,"400 Bad Request","invalid offset");}
        else if(!strcmp(p,"limit")){bit=16;if(!parse_num(eq,&limit))return fail(r,"400 Bad Request","invalid limit");}
        else if(!strcmp(p,"device_id")){bit=32;if(strlen(eq)!=12)return fail(r,"400 Bad Request","invalid device");memcpy(device_query,eq,13);}
        else return fail(r,"400 Bad Request","unknown query field");
        if(mask&bit)return fail(r,"400 Bad Request","duplicate query field");
        mask|=bit;if(!next)break;if(!*next)return fail(r,"400 Bad Request","invalid query");p=next;
    }
    if(mask!=63||!limit||limit>512)return fail(r,"400 Bad Request","invalid page");
    char device[13];navigation_device_id(device);
    if(strcmp(device_query,device))return fail(r,"409 Conflict","device mismatch");
    run_t x=snapshot();if(x.phase!=FROZEN||x.decoding||!id||id!=x.id||boot!=navigation_board_boot_id())return fail(r,"409 Conflict","session not frozen or changed");
    const void *base;uint32_t count;size_t size;
    if(!strcmp(part,"raw")){base=raw_rows;count=x.nr;size=sizeof(*raw_rows);}
    else if(!strcmp(part,"packets")){base=packet_rows;count=x.np;size=sizeof(*packet_rows);}
    else if(!strcmp(part,"imu")){base=imu_rows;count=x.ni;size=sizeof(*imu_rows);}
    else if(!strcmp(part,"depth")){base=depth_rows;count=x.nd;size=sizeof(*depth_rows);}
    else return fail(r,"400 Bad Request","invalid part");
    if(offset>=count)return fail(r,"400 Bad Request","invalid offset");
    count-=offset;if(count>limit)count=limit;
    char identity[160];
    snprintf(identity,sizeof(identity),"1,%s,%" PRIu32 ",%" PRIu32 ",%s,%" PRIu32 ",%" PRIu32,device,boot,id,part,offset,count);
    httpd_resp_set_type(r,"application/octet-stream");httpd_resp_set_hdr(r,"Cache-Control","no-store");httpd_resp_set_hdr(r,"X-Optical-Link-Page",identity);
    return httpd_resp_send(r,(const char*)base+(size_t)offset*size,(size_t)count*size);
}
esp_err_t optical_link_http_register(httpd_handle_t server){const httpd_uri_t a={.uri="/api/optical-link",.method=HTTP_GET,.handler=get},b={.uri="/api/optical-link",.method=HTTP_POST,.handler=post};esp_err_t e=httpd_register_uri_handler(server,&a);return e==ESP_OK?httpd_register_uri_handler(server,&b):e;}
