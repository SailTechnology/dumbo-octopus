/* Both production C endpoints separated by an independent two-RC channel.
 * The decoder sees no command payloads, only ADC counts and receiver time. */
#include "optical_link_decoder.h"
#include "beacon_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void exercise(unsigned rate,bool test)
{
    beacon_core_t tx;beacon_core_init(&tx);
    beacon_core_tick(&tx,1000);
    beacon_command_t start={.action=BEACON_OPT_START,.bitrate=rate,.lease_ms=120000,
        .expiry_ms=5000,.optical_channel=3,.optical_test=test,.offline=true};
    assert(beacon_core_apply(&tx,&start)==BEACON_OK);
    ol_decoder_t rx;ol_decoder_init(&rx,rate,rate>=100,64);
    uint64_t now=1000,next_tick=1500,next_sample=1517,next_update=1000;
    uint64_t end=now+6ULL*tx.optical_period_ms*1000+50000;
    double a=0,b=0;unsigned received=0,update=0;uint8_t counter=245,last_seq=0;
    while(now<end) {
        if(!test && now>=next_update) {
            /* Alternating values make mixed coordinates/source times visible. */
            beacon_command_t c={.action=BEACON_OPT_UPDATE,.source_ms16=(uint16_t)update,
                .x_mm=(uint16_t)(1000+update),.y_mm=(uint16_t)(60000-update)};
            assert(beacon_core_apply(&tx,&c)==BEACON_OK);
            next_update=now+200000;++update;
        }
        if(now==next_tick) {beacon_core_tick(&tx,now);next_tick+=500;}
        if(now==next_sample) {
            ol_decoded_t out;counter++;
            int32_t raw=(int32_t)llround(2700000-100000*b);
            if(ol_decoder_feed(&rx,now,raw,counter,&out)) {
                assert(out.packet.test==test);
                if(received)assert((uint8_t)(out.packet.sequence-last_seq)==1);
                last_seq=out.packet.sequence;++received;
                if(test) {
                    assert(out.packet.x_mm==1000+out.packet.sequence);
                    assert(out.packet.y_mm==2000+out.packet.sequence);
                } else {
                    assert(out.packet.x_mm==1000+out.packet.source_ms);
                    assert(out.packet.y_mm==60000-out.packet.source_ms);
                }
            }
            next_sample+=503+(counter%31); /* sampling clock independent of TX */
        }
        uint64_t step=25;
        if(next_tick-now<step)step=next_tick-now;
        if(next_sample-now<step)step=next_sample-now;
        assert(step);
        double input=(tx.light_mask&(1u<<3))?1:0,old=a;
        double e1=exp(-(double)step/1034),e2=exp(-(double)step/3300);
        a=input+(a-input)*e1;
        b=input+(b-input)*e2+(old-input)*1034./(1034.-3300.)*(e1-e2);
        now+=step;
    }
    printf("production TX -> RC -> production RX: %u bit/s %s = %u packets\n",rate,test?"test":"live",received);
    assert(received==6);
    beacon_core_stop(&tx,BEACON_STOP_COMMAND);assert(tx.light_mask==0);
}
static void exercise_pool(unsigned crc_bits,bool test,unsigned offset)
{
    enum { N=40 };
    beacon_core_t tx;beacon_core_init(&tx);beacon_core_tick(&tx,1000);
    beacon_command_t start={.action=BEACON_OPT_START,.bitrate=400,.crc_bits=crc_bits,.lease_ms=120000,
        .expiry_ms=1000,.optical_channel=3,.optical_test=test,.offline=true};
    assert(beacon_core_apply(&tx,&start)==BEACON_OK);
    ol_decoder_t rx;ol_decoder_init_crc(&rx,400,true,64,crc_bits);
    uint64_t now=1000,next_tick=1500,next_sample=1517+offset,next_update=1000;
    uint64_t end=now+(uint64_t)N*tx.optical_period_ms*1000+400000;
    double a=0,b=0;unsigned received=0,update=0,last_input=0;uint8_t counter=245,last_seq=0;
    while(now<end) {
        if(!test && tx.optical_active && now>=next_update) {
            beacon_command_t c={.action=BEACON_OPT_UPDATE,.source_ms16=(uint16_t)update,
                .x_mm=(uint16_t)(1000+update*37),.y_mm=(uint16_t)(7000-update*17)};
            assert(beacon_core_apply(&tx,&c)==BEACON_OK);
            next_update=now+200000;++update;
        }
        if(now==next_tick) {
            beacon_core_tick(&tx,now);next_tick+=500;
            if(tx.optical_sent>=N)beacon_core_stop(&tx,BEACON_STOP_COMMAND);
        }
        if(now==next_sample) {
            ol_decoded_t out;counter++;
            int32_t raw=(int32_t)llround(2700000-100000*b+12*sin(now*.017));
            if(ol_decoder_feed(&rx,now,raw,counter,&out)) {
                assert(out.packet.test==test && out.packet.source_ms==0);
                assert(out.end_us-out.start_us==ol_frame_bytes_for_crc(400,crc_bits)*20000u);
                if(received)assert(((out.packet.sequence-last_seq)&31)==1);
                last_seq=out.packet.sequence;++received;
                if(test) {
                    unsigned i=out.packet.x_mm-1000;
                    assert(i<N && out.packet.y_mm==2000+i && out.packet.sequence==(i&31));
                } else {
                    assert(out.packet.x_mm>=1000 && (out.packet.x_mm-1000)%37==0);
                    unsigned i=(out.packet.x_mm-1000)/37;
                    assert(i<update && i>=last_input && out.packet.y_mm==7000-i*17);last_input=i;
                }
            }
            next_sample+=503+(counter%31);
        }
        uint64_t step=25;if(next_tick-now<step)step=next_tick-now;if(next_sample-now<step)step=next_sample-now;
        assert(step);
        double input=(tx.light_mask&(1u<<3))?1:0,old=a;
        double e1=exp(-(double)step/1034),e2=exp(-(double)step/3300);
        a=input+(a-input)*e1;b=input+(b-input)*e2+(old-input)*1034./(1034.-3300.)*(e1-e2);
        now+=step;
    }
    printf("production TX -> RC -> RX: 400 bit/s CRC%u %s offset=%u: %u/%u packets (cold acquisition included)\n",
        crc_bits,test?"test":"live",offset,received,N);
    assert(received>=N-3 && received<=N && !tx.light_mask);
}
int main(void)
{
    const unsigned rates[]={25,50,100,125,250,500};
    for(unsigned i=0;i<sizeof(rates)/sizeof(rates[0]);i++) {
        exercise(rates[i],true);exercise(rates[i],false);
    }
    for(unsigned crc=8;crc<=16;crc+=8)for(unsigned offset=0;offset<1600;offset+=731) {
        exercise_pool(crc,true,offset);exercise_pool(crc,false,offset);
    }
    puts("PASS: both production endpoints, legacy bitrates plus pool CRC8/16, polarity, sequence wrap, whole-packet updates (channel MODEL only)");
    return 0;
}
