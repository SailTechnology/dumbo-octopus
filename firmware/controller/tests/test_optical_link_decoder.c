#include "optical_link_decoder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned rng=98123;
static double uniform(void){rng=1664525*rng+1013904223;return (rng>>8)/16777216.;}
static double noise(void){double x=-6;for(unsigned k=0;k<12;k++)x+=uniform();return x;}

static void protocol(void) {
    assert(ol_crc16((const uint8_t*)"123456789",9)==0x29b1);
    for(unsigned trial=0;trial<512;trial++) {
        ol_packet_t p={.sequence=(uint8_t)trial,.source_ms=(uint16_t)(trial*811),
            .x_mm=(uint16_t)(trial*97),.y_mm=(uint16_t)(trial*321),.test=trial&1};
        uint8_t wire[OL_FRAME_BYTES];ol_encode(&p,wire);ol_balance(wire);
        unsigned ones=0;for(unsigned i=0;i<OL_FRAME_BITS;i++)ones+=(wire[i/8]>>(7-i%8))&1;
        assert(ones<=OL_FRAME_BITS/2);
        ol_packet_t q;assert(ol_decode(wire,&q));
        assert(q.sequence==p.sequence && q.source_ms==p.source_ms && q.x_mm==p.x_mm && q.y_mm==p.y_mm && q.test==p.test);
        for(unsigned i=0;i<OL_FRAME_BITS;i++) {
            wire[i/8]^=(uint8_t)(1u<<(i%8));assert(!ol_decode(wire,&q));wire[i/8]^=(uint8_t)(1u<<(i%8));
        }
    }
}

/* Independently integrate two continuous first-order RC states at <=25 us.
 * Frame payloads are only supplied to the emitter and compared after decoding.
 * Receiver sees only noisy ADC samples, counters and its own timestamps. */
static unsigned channel_test(unsigned rate,bool eq,bool disturbed) {
    enum{N=12};uint8_t tx[N][OL_FRAME_BYTES];ol_packet_t expected[N];
    const uint64_t bit=1000000/rate,period=OL_FRAME_BITS*bit+24000;
    const uint64_t origin=13793,total=origin+N*period+period;
    for(unsigned i=0;i<N;i++) {
        expected[i]=(ol_packet_t){.sequence=i,.source_ms=(uint16_t)(65500+i*period/1000),
            .x_mm=(uint16_t)(917+i*123),.y_mm=(uint16_t)(19811-i*173),.test=i&1};
        ol_encode(&expected[i],tx[i]);ol_balance(tx[i]);
    }
    if(disturbed)tx[3][5]^=0x20; /* on-air bit error, original CRC retained */
    ol_decoder_t d;ol_decoder_init(&d,rate,eq,64);
    double v1=0,v2=0;uint64_t tick=0,next=503;uint8_t counter=239;unsigned received=0;bool seen[N]={false};
    while(tick<total) {
        uint64_t step=next-tick;if(step>25)step=25;
        double u=0;
        if(tick>=origin) {
            uint64_t elapsed=tick-origin;unsigned f=elapsed/period,b=(elapsed%period)/bit;
            if(f<N && b<OL_FRAME_BITS)u=(tx[f][b/8]>>(7-b%8))&1u;
        }
        double a=exp(-(double)step/1034),b=exp(-(double)step/3300),old=v1;
        v1=u+(v1-u)*a;
        v2=u+(v2-u)*b+(old-u)*1034./(1034.-3300.)*(a-b);
        tick+=step;
        if(tick==next) {
            ++counter;
            bool skip=disturbed && tick>=origin+6*period+bit*35 && tick<origin+6*period+bit*35+2500;
            ol_decoded_t out;
            int32_t raw=(int32_t)llround(2700000-100000*v2+noise()*12);
            if(!skip && ol_decoder_feed(&d,tick,raw,counter,&out)) {
                unsigned seq=out.packet.sequence;assert(seq<N);
                assert(!seen[seq]);seen[seq]=true;++received;
                assert(out.packet.source_ms==expected[seq].source_ms && out.packet.x_mm==expected[seq].x_mm &&
                       out.packet.y_mm==expected[seq].y_mm && out.packet.test==expected[seq].test);
                if(disturbed)assert(seq!=3 && seq!=6);
            }
            next+=500+(unsigned)(uniform()*40); /* independent irregular ~1923 SPS */
        }
    }
    printf("rate=%u equalizer=%d disturbed=%d: decoded=%u/%u headers=%u crc_rejects=%u gaps=%u\n",
           rate,eq,disturbed,received,N,d.header_candidates,d.crc_failures,d.counter_gaps);
    assert(received>=(disturbed?N-2:N));
    if(disturbed)assert(d.counter_gaps>0 && d.crc_failures>0);
    return received;
}
static void background(void) {
    ol_decoder_t d;ol_decoder_init(&d,500,true,64);
    for(unsigned i=0;i<120000;i++) {
        uint64_t t=(uint64_t)i*520;
        int32_t raw=(int32_t)(3000000+1000*sin(2*3.141592653589793*50*t*1e-6)+noise()*20);
        ol_decoded_t out;assert(!ol_decoder_feed(&d,t,raw,(uint8_t)i,&out));
    }
    assert(!d.packets);
}
int main(void) {
    protocol();channel_test(25,false,false);channel_test(50,false,false);
    channel_test(100,true,false);channel_test(250,true,false);channel_test(500,true,false);
    channel_test(500,true,true);background();
    puts("PASS: wire/CRC, inverted duty balance, blind timestamp decoder, RC model, noise and gap rejection");
    return 0;
}
