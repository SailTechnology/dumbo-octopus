#include <assert.h>
#include <stdio.h>
/* Include the production implementation to exercise its private arbitration,
 * not a second implementation of those rules. Link optical_link_decoder.c. */
#include "../main/optical_link_pool.c"
static ol_decoder_t d;
static void encode(unsigned seq,unsigned x,unsigned y,uint8_t *wire) {
    ol_packet_t p={.sequence=seq,.x_mm=x,.y_mm=y};ol_pool_encode(&p,wire);
}
static void protocol(void) {
    assert(ol_period_ms(400)==184);
    for(unsigned seq=0;seq<256;seq++) {
        uint8_t wire[OL_FRAME_BYTES];encode(seq,seq*37%10001,seq*61%8001,wire);
        ol_packet_t p;assert(ol_pool_decode(wire,&p));assert(p.sequence==(seq&31));
        for(unsigned bit=0;bit<64;bit++) {
            wire[bit/8]^=1u<<(bit%8);assert(!ol_pool_decode(wire,&p));wire[bit/8]^=1u<<(bit%8);
        }
        ol_balance_bytes(wire,8);assert(ol_pool_decode(wire,&p));
    }
    uint8_t bad[OL_FRAME_BYTES];encode(1,10001,0,bad);ol_packet_t p;assert(!ol_pool_decode(bad,&p));
    encode(1,0,8001,bad);assert(!ol_pool_decode(bad,&p));
}
static void vote(unsigned phase,const uint8_t *wire) {
    d.last_us=1130000;
    stage_candidate(&d,&d.pool.phase[phase/OL_POOL_PHASES][phase%OL_POOL_PHASES],1000000,wire,1000,0,0);
}
static void decisions(void) {
    uint8_t a[OL_FRAME_BYTES],b[OL_FRAME_BYTES];encode(1,1234,5678,a);encode(1,1235,5678,b);
    ol_decoded_t out;
    ol_decoder_init(&d,400,true,64);vote(0,a);vote(0,a);
    assert(!finish_candidate(&d,1150000,&out));assert(d.pool_vote_rejects==1);
    ol_decoder_init(&d,400,true,64);vote(0,a);vote(1,a);
    assert(!finish_candidate(&d,1149999,&out));assert(finish_candidate(&d,1150000,&out));
    assert(out.packet.x_mm==1234 && d.packets==1);assert(!finish_candidate(&d,1150001,&out));
    ol_decoder_init(&d,400,true,64);vote(0,a);vote(1,a);vote(2,b);vote(3,b);
    assert(!finish_candidate(&d,1150000,&out));assert(d.pool_vote_rejects==1);
    ol_decoder_init(&d,400,true,64);vote(0,a);vote(1,a);vote(2,b);
    assert(finish_candidate(&d,1150000,&out));assert(out.packet.x_mm==1234);
    ol_decoder_init(&d,400,true,64);vote(0,a);vote(1,a);d.initialized=true;ol_decoder_gap(&d);
    assert(!finish_candidate(&d,1150000,&out));
}
int main(void){protocol();decisions();puts("PASS: pool CRC bit flips, limits, timing-phase votes, conflicts and reset");return 0;}
