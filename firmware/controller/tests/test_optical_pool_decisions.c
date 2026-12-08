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
    assert(ol_crc8((const uint8_t*)"123456789",9)==0xf4);
    assert(ol_period_ms_for_crc(400,8)==164 && ol_frame_bytes_for_crc(400,8)==7);
    assert(!ol_crc_bits_valid(500,8) && !ol_crc_bits_valid(400,12));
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
    /* Exhaust all single and double bit errors, including the preamble/type,
     * over every 5-bit sequence, both live/test and both optical polarities. */
    unsigned rejected=0;
    for(unsigned seq=0;seq<32;seq++)for(unsigned test=0;test<2;test++)for(unsigned invert=0;invert<2;invert++) {
        ol_packet_t in={.sequence=seq,.x_mm=seq==31?10000:seq*197,.y_mm=seq==31?8000:seq*233,.test=test};
        uint8_t wire[OL_FRAME_BYTES];ol_pool_encode_crc(&in,wire,8);
        if(invert)for(unsigned i=0;i<7;i++)wire[i]^=255;
        assert(ol_pool_decode_crc(wire,&p,8));assert(!ol_pool_decode_crc(wire,&p,16));
        assert(p.sequence==seq && p.x_mm==in.x_mm && p.y_mm==in.y_mm && p.test==in.test);
        for(unsigned a=0;a<56;a++) {
            wire[a/8]^=1u<<(a%8);assert(!ol_pool_decode_crc(wire,&p,8));rejected++;
            for(unsigned b=a+1;b<56;b++) {
                wire[b/8]^=1u<<(b%8);assert(!ol_pool_decode_crc(wire,&p,8));rejected++;
                wire[b/8]^=1u<<(b%8);
            }
            wire[a/8]^=1u<<(a%8);
        }
    }
    encode(1,1000,2000,bad);assert(!ol_pool_decode_crc(bad,&p,8));
    ol_packet_t invalid={.x_mm=10001};ol_pool_encode_crc(&invalid,bad,8);assert(!ol_pool_decode_crc(bad,&p,8));
    invalid.x_mm=0;invalid.y_mm=8001;ol_pool_encode_crc(&invalid,bad,8);assert(!ol_pool_decode_crc(bad,&p,8));
    printf("PASS CRC8 standard vector and %u single/double-bit corruptions rejected\n",rejected);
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
static bool finish8(unsigned seq,uint64_t end) {
    uint8_t wire[OL_FRAME_BYTES];ol_packet_t in={.sequence=seq,.x_mm=1234,.y_mm=5678};
    ol_pool_encode_crc(&in,wire,8);d.last_us=end+130000;
    for(unsigned i=0;i<2;i++)stage_candidate(&d,&d.pool.phase[0][i],end,wire,1000,0,0);
    ol_decoded_t out;bool accepted=finish_candidate(&d,end+150000,&out);
    if(accepted)assert(out.packet.sequence==seq && out.start_us==end-140000 && out.packet.x_mm==1234);
    return accepted;
}
static void continuity(void) {
    ol_decoder_init_crc(&d,400,true,64,8);
    assert(!finish8(30,1000000));assert(finish8(31,1164000));assert(finish8(0,1328000));
    assert(finish8(2,1656000)); /* A missing slot is not a fabricated XY. */
    assert(!finish8(3,1840000)); /* Old 184 ms cadence must not pass. */
    assert(finish8(4,1984000)); /* A stray candidate must not destroy lock. */
    assert(!finish8(10,3000000));assert(finish8(11,3164000));
    d.initialized=true;ol_decoder_gap(&d);
    assert(!finish8(1,3328000)); /* Cleared receiver must not reuse last seq. */
    assert(finish8(2,3492000));
    puts("PASS CRC8 acquisition, wrap, missing slots, wrong cadence, reacquisition and gap reset");
}
int main(void){protocol();decisions();continuity();puts("PASS: pool CRC bit flips, limits, timing-phase votes, conflicts and reset");return 0;}
