#pragma once
#ifndef DUMBO_OPTICAL_LINK_WIRE_V1_H
#define DUMBO_OPTICAL_LINK_WIRE_V1_H

#if defined(__GNUC__)
#define OL_INLINE static inline __attribute__((always_inline))
#else
#define OL_INLINE static inline
#endif
/* Optical XY link v1. Canonical copy is in controller/include.
 * Bytes: 55, D3(live)/D2(test), sequence, source_ms16 LE, x_mm16 LE,
 * y_mm16 LE, CRC16-CCITT-FALSE LE over bytes 1..8. MSB first on the light.
 * Whole-frame inversion is permitted to cap the number of ON bits at 44/88.
 * The receiver normalizes polarity from the header, then checks the CRC.
 * source_ms16 is an UNMAPPED sender measurement time, not a receiver timestamp.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define OL_FRAME_BYTES 11u
#define OL_FRAME_BITS (OL_FRAME_BYTES * 8u)
#define OL_SYNC_LIVE 0xd3u
#define OL_SYNC_TEST 0xd2u

/* Pool XY frame: 55, compact sync, packed X14/Y13/sequence5 LE, CRC16 LE.
 * X and Y are measured in mm from a fixed origin. No source clock on wire. */
#define OL_POOL_RATE 400u
#define OL_POOL_FRAME_BYTES 8u
#define OL_POOL_SYNC_LIVE 0xb4u
#define OL_POOL_SYNC_TEST 0xb5u
#define OL_POOL_CRC8_FRAME_BYTES 7u
#define OL_POOL_CRC8_SYNC_LIVE 0xb6u
#define OL_POOL_CRC8_SYNC_TEST 0xb7u
#define OL_POOL_X_MAX_MM 10000u
#define OL_POOL_Y_MAX_MM 8000u

typedef struct {
    uint16_t source_ms, x_mm, y_mm;
    uint8_t sequence;
    bool test;
} ol_packet_t;

/* CRC-8/SMBUS: poly 0x07, init 0, no reflection, xorout 0.
 * Compact frames protect sync/type and the four payload bytes. The preamble
 * is checked independently. Legacy helpers deliberately remain CRC16. */
OL_INLINE uint8_t ol_crc8(const uint8_t *data, size_t n) {
    uint8_t crc=0;
    for(size_t i=0;i<n;i++) {
        crc^=data[i];
        for(unsigned b=0;b<8;b++)crc=(uint8_t)((crc&0x80)?(crc<<1)^0x07:crc<<1);
    }
    return crc;
}
OL_INLINE uint16_t ol_crc16(const uint8_t *data, size_t n) {
    uint16_t crc=0xffff;
    for(size_t i=0;i<n;i++) {
        crc^=(uint16_t)data[i]<<8;
        for(unsigned b=0;b<8;b++) crc=(uint16_t)((crc&0x8000)?(crc<<1)^0x1021:crc<<1);
    }
    return crc;
}
OL_INLINE bool ol_rate_valid(unsigned rate) {
    return rate==25 || rate==50 || rate==100 || rate==125 || rate==250 || rate==OL_POOL_RATE || rate==500;
}
OL_INLINE bool ol_crc_bits_valid(unsigned rate,unsigned bits) {
    return ol_rate_valid(rate) && (bits==16 || (rate==OL_POOL_RATE && bits==8));
}
OL_INLINE unsigned ol_frame_bytes_for_crc(unsigned rate,unsigned bits) {
    return rate==OL_POOL_RATE?(bits==8?OL_POOL_CRC8_FRAME_BYTES:OL_POOL_FRAME_BYTES):OL_FRAME_BYTES;
}
OL_INLINE unsigned ol_period_ms_for_crc(unsigned rate,unsigned bits) {
    return ol_frame_bytes_for_crc(rate,bits)*8000u/rate+24u;
}
OL_INLINE uint8_t ol_sync_for_crc(unsigned rate,bool test,unsigned bits) {
    if(rate!=OL_POOL_RATE)return test?OL_SYNC_TEST:OL_SYNC_LIVE;
    return bits==8?(test?OL_POOL_CRC8_SYNC_TEST:OL_POOL_CRC8_SYNC_LIVE):(test?OL_POOL_SYNC_TEST:OL_POOL_SYNC_LIVE);
}
OL_INLINE unsigned ol_frame_bytes(unsigned rate) {
    return ol_frame_bytes_for_crc(rate,16);
}
OL_INLINE unsigned ol_period_ms(unsigned rate) {
    return ol_period_ms_for_crc(rate,16);
}
OL_INLINE uint8_t ol_sync(unsigned rate,bool test) {
    return ol_sync_for_crc(rate,test,16);
}
OL_INLINE bool ol_pool_xy_valid(uint16_t x,uint16_t y) {
    return x<=OL_POOL_X_MAX_MM && y<=OL_POOL_Y_MAX_MM;
}
OL_INLINE void ol_put16(uint8_t *p,uint16_t v) {p[0]=(uint8_t)v;p[1]=(uint8_t)(v>>8);}
OL_INLINE uint16_t ol_get16(const uint8_t *p) {return (uint16_t)(p[0]|(uint16_t)p[1]<<8);}
OL_INLINE void ol_encode(const ol_packet_t *p,uint8_t out[OL_FRAME_BYTES]) {
    out[0]=0x55;out[1]=p->test?OL_SYNC_TEST:OL_SYNC_LIVE;out[2]=p->sequence;
    ol_put16(out+3,p->source_ms);ol_put16(out+5,p->x_mm);ol_put16(out+7,p->y_mm);
    ol_put16(out+9,ol_crc16(out+1,8));
}
OL_INLINE bool ol_balance_bytes(uint8_t *frame,unsigned bytes) {
    unsigned ones=0;
    for(unsigned i=0;i<bytes;i++)for(unsigned b=0;b<8;b++)ones+=(frame[i]>>b)&1u;
    bool invert=ones>bytes*4;
    if(invert)for(unsigned i=0;i<bytes;i++)frame[i]^=0xff;
    return invert;
}
OL_INLINE bool ol_balance(uint8_t frame[OL_FRAME_BYTES]) {
    return ol_balance_bytes(frame,OL_FRAME_BYTES);
}
OL_INLINE bool ol_decode(const uint8_t wire[OL_FRAME_BYTES],ol_packet_t *out) {
    uint8_t f[OL_FRAME_BYTES];memcpy(f,wire,sizeof(f));
    if(f[0]==0xaa)for(unsigned i=0;i<OL_FRAME_BYTES;i++)f[i]^=0xff;
    if(f[0]!=0x55 || (f[1]!=OL_SYNC_LIVE && f[1]!=OL_SYNC_TEST) ||
        ol_crc16(f+1,8)!=ol_get16(f+9))return false;
    out->source_ms=ol_get16(f+3);out->x_mm=ol_get16(f+5);out->y_mm=ol_get16(f+7);
    out->sequence=f[2];out->test=f[1]==OL_SYNC_TEST;
    return true;
}

OL_INLINE void ol_pool_encode_crc(const ol_packet_t *p,uint8_t out[OL_FRAME_BYTES],unsigned bits) {
    uint32_t xy=p->x_mm|((uint32_t)p->y_mm<<14)|((uint32_t)(p->sequence&31u)<<27);
    memset(out,0,OL_FRAME_BYTES);
    out[0]=0x55;out[1]=ol_sync_for_crc(OL_POOL_RATE,p->test,bits);
    for(unsigned i=0;i<4;i++)out[i+2]=(uint8_t)(xy>>(8*i));
    if(bits==8)out[6]=ol_crc8(out+1,5);
    else ol_put16(out+6,ol_crc16(out+1,5));
}
OL_INLINE void ol_pool_encode(const ol_packet_t *p,uint8_t out[OL_FRAME_BYTES]) {
    ol_pool_encode_crc(p,out,16);
}
OL_INLINE bool ol_pool_decode_crc(const uint8_t *wire,ol_packet_t *out,unsigned bits) {
    if(bits!=8 && bits!=16)return false;
    uint8_t f[OL_POOL_FRAME_BYTES]={0};
    const uint8_t polarity=wire[0]==0xaa?0xff:0;
    for(unsigned i=0;i<ol_frame_bytes_for_crc(OL_POOL_RATE,bits);i++)f[i]=wire[i]^polarity;
    const uint8_t sync_live=ol_sync_for_crc(OL_POOL_RATE,false,bits),sync_test=ol_sync_for_crc(OL_POOL_RATE,true,bits);
    if(f[0]!=0x55 || (f[1]!=sync_live && f[1]!=sync_test))return false;
    if(bits==8?ol_crc8(f+1,5)!=f[6]:ol_crc16(f+1,5)!=ol_get16(f+6))return false;
    const uint32_t xy=(uint32_t)ol_get16(f+2)|((uint32_t)ol_get16(f+4)<<16);
    const uint16_t x=(uint16_t)(xy&0x3fffu),y=(uint16_t)((xy>>14)&0x1fffu);
    if(!ol_pool_xy_valid(x,y))return false;
    *out=(ol_packet_t){.x_mm=x,.y_mm=y,.sequence=(uint8_t)(xy>>27),.test=f[1]==sync_test};
    return true;
}
OL_INLINE bool ol_pool_decode(const uint8_t wire[OL_POOL_FRAME_BYTES],ol_packet_t *out) {
    return ol_pool_decode_crc(wire,out,16);
}

#undef OL_INLINE
#endif /* DUMBO_OPTICAL_LINK_WIRE_V1_H */
