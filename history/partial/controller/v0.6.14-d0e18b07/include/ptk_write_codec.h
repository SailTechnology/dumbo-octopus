#pragma once
#include "ptk_readonly_codec.h"

typedef enum { PTK_REAPPLY=1, PTK_NEUTRAL_CYCLE, PTK_GAIN_CYCLE, PTK_RECOVER, PTK_SET_PARAMETERS } ptk_write_mode_t;

static inline void ptk_block_checksum(uint8_t frame[38])
{
    uint8_t sum=0;
    for (size_t i=0;i<37;++i) sum+=frame[i];
    frame[37]=(uint8_t)(sum-1);
}

static inline bool ptk_read_block_valid(const uint8_t frame[38])
{
    size_t at;
    return frame[0]==0x26 && frame[1]==0x40 &&
           ptk_find_expected_response(frame,38,PTK_RESPONSE_BLOCK,&at)==38 && at==0;
}

/* The physical servo retains P[27].bit7 after a successful write. Validate
 * each raw frame checksum, then compare all configuration bits; only this
 * observed command marker and its resulting checksum are excluded. */
static inline bool ptk_block_parameters_equal(const uint8_t a[38],const uint8_t b[38])
{
    if (!ptk_read_block_valid(a) || !ptk_read_block_valid(b)) return false;
    for (size_t i=0;i<37;++i) {
        const uint8_t mask=i==29 ? 0x7f : 0xff;
        if ((a[i]&mask)!=(b[i]&mask)) return false;
    }
    return true;
}

/* Patch only the requested field, preserving every other byte/bit. This is
 * narrower than the vendor GUI packer, which also rewrites unrelated nibbles. */
static inline bool ptk_make_bench_target(const uint8_t original[38],ptk_write_mode_t mode,
                                         int delta,uint8_t target[38])
{
    if (!ptk_read_block_valid(original)) return false;
    memcpy(target,original,38);
    if (mode==PTK_REAPPLY) { if (delta) return false; }
    else if (mode==PTK_NEUTRAL_CYCLE) {
        if (!delta || delta < -8 || delta > 8) return false;
        const int center=((int)original[12]<<8)|original[13];
        const int lower=((int)original[14]<<8)|original[15];
        const int upper=((int)original[10]<<8)|original[11];
        const int next=center+delta;
        if (lower>=upper || next<lower || next>upper || next<0 || next>4096) return false;
        target[12]=(uint8_t)(next>>8);target[13]=(uint8_t)next;
    } else if (mode==PTK_GAIN_CYCLE) {
        const int next=(int)original[2]+delta;
        if ((delta!=-1 && delta!=1) || next<0 || next>255) return false;
        target[2]=(uint8_t)next;
    } else return false;
    ptk_block_checksum(target);
    return true;
}

static inline bool ptk_make_block_write(const uint8_t read_frame[38],uint8_t tx[38])
{
    if (!ptk_read_block_valid(read_frame)) return false;
    memcpy(tx,read_frame,38);tx[29]|=0x80;ptk_block_checksum(tx);
    return true;
}

static inline bool ptk_compact_read_frame(const char *hex,uint8_t frame[38])
{
    if (!hex || strlen(hex)!=76) return false;
    for (size_t i=0;i<38;++i) {
        unsigned int value=0;
        for (size_t j=0;j<2;++j) {
            const char c=hex[i*2+j];
            int digit=c>='0' && c<='9' ? c-'0' : c>='a' && c<='f' ? c-'a'+10 : c>='A' && c<='F' ? c-'A'+10 : -1;
            if (digit<0) return false;
            value=(value<<4)|(unsigned int)digit;
        }
        frame[i]=(uint8_t)value;
    }
    return ptk_read_block_valid(frame);
}
