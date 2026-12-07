#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Lossless wire encoding. The 16-bit mask selects changed eight-byte groups.
 * One byte per selected group identifies the new byte values that follow. */
static inline size_t navigation_pack_delta(const uint8_t row[128],const uint8_t previous[128],uint8_t out[146]) {
    uint16_t groups=0;
    size_t pos=2;
    for(unsigned g=0;g<16;g++) {
        const uint8_t *a=row+8*g,*b=previous+8*g;
        if(!memcmp(a,b,8))continue;
        groups|=(uint16_t)(1u<<g);
        size_t mask_at=pos++;
        uint8_t mask=0;
        for(unsigned j=0;j<8;j++) if(a[j]!=b[j]){mask|=(uint8_t)(1u<<j);out[pos++]=a[j];}
        out[mask_at]=mask;
    }
    out[0]=(uint8_t)groups;out[1]=(uint8_t)(groups>>8);
    return pos;
}
