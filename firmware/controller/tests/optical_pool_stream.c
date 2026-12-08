#include <stdio.h>
#include <stdlib.h>
#include "optical_link_decoder.h"
typedef struct {uint64_t us;int32_t raw;uint8_t eye,channel,counter,flags;} raw_row;
_Static_assert(sizeof(raw_row)==16,"raw record ABI");
static ol_decoder_t decoder;
int main(int argc,char **argv) {
    if(argc<2)return 2;
    FILE *f=fopen(argv[1],"rb");if(!f)return 3;
    if(argc>2)fseek(f,16L*strtol(argv[2],NULL,10),SEEK_SET);
    unsigned crc_bits=argc>3?(unsigned)strtoul(argv[3],NULL,10):16;
    if(!ol_crc_bits_valid(400,crc_bits)){fclose(f);return 4;}
    ol_decoder_init_crc(&decoder,400,true,64,crc_bits);
    raw_row r;unsigned returned=0;
    while(fread(&r,sizeof(r),1,f)==1) {
        if(r.flags&4){ol_decoder_gap(&decoder);continue;}
        ol_decoded_t p;
        if(!ol_decoder_feed(&decoder,r.us,r.raw,r.counter,&p))continue;
        ++returned;
        printf("{\"start_us\":%llu,\"end_us\":%llu,\"ready_us\":%llu,\"sequence\":%u,\"x_mm\":%u,\"y_mm\":%u,\"test\":%u,\"header_error\":%.6f,\"wire\":\"",
          (unsigned long long)p.start_us,(unsigned long long)p.end_us,(unsigned long long)r.us,p.packet.sequence,p.packet.x_mm,p.packet.y_mm,p.packet.test,p.header_error);
        for(unsigned i=0;i<ol_frame_bytes_for_crc(400,crc_bits);i++)printf("%02x",p.wire[i]);puts("\"}");
    }
    fclose(f);
    printf("{\"summary\":true,\"returned\":%u,\"resets\":%u,\"headers\":%u,\"crc_failures\":%u,\"threshold_rescues\":%u,\"header_rescues\":%u,\"ambiguous\":%u,\"continuity_rejects\":%u}\n",
        returned,decoder.resets,decoder.header_candidates,decoder.crc_failures,decoder.pool_threshold_rescues,decoder.pool_header_rescues,decoder.pool_ambiguous_candidates,decoder.pool_continuity_rejects);
    return 0;
}
