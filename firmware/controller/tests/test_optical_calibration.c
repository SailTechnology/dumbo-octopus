#include "ads122c04_protocol.h"
#include "optical_calibration.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const double rad = .017453292519943295;
static void raw_from_signal(double u, double v, double total, const optical_calibration_t *c, int32_t raw[4])
{
    double weights[] = {(1+u)*(1-v)/4, (1+u)*(1+v)/4, (1-u)*(1+v)/4, (1-u)*(1-v)/4};
    for (int q=0; q<4; ++q) raw[optical_quadrant_channel[q]] = (int32_t)llround((c->dark[q]-weights[q]*total/c->gain[q])*8388608/2.8);
}

int main(void)
{
    assert(ads122_crc16((const uint8_t *)"123456789",9)==0x29b1);
    const uint8_t zero[]={0,0,0}, positive[]={0x7f,0xff,0xff}, negative[]={0x80,0,0}, minus_one[]={0xff,0xff,0xff};
    assert(ads122_signed24(zero)==0 && ads122_signed24(positive)==8388607);
    assert(ads122_signed24(negative)==-8388608 && ads122_signed24(minus_one)==-1);
    /* Independent CRC-CCITT vectors also checked with Python binascii in the runner. */
    uint8_t data[]={0x01,0x12,0x34,0x56,0,0};
    uint16_t checksum = ads122_crc16(data,4); data[4]=checksum>>8; data[5]=checksum;
    assert(ads122_crc_ok(data,4));
    for (int b=0;b<48;++b) { data[b/8]^=1u<<(b%8); assert(!ads122_crc_ok(data,4)); data[b/8]^=1u<<(b%8); }
    assert(ADS122_REG0(0)==0x81 && ADS122_REG0(3)==0xb1 && ADS122_REG1==0xd4 && ADS122_REG2==0x40);
    assert(!ADS122_CRC_ENABLED && ADS122_RDATA_BYTES==4 && ADS122_RREG_BYTES==1);
    optical_calibration_t c, before;
    optical_calibration_default(&c); assert(optical_calibration_valid(&c));
    optical_measurement_t m;
    int32_t raw[4];
    for(int i=0;i<4;++i) raw[i]=0;
    optical_measure(&c,raw,&m); assert(!m.light_valid && m.near_rail);
    const double dark[]={1.00,1.01,.99,1.02}, noise[]={.001,.001,.001,.001};
    assert(optical_calibrate_dark(&c,dark,noise));
    raw_from_signal(.3,-.2,.8,&c,raw); optical_measure(&c,raw,&m);
    assert(m.light_valid && !m.angle_valid && fabs(m.u-.3)<2e-6 && fabs(m.v+.2)<2e-6);
    /* The new board order, polarity, and signed negative deltas are observable. */
    assert(m.signal[0]>m.signal[1] && m.signal[1]>m.signal[2]);
    raw_from_signal(0,0,0,&c,raw); optical_measure(&c,raw,&m); assert(!m.light_valid);
    raw_from_signal(0,0,-.3,&c,raw); optical_measure(&c,raw,&m); assert(!m.light_valid);
    raw_from_signal(0,0,.8,&c,raw); raw[2]=0; optical_measure(&c,raw,&m); assert(m.near_rail && !m.light_valid);
    double lit[]={.8,.91,.59,.82};
    assert(optical_calibrate_flat(&c,lit,noise));
    assert(fabs(c.gain[0]-1.125)<1e-10 && fabs(c.gain[1]-2.25)<1e-10 && fabs(c.gain[2]-.5625)<1e-10);
    before=c; double bad_noise[]={.01,0,0,0};
    assert(!optical_calibrate_dark(&c,dark,bad_noise) && !memcmp(&c,&before,sizeof(c)));
    double wrong_polarity[]={1.2,1.2,1.2,1.2};
    assert(!optical_calibrate_flat(&c,wrong_polarity,noise) && !memcmp(&c,&before,sizeof(c)));
    optical_point_t points[9]; unsigned n=0;
    for(int x=-1;x<=1;++x) for(int y=-1;y<=1;++y) {
        double u=x*.5, v=y*.5;
        points[n++]=(optical_point_t){u,v,atan(.01+.35*u+.08*v)/rad,atan(-.02-.04*u+.4*v)/rad};
    }
    assert(optical_calibrate_angles(&c,points,n)); assert(c.hull_count==4 && c.fit_max_deg<1e-10);
    assert(optical_calibration_valid(&c));
    raw_from_signal(.23,-.17,.8,&c,raw); optical_measure(&c,raw,&m);
    assert(m.angle_valid && fabs(m.x_deg-atan(.01+.35*.23+.08*(-.17))/rad)<1e-4);
    assert(fabs(m.y_deg-atan(-.02-.04*.23+.4*(-.17))/rad)<1e-4);
    assert(fabs(m.bearing[0]*m.bearing[0]+m.bearing[1]*m.bearing[1]+m.bearing[2]*m.bearing[2]-1)<1e-12);
    raw_from_signal(.7,0,.8,&c,raw); optical_measure(&c,raw,&m); assert(m.light_valid && !m.angle_valid);
    before=c;
    assert(!optical_calibrate_angles(&c,points,4) && !memcmp(&c,&before,sizeof(c)));
    points[0].x_deg=50; assert(!optical_calibrate_angles(&c,points,n) && !memcmp(&c,&before,sizeof(c)));
    for(unsigned i=0;i<n;++i) points[i]=(optical_point_t){i*.1,0,(double)i,0};
    assert(!optical_calibrate_angles(&c,points,n));
    const double diamond[5][2]={{0,0},{-.5,0},{.5,0},{0,-.5},{0,.5}};
    for(int i=0;i<5;++i) points[i]=(optical_point_t){diamond[i][0],diamond[i][1],atan(.3*diamond[i][0])/rad,atan(.3*diamond[i][1])/rad};
    assert(optical_calibrate_angles(&c,points,5));
    raw_from_signal(.4,.4,.8,&c,raw); optical_measure(&c,raw,&m); assert(!m.angle_valid); /* in bbox, outside hull */
    c.mapping ^= 1; assert(!optical_calibration_valid(&c)); c.mapping ^= 1;
    c.dark[0]=NAN; assert(!optical_calibration_valid(&c));
    assert(optical_calibrate_dark(&c,dark,noise)); assert(c.flags==OPTICAL_DARK_VALID && c.gain[0]==1 && !c.hull_count);
    puts("PASS: CRC/sign/mapping/polarity, dark/flat rejection, affine fit, holdout bearing, hull, invalid persistence and invalidation");
    return 0;
}
