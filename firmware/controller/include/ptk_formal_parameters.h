#pragma once
#include "ptk_write_codec.h"

enum { PTK_NEUTRAL, PTK_MIN_ANGLE, PTK_MAX_ANGLE, PTK_MIN_PULSE, PTK_MAX_PULSE,
       PTK_GAIN, PTK_DAMPING, PTK_DEADBAND, PTK_SOFT_START, PTK_MAX_POWER,
       PTK_STALL_TIME, PTK_STALL_POWER, PTK_INVERSION, PTK_PARAM_COUNT };
static const char *const ptk_parameter_names[PTK_PARAM_COUNT]={
    "neutral","min_angle","max_angle","min_pulse_us","max_pulse_us","gain","damping",
    "deadband","soft_start","max_power","stall_time_ms","stall_power","inversion"};
static const uint16_t ptk_parameter_max[PTK_PARAM_COUNT]={4096,4096,4096,4096,4096,255,255,13,255,150,20000,15,1};

static inline uint16_t ptk_be16(const uint8_t *p) { return (uint16_t)(((uint16_t)p[0]<<8)|p[1]); }
static inline void ptk_put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)(v>>8);p[1]=(uint8_t)v; }
static inline void ptk_decode_parameter_values(const uint8_t f[38],uint16_t v[PTK_PARAM_COUNT])
{
    v[PTK_NEUTRAL]=ptk_be16(f+12);v[PTK_MIN_ANGLE]=ptk_be16(f+14);v[PTK_MAX_ANGLE]=ptk_be16(f+10);
    v[PTK_MIN_PULSE]=ptk_be16(f+8);v[PTK_MAX_PULSE]=ptk_be16(f+4);
    v[PTK_GAIN]=f[2];v[PTK_DAMPING]=f[3];v[PTK_DEADBAND]=f[21]&15;
    v[PTK_SOFT_START]=(f[26]&0xf0)|(f[30]>>4);v[PTK_MAX_POWER]=f[24];
    v[PTK_STALL_TIME]=(uint16_t)f[16]*100;v[PTK_STALL_POWER]=f[17]>>4;v[PTK_INVERSION]=(f[29]>>4)&1;
}

static inline bool ptk_patch_parameter_values(const uint8_t original[38],uint16_t mask,
                                              const uint16_t patch[PTK_PARAM_COUNT],uint8_t target[38])
{
    if (!ptk_read_block_valid(original) || !mask || (mask>>PTK_PARAM_COUNT)) return false;
    uint16_t v[PTK_PARAM_COUNT];ptk_decode_parameter_values(original,v);
    for (size_t i=0;i<PTK_PARAM_COUNT;++i) if (mask&(1U<<i)) v[i]=patch[i];
    for (size_t i=0;i<PTK_PARAM_COUNT;++i) if (v[i]>ptk_parameter_max[i]) return false;
    if (v[PTK_MIN_ANGLE]>=v[PTK_MAX_ANGLE] || v[PTK_NEUTRAL]<v[PTK_MIN_ANGLE] || v[PTK_NEUTRAL]>v[PTK_MAX_ANGLE] ||
        v[PTK_MIN_PULSE]>=v[PTK_MAX_PULSE] || v[PTK_STALL_TIME]%100) return false;
    memcpy(target,original,38);
    if (mask&(1U<<PTK_NEUTRAL)) ptk_put16(target+12,v[PTK_NEUTRAL]);
    if (mask&(1U<<PTK_MIN_ANGLE)) ptk_put16(target+14,v[PTK_MIN_ANGLE]);
    if (mask&(1U<<PTK_MAX_ANGLE)) ptk_put16(target+10,v[PTK_MAX_ANGLE]);
    if (mask&(1U<<PTK_MIN_PULSE)) ptk_put16(target+8,v[PTK_MIN_PULSE]);
    if (mask&(1U<<PTK_MAX_PULSE)) ptk_put16(target+4,v[PTK_MAX_PULSE]);
    if (mask&(1U<<PTK_GAIN)) target[2]=(uint8_t)v[PTK_GAIN];
    if (mask&(1U<<PTK_DAMPING)) target[3]=(uint8_t)v[PTK_DAMPING];
    if (mask&(1U<<PTK_DEADBAND)) target[21]=(uint8_t)(((v[PTK_DEADBAND]+2)<<4)|v[PTK_DEADBAND]);
    if (mask&(1U<<PTK_SOFT_START)) {
        target[26]=(target[26]&15)|(v[PTK_SOFT_START]&0xf0);
        target[30]=(uint8_t)((target[30]&15)|((v[PTK_SOFT_START]&15)<<4));
    }
    if (mask&(1U<<PTK_MAX_POWER)) target[24]=(uint8_t)v[PTK_MAX_POWER];
    if (mask&(1U<<PTK_STALL_TIME)) target[16]=(uint8_t)(v[PTK_STALL_TIME]/100);
    if (mask&(1U<<PTK_STALL_POWER)) target[17]=(uint8_t)((target[17]&15)|(v[PTK_STALL_POWER]<<4));
    if (mask&(1U<<PTK_INVERSION)) target[29]=(uint8_t)((target[29]&~0x10U)|(v[PTK_INVERSION]<<4));
    ptk_block_checksum(target);return true;
}
