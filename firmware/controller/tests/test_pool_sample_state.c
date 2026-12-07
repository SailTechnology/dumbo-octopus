#include <assert.h>
#include <stdio.h>
#include "beacon_core.h"
#include "status_led_policy.h"

static void color(ps_phase_t phase, uint64_t remaining, uint64_t ms, int r, int g, int b) {
    status_indicator_t led=sample_indicator(phase,remaining,ms,100);
    assert(led.rgb[0]==r && led.rgb[1]==g && led.rgb[2]==b);
}

static void r8_lease(void) {
    const unsigned ch[]={1,2,3,5,6,7}, mhz[]={8000,13000,18000,22500,28500,33000};
    const uint64_t r8_start=123000,board_arm=780000000,handshake=2000000;
    beacon_core_t lamp;beacon_core_init(&lamp);beacon_core_tick(&lamp,r8_start);
    beacon_command_t cfg={.action=BEACON_CONFIGURE};memcpy(cfg.channels,lamp.channels,sizeof(cfg.channels));
    unsigned mask=0,rises[6]={0};
    for(unsigned i=0;i<6;i++) {
        cfg.channels[ch[i]-1]=(beacon_channel_t){mhz[i],250,true};mask|=1u<<(ch[i]-1);
    }
    assert(beacon_core_apply(&lamp,&cfg)==BEACON_OK);
    beacon_command_t start={.action=BEACON_START,.lease_ms=105000};assert(beacon_core_apply(&lamp,&start)==BEACON_OK);
    ps_run_t s={0};assert(ps_arm(&s,board_arm));
    for(uint64_t d=BEACON_TICK_US;d<=105000000;d+=BEACON_TICK_US) {
        unsigned prev=lamp.light_mask;beacon_core_tick(&lamp,r8_start+d);
        assert(!(lamp.light_mask&~mask));
        if(d>=handshake && ps_in_window(&s,board_arm+d-handshake,board_arm+d-handshake)) {
            assert(lamp.running && !lamp.timing_fault);
            for(unsigned i=0;i<6;i++)rises[i]+=((lamp.light_mask&~prev)>>(ch[i]-1))&1u;
        }
    }
    for(unsigned i=0;i<6;i++)assert(rises[i]==mhz[i]*PS_DURATION_S/1000);
    assert(!lamp.running && !lamp.light_mask && beacon_gpio_high_mask(lamp.light_mask)==BEACON_GPIO_MASK &&
           lamp.last_stop==BEACON_STOP_LEASE);
}

int main(void) {
    r8_lease();
    ps_run_t s={0};
    assert(ps_arm(&s,1000000) && s.id==1 && s.begin==31000000 && s.end==91000000);
    assert(!ps_arm(&s,1100000) && !ps_sample(&s,0,s.begin-1));
    ps_tick(&s,s.begin-1,false); assert(s.phase==PS_DELAY);
    color(s.phase,4000000,0,100,100,0);color(s.phase,4000000,500,100,100,0);
    color(s.phase,1000000,300,100,100,0);color(s.phase,1000000,450,100,100,0);
    ps_mark_led_start(&s,s.id,PS_STARTING,s.begin-1);assert(!s.led_start_us);
    ps_tick(&s,s.begin,false);assert(s.phase==PS_STARTING);
    color(s.phase,0,701,0,100,0); /* Changes at window start, before the first depth frame. */
    ps_mark_led_start(&s,s.id+1,PS_STARTING,s.begin+100);assert(!s.led_start_us);
    ps_mark_led_start(&s,s.id,PS_DELAY,s.begin+100);assert(!s.led_start_us);
    ps_mark_led_start(&s,s.id,PS_STARTING,s.begin+1200);assert(s.led_start_us==s.begin+1200);
    ps_mark_led_start(&s,s.id,PS_RECORDING,s.begin+2400);assert(s.led_start_us==s.begin+1200);
    for(uint64_t t=s.begin;t<s.end;t+=1250) {
        assert(ps_sample(&s,0,t));
        if((t-s.begin)%50000==0)assert(ps_sample(&s,PS_DEPTH,t));
        if((t-s.begin)%10000==0) {
            assert(ps_sample(&s,1,t+100));
            if(t==s.begin)assert(s.phase==PS_STARTING);
            assert(ps_sample(&s,2,t+200));assert(s.phase==PS_RECORDING);
        }
        ps_tick(&s,t,false);
    }
    color(s.phase,0,0,0,100,0);color(s.phase,0,999,0,100,0);
    assert(!ps_sample(&s,0,s.end));ps_tick(&s,s.end+150000,false);
    assert(s.phase==PS_DONE && s.n[0]==48000 && s.n[1]==6000 && s.n[2]==6000);
    color(s.phase,0,0,100,100,100);color(s.phase,0,250,100,100,100);color(s.phase,0,360,100,100,100);
    assert(!ps_arm(&s,s.end+1000000));
    s.phase=PS_IDLE;assert(ps_arm(&s,0));assert(!s.led_start_us);
    assert(ps_sample(&s,0,s.begin));ps_tick(&s,s.begin+350001,false);assert(s.phase==PS_DIAGNOSTIC);
    assert(s.fault_mask==15 && !strcmp(s.first_fault,"imu_stale"));
    assert(ps_sample(&s,2,s.begin+360000) && ps_sample(&s,0,s.begin+360100));
    ps_tick(&s,s.end+150000,false);assert(s.phase==PS_FAILED && s.n[0]==2 && s.n[2]==1 && s.frozen_us==s.end+150000);
    color(PS_DIAGNOSTIC,0,0,100,0,100);color(PS_DIAGNOSTIC,0,501,100,0,100);
    s.phase=PS_IDLE;assert(ps_arm(&s,0));ps_sensor_fault(&s,1,1,"eye_offline_at_arm");assert(s.phase==PS_DELAY);
    ps_tick(&s,s.begin,false);assert(s.phase==PS_DIAGNOSTIC);ps_full(&s,1,s.begin+1);
    ps_freeze(&s,PS_CANCELLED,s.begin+2,"operator_cancelled");
    assert(!ps_sample(&s,0,s.begin+3) && s.dropped[1]==1 && !strcmp(s.first_fault,"eye_offline_at_arm"));
    s.phase=PS_IDLE;assert(ps_arm(&s,0));ps_tick(&s,s.end+150000,false);assert(s.phase==PS_FAILED);
    color(s.phase,0,0,100,0,0);color(PS_CANCELLED,0,0,0,0,100);
    s.phase=PS_IDLE;assert(ps_arm(&s,0));ps_tick(&s,1,true);assert(s.phase==PS_FAILED);
    puts("PASS: six R8 edge counts over the board window, finite local expiry; 30/60 s state, three streams, LEDs and faults");
    return 0;
}
