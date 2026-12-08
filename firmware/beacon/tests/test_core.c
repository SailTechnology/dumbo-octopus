#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "beacon_core.h"
#include "beacon_protocol.h"

static unsigned tests;
static void pass(const char *name) { ++tests; printf("PASS %s\n", name); }
static beacon_core_t fresh(void)
{
    beacon_core_t c;
    beacon_core_init(&c);
    beacon_core_tick(&c, 1000000);
    return c;
}
static beacon_command_t configuration(const beacon_core_t *c, unsigned count)
{
    beacon_command_t cmd = {.action = BEACON_CONFIGURE};
    const unsigned frequencies[] = {8, 13, 17, 19, 23, 29, 31, 37, 41, 43};
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        cmd.channels[i] = c->channels[i];
        cmd.channels[i].enabled = i < count;
        cmd.channels[i].frequency_millihz = frequencies[i] * 1000;
    }
    return cmd;
}
static void start(beacon_core_t *c, unsigned ms)
{
    beacon_command_t cmd = {.action = BEACON_START, .lease_ms = ms};
    assert(beacon_core_apply(c, &cmd) == BEACON_OK);
}
static void advance(beacon_core_t *c, uint64_t microseconds)
{
    assert(microseconds % BEACON_TICK_US == 0);
    uint64_t stop = c->now_us + microseconds;
    while (c->now_us < stop) beacon_core_tick(c, c->now_us + BEACON_TICK_US);
}
static bool parse(const char *body, const beacon_core_t *c, beacon_command_t *cmd)
{
    const char *error;
    return beacon_parse_command(body, strlen(body), c, cmd, &error);
}
static void test_boot_and_polarity(void)
{
    beacon_core_t c = fresh();
    assert(!c.running && !c.identifying && c.light_mask == 0);
    assert(beacon_gpio_high_mask(0) == BEACON_GPIO_MASK);
    assert(beacon_gpio_high_mask(0x3ff) == 0);
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i)
        assert(beacon_gpio_high_mask(1U << i) == (BEACON_GPIO_MASK & ~(1U << (i + 4))));
    pass("boot_off_and_all_ten_inverted_gpio_bits");
}
static void test_parser(void)
{
    beacon_core_t c = fresh(); beacon_command_t cmd;
    assert(parse("{\"action\":\"off\",\"channel\":10,\"lease_ms\":5000}", &c, &cmd));
    assert(cmd.action == BEACON_OFF);
    assert(parse("{\"action\":\"identify\",\"channel\":10}", &c, &cmd));
    assert(cmd.lease_ms == 5000 && cmd.identify_channel == 9);
    assert(parse("{\"action\":\"start\"}", &c, &cmd) && cmd.lease_ms == 60000);
    assert(parse("{\"action\":\"configure\",\"channels\":[{\"channel\":1,\"frequency_hz\":8.123,\"duty\":0.333,\"enabled\":true}]}", &c, &cmd));
    assert(cmd.channels[0].frequency_millihz == 8123 && cmd.channels[0].duty_permille == 333);
    assert(!c.channels[0].enabled); /* Parse is read-only. */
    pass("legacy_ground_station_commands_and_fixed_point_configuration");
    const char *bad[] = {
        "{}", "[]", "{\"action\":true}", "{\"action\":\"unknown\"}",
        "{\"action\":\"off\",\"action\":\"start\"}", "{\"action\":\"off\"}x",
        "{\"action\":\"off\",\"typo\":1}", "{\"action\":\"start\",\"lease_ms\":0}",
        "{\"action\":\"start\",\"lease_ms\":3600001}", "{\"action\":\"start\",\"lease_ms\":true}",
        "{\"action\":\"identify\",\"channel\":0}", "{\"action\":\"identify\",\"channel\":11}",
        "{\"action\":\"identify\",\"channel\":1.5}", "{\"action\":\"identify\",\"channel\":1,\"lease_ms\":5001}",
        "{\"action\":\"configure\",\"channels\":[]}",
        "{\"action\":\"configure\",\"channels\":[{\"channel\":1,\"frequency_hz\":101,\"duty\":0.5,\"enabled\":true}]}",
        "{\"action\":\"configure\",\"channels\":[{\"channel\":1,\"frequency_hz\":8,\"duty\":0.501,\"enabled\":true}]}",
        "{\"action\":\"configure\",\"channels\":[{\"channel\":1,\"frequency_hz\":8,\"duty\":0.5,\"enabled\":1}]}",
        "{\"action\":\"configure\",\"channels\":[{\"channel\":1,\"frequency_hz\":8,\"duty\":0.5,\"enabled\":true},{\"channel\":2,\"frequency_hz\":8,\"duty\":0.5,\"enabled\":true}]}",
        "{\"action\":\"configure\",\"channels\":[{\"channel\":1,\"frequency_hz\":8,\"duty\":0.5,\"enabled\":true},{\"channel\":1,\"frequency_hz\":13,\"duty\":0.5,\"enabled\":true}]}"
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) assert(!parse(bad[i], &c, &cmd));
    const char nul[] = "{\"action\":\"off\"}\0garbage";
    const char *error;
    assert(!beacon_parse_command(nul, sizeof(nul) - 1, &c, &cmd, &error));
    pass("reject_21_malformed_duplicate_nonfinite_or_out_of_range_requests");
}
static void test_config_atomicity(void)
{
    beacon_core_t c = fresh();
    beacon_command_t cmd = configuration(&c, 2);
    cmd.channels[1].frequency_millihz = cmd.channels[0].frequency_millihz;
    assert(beacon_core_apply(&c, &cmd) == BEACON_INVALID);
    assert(!c.channels[0].enabled && c.channels[0].frequency_millihz == 20000);
    cmd = configuration(&c, 2);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK);
    start(&c, 10000);
    cmd.channels[0].frequency_millihz = 10000;
    assert(beacon_core_apply(&c, &cmd) == BEACON_RUNNING);
    assert(c.channels[0].frequency_millihz == 8000);
    pass("configuration_rejection_is_atomic_and_live_reconfiguration_is_blocked");
}
static void test_waveform(void)
{
    beacon_core_t c = fresh();
    beacon_command_t cmd = configuration(&c, 10);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK);
    start(&c, 10000);
    const uint64_t origin = c.now_us;
    for (unsigned n = 0; n < 16000; ++n) {
        unsigned delta = n % 3 == 0 ? 450 : n % 3 == 1 ? 550 : 500;
        beacon_core_tick(&c, c.now_us + delta);
        for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
            uint64_t phase = ((c.now_us - origin) * c.channels[i].frequency_millihz) % BEACON_PHASE_SCALE;
            assert(c.phase[i] == phase);
            assert(!!(c.light_mask & (1U << i)) == (phase < c.channels[i].duty_permille * 1000000U));
        }
    }
    assert(!c.timing_fault);
    pass("ten_independent_frequencies_follow_elapsed_time_under_tick_jitter");
    c = fresh(); cmd = configuration(&c, 1);
    cmd.channels[0].frequency_millihz = 100000; cmd.channels[0].duty_permille = 50;
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK); start(&c, 1000);
    unsigned on = 0;
    for (unsigned i = 0; i < 200; ++i) { on += !!c.light_mask; advance(&c, 500); }
    assert(on == 10);
    pass("100hz_minimum_duty_and_500us_pulse_grid");
}
static void test_leases_and_restore(void)
{
    beacon_core_t c = fresh(); beacon_command_t cmd = configuration(&c, 2);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK); start(&c, 10000);
    const uint64_t origin = c.now_us;
    advance(&c, 500000);
    cmd = (beacon_command_t){.action = BEACON_IDENTIFY, .identify_channel = 9, .lease_ms = 5000};
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK);
    assert(c.light_mask == (1U << 9));
    for (unsigned i = 0; i < 9999; ++i) {
        advance(&c, 500); assert((c.light_mask & ~(1U << 9)) == 0);
    }
    advance(&c, 500);
    assert(!c.identifying && c.running);
    assert(c.phase[0] == ((c.now_us - origin) * 8000) % BEACON_PHASE_SCALE);
    assert(c.phase[1] == ((c.now_us - origin) * 13000) % BEACON_PHASE_SCALE);
    advance(&c, 4500000);
    assert(!c.running && c.light_mask == 0 && c.last_stop == BEACON_STOP_LEASE);
    pass("identify_is_exclusive_and_restores_original_running_phase_until_run_lease_expires");
    c = fresh(); assert(beacon_core_apply(&c, &cmd) == BEACON_OK); advance(&c, 5000000);
    assert(!c.identifying && !c.running && !c.light_mask);
    pass("identify_from_off_expires_without_network_or_browser");
    c = fresh(); beacon_command_t cfg = configuration(&c, 2);
    assert(beacon_core_apply(&c, &cfg) == BEACON_OK); start(&c, 1000);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK); advance(&c, 5000000);
    assert(!c.identifying && !c.running && !c.light_mask);
    pass("identify_never_resurrects_an_expired_run");
}
static void test_stop_and_fault(void)
{
    beacon_core_t c = fresh(); beacon_command_t cmd = configuration(&c, 10);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK); start(&c, 10000);
    cmd = (beacon_command_t){.action = BEACON_OFF};
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK && c.light_mask == 0 && !c.running);
    start(&c, 10000); beacon_core_stop(&c, BEACON_STOP_WIFI);
    advance(&c, 500); assert(!c.light_mask && !c.running && c.last_stop == BEACON_STOP_WIFI);
    start(&c, 10000); beacon_core_stop(&c, BEACON_STOP_OTA);
    assert(!c.light_mask && !c.running && c.last_stop == BEACON_STOP_OTA);
    pass("global_off_wifi_and_ota_stop_all_ten_channels");
    start(&c, 10000); beacon_core_tick(&c, c.now_us + BEACON_MAX_GAP_US + 1);
    assert(c.timing_fault && !c.running && !c.light_mask && c.timing_faults == 1);
    beacon_command_t run = {.action = BEACON_START, .lease_ms = 1000};
    assert(beacon_core_apply(&c, &run) == BEACON_TIMING_FAULT);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK && !c.timing_fault);
    assert(beacon_core_apply(&c, &run) == BEACON_OK && c.running);
    pass("timer_stall_latches_off_until_explicit_off_acknowledgement");
}
static void test_long_uptime(void)
{
    beacon_core_t c = fresh(); beacon_core_tick(&c, UINT64_C(5000000000));
    assert(!c.timing_fault);
    beacon_command_t cmd = configuration(&c, 1);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK); start(&c, BEACON_MAX_LEASE_MS);
    assert(c.run_deadline_us == UINT64_C(8600000000));
    advance(&c, 1000000); assert(c.running);
    pass("64bit_uptime_and_one_hour_lease_do_not_overflow");
}
static void test_optical(void)
{
    const unsigned rates[]={25,50,100,125,250,500};
    for(unsigned r=0;r<6;r++) {
        beacon_core_t c=fresh(); beacon_command_t cmd={.action=BEACON_OPT_START,.optical_channel=2,.bitrate=rates[r],.lease_ms=120000,.expiry_ms=1000,.optical_test=true,.offline=true};
        assert(beacon_core_apply(&c,&cmd)==BEACON_OK);
        advance(&c,500); unsigned bit_us=1000000/rates[r]; unsigned on=0; uint8_t wire[OL_FRAME_BYTES]={0};
        for(unsigned bit=0;bit<OL_FRAME_BITS;bit++) {
            if(c.light_mask) { wire[bit/8] |= 0x80u>>(bit%8); ++on; assert(c.light_mask==4); }
            advance(&c,bit_us);
        }
        ol_packet_t p; assert(ol_decode(wire,&p) && p.test && p.sequence==0 && p.x_mm==1000 && p.y_mm==2000);
        assert(on<=44 && c.optical_sent==1 && !c.light_mask);
        assert(c.optical_period_ms>=88000/rates[r]+24);
        beacon_core_stop(&c,BEACON_STOP_OTA); assert(!c.optical_active && !c.light_mask);
    }
    beacon_core_t c=fresh(); beacon_command_t cmd={.action=BEACON_OPT_START,.optical_channel=0,.bitrate=500,.lease_ms=3000,.expiry_ms=500};
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK); advance(&c,300000); assert(c.optical_sent==0 && !c.light_mask);
    cmd=(beacon_command_t){.action=BEACON_OPT_UPDATE,.source_ms16=42,.x_mm=123,.y_mm=456};
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK); advance(&c,500); assert(c.optical_frame);
    cmd.x_mm=999; assert(beacon_core_apply(&c,&cmd)==BEACON_OK); assert(c.optical_pending && c.optical_x==123);
    advance(&c,176000); assert(!c.optical_pending && c.optical_x==999);
    advance(&c,1000000); unsigned n=c.optical_sent; advance(&c,500000); assert(c.optical_sent==n && !c.light_mask);
    beacon_core_tick(&c,c.now_us+3000); assert(c.timing_fault && !c.optical_active && !c.light_mask);
    pass("optical_six_rates_wire_balance_boundary_expiry_and_fault");
    const char *error; beacon_command_t parsed;
    const char *good="{\"action\":\"start\",\"device_id\":\"abc\",\"channel\":1,\"bitrate\":500,\"mode\":\"test\",\"offline\":true}";
    assert(beacon_parse_optical(good,strlen(good),"abc",&parsed,&error) && parsed.lease_ms==120000);
    assert(!beacon_parse_optical(good,strlen(good),"wrong",&parsed,&error));
    const char *bad[]={
      "{\"action\":\"start\",\"device_id\":\"abc\",\"channel\":1,\"bitrate\":500,\"mode\":\"test\"}",
      "{\"action\":\"start\",\"device_id\":\"abc\",\"channel\":1,\"bitrate\":200,\"mode\":\"test\",\"offline\":true}",
      "{\"action\":\"update\",\"device_id\":\"abc\",\"source_ms16\":0,\"x_mm\":65536,\"y_mm\":0}",
      "{\"action\":\"stop\",\"device_id\":\"abc\",\"device_id\":\"abc\"}"};
    for(unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);i++) assert(!beacon_parse_optical(bad[i],strlen(bad[i]),"abc",&parsed,&error));
    c=fresh(); cmd=(beacon_command_t){.action=BEACON_OPT_START,.bitrate=25,.lease_ms=10000,.expiry_ms=500};
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK);
    cmd=(beacon_command_t){.action=BEACON_OPT_UPDATE,.x_mm=1}; assert(beacon_core_apply(&c,&cmd)==BEACON_OK);
    advance(&c,500000); assert(!c.optical_frame && !c.light_mask && !c.optical_sent);
    cmd=(beacon_command_t){.action=BEACON_OFF}; assert(beacon_core_apply(&c,&cmd)==BEACON_OK && !c.optical_active);
    c=fresh(); cmd=(beacon_command_t){.action=BEACON_OPT_START,.bitrate=500,.lease_ms=100,.expiry_ms=1000,.optical_test=true};
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK); advance(&c,100000); assert(!c.optical_active && !c.light_mask && c.last_stop==BEACON_STOP_LEASE);
    c=fresh(); cmd=(beacon_command_t){.action=BEACON_OPT_START,.bitrate=500,.lease_ms=2000,.expiry_ms=1000,.optical_test=true,.offline=true};
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK); advance(&c,500); beacon_core_wifi_disconnected(&c);
    assert(c.optical_active); advance(&c,200000); assert(c.optical_sent==1);
    cmd=(beacon_command_t){.action=BEACON_OFF}; assert(beacon_core_apply(&c,&cmd)==BEACON_OK);
    cmd=(beacon_command_t){.action=BEACON_OPT_START,.bitrate=500,.lease_ms=2000,.expiry_ms=1000,.optical_test=true};
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK); advance(&c,500); beacon_core_wifi_disconnected(&c);
    assert(!c.optical_active && !c.light_mask && c.last_stop==BEACON_STOP_WIFI);
    cmd.offline=true; assert(beacon_core_apply(&c,&cmd)==BEACON_OK); advance(&c,500);
    c.optical_bit_us=c.now_us-c.optical_bit_period_us; advance(&c,500);
    assert(c.timing_fault && !c.optical_active && !c.light_mask && c.last_stop==BEACON_STOP_TIMING);
    assert(beacon_core_apply(&c,&cmd)==BEACON_TIMING_FAULT);
    beacon_command_t off={.action=BEACON_OFF}; assert(beacon_core_apply(&c,&off)==BEACON_OK);
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK); beacon_core_stop(&c,BEACON_STOP_OTA);
    assert(!c.optical_active && !c.light_mask);
    pass("optical_parser_identity_defaults_lease_wifi_late_and_truncated_stale_frame");
}
static void trace(const char *path)
{
    FILE *f = fopen(path, "w"); assert(f);
    fprintf(f, "time_us,light_mask,gpio_high_mask\n");
    beacon_core_t c = fresh(); beacon_command_t cmd = configuration(&c, 2);
    assert(beacon_core_apply(&c, &cmd) == BEACON_OK); start(&c, 10000);
    for (unsigned i = 0; i <= 12000; ++i) {
        fprintf(f, "%llu,%u,%u\n", (unsigned long long)c.now_us, c.light_mask, beacon_gpio_high_mask(c.light_mask));
        advance(&c, 500);
    }
    fclose(f);
}
static void test_pool_tx(void)
{
    for (unsigned crc=8; crc<=16; crc+=8) {
        beacon_core_t c=fresh();
        beacon_command_t cmd={.action=BEACON_OPT_START,.bitrate=400,.crc_bits=crc,.lease_ms=5000,.expiry_ms=1000,.optical_test=true};
        assert(beacon_core_apply(&c,&cmd)==BEACON_OK);
        assert(c.optical_frame_bytes==(crc==8?7:8) && c.optical_period_ms==(crc==8?164:184));
        c.optical_sent=5999; c.optical_seq=31; advance(&c,500);
        uint8_t wire[OL_FRAME_BYTES]={0};
        for (unsigned bit=0;bit<c.optical_frame_bytes*8u;bit++) {
            if(c.light_mask) wire[bit/8] |= 0x80u>>(bit%8);
            advance(&c,2500);
        }
        ol_packet_t p; assert(ol_pool_decode_crc(wire,&p,crc));
        assert(p.sequence==31 && p.x_mm==6999 && p.y_mm==7999 && c.optical_seq==0);
        wire[3]^=1; assert(!ol_pool_decode_crc(wire,&p,crc));
        beacon_core_stop(&c,BEACON_STOP_OTA); assert(!c.optical_active && !c.light_mask);
    }
    beacon_core_t c=fresh(); beacon_command_t cmd={.action=BEACON_OPT_START,.bitrate=400,.lease_ms=2000,.expiry_ms=1000};
    assert(beacon_core_apply(&c,&cmd)==BEACON_OK && c.optical_crc_bits==8);
    cmd=(beacon_command_t){.action=BEACON_OPT_UPDATE,.x_mm=10001,.y_mm=0};
    assert(beacon_core_apply(&c,&cmd)==BEACON_INVALID && !c.optical_pending);
    cmd.x_mm=10000; cmd.y_mm=8000; assert(beacon_core_apply(&c,&cmd)==BEACON_OK);
    const char *err; beacon_command_t parsed;
    const char *s="{\"action\":\"start\",\"device_id\":\"abc\",\"channel\":1,\"bitrate\":400,\"mode\":\"test\",\"offline\":true}";
    assert(beacon_parse_optical(s,strlen(s),"abc",&parsed,&err) && parsed.crc_bits==8);
    pass("pool_crc8_crc16_wire_timing_bounds_and_sequence");
}
int main(int argc, char **argv)
{
    test_boot_and_polarity(); test_parser(); test_config_atomicity(); test_waveform();
    test_leases_and_restore(); test_stop_and_fault(); test_long_uptime(); test_optical(); test_pool_tx();
    if (argc == 2) trace(argv[1]);
    printf("%u C test groups passed\n", tests);
    return 0;
}
