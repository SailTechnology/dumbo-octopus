/* 独立牺牲样板固件。仅 USB Serial/JTAG；不驱动舵机、LED 或其他 GPIO。 */
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <limits.h>
#include <assert.h>
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_random.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_partition.h"
#include "esp_flash.h"
#include "esp_psram.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "esp_app_desc.h"
#include "driver/usb_serial_jtag.h"
#include "driver/temperature_sensor.h"
#include "soc/rtc.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "wifi_credentials.local.h"

#define MAGIC 0x31525450u /* PTR1 little endian */
#define SAMPLE_US 5000000LL
#define DURATION_US (6LL * 60 * 60 * 1000000)
#define PS_BYTES (6u * 1024 * 1024)
#define SR_BYTES (64u * 1024)
#define SECTOR 4096u
#define CPU_EXPECT 0xf6e37410u
enum { BOOT=1, SAMPLE=2, STOP=3, RECOVERY=4, ARMED=5 };
enum { F_INIT=1, F_LOG=2, F_STALL=4, F_FULL=8, F_TEMP=16,
       F_OLD_CORRUPT=32, F_HEAP=64, F_CLOCK_MEASURE=128 };
enum { R_NONE=0, R_TIME=1, R_USER=2, R_ERROR=3, R_REBOOT=4 };
/* A record is 64 little-endian uint32 words; word 63 is IEEE CRC32. */
enum { W_MAGIC, W_VERSION, W_KIND, W_SEQ, W_BOOT, W_US_LO, W_US_HI,
       W_RESET, W_FLAGS, W_C0_PASS, W_C1_PASS, W_C0_ERR, W_C1_ERR,
       W_C0_US, W_C1_US, W_SR_PASS, W_SR_ERR, W_SR_US,
       W_PS_PASS, W_PS_ERR, W_PS_US, W_PS_BYTES, W_SR_BYTES,
       W_FLASH_PASS, W_FLASH_ERR, W_FLASH_US, W_TEMP_MC,
       W_HEAP_FREE, W_HEAP_MIN, W_RUNNING, W_STOP_REASON,
       W_FIRST_ADDR, W_FIRST_EXPECT, W_FIRST_ACTUAL, W_FIRST_REGION,
       W_FLASH_BYTES, W_PSRAM_BYTES, W_MAC_LO, W_MAC_HI, W_COVERAGE,
       W_APP_SHA=40, W_XTAL_PER_SLOW_WINDOW=48, W_XTAL_PER_FAST_WINDOW,
       W_RTC_LO, W_RTC_HI, W_RTC_SRC, W_CAL_N, W_CLOCK_VERSION, W_CRC=63 };
typedef struct { uint32_t w[64]; } record_t;
_Static_assert(sizeof(record_t)==256, "record size");
typedef struct { uint32_t passes, errors, us; int64_t progress; } stats_t;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static stats_t cpu[2], sr, ps, fl;
static bool running;
static uint32_t flags, stop_reason, boot_id, first_addr=UINT32_MAX,
                first_expect, first_actual, first_region;
static uint32_t flash_bytes, psram_bytes;
static uint32_t *ps_buf, *sr_buf;
static const esp_partition_t *log_part, *scratch_part;
static uint32_t next_slot, bad_slots, occupied;
static bool log_healthy=true;
static bool armed_on_boot;
static int64_t started;
static temperature_sensor_handle_t tsens;
static uint8_t tx_buf[SECTOR], rx_buf[SECTOR];
static uint32_t flash_round;
static bool previous_sector_valid;
static uint32_t previous_sector;
static record_t verify_record;
static SemaphoreHandle_t control_mutex;
static esp_netif_t *station;
static esp_timer_handle_t reconnect_timer;
static uint32_t slow_xtal_count, fast_xtal_count;
static void add_flags(uint32_t f);

/* Raw hardware counts: do NOT convert RTC ticks to 'seconds' using a value
 * calibrated against the very XTAL under test, and do NOT auto-correct clocks.
 * The IDF routine enables RC_FAST/256 temporarily, measures, then restores it.
 * One application task owns calibration; no sleep/DFS/other calibration users. */
static void measure_clocks(void) {
    slow_xtal_count=rtc_clk_cal_internal(RTC_CAL_INTERNAL_OSC,1024);
    fast_xtal_count=rtc_clk_cal_internal(RTC_CAL_8MD256,1024);
    if(!slow_xtal_count || !fast_xtal_count) add_flags(F_CLOCK_MEASURE);
}

static uint32_t crc32(const void *data, size_t n) {
    uint32_t c=UINT32_MAX; const uint8_t *p=data;
    while(n--) { c ^= *p++; for(int b=0;b<8;b++) c=(c>>1)^(0xedb88320u & (0u-(c&1))); }
    return ~c;
}
static uint32_t mix(uint32_t x) { x^=x<<13; x^=x>>17; x^=x<<5; return x; }
static bool active(void) {
    portENTER_CRITICAL(&mux); bool v=running; portEXIT_CRITICAL(&mux); return v;
}
static void add_flags(uint32_t f) {
    portENTER_CRITICAL(&mux); flags|=f; portEXIT_CRITICAL(&mux);
}
static uint32_t sat_add(uint32_t a, uint32_t b) { return UINT32_MAX-a < b ? UINT32_MAX : a+b; }
static void update(stats_t *s, uint32_t errors, uint32_t us) {
    portENTER_CRITICAL(&mux);
    s->passes=sat_add(s->passes, 1); s->errors=sat_add(s->errors, errors);
    s->us=us; s->progress=esp_timer_get_time();
    portEXIT_CRITICAL(&mux);
}
static void memory_error(uint32_t offset, uint32_t expected, uint32_t actual, uint32_t region) {
    portENTER_CRITICAL(&mux);
    if(first_addr==UINT32_MAX) { first_addr=offset; first_expect=expected;
        first_actual=actual; first_region=region; }
    portEXIT_CRITICAL(&mux);
}
static void cpu_task(void *arg) {
    unsigned core=(unsigned)(uintptr_t)arg;
    volatile uint32_t seed=0x12345678u;
    volatile float input=0.5f;
    for(;;) {
        if(!active()) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        int64_t t=esp_timer_get_time(); uint32_t errors=0;
        /* Repeat fixed-vector arithmetic; volatile inputs prevent constant folding. */
        for(int batch=0;batch<32;batch++) {
            uint32_t x=seed;
            for(int i=0;i<4096;i++) x=mix(x);
            float y=0.0f;
            for(int i=1;i<=256;i++) y+=(float)i*input;
            if(x!=CPU_EXPECT || y!=16448.0f) errors++;
        }
        update(&cpu[core], errors, (uint32_t)(esp_timer_get_time()-t));
        vTaskDelay(1); /* Let idle/WDT and other work run; not a 100% utilisation claim. */
    }
}
static uint32_t pattern(uint32_t index, uint32_t round) {
    switch(round%6) {
        case 0: return 0;
        case 1: return UINT32_MAX;
        case 2: return 0xaaaaaaaau;
        case 3: return 0x55555555u;
        case 4: return mix(index ^ (round*0x9e3779b9u) ^ 0x13579bdfu);
        default: return ~mix(index ^ ((round-1)*0x9e3779b9u) ^ 0x13579bdfu);
    }
}
static bool memory_pass(volatile uint32_t *p, uint32_t bytes, uint32_t round,
                        stats_t *s, uint32_t region) {
    int64_t t=esp_timer_get_time(); uint32_t errors=0, n=bytes/4;
    /* Full write THEN full read. PSRAM region is far larger than the CPU cache. */
    for(uint32_t i=0;i<n;i++) {
        p[i]=pattern(i,round);
        if((i & 4095)==4095) { vTaskDelay(1); if(!active()) return false; }
    }
    for(uint32_t i=0;i<n;i++) {
        uint32_t expected=pattern(i,round), actual=p[i];
        if(actual!=expected) { errors=sat_add(errors,1); memory_error(i*4,expected,actual,region); }
        if((i & 4095)==4095) { vTaskDelay(1); if(!active()) return false; }
    }
    update(s, errors, (uint32_t)(esp_timer_get_time()-t)); return true;
}
static void mem_task(void *arg) {
    (void)arg; uint32_t round=0;
    for(;;) {
        if(!active()) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        if(!memory_pass(sr_buf,SR_BYTES,round,&sr,1)) continue;
        if(!memory_pass(ps_buf,PS_BYTES,round,&ps,2)) continue;
        round++;
    }
}
static bool erased(const record_t *r) {
    for(int i=0;i<64;i++) if(r->w[i]!=UINT32_MAX) return false;
    return true;
}
static bool valid(const record_t *r) {
    return r->w[W_MAGIC]==MAGIC && r->w[W_VERSION]==1 && r->w[W_CRC]==crc32(r,252);
}
static bool scan_log(void) {
    if(!log_part) return false;
    record_t r; bool first_is_arm=false;
    for(uint32_t i=0;i<log_part->size/sizeof(r);i++) {
        if(esp_partition_read(log_part,i*sizeof(r),&r,sizeof(r))!=ESP_OK) return false;
        if(i==0) first_is_arm=valid(&r) && r.w[W_KIND]==ARMED;
        if(!erased(&r)) { next_slot=i+1; occupied++; if(!valid(&r)) bad_slots++; }
        if((i&63)==63) vTaskDelay(1);
    }
    if(bad_slots) add_flags(F_OLD_CORRUPT);
    armed_on_boot=(next_slot==1 && occupied==1 && bad_slots==0 && first_is_arm);
    return true;
}
static void snapshot(record_t *r, uint32_t kind) {
    memset(r,0,sizeof(*r)); uint32_t *w=r->w;
    int64_t now=esp_timer_get_time();
    w[W_MAGIC]=MAGIC; w[W_VERSION]=1; w[W_KIND]=kind; w[W_SEQ]=next_slot;
    w[W_BOOT]=boot_id; w[W_US_LO]=(uint32_t)now; w[W_US_HI]=(uint32_t)(now>>32);
    w[W_RESET]=esp_reset_reason();
    portENTER_CRITICAL(&mux);
    w[W_FLAGS]=flags;
    w[W_C0_PASS]=cpu[0].passes; w[W_C1_PASS]=cpu[1].passes;
    w[W_C0_ERR]=cpu[0].errors; w[W_C1_ERR]=cpu[1].errors;
    w[W_C0_US]=cpu[0].us; w[W_C1_US]=cpu[1].us;
    w[W_SR_PASS]=sr.passes; w[W_SR_ERR]=sr.errors; w[W_SR_US]=sr.us;
    w[W_PS_PASS]=ps.passes; w[W_PS_ERR]=ps.errors; w[W_PS_US]=ps.us;
    w[W_RUNNING]=running; w[W_STOP_REASON]=stop_reason;
    w[W_FIRST_ADDR]=first_addr; w[W_FIRST_EXPECT]=first_expect;
    w[W_FIRST_ACTUAL]=first_actual; w[W_FIRST_REGION]=first_region;
    portEXIT_CRITICAL(&mux);
    w[W_FLASH_PASS]=fl.passes; w[W_FLASH_ERR]=fl.errors; w[W_FLASH_US]=fl.us;
    w[W_PS_BYTES]=ps_buf ? PS_BYTES : 0; w[W_SR_BYTES]=sr_buf ? SR_BYTES : 0;
    float temp=0;
    if(tsens && temperature_sensor_get_celsius(tsens,&temp)==ESP_OK)
        w[W_TEMP_MC]=(uint32_t)(int32_t)(temp*1000);
    else { w[W_TEMP_MC]=(uint32_t)INT32_MIN; w[W_FLAGS]|=F_TEMP; }
    w[W_HEAP_FREE]=heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    w[W_HEAP_MIN]=heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    w[W_FLASH_BYTES]=flash_bytes; w[W_PSRAM_BYTES]=psram_bytes;
    uint8_t mac[6]={0}; esp_efuse_mac_get_default(mac);
    memcpy(&w[W_MAC_LO],mac,6);
    w[W_COVERAGE]=(cpu[0].passes?1:0)|(cpu[1].passes?2:0)|
        (sr.passes>=6?4:0)|(ps.passes>=6?8:0)|(fl.passes?16:0);
    memcpy(&w[W_APP_SHA],esp_app_get_description()->app_elf_sha256,32);
    uint64_t rtc_ticks=rtc_time_get();
    w[W_XTAL_PER_SLOW_WINDOW]=slow_xtal_count;
    w[W_XTAL_PER_FAST_WINDOW]=fast_xtal_count;
    w[W_RTC_LO]=(uint32_t)rtc_ticks; w[W_RTC_HI]=(uint32_t)(rtc_ticks>>32);
    w[W_RTC_SRC]=rtc_clk_slow_src_get(); w[W_CAL_N]=1024; w[W_CLOCK_VERSION]=1;
    w[W_CRC]=crc32(r,252);
}
static bool append_record(uint32_t kind) {
    if(!log_healthy || !log_part) return false;
    if(next_slot>=log_part->size/sizeof(record_t)) { add_flags(F_FULL); return false; }
    record_t r; snapshot(&r,kind);
    uint32_t offset=next_slot++*sizeof(r); /* Never reuse a torn/failed slot. */
    esp_err_t e=esp_partition_write(log_part,offset,&r,sizeof(r));
    if(e==ESP_OK) e=esp_partition_read(log_part,offset,&verify_record,sizeof(r));
    if(e!=ESP_OK || memcmp(&r,&verify_record,sizeof(r))) {
        add_flags(F_LOG); log_healthy=false; return false;
    }
    occupied++; return true;
}
static void stop_test(uint32_t reason) {
    portENTER_CRITICAL(&mux); running=false; stop_reason=reason; portEXIT_CRITICAL(&mux);
    /* Wait for in-flight bounded CPU batches to leave the counters stable. */
    vTaskDelay(pdMS_TO_TICKS(100));
    append_record(STOP);
}
static void flash_test(void) {
    int64_t t=esp_timer_get_time(); uint32_t errors=0;
    /* Check retention of the PREVIOUS write before rotating to the next sector. */
    if(previous_sector_valid) {
        if(esp_partition_read(scratch_part,previous_sector,rx_buf,SECTOR)!=ESP_OK ||
           memcmp(tx_buf,rx_buf,SECTOR)) errors++;
    }
    uint32_t offset=(flash_round%(scratch_part->size/SECTOR))*SECTOR;
    for(uint32_t i=0;i<SECTOR;i++) tx_buf[i]=(uint8_t)mix(i^(flash_round*0x9e3779b9u)^0x42f00du);
    esp_err_t e=esp_partition_erase_range(scratch_part,offset,SECTOR);
    if(e==ESP_OK) e=esp_partition_read(scratch_part,offset,rx_buf,SECTOR);
    if(e==ESP_OK) { for(uint32_t i=0;i<SECTOR;i++) if(rx_buf[i]!=255) { errors++; break; } }
    if(e==ESP_OK) e=esp_partition_write(scratch_part,offset,tx_buf,SECTOR);
    if(e==ESP_OK) e=esp_partition_read(scratch_part,offset,rx_buf,SECTOR);
    if(e!=ESP_OK || memcmp(tx_buf,rx_buf,SECTOR)) errors++;
    previous_sector_valid=(e==ESP_OK); previous_sector=offset; flash_round++;
    update(&fl,errors,(uint32_t)(esp_timer_get_time()-t));
}
static bool send_text(const char *text) {
    size_t n=strlen(text);
    while(n) {
        int sent=usb_serial_jtag_write_bytes(text,n,pdMS_TO_TICKS(200));
        if(sent<=0) return false;
        text+=sent; n-=sent;
    }
    return true;
}
static void reply(const char *fmt, ...) {
    char b[256]; va_list ap; va_start(ap,fmt); vsnprintf(b,sizeof(b),fmt,ap); va_end(ap); send_text(b);
}
static void dump_log(void) {
    if(active()) stop_test(R_USER);
    if(!log_part) { send_text("ERROR no_log_partition\n"); return; }
    reply("BEGIN PTR1 slots=%lu bad=%lu\n",(unsigned long)next_slot,(unsigned long)bad_slots);
    static const char hex[]="0123456789abcdef";
    record_t r; char line[518];
    for(uint32_t i=0;i<next_slot;i++) {
        if(esp_partition_read(log_part,i*sizeof(r),&r,sizeof(r))!=ESP_OK) {
            reply("ERROR read_slot=%lu\n",(unsigned long)i); return;
        }
        memcpy(line,"REC ",4);
        for(size_t j=0;j<sizeof(r);j++) { uint8_t b=((uint8_t*)&r)[j]; line[4+j*2]=hex[b>>4]; line[5+j*2]=hex[b&15]; }
        line[516]='\n'; line[517]=0;
        if(!send_text(line)) return;
        if((i&15)==15) vTaskDelay(1);
    }
    reply("END slots=%lu\n",(unsigned long)next_slot);
}
static bool init_ready(void) {
    return ps_buf && sr_buf && scratch_part && log_part && flash_bytes==8*1024*1024 &&
           psram_bytes==8*1024*1024 && log_healthy;
}
static void start_test(void) {
    if(!init_ready() || (next_slot!=0 && !armed_on_boot) || flags) { send_text("ERROR not_ready_or_log_not_empty\n"); return; }
    armed_on_boot=false;
    started=esp_timer_get_time();
    portENTER_CRITICAL(&mux); running=true; stop_reason=R_NONE;
    cpu[0].progress=cpu[1].progress=ps.progress=sr.progress=started;
    portEXIT_CRITICAL(&mux);
    if(!append_record(BOOT)) stop_test(R_ERROR);
}
static void command(char *s) {
    if(!strcmp(s,"STATUS")) {
        reply("STATUS fw=pressure-1.1.0 running=%u slots=%lu bad=%lu flags=%lu flash=%lu psram=%lu\n",
              active(),(unsigned long)next_slot,(unsigned long)bad_slots,(unsigned long)flags,
              (unsigned long)flash_bytes,(unsigned long)psram_bytes);
    } else if(!strcmp(s,"STOP")) { if(active()) stop_test(R_USER); send_text("OK STOPPED\n"); }
    else if(!strcmp(s,"DUMP")) dump_log();
    else if(!strcmp(s,"ERASE_AND_ARM_NEXT_BOOT") || !strcmp(s,"ERASE_AND_START_NOW")) {
        /* Explicit destructive command, only sent after the user has saved old data. */
        if(active()) stop_test(R_USER);
        if(!log_part || esp_partition_erase_range(log_part,0,log_part->size)!=ESP_OK) {
            add_flags(F_LOG); send_text("ERROR erase_failed\n"); return;
        }
        next_slot=0; occupied=0; bad_slots=0; log_healthy=true;
        if(!strcmp(s,"ERASE_AND_START_NOW")) {
            vTaskDelay(pdMS_TO_TICKS(300)); esp_restart();
        }
        if(!append_record(ARMED)) { send_text("ERROR arm_write_failed\n"); return; }
        send_text("OK ARMED disconnect_USB_then_power_from_test_supply\n");
    } else send_text("ERROR commands: STATUS STOP DUMP ERASE_AND_ARM_NEXT_BOOT\n");
}
static const char web_page[]=
"<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>"
"<title>Zero 耐压测试</title><style>body{font:18px system-ui;max-width:850px;margin:40px auto;padding:20px}"
"button,a{margin:8px;padding:12px}pre{white-space:pre-wrap}</style><h1>Zero 耐压测试</h1>"
"<p>罐内自动记录，出罐后读取。下载前先停止测试。查看状态不会清日志。</p>"
"<button onclick=refresh()>刷新状态</button><button onclick=ctl('STOP')>停止并保存</button>"
"<a href=/api/pressure/log download=testlog.bin>下载原始日志</a>"
"<p><button onclick=begin()>清除旧日志并开始新测试</button></p><pre id=s>读取中</pre>"
"<p>时钟自检比较主晶振与两路片内RC频率比；不能作为绝对时间精度认证。</p>"
"<script>async function refresh(){s.textContent=JSON.stringify(await(await fetch('/api/pressure/status')).json(),null,2)}"
"async function ctl(x){let r=await fetch('/api/pressure/control',{method:'POST',headers:{'X-Pressure-Control':x},body:x});"
"s.textContent=await r.text()}function begin(){if(confirm('旧日志已经下载保存？确认将擦除旧日志并重启开始测试。'))ctl('ERASE_AND_START_NOW')}refresh()</script>";
static esp_err_t web_index(httpd_req_t *req) {
    httpd_resp_set_type(req,"text/html; charset=utf-8");
    return httpd_resp_send(req,web_page,HTTPD_RESP_USE_STRLEN);
}
static esp_err_t web_busy(httpd_req_t *req) {
    httpd_resp_set_status(req,"503 Service Unavailable");
    return httpd_resp_sendstr(req,"busy");
}
static esp_err_t web_clock(httpd_req_t *req) {
    int64_t t2=esp_timer_get_time(); uint8_t mac[6]; esp_efuse_mac_get_default(mac);
    char b[300]; int64_t t3=esp_timer_get_time();
    snprintf(b,sizeof(b),"{\"boot_id\":%lu,\"rx_us\":%lld,\"tx_us\":%lld,\"mac\":\"%02x%02x%02x%02x%02x%02x\"}",
        (unsigned long)boot_id,(long long)t2,(long long)t3,mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);
    httpd_resp_set_type(req,"application/json"); httpd_resp_set_hdr(req,"Cache-Control","no-store");
    return httpd_resp_send(req,b,HTTPD_RESP_USE_STRLEN);
}
static esp_err_t web_status(httpd_req_t *req) {
    char b[600];
    if(xSemaphoreTake(control_mutex,pdMS_TO_TICKS(1000))!=pdTRUE)
        return web_busy(req);
    snprintf(b,sizeof(b),"{\"firmware\":\"pressure-1.1.0\",\"boot_id\":%lu,\"running\":%s,"
        "\"slots\":%lu,\"bad_slots\":%lu,\"flags\":%lu,\"flash_bytes\":%lu,\"psram_bytes\":%lu,"
        "\"uptime_s\":%.3f,\"xtal_cycles_per_1024_rc_slow\":%lu,\"xtal_cycles_per_1024_rc_fast_div256\":%lu}",
        (unsigned long)boot_id,active()?"true":"false",(unsigned long)next_slot,(unsigned long)bad_slots,
        (unsigned long)flags,(unsigned long)flash_bytes,(unsigned long)psram_bytes,
        esp_timer_get_time()/1e6,(unsigned long)slow_xtal_count,(unsigned long)fast_xtal_count);
    xSemaphoreGive(control_mutex);
    httpd_resp_set_type(req,"application/json"); httpd_resp_set_hdr(req,"Cache-Control","no-store");
    return httpd_resp_send(req,b,HTTPD_RESP_USE_STRLEN);
}
static esp_err_t web_log(httpd_req_t *req) {
    if(xSemaphoreTake(control_mutex,pdMS_TO_TICKS(1000))!=pdTRUE)
        return web_busy(req);
    if(active() || !log_part) {
        xSemaphoreGive(control_mutex);
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"STOP test before download");
    }
    char count[32]; snprintf(count,sizeof(count),"%lu",(unsigned long)next_slot);
    httpd_resp_set_type(req,"application/octet-stream");
    httpd_resp_set_hdr(req,"Content-Disposition","attachment; filename=testlog.bin");
    httpd_resp_set_hdr(req,"X-Record-Count",count); httpd_resp_set_hdr(req,"Cache-Control","no-store");
    uint8_t buf[1024]; esp_err_t e=ESP_OK; uint32_t size=next_slot*256;
    for(uint32_t off=0;off<size;off+=sizeof(buf)) {
        uint32_t n=size-off < sizeof(buf) ? size-off : sizeof(buf);
        e=esp_partition_read(log_part,off,buf,n); if(e!=ESP_OK) break;
        e=httpd_resp_send_chunk(req,(const char*)buf,n); if(e!=ESP_OK) break;
        vTaskDelay(1);
    }
    xSemaphoreGive(control_mutex);
    if(e==ESP_OK) e=httpd_resp_send_chunk(req,NULL,0);
    return e;
}
static esp_err_t web_control(httpd_req_t *req) {
    char action[64],header[64];
    if(req->content_len<1 || req->content_len>=sizeof(action) ||
       httpd_req_get_hdr_value_str(req,"X-Pressure-Control",header,sizeof(header))!=ESP_OK)
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"explicit control header required");
    size_t received=0;
    while(received<req->content_len) {
        int n=httpd_req_recv(req,action+received,req->content_len-received);
        if(n<=0) return ESP_FAIL;
        received+=n;
    }
    action[received]=0;
    if(strcmp(action,header) || (strcmp(action,"STOP") && strcmp(action,"ERASE_AND_START_NOW") &&
       strcmp(action,"ERASE_AND_ARM_NEXT_BOOT")))
        return httpd_resp_send_err(req,HTTPD_400_BAD_REQUEST,"unsupported action");
    if(xSemaphoreTake(control_mutex,pdMS_TO_TICKS(1000))!=pdTRUE)
        return web_busy(req);
    if(!strcmp(action,"ERASE_AND_START_NOW")) {
        if(active()) stop_test(R_USER);
        if(!log_part || esp_partition_erase_range(log_part,0,log_part->size)!=ESP_OK) {
            add_flags(F_LOG); xSemaphoreGive(control_mutex);
            return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"erase failed");
        }
        httpd_resp_sendstr(req,"Erased. Rebooting; wait for Wi-Fi and verify running=true.");
        vTaskDelay(pdMS_TO_TICKS(300)); esp_restart();
    }
    command(action);
    bool ok=(!strcmp(action,"STOP")) || (next_slot==1 && log_healthy);
    xSemaphoreGive(control_mutex);
    if(!ok) return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"control failed");
    return httpd_resp_sendstr(req,"OK");
}
static void reconnect(void *arg) { (void)arg; esp_wifi_connect(); }
static void network_event(void *arg,esp_event_base_t base,int32_t id,void *data) {
    (void)arg; (void)data;
    if(base==WIFI_EVENT && id==WIFI_EVENT_STA_START) esp_wifi_connect();
    else if(base==WIFI_EVENT && id==WIFI_EVENT_STA_DISCONNECTED) {
        esp_timer_stop(reconnect_timer); esp_timer_start_once(reconnect_timer,5000000);
    } else if(base==IP_EVENT && id==IP_EVENT_STA_GOT_IP) esp_timer_stop(reconnect_timer);
}
static esp_err_t start_wifi(void) {
    /* Same private credential entry as the existing controller; no credentials in source/logs. */
    if(!DUMBO_WIFI_SSID[0]) return ESP_ERR_INVALID_STATE;
    ESP_RETURN_ON_ERROR(nvs_flash_init(),"pressure","nvs");
    ESP_RETURN_ON_ERROR(esp_netif_init(),"pressure","netif");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(),"pressure","events");
    station=esp_netif_create_default_wifi_sta(); if(!station) return ESP_ERR_NO_MEM;
    esp_netif_set_hostname(station,"zero-pressure");
    wifi_init_config_t init=WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init),"pressure","wifi");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM),"pressure","storage");
    wifi_config_t cfg={0};
    _Static_assert(sizeof(DUMBO_WIFI_SSID)<=33 && sizeof(DUMBO_WIFI_PASSWORD)<=65,"WiFi length");
    memcpy(cfg.sta.ssid,DUMBO_WIFI_SSID,sizeof(DUMBO_WIFI_SSID)-1);
    memcpy(cfg.sta.password,DUMBO_WIFI_PASSWORD,sizeof(DUMBO_WIFI_PASSWORD)-1);
    cfg.sta.threshold.authmode=WIFI_AUTH_WPA2_PSK; cfg.sta.pmf_cfg.capable=true;
    const esp_timer_create_args_t timer={.callback=reconnect,.name="reconnect"};
    ESP_RETURN_ON_ERROR(esp_timer_create(&timer,&reconnect_timer),"pressure","timer");
    esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,network_event,NULL);
    esp_event_handler_register(IP_EVENT,IP_EVENT_STA_GOT_IP,network_event,NULL);
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA),"pressure","mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA,&cfg),"pressure","config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(),"pressure","start");
    esp_wifi_set_ps(WIFI_PS_NONE);
    httpd_config_t hc=HTTPD_DEFAULT_CONFIG(); hc.stack_size=6144;
    hc.lru_purge_enable=true; hc.send_wait_timeout=3; hc.recv_wait_timeout=3;
    httpd_handle_t server; ESP_RETURN_ON_ERROR(httpd_start(&server,&hc),"pressure","http");
    const httpd_uri_t routes[]={
        {.uri="/",.method=HTTP_GET,.handler=web_index},
        {.uri="/api/pressure/status",.method=HTTP_GET,.handler=web_status},
        {.uri="/api/pressure/clock",.method=HTTP_GET,.handler=web_clock},
        {.uri="/api/pressure/log",.method=HTTP_GET,.handler=web_log},
        {.uri="/api/pressure/control",.method=HTTP_POST,.handler=web_control}};
    for(unsigned i=0;i<sizeof(routes)/sizeof(routes[0]);i++)
        ESP_RETURN_ON_ERROR(httpd_register_uri_handler(server,&routes[i]),"pressure","route");
    return ESP_OK;
}
void app_main(void) {
    boot_id=esp_random();
    control_mutex=xSemaphoreCreateMutex(); assert(control_mutex);
    usb_serial_jtag_driver_config_t uc={.rx_buffer_size=256,.tx_buffer_size=2048};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&uc));
    log_part=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,0x41,"testlog");
    scratch_part=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,0x40,"scratch");
    if(esp_flash_get_size(NULL,&flash_bytes)!=ESP_OK) add_flags(F_INIT);
    psram_bytes=esp_psram_get_size();
    ps_buf=heap_caps_malloc(PS_BYTES,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT);
    sr_buf=heap_caps_malloc(SR_BYTES,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    temperature_sensor_config_t tc=TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10,80);
    if(temperature_sensor_install(&tc,&tsens)!=ESP_OK) tsens=NULL;
    else if(temperature_sensor_enable(tsens)!=ESP_OK) tsens=NULL;
    log_healthy=scan_log();
    xSemaphoreTake(control_mutex,portMAX_DELAY);
    /* Do not gate the autonomous test on hotspot availability. */
    if(start_wifi()!=ESP_OK) send_text("WIFI_INIT_FAILED USB recovery remains available\n");
    if(!init_ready()) add_flags(F_INIT);
    if(xTaskCreatePinnedToCore(cpu_task,"cpu0",3072,(void*)0,1,NULL,0)!=pdPASS) add_flags(F_INIT);
    if(xTaskCreatePinnedToCore(cpu_task,"cpu1",3072,(void*)1,1,NULL,1)!=pdPASS) add_flags(F_INIT);
    if(xTaskCreatePinnedToCore(mem_task,"memory",4096,NULL,1,NULL,0)!=pdPASS) add_flags(F_INIT);
    if(next_slot && !armed_on_boot) {
        /* A restart is not silent continuation. Keep the old run, append this boot once. */
        stop_reason=R_REBOOT; append_record(RECOVERY);
    } else if(flags) { stop_reason=R_ERROR; append_record(STOP); }
    else start_test();
    xSemaphoreGive(control_mutex);
    int64_t sample_due=esp_timer_get_time()+SAMPLE_US, flash_due=esp_timer_get_time();
    char cmd[80]; size_t len=0; bool overflow=false;
    for(;;) {
        xSemaphoreTake(control_mutex,portMAX_DELAY);
        uint8_t ch;
        while(usb_serial_jtag_read_bytes(&ch,1,0)==1) {
            if(ch=='\n') { if(!overflow) { cmd[len]=0; command(cmd); } len=0; overflow=false; }
            else if(ch!='\r') { if(len<sizeof(cmd)-1) cmd[len++]=ch; else overflow=true; }
        }
        int64_t now=esp_timer_get_time();
        if(active()) {
            if(now>=flash_due) { flash_test(); flash_due=esp_timer_get_time()+60000000LL; }
            if(now>=sample_due) {
                measure_clocks();
                if(!heap_caps_check_integrity_all(false)) add_flags(F_HEAP);
                portENTER_CRITICAL(&mux);
                if(now-cpu[0].progress>10000000 || now-cpu[1].progress>10000000 ||
                   now-ps.progress>30000000 || now-sr.progress>30000000) flags|=F_STALL;
                uint32_t f=flags;
                portEXIT_CRITICAL(&mux);
                if(f || next_slot>=log_part->size/sizeof(record_t)-2) {
                    if(!f) add_flags(F_FULL);
                    stop_test(R_ERROR);
                } else if(!append_record(SAMPLE)) stop_test(R_ERROR);
                sample_due=esp_timer_get_time()+SAMPLE_US;
            }
            if(active() && now-started>=DURATION_US) stop_test(R_TIME);
        }
        xSemaphoreGive(control_mutex);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
