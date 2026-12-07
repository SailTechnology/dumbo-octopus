#include <string.h>
#include "board_config.h"
#include "board_i2c.h"
#include "power_monitor.h"
#include "fin_batch.h"
#include "servo_test.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "cpu_load.h"

static const char *TAG = "power";
#define INA_FAST_HZ 400000U
#define INA_SAFE_HZ 100000U
#define INA_SCAN_WORDS 12U
#define INA_FORCE_AFTER_US 75000
#define INA_SAMPLER_STALE_US 20000
#define INA_RUNTIME_TIMEOUT_MS 10
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static power_snapshot_t s_snapshot;
static i2c_master_dev_handle_t s_ina[2];
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cal;
static uint32_t s_i2c_read_retries;
static SemaphoreHandle_t s_ina_service_mutex;
static int64_t s_service_ping_us;
static uint32_t s_enable_generation;
static unsigned s_ina_speed[2] = {INA_FAST_HZ,INA_FAST_HZ};
static bool s_power_ready;
static struct {
    bool active, ever;
    unsigned word;
    uint32_t generation;
    int64_t started_us, slot_us, shunt_us;
    uint16_t shunt;
    esp_err_t config_error[2], shunt_error;
} s_scan;
static uint32_t s_ina_read_budget[2];
static const adc_channel_t s_adc_channels[] = {ADC_CHANNEL_0, ADC_CHANNEL_1};

void power_monitor_get(power_snapshot_t *snapshot)
{
    portENTER_CRITICAL(&s_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
}

static esp_err_t read_word(i2c_master_dev_handle_t device, uint8_t reg, uint16_t *word)
{
    if (!device) return ESP_ERR_INVALID_STATE;
    uint8_t bytes[2];
    uint8_t address=device==s_ina[0]?0x40:0x41;
    esp_err_t err = board_i2c_transmit_receive(device, address, &reg, 1, bytes, 2, 50);
    if (err == ESP_ERR_TIMEOUT || err == BOARD_I2C_ERR_BUSY) {
        /* Retry only this read after a shared-bus timeout. Do not reuse old
         * current data or retry any actuator/parameter write. */
        ++s_i2c_read_retries;
        vTaskDelay(1);
        err = board_i2c_transmit_receive(device, address, &reg, 1, bytes, 2, 50);
    }
    if (err == ESP_OK) *word = ((uint16_t)bytes[0] << 8) | bytes[1];
    return err;
}

/* Only this service owns scan state. The optical task calls it once per idle
 * slot; the battery task takes over if the optical heartbeat stops. Both use a
 * nonblocking mutex, so an INA transfer can never race another scan or fallback. */
static esp_err_t ina_set_speed(unsigned chip, unsigned speed)
{
    if (s_ina[chip]) {
        esp_err_t err=board_i2c_remove_device(s_ina[chip],0x40+chip);
        if (err!=ESP_OK) return err;
        s_ina[chip]=NULL;
    }
    s_ina_speed[chip]=speed;
    const i2c_device_config_t config={.dev_addr_length=I2C_ADDR_BIT_LEN_7,
        .device_address=0x40+chip,.scl_speed_hz=speed};
    return board_i2c_add_device(&config,&s_ina[chip]);
}

static esp_err_t configure_ina(unsigned chip, unsigned speed)
{
    esp_err_t err=ina_set_speed(chip,speed);
    if (err!=ESP_OK) return err;
    const uint16_t configuration=chip ? 0x6327 : 0x7327;
    const uint8_t message[]={0, configuration>>8, configuration&0xff};
    err=board_i2c_transmit(s_ina[chip],0x40+chip,message,sizeof(message),50);
    uint16_t actual=0;
    if (err==ESP_OK) err=read_word(s_ina[chip],0,&actual);
    if (err==ESP_OK && actual!=configuration) err=ESP_ERR_INVALID_RESPONSE;
    return err;
}

static bool ina_service_step(int64_t deadline, bool use_direct)
{
    if (!s_power_ready || !s_ina_service_mutex || xSemaphoreTake(s_ina_service_mutex,0)!=pdTRUE) return false;
    int64_t now=esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    unsigned interval=s_snapshot.ina_poll_ms ? s_snapshot.ina_poll_ms : POWER_INA_IDLE_POLL_MS;
    uint32_t generation=s_enable_generation;
    portEXIT_CRITICAL(&s_lock);
    if (!s_scan.active) {
        int64_t interval_us=(int64_t)interval*1000;
        int64_t due=!s_scan.ever || generation!=s_scan.generation ? now : s_scan.slot_us+interval_us;
        if (now<due) {
            xSemaphoreGive(s_ina_service_mutex); return false;
        }
        /* Anchor on the schedule; skip missed cycles instead of drifting or
         * reading back-to-back scans for samples that no longer exist. */
        s_scan.slot_us=due+((now-due)/interval_us)*interval_us;
        s_scan.active=true; s_scan.word=0; s_scan.started_us=now;
        s_scan.generation=generation;
    }
    unsigned chip=s_scan.word>=7, local=s_scan.word-(chip ? 7 : 0);
    unsigned channel=chip*3+(local ? (local-1)/2 : 0);
    uint8_t reg=local; /* config, CH1 shunt/bus, CH2 shunt/bus, [CH3]. */
    bool direct = use_direct && s_ina[chip] && s_ina_speed[chip] == INA_FAST_HZ;
    unsigned budget=(45000000U+s_ina_speed[chip]-1)/s_ina_speed[chip]+55;
    if (!direct && s_ina_read_budget[chip]>budget) budget=s_ina_read_budget[chip];
    bool forced=deadline-now<budget;
    if (forced && now-s_scan.started_us<INA_FORCE_AFTER_US) {
        portENTER_CRITICAL(&s_lock); ++s_snapshot.ina_slot_deferrals; portEXIT_CRITICAL(&s_lock);
        xSemaphoreGive(s_ina_service_mutex); return false;
    }
    /* Never starve current protection to improve an optical throughput number.
     * Under overload a forced single read is counted and may delay an eye slot. */
    uint8_t bytes[2]={0};
    esp_err_t err=ESP_OK;
    if (!s_ina[chip]) err=ina_set_speed(chip,s_ina_speed[chip]);
    if (err==ESP_OK) {
        if (direct) err=board_i2c_direct_read(0x40+chip,reg,bytes,sizeof(bytes));
        if (!direct || err!=ESP_OK)
            err=board_i2c_transmit_receive(s_ina[chip],0x40+chip,&reg,1,bytes,sizeof(bytes),INA_RUNTIME_TIMEOUT_MS);
    }
    int64_t acquired=esp_timer_get_time();
    uint32_t duration=(uint32_t)(acquired-now);
    if (err==ESP_OK && !direct) {
        /* Don't use the all-time maximum as a permanent slot budget. */
        uint32_t estimate=s_ina_read_budget[chip], sample=duration+15;
        s_ina_read_budget[chip]=sample>=estimate ? sample : estimate-(estimate-sample+3)/4;
    }
    uint16_t word=((uint16_t)bytes[0]<<8)|bytes[1];
    if (!local && err==ESP_OK && word!=(chip ? 0x6327 : 0x7327)) err=ESP_ERR_INVALID_RESPONSE;
    portENTER_CRITICAL(&s_lock);
    if (forced) ++s_snapshot.ina_forced_reads;
    if (err==ESP_OK && duration>s_snapshot.ina_max_read_us) s_snapshot.ina_max_read_us=duration;
    s_snapshot.ina_i2c_hz[chip]=s_ina_speed[chip];
    if (err!=ESP_OK) ++s_snapshot.errors;
    if (!local) {
        s_scan.config_error[chip]=err;
        if (err==ESP_OK) s_snapshot.ina_config[chip]=word;
        else for(unsigned q=chip*3;q<(chip ? 5U : 3U);++q) s_snapshot.channels[q].error=err;
    } else if (local%2) {
        s_scan.shunt=word; s_scan.shunt_error=err; s_scan.shunt_us=acquired;
        if (err!=ESP_OK) s_snapshot.channels[channel].error=err;
    } else {
        power_channel_t *item=&s_snapshot.channels[channel];
        item->error=s_scan.config_error[chip]!=ESP_OK ? s_scan.config_error[chip] :
            s_scan.shunt_error!=ESP_OK ? s_scan.shunt_error : err;
        if (item->error==ESP_OK) {
            item->raw_shunt=(int16_t)s_scan.shunt; item->raw_bus=(int16_t)word;
            item->shunt_mv=(int16_t)s_scan.shunt/8*0.040f;
            item->bus_v=(int16_t)word/8*0.008f;
            item->current_a=item->shunt_mv*.001f/BOARD_CURRENT_SHUNT_OHMS;
            /* The older shunt timestamp defines current freshness. */
            item->updated_ms=s_scan.shunt_us/1000;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    if (err!=ESP_OK && err!=BOARD_I2C_ERR_BUSY && s_ina_speed[chip]>INA_SAFE_HZ) {
        /* Electrical/transport failure is visible first; slower retries are
         * sticky and never advertised as compatible with guaranteed 250 Hz. */
        (void)ina_set_speed(chip,INA_SAFE_HZ);
        s_ina_read_budget[chip]=0;
        portENTER_CRITICAL(&s_lock);
        ++s_snapshot.ina_i2c_fallbacks[chip]; s_snapshot.ina_i2c_hz[chip]=s_ina_speed[chip];
        portEXIT_CRITICAL(&s_lock);
    }
    if (++s_scan.word==INA_SCAN_WORDS) {
        s_scan.active=false; s_scan.ever=true;
        portENTER_CRITICAL(&s_lock);
        ++s_snapshot.ina_samples; s_snapshot.ina_updated_ms=acquired/1000;
        s_snapshot.ina_last_scan_us=(uint32_t)(acquired-s_scan.started_us);
        portEXIT_CRITICAL(&s_lock);
    }
    xSemaphoreGive(s_ina_service_mutex); return true;
}

bool power_monitor_bus_step(int64_t deadline_us, bool use_direct)
{
    portENTER_CRITICAL(&s_lock); s_service_ping_us=esp_timer_get_time(); portEXIT_CRITICAL(&s_lock);
    return ina_service_step(deadline_us, use_direct);
}

static void power_battery_step(void)
{
    static bool was_enabled=false;
    power_snapshot_t data={0};
    servo_test_snapshot_t servo;
    servo_test_get(&servo);
    data.ina_poll_ms=!servo.enabled && !fin_batch_live() ? POWER_INA_IDLE_POLL_MS :
        servo.deadline_ms ? POWER_INA_PROBE_POLL_MS : POWER_INA_ACTIVE_POLL_MS;
    portENTER_CRITICAL(&s_lock);
    s_snapshot.ina_poll_ms=data.ina_poll_ms;
    if (servo.enabled && !was_enabled) ++s_enable_generation;
    portEXIT_CRITICAL(&s_lock);
    was_enabled=servo.enabled;

    uint32_t adc_errors=0;
    for (unsigned ch=0; ch<2; ++ch) {
        int sum=0, mv=0;
        esp_err_t err=s_adc ? ESP_OK : ESP_ERR_INVALID_STATE;
        for (unsigned i=0; i<64 && err==ESP_OK; ++i) {
            int raw;
            err=adc_oneshot_read(s_adc,s_adc_channels[ch],&raw);
            if (err==ESP_OK) sum+=raw;
        }
        data.adc_raw[ch]=sum/64;
        if (err==ESP_OK && s_cal) err=adc_cali_raw_to_voltage(s_cal,data.adc_raw[ch],&mv);
        /* No uncalibrated raw/4095*3.3 fallback. */
        data.adc_pin_mv[ch]=mv;
        data.adc_valid[ch]=err==ESP_OK && s_cal && mv>=150 && mv<=3100 && data.adc_raw[ch]<4090;
        if (err!=ESP_OK) ++adc_errors;
    }
    data.pack_v=data.adc_pin_mv[0]*.001f*BOARD_BATTERY_PACK_DIVIDER*BOARD_BATTERY_PACK_CALIBRATION;
    data.midpoint_v=data.adc_pin_mv[1]*.001f*BOARD_BATTERY_MID_DIVIDER;
    data.battery_input_present=data.adc_valid[0] && data.pack_v>1.0f;
    data.midpoint_connected=data.adc_valid[1] && data.midpoint_v>.5f && data.midpoint_v<data.pack_v;
    data.upper_cell_v=data.pack_v-data.midpoint_v;
    uint64_t acquired=esp_timer_get_time()/1000;
    portENTER_CRITICAL(&s_lock);
    s_snapshot.adc_ready=s_adc!=NULL;
    s_snapshot.adc_efuse_calibrated=s_cal!=NULL;
    s_snapshot.battery_input_present=data.battery_input_present;
    s_snapshot.midpoint_connected=data.midpoint_connected;
    s_snapshot.pack_v=data.pack_v;
    s_snapshot.midpoint_v=data.midpoint_v;
    s_snapshot.upper_cell_v=data.upper_cell_v;
    memcpy(s_snapshot.adc_raw,data.adc_raw,sizeof(data.adc_raw));
    memcpy(s_snapshot.adc_pin_mv,data.adc_pin_mv,sizeof(data.adc_pin_mv));
    memcpy(s_snapshot.adc_valid,data.adc_valid,sizeof(data.adc_valid));
    s_snapshot.i2c_read_retries=s_i2c_read_retries;
    s_snapshot.updated_ms=acquired;
    s_snapshot.errors+=adc_errors;
    bool log=(++s_snapshot.samples)%50==1;
    if (log) data=s_snapshot;
    portEXIT_CRITICAL(&s_lock);
    if (log) ESP_LOGI(TAG, "pack=%.3fV mid=%.3fV ADC=%d/%d input=%d I=%.3f,%.3f,%.3f,%.3f,%.3fA errors=%lu",
        data.pack_v, data.midpoint_v, data.adc_raw[0], data.adc_raw[1], data.battery_input_present,
        data.channels[0].current_a, data.channels[1].current_a, data.channels[2].current_a,
        data.channels[3].current_a, data.channels[4].current_a, (unsigned long)data.errors);
}

static bool power_recover_bus_step(void)
{
    int64_t now=esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    int64_t ping=s_service_ping_us;
    portEXIT_CRITICAL(&s_lock);
    return (!ping || now-ping>INA_SAMPLER_STALE_US) && ina_service_step(now+10000, false);
}

static void power_task(void *argument)
{
    (void)argument;
    cpu_load_track_task(CPU_LOAD_POWER);
    const TickType_t battery_period=pdMS_TO_TICKS(100), tick=pdMS_TO_TICKS(5);
    TickType_t wake=xTaskGetTickCount(), next_battery=wake;
    while (true) {
        TickType_t now=xTaskGetTickCount();
        if ((int32_t)(now-next_battery)>=0) {
            next_battery+=((now-next_battery)/battery_period+1)*battery_period;
            power_battery_step();
        }
        /* An unavailable sampler still gets current data, one word per
         * wake. A stalled I2C call cannot queue a whole scan ahead of ADC. */
        (void)power_recover_bus_step();
        now=xTaskGetTickCount();
        if (now-wake>=tick) wake=now;
        vTaskDelayUntil(&wake,tick);
    }
}

esp_err_t power_monitor_start(void)
{
    if(s_ina_service_mutex) return ESP_ERR_INVALID_STATE;
    s_ina_service_mutex=xSemaphoreCreateMutex();
    if(!s_ina_service_mutex) return ESP_ERR_NO_MEM;
    esp_err_t first_error = board_i2c_init();
    if (first_error == ESP_OK) {
        for (unsigned int i = 0; i < 2; ++i) {
            /* Four-sample average, 1.1 ms per shunt/bus conversion, continuous.
             * U3 CH3 is unwired and stays disabled. U1=0x7327, U3=0x6327. */
            esp_err_t err=configure_ina(i,INA_FAST_HZ);
            if (err!=ESP_OK) {
                err=configure_ina(i,INA_SAFE_HZ);
                ++s_snapshot.ina_i2c_fallbacks[i];
            }
            s_snapshot.ina_i2c_hz[i]=s_ina[i] ? s_ina_speed[i] : 0;
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "INA %u configuration: %s", i, esp_err_to_name(err));
                if (first_error == ESP_OK) first_error = err;
            }
        }
    }
    const adc_oneshot_unit_init_cfg_t adc_config = {.unit_id = ADC_UNIT_1};
    esp_err_t err = adc_oneshot_new_unit(&adc_config, &s_adc);
    const adc_oneshot_chan_cfg_t channel = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    for (unsigned int i = 0; err == ESP_OK && i < 2; ++i) err = adc_oneshot_config_channel(s_adc, s_adc_channels[i], &channel);
    if (err != ESP_OK && first_error == ESP_OK) first_error = err;
    const adc_cali_curve_fitting_config_t cal_config = {
        .unit_id = ADC_UNIT_1, .chan = ADC_CHANNEL_0, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12,
    };
    err = adc_cali_create_scheme_curve_fitting(&cal_config, &s_cal);
    if (err != ESP_OK) ESP_LOGW(TAG, "ADC eFuse calibration unavailable: %s; voltages invalid", esp_err_to_name(err));
    /* Keep battery averaging off the optical sampler core. */
    s_power_ready=true;
    if (xTaskCreatePinnedToCore(power_task, "power_monitor", 4096, NULL, 4, NULL, 0) != pdPASS) {
        s_power_ready=false; return ESP_ERR_NO_MEM;
    }
    return first_error;
}
