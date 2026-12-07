#include "beacon_core.h"

void beacon_core_init(beacon_core_t *c)
{
    *c = (beacon_core_t){0};
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        c->channels[i].frequency_millihz = 20000;
        c->channels[i].duty_permille = 500;
    }
    c->last_stop = BEACON_STOP_BOOT;
}

BEACON_IRAM beacon_result_t beacon_validate_channels(const beacon_channel_t channels[BEACON_CHANNELS])
{
    for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
        if (channels[i].frequency_millihz < 1000 || channels[i].frequency_millihz > 100000 ||
            channels[i].duty_permille < 50 || channels[i].duty_permille > 500) return BEACON_INVALID;
        for (unsigned j = 0; j < i; ++j) {
            if (channels[i].enabled && channels[j].enabled &&
                channels[i].frequency_millihz == channels[j].frequency_millihz) return BEACON_INVALID;
        }
    }
    return BEACON_OK;
}

BEACON_IRAM static void render(beacon_core_t *c)
{
    uint16_t mask = 0;
    if (c->identifying) {
        /* 2 Hz, 25% ON, only the selected physical head. */
        if (c->identify_phase < 250000000U) mask = 1U << c->identify_channel;
    } else if (c->running) {
        for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
            if (c->channels[i].enabled && c->phase[i] < c->channels[i].duty_permille * 1000000U)
                mask |= 1U << i;
        }
    }
    c->light_mask = mask;
}

BEACON_IRAM void beacon_core_stop(beacon_core_t *c, beacon_stop_t reason)
{
    c->running = false;
    c->identifying = false;
    c->run_deadline_us = c->identify_deadline_us = 0;
    c->light_mask = 0;
    c->last_stop = reason;
}

BEACON_IRAM void beacon_core_tick(beacon_core_t *c, uint64_t now_us)
{
    uint64_t elapsed = c->previous_us ? now_us - c->previous_us : 0;
    c->now_us = c->previous_us = now_us;
    /* A long interrupt gap could leave a head ON. Latch OFF instead of silently
     * emitting a distorted frequency. The next explicit OFF clears the latch. */
    if ((c->running || c->identifying) && elapsed > BEACON_MAX_GAP_US) {
        c->timing_fault = true;
        ++c->timing_faults;
        beacon_core_stop(c, BEACON_STOP_TIMING);
    }
    if (c->running && now_us >= c->run_deadline_us) {
        c->running = false;
        c->run_deadline_us = 0;
        c->last_stop = BEACON_STOP_LEASE;
    }
    if (c->identifying && now_us >= c->identify_deadline_us) {
        c->identifying = false;
        c->identify_deadline_us = 0;
        if (!c->running) c->last_stop = BEACON_STOP_LEASE;
    }
    /* mHz * microseconds is 1e9 units per cycle. All ISR arithmetic stays
     * bounded to 32 bits; no floating point, heap, division, logging or I/O. */
    if (elapsed <= BEACON_MAX_GAP_US) {
        uint32_t delta = (uint32_t)elapsed;
        if (c->running) {
            for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
                c->phase[i] += c->channels[i].frequency_millihz * delta;
                if (c->phase[i] >= BEACON_PHASE_SCALE) c->phase[i] -= BEACON_PHASE_SCALE;
            }
        }
        if (c->identifying) {
            c->identify_phase += 2000U * delta;
            if (c->identify_phase >= BEACON_PHASE_SCALE) c->identify_phase -= BEACON_PHASE_SCALE;
        }
    }
    render(c);
}

BEACON_IRAM beacon_result_t beacon_core_apply(beacon_core_t *c, const beacon_command_t *cmd)
{
    if (cmd->action == BEACON_OFF) {
        beacon_core_stop(c, BEACON_STOP_COMMAND);
        c->timing_fault = false;
        return BEACON_OK;
    }
    if (c->timing_fault) return BEACON_TIMING_FAULT;
    if (cmd->action == BEACON_CONFIGURE) {
        if (c->running || c->identifying) return BEACON_RUNNING;
        beacon_result_t result = beacon_validate_channels(cmd->channels);
        if (result != BEACON_OK) return result;
        for (unsigned i = 0; i < BEACON_CHANNELS; ++i) c->channels[i] = cmd->channels[i];
    } else if (cmd->action == BEACON_START) {
        if (c->identifying) return BEACON_RUNNING;
        if (!cmd->lease_ms || cmd->lease_ms > BEACON_MAX_LEASE_MS) return BEACON_INVALID;
        bool any = false;
        for (unsigned i = 0; i < BEACON_CHANNELS; ++i) any |= c->channels[i].enabled;
        if (!any) return BEACON_NO_CHANNELS;
        c->running = true;
        c->run_deadline_us = c->now_us + (uint64_t)cmd->lease_ms * 1000;
        for (unsigned i = 0; i < BEACON_CHANNELS; ++i) {
            c->phase[i] = 0;
            c->phase_start_us[i] = c->now_us;
        }
    } else if (cmd->action == BEACON_IDENTIFY) {
        if (cmd->identify_channel >= BEACON_CHANNELS || !cmd->lease_ms || cmd->lease_ms > 5000)
            return BEACON_INVALID;
        c->identifying = true;
        c->identify_channel = cmd->identify_channel;
        c->identify_deadline_us = c->now_us + (uint64_t)cmd->lease_ms * 1000;
        c->identify_start_us = c->now_us;
        c->identify_phase = 0;
    } else return BEACON_INVALID;
    render(c);
    return BEACON_OK;
}

BEACON_IRAM uint32_t beacon_gpio_high_mask(uint16_t light_mask)
{
    /* R8: GPIO HIGH -> AO3400A ON -> AL8860 CTRL LOW -> LED OFF. */
    return (~((uint32_t)light_mask << 4)) & BEACON_GPIO_MASK;
}

const char *beacon_result_name(beacon_result_t r)
{
    switch (r) {
    case BEACON_OK: return "ok";
    case BEACON_RUNNING: return "stop_outputs_before_configuration";
    case BEACON_NO_CHANNELS: return "no_enabled_channels";
    case BEACON_TIMING_FAULT: return "timer_gap_send_off_before_restart";
    case BEACON_LOCKED: return "outputs_locked";
    default: return "invalid_command";
    }
}

const char *beacon_stop_name(beacon_stop_t r)
{
    switch (r) {
    case BEACON_STOP_COMMAND: return "off_command";
    case BEACON_STOP_LEASE: return "lease_expired";
    case BEACON_STOP_WIFI: return "wifi_disconnected";
    case BEACON_STOP_OTA: return "ota";
    case BEACON_STOP_TIMING: return "timer_gap";
    default: return "boot";
    }
}
