#include <math.h>
#include <string.h>
#include "cJSON.h"
#include "beacon_protocol.h"

static bool number(const cJSON *item, double lo, double hi)
{
    return cJSON_IsNumber(item) && isfinite(item->valuedouble) && item->valuedouble >= lo && item->valuedouble <= hi;
}

static bool integer(const cJSON *item, double lo, double hi)
{
    return number(item, lo, hi) && item->valuedouble == floor(item->valuedouble);
}

static bool known_keys(const cJSON *object, const char *const *keys, unsigned count)
{
    const cJSON *item;
    cJSON_ArrayForEach(item, object) {
        bool found = false;
        for (unsigned i = 0; i < count; ++i) if (!strcmp(item->string, keys[i])) found = true;
        if (!found) return false;
        for (const cJSON *other = item->next; other; other = other->next)
            if (!strcmp(item->string, other->string)) return false;
    }
    return true;
}

bool beacon_parse_command(const char *body, size_t length, const beacon_core_t *current,
                          beacon_command_t *cmd, const char **error)
{
    *error = "invalid_json_or_command";
    const char *end = NULL;
    cJSON *root = cJSON_ParseWithLengthOpts(body, length + 1, &end, true);
    if (!cJSON_IsObject(root) || end != body + length) { cJSON_Delete(root); return false; }
    *cmd = (beacon_command_t){0};
    static const char *const keys[] = {"action", "channel", "lease_ms", "channels"};
    if (!known_keys(root, keys, 4)) goto invalid;
    cJSON *action = cJSON_GetObjectItemCaseSensitive(root, "action");
    cJSON *lease = cJSON_GetObjectItemCaseSensitive(root, "lease_ms");
    cJSON *channel = cJSON_GetObjectItemCaseSensitive(root, "channel");
    cJSON *channels = cJSON_GetObjectItemCaseSensitive(root, "channels");
    if (!cJSON_IsString(action)) goto invalid;
    if (channel && !integer(channel, 1, BEACON_CHANNELS)) goto invalid;
    if (!strcmp(action->valuestring, "off")) {
        /* Legacy ground station sends channel/lease_ms with global OFF. */
        if (channels || (lease && !integer(lease, 1, BEACON_MAX_LEASE_MS))) goto invalid;
        cmd->action = BEACON_OFF;
    } else if (!strcmp(action->valuestring, "identify")) {
        if (!channel || channels || (lease && !integer(lease, 1, 5000))) goto invalid;
        cmd->action = BEACON_IDENTIFY;
        cmd->identify_channel = channel->valueint - 1;
        cmd->lease_ms = lease ? lease->valueint : 5000;
    } else if (!strcmp(action->valuestring, "start")) {
        if (channel || channels || (lease && !integer(lease, 1, BEACON_MAX_LEASE_MS))) goto invalid;
        cmd->action = BEACON_START;
        cmd->lease_ms = lease ? lease->valueint : 60000;
    } else if (!strcmp(action->valuestring, "configure")) {
        if (channel || lease || !cJSON_IsArray(channels) || cJSON_GetArraySize(channels) < 1 ||
            cJSON_GetArraySize(channels) > BEACON_CHANNELS) goto invalid;
        cmd->action = BEACON_CONFIGURE;
        for (unsigned i = 0; i < BEACON_CHANNELS; ++i) cmd->channels[i] = current->channels[i];
        uint16_t seen = 0;
        const cJSON *item;
        cJSON_ArrayForEach(item, channels) {
            static const char *const channel_keys[] = {"channel", "frequency_hz", "duty", "enabled"};
            if (!cJSON_IsObject(item) || !known_keys(item, channel_keys, 4)) goto invalid;
            const cJSON *index = cJSON_GetObjectItemCaseSensitive(item, "channel");
            const cJSON *f = cJSON_GetObjectItemCaseSensitive(item, "frequency_hz");
            const cJSON *d = cJSON_GetObjectItemCaseSensitive(item, "duty");
            const cJSON *e = cJSON_GetObjectItemCaseSensitive(item, "enabled");
            if (!integer(index, 1, BEACON_CHANNELS) || !number(f, 1, 100) || !number(d, .05, .5) || !cJSON_IsBool(e))
                goto invalid;
            unsigned i = index->valueint - 1;
            if (seen & (1U << i)) goto invalid;
            seen |= 1U << i;
            cmd->channels[i] = (beacon_channel_t){.frequency_millihz = (uint32_t)lround(f->valuedouble * 1000),
                .duty_permille = (uint16_t)lround(d->valuedouble * 1000), .enabled = cJSON_IsTrue(e)};
        }
        if (beacon_validate_channels(cmd->channels) != BEACON_OK) {
            *error = "invalid_channels_or_duplicate_enabled_frequency";
            goto invalid;
        }
    } else goto invalid;
    cJSON_Delete(root);
    return true;
invalid:
    cJSON_Delete(root);
    return false;
}
