#pragma once
#include "ptk_readonly_codec.h"

#define PTK_MAX_STEPS 9U
#define PTK_PRELUDE_MS 100U
#define PTK_REPLY_QUIET_US 10000U

typedef struct {
    uint8_t tx[38];
    size_t tx_size;
    ptk_response_kind_t expected;
    unsigned int window_ms;
    uint8_t reg;
} ptk_read_step_t;

/* A scan has one outstanding AF request at a time. The caller MUST stop after
 * a missing/invalid AF reply: AF replies contain no register or transaction ID.
 * The initial block request may be ignored by an AF-only servo. */
static inline size_t ptk_make_read_plan(const char *action, uint8_t reg,
                                         unsigned int window_ms,
                                         ptk_read_step_t steps[PTK_MAX_STEPS])
{
    if (!action || window_ms < 50 || window_ms > 1000) return 0;
    memset(steps, 0, sizeof(*steps)*PTK_MAX_STEPS);
    if (!strcmp(action, "listen")) {
        steps[0].window_ms = window_ms;
        return 1;
    }
    const bool block = !strcmp(action, "block");
    const bool af = !strcmp(action, "af");
    const bool session = !strcmp(action, "session");
    const bool scan = !strcmp(action, "scan");
    if ((!block && !af && !session && !scan) || ((af || session) && !ptk_af_read_register(reg))) return 0;
    size_t count = 0;
    if (!af) {
        steps[0].tx_size = ptk_make_read_request(false, 0, steps[0].tx);
        steps[0].expected = PTK_RESPONSE_BLOCK;
        steps[0].window_ms = block ? window_ms : PTK_PRELUDE_MS;
        ++count;
    }
    static const uint8_t registers[] = {0x38,0x3d,0x3f,0x50,0x51,0x52,0x53,0x54};
    const size_t af_count = scan ? sizeof(registers) : (af || session) ? 1 : 0;
    for (size_t i = 0; i < af_count; ++i) {
        ptk_read_step_t *step = &steps[count++];
        step->reg = scan ? registers[i] : reg;
        step->tx_size = ptk_make_read_request(true, step->reg, step->tx);
        step->expected = PTK_RESPONSE_AF;
        step->window_ms = window_ms;
    }
    return count;
}
