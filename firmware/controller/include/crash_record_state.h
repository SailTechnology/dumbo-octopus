#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { CRASH_RECORD_MAGIC = 0x44554d33, CRASH_RECORD_VERSION = 1 };
typedef struct {
    uint32_t magic, version, core, exception, pc, sp, return_pc, exc_cause, exc_vaddr;
    uint32_t elf_sha256[8];
    uint32_t checksum;
} crash_record_t;

/* Volatile word accesses work with cache disabled and a partially written RTC
 * record. No heap, locks, string operations or flash-backed lookup tables. */
static inline __attribute__((always_inline)) uint32_t crash_record_checksum(const volatile crash_record_t *r)
{
    uint32_t h = 0x9e3779b9u;
    const volatile uint32_t *p = &r->version;
    for (unsigned i = 0; i < (sizeof(*r) / sizeof(uint32_t)) - 2; ++i)
        h = ((h << 5) | (h >> 27)) ^ p[i];
    return h;
}
static inline bool crash_record_valid(const volatile crash_record_t *r)
{
    return r->magic == CRASH_RECORD_MAGIC && r->version == CRASH_RECORD_VERSION &&
           r->checksum == crash_record_checksum(r);
}
