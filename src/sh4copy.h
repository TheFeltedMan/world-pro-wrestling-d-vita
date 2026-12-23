/* sh4copy.h - helpers shared by sh4rt.c and native.c only (kept out of sh4rt.h so the generated code does not rebuild) */
#pragma once
#include "sh4rt.h"
/* build 88: block copy that prefetches 256 bytes ahead (the Vita's Cortex-A9 otherwise waits the full memory latency for every 32-byte
   line: large copies ran at ~300 MB/s). Same result as memcpy for non-overlapping areas. */
static inline void copy_pf(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst; const uint8_t *s = (const uint8_t *)src;
    if (!(((uintptr_t)d | (uintptr_t)s) & 7u)) {
        while (n >= 64u) { __builtin_prefetch(s + 256); __builtin_prefetch(s + 288); __builtin_prefetch(d + 256, 1); __builtin_prefetch(d + 288, 1);
            uint64_t a0, a1, a2, a3, a4, a5, a6, a7;
            memcpy(&a0, s, 8); memcpy(&a1, s + 8, 8); memcpy(&a2, s + 16, 8); memcpy(&a3, s + 24, 8); memcpy(&a4, s + 32, 8); memcpy(&a5, s + 40, 8); memcpy(&a6, s + 48, 8); memcpy(&a7, s + 56, 8);
            memcpy(d, &a0, 8); memcpy(d + 8, &a1, 8); memcpy(d + 16, &a2, 8); memcpy(d + 24, &a3, 8); memcpy(d + 32, &a4, 8); memcpy(d + 40, &a5, 8); memcpy(d + 48, &a6, 8); memcpy(d + 56, &a7, 8);
            s += 64; d += 64; n -= 64u; }
    }
    if (n) memcpy(d, s, n);
}
