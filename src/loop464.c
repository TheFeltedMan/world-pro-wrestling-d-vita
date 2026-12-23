/* loop464.c - build 170: native version of the 64-word copy loop at 8C04B464 (inside the translated region 8C04B5BA; reached
   through a loop hook that the lift post-step crowd/loophook.py puts on the loop's label).

   The translated loop, per iteration (registers as in the region; S = R15):
       R3 = [S+4]; R4--; T = (R4 == 0); R3 += 4; [S+4] = R3; R3 -= 4;  R1 = rd32(R3) | R13;  wr32(R5, R1); R5 += 4;
       if (!T) { interrupt check (++g_irq_div & g_irq_mask_back) == 0 -> write back, sh4_irq_poll, sample mark }
   i.e. it copies R4 words from the pointer kept at [S+4] to R5, ORing R13 into each one. Most of its time went into the
   texture-memory store path (one hw_write per word).

   Here: the iterations between two due interrupt checks run as one chunk. A chunk whose source is plain RAM and whose
   destination is RAM or one texture-memory view, with nothing overlapping the pointer slot [S+4], is done in bulk (the slot is
   written once with its final value: nothing can read it in between); any other chunk runs the per-iteration code exactly as
   translated. Interrupt checks happen at the same iterations with the same register values written back; the slot and the
   source are read again after each one. Final registers: R1, R3, R4, R5, T and the slot as the translation leaves them.
   Returns 0 (the translation runs instead) only for a count of 0 or one above 65536. R1 is passed separately: the region does
   not write it back at its interrupt checks, so c->r[1] stays untouched here. */
#include "sh4rt.h"
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif
int sh4_vram_w32n(uint32_t a, const uint32_t *w, uint32_t n);
void (*g_l464_poll)(SH4 *c) = sh4_irq_poll;   /* the harness replaces it */
unsigned long g_l464_chkn, g_l464_chkbad;
int g_l464_on = 1; unsigned long g_l464_calls, g_l464_words, g_l464_bulk, g_l464_vram, g_l464_us;
unsigned long aica_now_us(void) __attribute__((weak));   /* Vita: time spent in here (build 172 measurement) */
#define L464_MARK() SAMPLE_MARK(0x8c04b5bau)
static inline int ram_run(uint32_t a, uint32_t len) { return IS_RAM(a) && (a & RAM_MASK) + len <= RAM_MASK + 1u && len <= RAM_MASK; }
static inline int src_ahead_ok(uint32_t a, uint32_t len) { return IS_RAM(a) && (a & RAM_MASK) + len <= RAM_MASK + 1u; }
static inline int overl(uint32_t a, uint32_t alen, uint32_t b, uint32_t blen) {   /* same RAM bytes (any mirror) */
    uint32_t x = a & RAM_MASK, y = b & RAM_MASK; return x < y + blen && y < x + alen; }
int ovl_8c04b464(SH4 *c, uint32_t *pr1) {
    uint32_t R4 = c->r[4];
    if (!g_l464_on || R4 == 0 || R4 > 65536u) return 0;
    uint8_t *m = g_ram;
    uint32_t R1 = *pr1, R3 = c->r[3], R5 = c->r[5], R13 = c->r[13], S = c->r[15], slot = S + 4u;
    int T = 0;
    g_l464_calls++; g_l464_words += R4; int tm_ = aica_now_us && !(g_l464_calls & 15u); unsigned long t0_ = 0, ov_ = 0; if (tm_) { unsigned long a_ = aica_now_us(); t0_ = aica_now_us(); ov_ = t0_ - a_; }   /* ov_: one clock read */
    static uint32_t buf[1024];
    for (;;) {
        uint32_t M = g_irq_mask_back, d = g_irq_div & M, j = M + 1u - d;     /* the j-th check from now is due (j >= 1) */
        uint32_t k = R4 <= j ? R4 : j;                                       /* iterations in this chunk */
        int last = (k == R4);                                                /* the chunk ends the loop: k-1 checks, none due */
        uint32_t src = rd32s(m, slot);
        int fast = !(src & 3u) && ram_run(src, 4u * k) && !overl(src, 4u * k, slot, 4u)
#ifdef SH4_WATCH
                   && !g_watch_lo
#endif
                   ;
        int dram = fast && ram_run(R5, 4u * k) && !(R5 & 3u) && !overl(R5, 4u * k, slot, 4u);
        int done = 0;
        if (fast && dram) {                                                  /* RAM to RAM, in order (the ranges may overlap) */
            uint32_t *sp = (uint32_t *)(m + (src & RAM_MASK)), *dp = (uint32_t *)(m + (R5 & RAM_MASK));
            /* build 173: the copy waited on one cache miss after another (scattered sources, scattered destinations): ask for
               all the lines first, so the misses overlap (prefetches change nothing but timing) */
            for (uint32_t i = 0; i < k; i += 8u) { __builtin_prefetch(sp + i, 0, 0); __builtin_prefetch(dp + i, 1, 0); }
            if (src_ahead_ok(src + 4u * k, 256u)) for (uint32_t i = 0; i < 64u; i += 8u) __builtin_prefetch(sp + k + i, 0, 0);   /* build 175: the next run's source (it continues here) */
#if defined(__ARM_NEON) && defined(L464_NEON_SKIP)   /* build 179: off - 1.4 ms per render vs ~1.0 for the plain prefetched loop (bench178) */
            if (!overl(src, 4u * k, R5, 4u * k)) {   /* build 178: 4 words at a time, and a group that already holds the new value is
                                                    not stored again (the game rebuilds mostly the same tiles every frame: lines left
                                                    clean are not written back to memory) - the same final memory */
                uint32x4_t mm = vdupq_n_u32(R13); uint32_t i = 0;
                for (; i + 4u <= k; i += 4u) { uint32x4_t nv = vorrq_u32(vld1q_u32(sp + i), mm), x = veorq_u32(nv, vld1q_u32(dp + i));
                    uint32x2_t y = vorr_u32(vget_low_u32(x), vget_high_u32(x)); if (vget_lane_u32(y, 0) | vget_lane_u32(y, 1)) vst1q_u32(dp + i, nv); }
                for (; i < k; i++) dp[i] = sp[i] | R13;
                R1 = sp[k - 1u] | R13;
                if (g_l464_chkn < 20000u) { g_l464_chkn++; for (uint32_t j = 0; j < k; j++) if (dp[j] != (sp[j] | R13)) { g_l464_chkbad++; break; } }   /* in-game check of the NEON path */
            } else
#endif
            for (uint32_t i = 0; i < k; i++) { uint32_t v = sp[i] | R13; dp[i] = v; R1 = v; }
            done = 1; g_l464_bulk++;
        } else if (fast && k <= 1024u) {                                      /* RAM to texture memory */
            const uint32_t *sp = (const uint32_t *)(m + (src & RAM_MASK));
            for (uint32_t i = 0; i < k; i++) buf[i] = sp[i] | R13;
            if (sh4_vram_w32n(R5, buf, k)) { R1 = buf[k - 1]; done = 1; g_l464_bulk++; g_l464_vram++; }
        }
        if (done) {
            wr32s(m, slot, src + 4u * k);
            R3 = src + 4u * (k - 1u); R5 += 4u * k; R4 -= k;
        } else {                                                             /* the translation, iteration by iteration */
            for (uint32_t i = 0; i < k; i++) {
                R3 = rd32s(m, slot); R3 += 4u; wr32s(m, slot, R3); R3 -= 4u;
                R1 = rd32b(m, R3); R1 |= R13; wr32b(m, R5, R1); R5 += 4u; R4--;
            }
        }
        if (last) { g_irq_div += k - 1u; T = 1; break; }
        g_irq_div += k;                                                      /* the k-th check: due */
        c->r[3] = R3; c->r[4] = R4; c->r[5] = R5; c->t = 0;                  /* what the region writes back (R1 is not among them) */
        g_l464_poll(c); L464_MARK();
    }
    c->r[3] = R3; c->r[4] = R4; c->r[5] = R5; c->t = T; *pr1 = R1;
    if (tm_) { unsigned long d_ = aica_now_us() - t0_; g_l464_us += 16u * (d_ > ov_ ? d_ - ov_ : 0u); }   /* one call in 16, scaled, minus the clock read itself */
    return 1;
}
