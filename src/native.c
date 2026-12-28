/* native.c - hand-written native versions of the game's hottest functions (mode "native" in overrides.txt).
   Each ovr_XXXXXXXX(c) does exactly what the translated f_XXXXXXXX does - same float operations in the same order, same memory
   writes, same final registers, interrupt checks at the same loop points - but without the per-instruction overhead of the
   translation. It returns 0 (and changes nothing) when it cannot handle a call; the translation (f_XXXXXXXX_tr) then runs.
   NATIVE_OFF=1 disables all of them (to compare: the polygon-stream hash in the render log must not change). */
#include "sh4rt.h"
#if defined(__ARM_NEON__) || defined(__ARM_NEON)
#include <arm_neon.h>
#endif
unsigned long g_litchk_n, g_litchk_bad, g_litneon_why[4], g_litneon_n, g_lit_ramq, g_lit_other;   /* build 149: NEON lighting check mode (litchk.txt) */
#include "sh4copy.h"
#include "litv4.h"   /* build 153 */
int g_lit_var = 0, g_lt_force = -1;   /* build 154: lighting speed test only (litbench): parts left out, forced mode */
/* build 152: timing of the lighting loop (8C1798B4) and the strip sender (8C17959C); index 0 = NEON lighting, 1 = scalar
   (alternating about every second on the Vita, every other call on the PC) */
unsigned long g_lt_us[2], g_lt_setup_us[2], g_lt_poll_us[2], g_lt_polls[2], g_lt_calls[2], g_lt_verts[2], g_ls_us, g_ls_calls;
#ifdef __vita__
#include <psp2/kernel/processmgr.h>
int g_lt_on = 1;   /* build 154: timers on (litbench turns them off for one variant) */
#define LT_NOW() (g_lt_on ? (unsigned long)sceKernelGetProcessTimeLow() : 0UL)
#else
#define LT_NOW() 0UL
#endif
int sh4_sq_ta_range(uint32_t a0, uint32_t a1); void sh4_ta_put8(const uint32_t *w); int sh4_sq_ram_bases(uint32_t a0, uint32_t a1, uint32_t *b); extern unsigned long g_sq_flushes; int sh4_vram_put32(uint32_t a, const uint32_t *w);
/* store-queue fast path (2026-12-09): with fastq set (both queues go to the polygon port, checked once per call), a float goes
   straight into the queue and a pref of a queue address hands the block to the polygon port, skipping the general write and flush */
static inline uint32_t fbits_(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
#define SQWF(a, v) do { uint32_t a_ = (a); if (fastq && (a_ & 0xFC000000u) == 0xE0000000u) sh4_sq[(a_ >> 5) & 1][(a_ >> 2) & 7] = fbits_(v); else wrfb(m, a_, (v)); } while (0)
#define SQW32(a, v) do { uint32_t a_ = (a); if (fastq && (a_ & 0xFC000000u) == 0xE0000000u) sh4_sq[(a_ >> 5) & 1][(a_ >> 2) & 7] = (v); else wr32b(m, a_, (v)); } while (0)
#include <stdio.h>
#include <stdlib.h>
#define PREFQ(a) do { uint32_t a_ = (a); if (fastq && (a_ & 0xFC000000u) == 0xE0000000u && (a_ & 0x03FFFFE0u) < 0x00800000u) sh4_ta_put8(sh4_sq[(a_ >> 5) & 1]); else sh4_pref(c, a_); } while (0)
#include <stdlib.h>
#include <stdio.h>

static int div_cf_off(void) { static int o = -1; if (o < 0) o = getenv("DIVCF_OFF") != NULL; return o; }   /* build 141 */
static int native_off = -1;
static int native_enabled(void) { if (native_off < 0) native_off = getenv("NATIVE_OFF") != NULL; return !native_off; }

/* ---- 8C1798B4: graphics-library vertex loop. Per vertex (28 bytes: position, normal, packed color bytes):
   transform position and normal by XMTRX, add up the enabled lights (directional: -dot(L,n) x color when facing; point: range and
   attenuation tests, 1/sqrt falloff), scale by the color bytes x constant, perspective divide, write a 32-byte vertex to a store
   queue and send it. Parameter block at R4: count, source, R6 (advanced by 32 per vertex), store-queue address, then
   x scale, y scale, x offset, y offset. Light mask at 8C2CB290, 32-byte light records from 8C2CB2A0. */
#define POLL() do { if (SH4_POLL_DUE()) { unsigned long pa_ = LT_NOW(); c->r[15] = sp; sh4_irq_poll(c); g_lt_poll_us[lt_mode] += LT_NOW() - pa_; g_lt_polls[lt_mode]++; } } while (0)
static int lt_mode;
unsigned long g_lit_calls, g_lit_verts, g_lit_dir, g_lit_dir_lit, g_lit_pt, g_lit_pt_lit;   /* statistics, printed with the profile */
/* build 155: the lighting run kernel for 8C1798B4's directional fast path - a small function the compiler can keep in registers.
   Per vertex exactly the fast path's work: the same reads, the same float operations in the same order (the Vita's VFP has no fused
   multiply-add, so a*b + c is always a rounded product then a rounded sum), the same 32-byte block written to the store queue and
   sent the same way. Interrupt checks are left to the caller, which only runs it for vertices whose checks are none of them due.
   Stops early (returns how many it did) at a block address it does not handle. */
typedef struct { float m[12]; int nl; float L[10][6]; float kc, p0, p1, p2, p3; int fastq; uint32_t qb0, qb1; int var; } LitK;   /* var: bench only (0) */
/* one vertex: source s (28 bytes), previous screen y q7 -> the 32-byte block o[8]; returns 1 if 1 > z */
static inline __attribute__((always_inline)) uint32_t lit_vtx(const LitK *k, const uint8_t *s, float q7, float *o) {
    const float m0 = k->m[0], m1 = k->m[1], m2 = k->m[2], m3 = k->m[3], m4 = k->m[4], m5 = k->m[5],
                m6 = k->m[6], m7 = k->m[7], m8 = k->m[8], m9 = k->m[9], m10 = k->m[10], m11 = k->m[11];
    const float *sf = (const float *)__builtin_assume_aligned(s, 4);   /* (callers check 4-byte alignment) */
    const float a = sf[0], b = sf[1], c = sf[2], na = sf[3], nb = sf[4], nc = sf[5]; const uint32_t col = ((const uint32_t *)sf)[6];
    const float one = 1.0f, zero = 0.0f;
    const float f12 = m0 * a + m3 * b + m6 * c + m9 * one, f13 = m1 * a + m4 * b + m7 * c + m10 * one, f14 = m2 * a + m5 * b + m8 * c + m11 * one;
    const float n8 = m0 * na + m3 * nb + m6 * nc + m9 * zero, n9 = m1 * na + m4 * nb + m7 * nc + m10 * zero, n10 = m2 * na + m5 * nb + m8 * nc + m11 * zero;
    float s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
    const int nl_ = (k->var & 2) ? 0 : k->nl;
    for (int i = 0; i < nl_; i++) {
        const float *Li = k->L[i];
        const float d = Li[0] * n8 + Li[1] * n9 + Li[2] * n10 + q7 * zero; q7 = 0.0f;
        if (0.0f > d) { const float g = -d; s1 = g * Li[3] + s1; s2 = g * Li[4] + s2; s3 = g * Li[5] + s3; }
    }
    const float inv = (k->var & 4) ? f14 : one / f14; const uint32_t t = (one > f14) ? 1u : 0u;
    float w; const float kc = k->kc;
    w = (float)(int32_t)(col & 0xFFu) * kc; s3 *= w;
    w = (float)(int32_t)((col >> 8) & 0xFFu) * kc; s2 *= w;
    w = (float)(int32_t)((col >> 16) & 0xFFu) * kc; s1 *= w;
    const float al = (float)(int32_t)(col >> 24) * kc;
    const float y = inv * (k->p1 * f13) + k->p3, x = inv * (k->p0 * f12) + k->p2;
    o[0] = f14; o[1] = x; o[2] = y; o[3] = inv; o[4] = al; o[5] = s1; o[6] = s2; o[7] = s3;
    return t;
}
static inline int lit_blk_ok(uint32_t r7, int fastq) { return (r7 & 0xFC00001Fu) == 0xE0000000u && !(fastq && (r7 & 0x03FFFFE0u) >= 0x00800000u); }
static inline float *lit_dst(const LitK *k, uint8_t *mem, uint32_t r7) {   /* the RAM block a send to queue address r7 lands on */
    return (float *)(mem + (((((r7 >> 5) & 1u) ? k->qb1 : k->qb0) | (r7 & 0x03FFFFE0u)) & RAM_MASK));
}
static __attribute__((noinline)) uint32_t lit_run(const LitK *k, uint8_t *mem, uint32_t *pr5, uint32_t *pr6, uint32_t *pr7, uint32_t *pr8, float *pf7, uint32_t nv) {
    uint32_t r5 = *pr5, r6 = *pr6, r7 = *pr7, r8 = *pr8, done = 0; float f7 = *pf7;
    for (; done < nv; done++) {
        if (!lit_blk_ok(r7, k->fastq) || (r5 & 3u) || (r5 & RAM_MASK) > RAM_MASK - 28u) break;
        float o[8]; r8 += lit_vtx(k, mem + (r5 & RAM_MASK), f7, o);
        if (k->var & 1) { f7 = o[2]; r6 += 0x20u; r5 += 28u; r7 += 0x20u; continue; }
        float *sq = (float *)sh4_sq[(r7 >> 5) & 1u];
        sq[0] = o[0]; sq[1] = o[1]; sq[2] = o[2]; sq[3] = o[3]; sq[4] = o[4]; sq[5] = o[5]; sq[6] = o[6]; sq[7] = o[7];
        if (k->fastq) sh4_ta_put8((const uint32_t *)sq);
        else { float *d_ = lit_dst(k, mem, r7); d_[0] = o[0]; d_[1] = o[1]; d_[2] = o[2]; d_[3] = o[3]; d_[4] = o[4]; d_[5] = o[5]; d_[6] = o[6]; d_[7] = o[7]; g_sq_flushes++; }
        f7 = o[2]; r6 += 0x20u; r5 += 28u; r7 += 0x20u;
    }
    *pr5 = r5; *pr6 = r6; *pr7 = r7; *pr8 = r8; *pf7 = f7;
    return done;
}
/* build 156: four vertices at a time, one per lane (NEON on the Vita). The Vita runs the float unit with flush-to-zero, default NaN
   and round-to-nearest - exactly NEON's fixed behaviour - so each lane gives the scalar result bit for bit; the caller checks the
   mode once per call. The groups read their four source vertices before writing their four blocks, so a group whose blocks would
   land on its own source is left to lit_run, as is any address the kernel does not handle. chk: compare against lit_vtx. */
unsigned long g_lit4_chk_n, g_lit4_chk_bad; int g_lit4_on = 1;
/* build 157: constants packed into four vectors and multiplied by lane, to keep everything in registers; the "1 > z" count from the
   stored z values (the same comparison as the scalar code) */
static __attribute__((noinline)) uint32_t lit_run4(const LitK *k, uint8_t *mem, uint32_t *pr5, uint32_t *pr6, uint32_t *pr7, uint32_t *pr8, float *pf7, uint32_t nv, int chk) {
    uint32_t r5 = *pr5, r6 = *pr6, r7 = *pr7, done = 0, n1 = 0; float f7 = *pf7;
    /* packed constants: M0 = (x0 x1 x2 x4), M1 = (x5 x6 x8 x9), M2 = (x10 x12 x13 x14), P = (p0 p1 p2 p3) */
    const lv4f M0 = LV_LD(k->m), M1 = LV_LD(k->m + 4), M2 = LV_LD(k->m + 8);
    float pk_[4] __attribute__((aligned(16))) = { k->p0, k->p1, k->p2, k->p3 };
    const lv4f P = LV_LD(pk_);
    const lv4f one = LV_DUP(1.0f), zero = LV_DUP(0.0f);
    lv4f ylast = LV_DUP(f7);
    while (done + 4u <= nv) {
        const uint32_t s0 = r5 & RAM_MASK;
        if ((r5 & 3u) || s0 > RAM_MASK - 112u) break;
        int bad = 0;
        for (uint32_t j = 0; j < 4u; j++) { uint32_t a_ = r7 + 32u * j; if (!lit_blk_ok(a_, k->fastq)) bad = 1;
            else if (!k->fastq) { uint32_t d_ = (uint32_t)((uint8_t *)lit_dst(k, mem, a_) - mem); if (d_ < s0 + 112u && s0 < d_ + 32u) bad = 1; } }
        if (bad) break;
        const float *s = (const float *)__builtin_assume_aligned(mem + s0, 4);
        lv4f a = zero, b = zero, c = zero, na = zero, nb = zero, nc = zero; lv4u col = LV_UDUP(0u);
#define LDV_(l) do { const float *q_ = s + 7 * (l); a = LV_LDLANE(q_, a, l); b = LV_LDLANE(q_ + 1, b, l); c = LV_LDLANE(q_ + 2, c, l); \
                     na = LV_LDLANE(q_ + 3, na, l); nb = LV_LDLANE(q_ + 4, nb, l); nc = LV_LDLANE(q_ + 5, nc, l); col = LV_ULDLANE(q_ + 6, col, l); } while (0)
        LDV_(0); LDV_(1); LDV_(2); LDV_(3);
#undef LDV_
        /* m index: x0=M0[0] x1=M0[1] x2=M0[2] x4=M0[3] x5=M1[0] x6=M1[1] x8=M1[2] x9=M1[3] x10=M2[0] x12=M2[1] x13=M2[2] x14=M2[3] */
        const lv4f f14 = LV_MLAL(LV_MLAL(LV_MLAL(LV_MULL(a, M0, 2), b, M1, 1), c, M2, 0), one, M2, 3);
        float zq_[4] __attribute__((aligned(16))), iq_[4] __attribute__((aligned(16)));
        LV_STP(zq_, f14);
        if (k->var & 4) { iq_[0] = zq_[0]; iq_[1] = zq_[1]; iq_[2] = zq_[2]; iq_[3] = zq_[3]; } else { iq_[0] = 1.0f / zq_[0]; iq_[1] = 1.0f / zq_[1]; iq_[2] = 1.0f / zq_[2]; iq_[3] = 1.0f / zq_[3]; }
        n1 += (zq_[0] < 1.0f) + (zq_[1] < 1.0f) + (zq_[2] < 1.0f) + (zq_[3] < 1.0f);
        const lv4f f12 = LV_MLAL(LV_MLAL(LV_MLAL(LV_MULL(a, M0, 0), b, M0, 3), c, M1, 2), one, M2, 1);
        const lv4f f13 = LV_MLAL(LV_MLAL(LV_MLAL(LV_MULL(a, M0, 1), b, M1, 0), c, M1, 3), one, M2, 2);
        const lv4f n8 = LV_MLAL(LV_MLAL(LV_MLAL(LV_MULL(na, M0, 0), nb, M0, 3), nc, M1, 2), zero, M2, 1);
        const lv4f n9 = LV_MLAL(LV_MLAL(LV_MLAL(LV_MULL(na, M0, 1), nb, M1, 0), nc, M1, 3), zero, M2, 2);
        const lv4f n10 = LV_MLAL(LV_MLAL(LV_MLAL(LV_MULL(na, M0, 2), nb, M1, 1), nc, M2, 0), zero, M2, 3);
        const lv4f inv = LV_LD(iq_);
        const lv4f y = LV_MLA(LV_DUPL(P, 3), inv, LV_MULL(f13, P, 1)), x = LV_MLA(LV_DUPL(P, 2), inv, LV_MULL(f12, P, 0));
        const lv4f prev = LV_EXT3(ylast, y);
        lv4f s1 = zero, s2 = zero, s3 = zero;
        const int nl4_ = (k->var & 2) ? 0 : k->nl;
        for (int i = 0; i < nl4_; i++) {
            const lv4f LA = LV_LD(k->L[i]), LB = LV_LD(k->L[i] + 2);   /* (L0 L1 L2 L3), (L2 L3 L4 L5) */
            const lv4f d = LV_MLA(LV_MLAL(LV_MLAL(LV_MULL(n8, LA, 0), n9, LA, 1), n10, LA, 2), i ? zero : prev, zero);
            const lv4u lit = LV_LT0(d); const lv4f g = LV_NEG(d);
            s1 = LV_SEL(lit, LV_MLAL(s1, g, LA, 3), s1);
            s2 = LV_SEL(lit, LV_MLAL(s2, g, LB, 2), s2);
            s3 = LV_SEL(lit, LV_MLAL(s3, g, LB, 3), s3);
        }
        const lv4u ff = LV_UDUP(0xFFu); const lv4f kc = LV_DUP(k->kc);
        s3 = LV_MUL(s3, LV_MUL(LV_CVTU(LV_UAND(col, ff)), kc));
        s2 = LV_MUL(s2, LV_MUL(LV_CVTU(LV_UAND(LV_USHR(col, 8), ff)), kc));
        s1 = LV_MUL(s1, LV_MUL(LV_CVTU(LV_UAND(LV_USHR(col, 16), ff)), kc));
        const lv4f al = LV_MUL(LV_CVTU(LV_USHR(col, 24)), kc);
        lv4f H[4], G[4];
        LV_T4(f14, x, y, inv, H); LV_T4(al, s1, s2, s3, G);
        if (chk) for (uint32_t j = 0; j < 4u; j++) {
            float o[8], v[8]; lit_vtx(k, (const uint8_t *)(s + 7 * j), j ? LV_GET(H[j - 1], 2) : f7, o); LV_STP(v, H[j]); LV_STP(v + 4, G[j]);
            g_lit4_chk_n++; if (memcmp(o, v, 32)) g_lit4_chk_bad++;
        }
        if (k->var & 1) { static float sink_[8] __attribute__((aligned(16))); for (uint32_t j = 0; j < 4u; j++) { LV_STP(sink_, H[j]); LV_STP(sink_ + 4, G[j]); } }
        else if (k->var & 8) { static float priv_[64] __attribute__((aligned(32))); for (uint32_t j = 0; j < 4u; j++) { LV_STP(priv_ + 8 * j, H[j]); LV_STP(priv_ + 8 * j + 4, G[j]); } }
        else for (uint32_t j = 0; j < 4u; j++) {
            const uint32_t a_ = r7 + 32u * j; uint32_t *sq = sh4_sq[(a_ >> 5) & 1u];
            LV_STP(sq, H[j]); LV_STP(sq + 4, G[j]);
            if (k->fastq) sh4_ta_put8(sq); else { float *d_ = lit_dst(k, mem, a_); LV_STP(d_, H[j]); LV_STP(d_ + 4, G[j]); g_sq_flushes++; }
        }
        ylast = y; f7 = LV_GET(y, 3);
        r5 += 112u; r6 += 128u; r7 += 128u; done += 4u;
    }
    *pr8 += n1;
    *pr5 = r5; *pr6 = r6; *pr7 = r7; *pf7 = f7;
    return done;
}
#ifdef __vita__
/* build 156 bench only: the kernels by themselves on nv vertices at src (4 lights from the records at 8C2CB2A0, blocks to RAM at
   0x0C800000 through queue address 0xE0800000); which: 0 = lit_run, 1 = lit_run4; returns microseconds for reps passes */
unsigned long lit_kernel_bench(int which, uint32_t src, uint32_t nv, int reps) {
    LitK k; k.var = which >> 1; which &= 1; const float M_[12] = { 0.9f, 0.1f, -0.3f, -0.1f, 0.95f, 0.2f, 0.3f, -0.2f, 0.9f, 5.0f, -3.0f, 300.0f }; memcpy(k.m, M_, sizeof M_);
    k.nl = 4; for (int i = 0; i < 4; i++) for (int j = 0; j < 6; j++) k.L[i][j] = rdfb(g_ram, 0x8C2CB2A0u + 32u * i + (j < 3 ? 4u * j : 0x14u + 4u * (j - 3)));
    k.kc = 1.0f / 255.0f; k.p0 = 320.0f; k.p1 = -240.0f; k.p2 = 320.0f; k.p3 = 240.0f; k.fastq = 0; k.qb0 = k.qb1 = 0x0C000000u;
    unsigned long t0 = sceKernelGetProcessTimeLow();
    for (int r = 0; r < reps; r++) { uint32_t r5 = src, r6 = 0, r7 = 0xE0800000u, r8 = 0; float f7 = 0.0f;
        if (which) { uint32_t d = lit_run4(&k, g_ram, &r5, &r6, &r7, &r8, &f7, nv, 0); if (d < nv) lit_run(&k, g_ram, &r5, &r6, &r7, &r8, &f7, nv - d); }
        else lit_run(&k, g_ram, &r5, &r6, &r7, &r8, &f7, nv); }
    return sceKernelGetProcessTimeLow() - t0;
}
#endif
static int ovr_8c1798b4_x(SH4 *c);
int ovr_8c1798b4(SH4 *c) {
    unsigned long t0_ = LT_NOW();
#ifdef __vita__
    lt_mode = 0;   /* build 157: the new code all the time (152-156 alternated each second) */
#else
    { extern unsigned long g_lit_calls; lt_mode = (int)(g_lit_calls & 1u); }
#endif
    uint32_t n_ = IS_RAM(c->r[4]) ? rd32b(g_ram, c->r[4]) : 0u;
    if (g_lt_force >= 0) lt_mode = g_lt_force;
    int r_ = ovr_8c1798b4_x(c);
    if (r_) { g_lt_us[lt_mode] += LT_NOW() - t0_; g_lt_calls[lt_mode]++; g_lt_verts[lt_mode] += n_; }
    return r_;
}
static int ovr_8c1798b4_x(SH4 *c) {
    if (!native_enabled()) return 0;
    unsigned long lts_ = LT_NOW();
    if (c->fpscr & FPSCR_SZ) { static unsigned n; if (n++ < 5) printf("  native 8C1798B4: declined a call with FPSCR.SZ set\n"); return 0; }   /* the routine runs with single-size float moves */
    uint8_t *m = g_ram;
    uint32_t P = c->r[4];
    if (!IS_RAM(P) || !IS_RAM(P + 31)) { static unsigned n; if (n++ < 5) printf("  native 8C1798B4: declined (parameter block %08X)\n", P); return 0; }
    uint32_t r3 = rd32b(m, P);
    if (r3 == 0) { static unsigned n; if (n++ < 5) printf("  native 8C1798B4: declined (count 0)\n"); return 0; }                                               /* (the original would loop 2^32 times) */
    float *F = c->fp[c->frb], *X = c->fp[c->frb ^ 1];
    const float x0 = X[0], x1 = X[1], x2 = X[2], x3 = X[3], x4 = X[4], x5 = X[5], x6 = X[6], x7 = X[7],
                x8 = X[8], x9 = X[9], x10 = X[10], x11 = X[11], x12 = X[12], x13 = X[13], x14 = X[14], x15 = X[15];
    float f0 = F[0], f1 = F[1], f2 = F[2], f3 = F[3], f4 = F[4], f5 = F[5], f6 = F[6], f7 = F[7],
          f8 = F[8], f9 = F[9], f10 = F[10], f11 = F[11], f12 = F[12], f13 = F[13], f14 = F[14], f15 = F[15];
    const float s12 = f12, s13 = f13, s14 = f14, s15 = f15;
    uint32_t r0 = c->r[0], r1 = c->r[1], r2 = c->r[2], r5, r6, r7, r8 = c->r[8], r9 = c->r[9], r10 = c->r[10], r11 = c->r[11];
    const uint32_t s8 = r8, s9 = r9, s10 = r10, s11 = r11;
    uint32_t t = c->t, fpul = c->fpul, sp = c->r[15], r4;
    /* prologue: fmov.s FR15..FR12,@-r15 then mov.l r11..r8,@-r15 */
    sp -= 4; wrfb(m, sp, f15); sp -= 4; wrfb(m, sp, f14); sp -= 4; wrfb(m, sp, f13); sp -= 4; wrfb(m, sp, f12);
    sp -= 4; wr32b(m, sp, r11); sp -= 4; wr32b(m, sp, r10); sp -= 4; wr32b(m, sp, r9); sp -= 4; wr32b(m, sp, r8);
    r5 = rd32b(m, P + 4); r6 = rd32b(m, P + 8); r7 = rd32b(m, P + 12); r4 = P + 16;
    const int fastq = sh4_sq_ta_range(r7 & ~31u, r7 & ~31u);
    r0 = 0x8C179A14u; r11 = r0; r8 = 0;
    g_lit_calls++; g_lit_verts += r3;
#define ROT() (t = r2 & 1u, r2 = (r2 >> 1) | (t << 31))
    /* Fast path (build 79) for calls whose lights are all directional (or switched off): the light mask and records are read once
       per call instead of being decoded bit by bit for every vertex, and memory is read directly. Same float operations in the same
       order, same interrupt checks at the same points; every vertex but the last goes through here, and the last one through the
       general loop below so that all registers end exactly as in the original. LIT_FAST_OFF=1 turns it off. */
    { static int off = -1; if (off < 0) off = getenv("LIT_FAST_OFF") != NULL;
      /* build 151: also when both store queues go to main RAM (the entrance models' list is buffered there): the fast path's
         block writes then take the general route (store queue + flush), exactly as the loop below does */
      uint32_t qb_[2]; int ramq = !fastq && sh4_sq_ram_bases(r7 & ~31u, r7 & ~31u, qb_);
      { extern unsigned long g_lit_ramq, g_lit_other; if (!fastq) { if (ramq) g_lit_ramq++; else g_lit_other++; } }
      uint32_t mask = rd32b(m, 0x8C2CB290u); int nrec = 0, ok = (fastq || ramq) && !off && r3 > 1u;
      uint8_t en[10]; float L[10][6];
      for (int i = 0; ok && i < 10; i++) {
          uint32_t b = (mask >> (3 * i)) & 7u; en[i] = b & 1u;
          if ((b & 3u) == 3u) { ok = 0; break; }                              /* an enabled point light: general loop */
          for (int k = 0; k < 6; k++) { uint32_t a = 0x8C2CB2A0u + 32u * (uint32_t)i + (k < 3 ? 4u * k : 0x14u + 4u * (k - 3)); L[i][k] = rdfb(m, a); }
          nrec = i + 1; if (b & 4u) break;
          if (i == 9) ok = 0;                                                 /* no last-record bit within 10 records: general loop */
      }
      if (ok && (!IS_RAM(r5) || !IS_RAM(r5 + 28u * r3) || !IS_RAM(r4 + 15u))) ok = 0;   /* 28-byte source vertices */
      if (ok) {
          { static unsigned n; if (n++ < 3) printf("  native 8C1798B4: directional-only fast path (%d light records, %u vertices)\n", nrec, r3); }
          const float kc = rdfb(m, r11);
          const float p0 = rdfb(m, r4), p1 = rdfb(m, r4 + 4), p2 = rdfb(m, r4 + 8), p3 = rdfb(m, r4 + 12);
#define RFD(a) ({ float f_; memcpy(&f_, m + ((a) & RAM_MASK), 4); f_; })
          /* build 155: runs of vertices go through lit_run (above) as long as none of their interrupt checks is due - the counter
             is then advanced by the same amount; the vertex with a due check, or anything lit_run stops at, takes the code below.
             ux0:data/wpd/litrun_off.txt (LITRUN_OFF) turns it off. */
          static int lr_off = -1;
          if (lr_off < 0) { lr_off = getenv("LITRUN_OFF") != NULL; FILE *f_ = fopen("ux0:data/wpd/litrun_off.txt", "r"); if (f_) { lr_off = 1; fclose(f_); } }
          LitK lk_; int lr_ok = !lr_off && lt_mode == 0; lk_.var = 0;
          if (lr_ok) { const float M_[12] = { x0, x1, x2, x4, x5, x6, x8, x9, x10, x12, x13, x14 }; memcpy(lk_.m, M_, sizeof M_);
              lk_.nl = 0; for (int i = 0; i < nrec; i++) if (en[i]) { memcpy(lk_.L[lk_.nl], L[i], sizeof L[i]); lk_.nl++; }
              lk_.kc = kc; lk_.p0 = p0; lk_.p1 = p1; lk_.p2 = p2; lk_.p3 = p3; lk_.fastq = fastq; lk_.qb0 = ramq ? qb_[0] : 0u; lk_.qb1 = ramq ? qb_[1] : 0u;
              if (!fastq && !ramq) lr_ok = 0; }
          /* build 156: the 4-vertex kernel needs the float unit in NEON's fixed mode (flush-to-zero, default NaN, round to nearest);
             ux0:data/wpd/lit4_off.txt (LIT4_OFF) turns it off, litchk.txt compares its first million vertices with lit_vtx */
          static int lr4off_ = -1, lr4chk_ = 0;
          if (lr4off_ < 0) { lr4off_ = getenv("LIT4_OFF") != NULL; FILE *f_ = fopen("ux0:data/wpd/lit4_off.txt", "r"); if (f_) { lr4off_ = 1; fclose(f_); }
                             f_ = fopen("ux0:data/wpd/litchk.txt", "r"); if (f_) { lr4chk_ = 1; fclose(f_); } }
          int lr4_ = lr_ok && !lr4off_ && g_lit4_on;
#if defined(__ARM_NEON__) || defined(__ARM_NEON)
          if (lr4_) { uint32_t fs_; __asm__ volatile("vmrs %0, fpscr" : "=r"(fs_)); if ((fs_ & 0x03C00000u) != 0x03000000u) { lr4_ = 0; static unsigned nf_; if (nf_++ < 3) printf("  native 8C1798B4: float mode %08X, 4-vertex kernel not used\n", (unsigned)fs_); } }
#endif
          unsigned long ldir = 0; extern unsigned long g_litchk_n, g_litchk_bad, g_litneon_n;
          const unsigned lv_ = (unsigned)g_lit_var;
#define SQWV(a, v) do { if (!(lv_ & 1u)) SQWF(a, v); } while (0)
#define PREFV(a) do { if (!(lv_ & 1u)) PREFQ(a); } while (0)
#define POLLV() do { if (!(lv_ & 16u)) POLL(); } while (0)
          g_lt_setup_us[lt_mode] += LT_NOW() - lts_;
          /* the per-vertex tail: color bytes x constant x light sums, perspective divide, 32-byte vertex written backwards to the
             store queue and sent; STEP is the vertex's last interrupt check */
#define LVEND_(STEP) do { \
              f15 = kc; \
              r9 = rd32b(m, r5 + 24); \
              f0 = 1.0f; r7 += 0x20; \
              t = (f0 > f14); if (lv_ & 8u) f0 = f14; else f0 /= f14; \
              r10 = r9 & 0xFFu; f4 = p0; fpul = r10; \
              f5 = p1; r9 >>= 8; \
              f11 = (lv_ & 32u) ? kc : (float)(int32_t)fpul; \
              f6 = p2; f11 *= f15; r10 = r9 & 0xFFu; r0 = t; fpul = r10; r9 >>= 8; f3 *= f11; \
              f7 = p3; \
              f11 = (lv_ & 32u) ? kc : (float)(int32_t)fpul; r10 = r9 & 0xFFu; f11 *= f15; fpul = r10; f2 *= f11; \
              r9 >>= 8; f11 = (lv_ & 32u) ? kc : (float)(int32_t)fpul; r10 = r9 & 0xFFu; fpul = r10; f11 *= f15; \
              r7 -= 4; SQWV(r7, f3); \
              f1 *= f11; f5 *= f13; f11 = (lv_ & 32u) ? kc : (float)(int32_t)fpul; \
              r7 -= 4; SQWV(r7, f2); \
              f4 *= f12; \
              r7 -= 4; SQWV(r7, f1); \
              f11 *= f15; \
              r7 -= 4; SQWV(r7, f11); \
              f7 = f0 * f5 + f7; \
              r7 -= 4; SQWV(r7, f0); \
              f6 = f0 * f4 + f6; \
              r7 -= 4; SQWV(r7, f7); \
              r7 -= 4; SQWV(r7, f6); \
              r3--; \
              r7 -= 4; SQWV(r7, f14); \
              r8 += r0; r6 += 0x20; \
              PREFV(r7); \
              r5 += 28; \
              r7 += 0x20; STEP; } while (0)
          while (r3 > 1u) {
            if (lr_ok) {
                const uint32_t mb_ = g_irq_mask_back;
                if ((mb_ & (mb_ + 1u)) == 0u) {
                    uint64_t nv_ = ((uint64_t)mb_ - (uint64_t)(g_irq_div & mb_)) / (uint64_t)nrec;   /* vertices whose checks all come before a due one */
                    if (nv_ > (uint64_t)(r3 - 1u)) nv_ = r3 - 1u;
                    if (nv_) {
                        uint32_t dn_ = 0;
                        if (lr4_ && nv_ >= 4u) dn_ = lit_run4(&lk_, m, &r5, &r6, &r7, &r8, &f7, (uint32_t)nv_, lr4chk_ && g_lit4_chk_n < 1000000u);
                        if (dn_ < nv_) dn_ += lit_run(&lk_, m, &r5, &r6, &r7, &r8, &f7, (uint32_t)nv_ - dn_);
                        r3 -= dn_; g_irq_div += dn_ * (unsigned)nrec; ldir += (unsigned long)dn_ * (unsigned long)lk_.nl; g_litneon_n += dn_;
                        { static unsigned nb_; if (nb_ < 3 && dn_) { nb_++; printf("  native 8C1798B4: run kernel used (%u vertices)\n", dn_); } }
                        if (dn_) continue;
                    }
                }
            }
              f12 = RFD(r5); f13 = RFD(r5 + 4); f14 = RFD(r5 + 8);
              f15 = 1.0f;
              if (!(lv_ & 4u)) { float a = f12, b = f13, cc = f14, d = f15;
                f12 = x0 * a + x4 * b + x8 * cc + x12 * d; f13 = x1 * a + x5 * b + x9 * cc + x13 * d;
                f14 = x2 * a + x6 * b + x10 * cc + x14 * d; f15 = x3 * a + x7 * b + x11 * cc + x15 * d; }
              f8 = RFD(r5 + 12); f9 = RFD(r5 + 16); f10 = RFD(r5 + 20);
              f11 = 0.0f;
              if (!(lv_ & 4u)) { float a = f8, b = f9, cc = f10, d = f11;
                f8 = x0 * a + x4 * b + x8 * cc + x12 * d; f9 = x1 * a + x5 * b + x9 * cc + x13 * d;
                f10 = x2 * a + x6 * b + x10 * cc + x14 * d; f11 = x3 * a + x7 * b + x11 * cc + x15 * d; }
              f1 = 0.0f; f2 = 0.0f; f3 = 0.0f;
              for (int i = 0; i < nrec; i++) {
                  if (en[i] && !(lv_ & 2u)) {
                      g_lit_dir++;
                      f11 = 0.0f;
                      f11 = L[i][0] * f8 + L[i][1] * f9 + L[i][2] * f10 + f7 * f11;
                      f7 = 0.0f;
                      if (f7 > f11) { g_lit_dir_lit++; f0 = f11; f0 = -f0; f1 = f0 * L[i][3] + f1; f2 = f0 * L[i][4] + f2; f3 = f0 * L[i][5] + f3; }
                  }
                  if (i + 1 < nrec) POLLV();
              }
              /* vend: the color word is 24 bytes into the source vertex */
              LVEND_(POLLV());
          }
#undef LVEND_
#undef SQWV
#undef PREFV
#undef POLLV
          g_lit_dir += ldir;
#undef RFD
      }
    }
    for (;;) {
        /* position and normal through XMTRX (ftrv) */
        f12 = rdfb(m, r5); f13 = rdfb(m, r5 + 4); f14 = rdfb(m, r5 + 8); r5 += 12;
        f15 = 1.0f;
        { float a = f12, b = f13, cc = f14, d = f15;
          f12 = x0 * a + x4 * b + x8 * cc + x12 * d; f13 = x1 * a + x5 * b + x9 * cc + x13 * d;
          f14 = x2 * a + x6 * b + x10 * cc + x14 * d; f15 = x3 * a + x7 * b + x11 * cc + x15 * d; }
        f8 = rdfb(m, r5); f9 = rdfb(m, r5 + 4); f10 = rdfb(m, r5 + 8); r5 += 12;
        f11 = 0.0f;
        { float a = f8, b = f9, cc = f10, d = f11;
          f8 = x0 * a + x4 * b + x8 * cc + x12 * d; f9 = x1 * a + x5 * b + x9 * cc + x13 * d;
          f10 = x2 * a + x6 * b + x10 * cc + x14 * d; f11 = x3 * a + x7 * b + x11 * cc + x15 * d; }
        r1 = 0x8C2CB290u; f1 = 0.0f; r2 = rd32b(m, r1); f2 = 0.0f; r1 += 0x10; f3 = 0.0f;
        /* lights: three mask bits per record (enabled, point, last), records 32 bytes apart */
        ROT();
    L8f4:
        { uint32_t a = t; ROT();
          if (!a) { ROT(); r1 += 0x20; if (t) goto vend; ROT(); POLL(); goto L8f4; } }
        f4 = rdfb(m, r1); r1 += 4;
        { uint32_t b = t; f5 = rdfb(m, r1); r1 += 4;
          if (!b) {                                                        /* directional */
              f6 = rdfb(m, r1); r1 += 4; g_lit_dir++;
              f11 = 0.0f;
              f11 = f4 * f8 + f5 * f9 + f6 * f10 + f7 * f11;
              f7 = 0.0f;
              t = (f7 > f11);
              r1 += 0x14;
              { uint32_t cc = t; ROT();
                if (!cc) { if (t) goto vend; ROT(); POLL(); goto L8f4; } }
              g_lit_dir_lit++; r1 -= 12; f0 = f11; f4 = rdfb(m, r1); r1 += 4; f0 = -f0; f5 = rdfb(m, r1); r1 += 4;
              f1 = f0 * f4 + f1; f6 = rdfb(m, r1); r1 += 4; f2 = f0 * f5 + f2;
              { uint32_t cc = t; f3 = f0 * f6 + f3; if (cc) goto vend; }
              ROT(); POLL(); goto L8f4;
          }
        }
        /* point light */
        f4 -= f12; f6 = rdfb(m, r1); r1 += 4; f5 -= f13; f7 = 0.0f; f6 -= f14; f11 = 0.0f; f0 = 0.0f;
        f11 = f4 * f8 + f5 * f9 + f6 * f10 + f7 * f11;
        f15 = rdfb(m, r1); r1 += 4;
        f7 = f4 * f4 + f5 * f5 + f6 * f6 + f7 * f7;
        r0 = 0; t = (f11 > f0); f4 = f7;
        { uint32_t tt = r0 >> 31; r0 = (r0 << 1) | t; t = tt; }
        t = (f15 > f7); g_lit_pt++;
        { uint32_t tt = r0 >> 31; r0 = (r0 << 1) | t; t = tt; }
        t = (r0 == 3u);
        /* the inverse square root (FSRRA) is only needed when the light faces the vertex and reaches it: on the other path FR4 is
           reloaded before any use, so skipping it there changes nothing */
        { uint32_t cc = t; f15 = rdfb(m, r1); r1 += 4;
          if (!cc) { ROT(); r1 += 0x0C; if (t) goto vend; ROT(); POLL(); goto L8f4; } }
        f4 = 1.0f / sqrtf(f4); g_lit_pt_lit++;
        f11 *= f4; t = (f7 > f15); f4 *= f4;
        { uint32_t cc = t; f5 = rdfb(m, r1); r1 += 4; if (cc) { f11 *= f15; f11 *= f4; } }
        f0 = f11; ROT(); f4 = rdfb(m, r1); r1 += 4; f1 = f0 * f5 + f1; f6 = rdfb(m, r1); r1 += 4; f2 = f0 * f4 + f2;
        { uint32_t cc = t; f3 = f0 * f6 + f3; if (!cc) { POLL(); ROT(); goto L8f4; } }
    vend:
        /* color bytes x constant x light sums, perspective divide, 32-byte vertex written backwards to the store queue */
        f15 = rdfb(m, r11);
        r9 = rd32b(m, r5); r5 += 4;
        f0 = 1.0f; r7 += 0x20;
        t = (f0 > f14); f0 /= f14;
        r10 = r9 & 0xFFu; f4 = rdfb(m, r4); r4 += 4; fpul = r10;
        f5 = rdfb(m, r4); r4 += 4; r9 >>= 8; r5 += 0x1C;
        f11 = (float)(int32_t)fpul;
        f6 = rdfb(m, r4); r4 += 4; f11 *= f15; r10 = r9 & 0xFFu; r0 = t; fpul = r10; r9 >>= 8; f3 *= f11;
        f7 = rdfb(m, r4); r4 += 4;
        f11 = (float)(int32_t)fpul; r10 = r9 & 0xFFu; f11 *= f15; fpul = r10; f2 *= f11;
        sh4_pref(c, r5);
        r9 >>= 8; f11 = (float)(int32_t)fpul; r10 = r9 & 0xFFu; r4 -= 0x10; fpul = r10; f11 *= f15;
        r7 -= 4; SQWF(r7, f3);
        f1 *= f11; f5 *= f13; f11 = (float)(int32_t)fpul;
        r7 -= 4; SQWF(r7, f2);
        f4 *= f12;
        r7 -= 4; SQWF(r7, f1);
        f11 *= f15;
        r7 -= 4; SQWF(r7, f11);
        f7 = f0 * f5 + f7;
        r7 -= 4; SQWF(r7, f0);
        f6 = f0 * f4 + f6;
        r7 -= 4; SQWF(r7, f7);
        r5 -= 0x1C;
        r7 -= 4; SQWF(r7, f6);
        r3--; t = (r3 == 0);
        r7 -= 4; SQWF(r7, f14);
        r8 += r0; r6 += 0x20;
        PREFQ(r7);
        if (t) break;
        r7 += 0x20; POLL();
    }
#undef ROT
    /* epilogue: r0 = count of vertices with 1 > z, restore r8..r11 and FR12..FR15 */
    r0 = r8;
    r8 = rd32b(m, sp); sp += 4; r9 = rd32b(m, sp); sp += 4; r10 = rd32b(m, sp); sp += 4; r11 = rd32b(m, sp); sp += 4;
    f12 = rdfb(m, sp); sp += 4; f13 = rdfb(m, sp); sp += 4; f14 = rdfb(m, sp); sp += 4; f15 = rdfb(m, sp); sp += 4;
    (void)s8; (void)s9; (void)s10; (void)s11; (void)s12; (void)s13; (void)s14; (void)s15;
    c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7;
    c->r[8] = r8; c->r[9] = r9; c->r[10] = r10; c->r[11] = r11; c->r[15] = sp; c->t = t; c->fpul = fpul;
    F = c->fp[c->frb];                                                   /* (an interrupt cannot change the bank: it restores everything) */
    F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7;
    F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11; F[12] = f12; F[13] = f13; F[14] = f14; F[15] = f15;
    return 1;
}
#undef POLL

/* ---- 8C17959C: graphics-library textured strip sender (runs with 64-bit float moves: it switches FPSCR.SZ on and back off).
   R4: 16-bit stream - per strip: vertex count (sign ignored), first vertex index, then per vertex two 16-bit texture coordinates
   (x FR8) and the next index; indices select 32-byte transformed vertices at R5 + 32*index. R6: strip count (low 14 bits) and an
   extra per-vertex stride (bits 14-15, x2 bytes). Each vertex goes out as 64 bytes (two store-queue sends) to R7: control word
   0xE0000000 (0xF0000000 for the last vertex of a strip), x y z w, u v; then the colors offset by FR5..FR7 and +1.0.
   Totals are added to the counters at 8C27C9E0 / 8C27C9E4. */
#define SX16(a) ((uint32_t)(int32_t)(int16_t)rd16b(m, (a)))
#define POLL() do { if (SH4_POLL_DUE()) { c->r[15] = sp; sh4_irq_poll(c); } } while (0)
#define ST2(a, b) do { float x_ = (a), y_ = (b); r7 -= 8; SQWF(r7, x_); SQWF(r7 + 4, y_); } while (0)
#define LD2(a, b) do { a = rdfb(m, r9); b = rdfb(m, r9 + 4); r9 += 8; } while (0)
/* build 158: the strip sender's middle-vertex loop as a small separate function (kept in registers): per vertex exactly the
   native's work - the same stream and vertex reads, the same float operations, the same two 32-byte blocks written to the store
   queue and sent the same way, the same registers left behind. It runs iterations whose interrupt check is not due (the counter is
   advanced instead); returns 1 when the strip's middle loop ends, 0 after an iteration whose check is due (the caller makes it),
   2 before an iteration it does not handle (the caller's own code takes it). */
typedef struct { uint32_t r0, r4, r7, r8, r9, r10, fpul, t; float f0, f1, f2, f3, f10, f11; } StripS;
typedef struct { uint32_t r5, r6, r11; float f4, f5, f6, f7, f8, f9; int fastq; uint32_t qb0, qb1; } StripK;
int g_strip_k_on = 0; unsigned long g_strip_k_its, g_strip_qkind[3];   /* build 160: off - in game it was 13% slower (159 A/B) */
static inline int strip_blk_ok(uint32_t a, int fastq) { return (a & 0xFC00001Fu) == 0xE0000000u && !(fastq && (a & 0x03FFFFE0u) >= 0x00800000u); }
static inline void strip_send(const StripK *k, uint8_t *m, uint32_t a, const uint32_t *sq) {
    if (k->fastq) sh4_ta_put8(sq);
    else { memcpy(m + (((((a >> 5) & 1u) ? k->qb1 : k->qb0) | (a & 0x03FFFFE0u)) & RAM_MASK), sq, 32); g_sq_flushes++; }
}
static __attribute__((noinline)) int strip_mid(const StripK *k, uint8_t *m, StripS *S, uint32_t polls_ok) {
    uint32_t r0 = S->r0, r4 = S->r4, r7 = S->r7, r8 = S->r8, r9 = S->r9, r10 = S->r10, fpul = S->fpul, t = S->t;
    float f0 = S->f0, f1 = S->f1, f2 = S->f2, f3 = S->f3, f10 = S->f10, f11 = S->f11;
    const uint32_t r5 = k->r5, r6 = k->r6, pcw = k->r11; const float f4 = k->f4, f5 = k->f5, f6 = k->f6, f7 = k->f7, f8 = k->f8, f9 = k->f9;
    int rc = 2; unsigned long its = 0;
    for (;;) {
        /* everything this iteration touches, checked before it changes anything */
        if (!strip_blk_ok(r7, k->fastq) || !strip_blk_ok(r7 + 0x20u, k->fastq)) break;
        if (!IS_RAM(r9) || !IS_RAM(r9 + 15u) || !IS_RAM(r4) || !IS_RAM(r4 + 5u)) break;
        int16_t ix_, u_, v_; memcpy(&ix_, m + (r4 & RAM_MASK), 2); memcpy(&u_, m + ((r4 + 2u) & RAM_MASK), 2); memcpy(&v_, m + ((r4 + 4u) & RAM_MASK), 2);
        const uint32_t n9 = ((uint32_t)(int32_t)ix_ << 5) + r5, n4 = r4 + 6u + r6, n0 = n4 + 6u;
        if (!IS_RAM(n9) || !IS_RAM(n9 + 15u) || (n0 & 0xFC000000u) == 0xE0000000u) break;   /* (prefetches of RAM do nothing) */
        /* HEAD: control word, f1 f2 f3, u v; words 6-7 keep what the queue held */
        uint32_t *sq = sh4_sq[(r7 >> 5) & 1u];
        sq[0] = pcw; memcpy(sq + 1, &f1, 4); memcpy(sq + 2, &f2, 4); memcpy(sq + 3, &f3, 4); memcpy(sq + 4, &f10, 4); memcpy(sq + 5, &f11, 4);
        strip_send(k, m, r7, sq);
        r7 += 0x20u;
        /* the vertex's colors */
        const uint8_t *vp = m + (r9 & RAM_MASK);
        memcpy(&f0, vp, 4); memcpy(&f1, vp + 4, 4); memcpy(&f2, vp + 8, 4); memcpy(&f3, vp + 12, 4); r0 = 5;
        r4 += 2u; r9 = n9;
        f1 += f5; f2 += f6; f3 += f7;
        f0 *= f4;
        /* TAIL: (g0, g1+1, g2+1, g3+1, g0, g1, g2, g3) with g = the offset colors */
        sq = sh4_sq[(r7 >> 5) & 1u];
        memcpy(sq + 6, &f2, 4); memcpy(sq + 7, &f3, 4); f3 += f9;
        memcpy(sq + 4, &f0, 4); memcpy(sq + 5, &f1, 4); f2 += f9;
        memcpy(sq + 2, &f2, 4); memcpy(sq + 3, &f3, 4); f1 += f9;
        memcpy(sq + 0, &f0, 4); memcpy(sq + 1, &f1, 4);
        strip_send(k, m, r7, sq);
        r7 += 0x20u;
        /* the next texture coordinates and vertex position */
        r0 = (uint32_t)(int32_t)u_; r4 += 2u; r8--; t = (r8 == 0); r10 = (uint32_t)(int32_t)v_; r4 += 2u;
        fpul = r0; r4 += r6; f10 = (float)(int32_t)fpul; r0 = r4; fpul = r10; f11 = (float)(int32_t)fpul; r0 += 6u; f10 *= f8; f11 *= f8;
        vp = m + (r9 & RAM_MASK);
        memcpy(&f0, vp, 4); memcpy(&f1, vp + 4, 4); memcpy(&f2, vp + 8, 4); memcpy(&f3, vp + 12, 4); r9 += 16u;
        its++;
        if (t) { rc = 1; break; }
        if (!polls_ok) { rc = 0; break; }
        polls_ok--; g_irq_div++;
    }
    S->r0 = r0; S->r4 = r4; S->r7 = r7; S->r8 = r8; S->r9 = r9; S->r10 = r10; S->fpul = fpul; S->t = t;
    S->f0 = f0; S->f1 = f1; S->f2 = f2; S->f3 = f3; S->f10 = f10; S->f11 = f11;
    g_strip_k_its += its;
    return rc;
}
static int ovr_8c17959c_x(SH4 *c);
unsigned long g_ls_ab_us[2], g_ls_ab_calls[2]; int g_strip_ab = 0;   /* build 159: kernel on/off about every second (index 1 = on) */
static int strip_mode_;
int ovr_8c17959c(SH4 *c) { unsigned long t0_ = LT_NOW(); strip_mode_ = g_strip_ab ? (int)((t0_ >> 20) & 1u) : 1; int r_ = ovr_8c17959c_x(c);
    if (r_) { unsigned long d_ = LT_NOW() - t0_; g_ls_us += d_; g_ls_calls++; g_ls_ab_us[strip_mode_] += d_; g_ls_ab_calls[strip_mode_]++; } return r_; }
static int ovr_8c17959c_x(SH4 *c) {
    if (!native_enabled()) return 0;
    if (c->fpscr & FPSCR_SZ) { static unsigned n; if (n++ < 5) printf("  native 8C17959C: declined a call with FPSCR.SZ set\n"); return 0; }
    uint8_t *m = g_ram;
    float *F = c->fp[c->frb];
    float f0 = F[0], f1 = F[1], f2 = F[2], f3 = F[3], f4 = F[4], f5 = F[5], f6 = F[6], f7 = F[7],
          f8 = F[8], f9 = F[9], f10 = F[10], f11 = F[11];
    uint32_t r0 = c->r[0], r1 = c->r[1], r2 = c->r[2], r3 = c->r[3], r4 = c->r[4], r5 = c->r[5], r6 = c->r[6], r7 = c->r[7],
             r8 = c->r[8], r9 = c->r[9], r10 = c->r[10], r11 = c->r[11], r12 = c->r[12];
    uint32_t t = c->t, fpul = c->fpul, sp = c->r[15];
    sp -= 4; wr32b(m, sp, r8); sp -= 4; wr32b(m, sp, r9); sp -= 4; wr32b(m, sp, r10); sp -= 4; wr32b(m, sp, r11); sp -= 4; wr32b(m, sp, r12);
    const int fastq = sh4_sq_ta_range(r7 & ~31u, r7 & ~31u);
    /* build 158: the middle-vertex kernel (strip_mid) when blocks go to the polygon port or to main RAM; ux0:data/wpd/stripk_off.txt
       (STRIPK_OFF) turns it off */
    StripK sk_; int sk_ok;
    {   static int so_ = -1; if (so_ < 0) { so_ = getenv("STRIPK_OFF") != NULL; FILE *f_ = fopen("ux0:data/wpd/stripk_off.txt", "r"); if (f_) { so_ = 1; fclose(f_); } }
        uint32_t qb_[2] = { 0, 0 }; int ramq_ = !fastq && sh4_sq_ram_bases(r7 & ~31u, r7 & ~31u, qb_);
        sk_ok = !so_ && g_strip_k_on && strip_mode_ && (fastq || ramq_);
        { static unsigned long nq_[3]; extern unsigned long g_strip_qkind[3]; g_strip_qkind[fastq ? 0 : ramq_ ? 1 : 2]++; (void)nq_; }
#ifndef __vita__
        { static unsigned long ncall_; if (ncall_++ & 1u) sk_ok = 0; }   /* PC: every other call the original loop, for the check harness */
#endif
        sk_.fastq = fastq; sk_.qb0 = qb_[0]; sk_.qb1 = qb_[1]; }
    r0 = 0x3FFFu; r2 = r4; r2 += 6; sh4_pref(c, r2);
    r1 = r6; r1 &= r0;
    r2 = 0xFFFFFFF2u; r6 >>= 14;
    r3 = 3; r2 = 0; r6 &= r3; r3 = 0;
    f9 = 1.0f;
    t = r6 >> 31; r6 <<= 1;
    f5 -= f9; f6 -= f9; f7 -= f9;
    c->fpscr ^= FPSCR_SZ;
    r11 = 0xE0000000u; r12 = 0xF0000000u;
    sk_.r5 = r5; sk_.r6 = r6; sk_.r11 = r11; sk_.f4 = f4; sk_.f5 = f5; sk_.f6 = f6; sk_.f7 = f7; sk_.f8 = f8; sk_.f9 = f9;
#define HEAD(pcw) do { r7 += 0x18; ST2(f10, f11); ST2(f2, f3); ST2(f0, f1); SQW32(r7, (pcw)); PREFQ(r7); r7 += 0x20; } while (0)
#define TAIL() do { ST2(f2, f3); f3 += f9; ST2(f0, f1); f2 += f9; ST2(f2, f3); f1 += f9; ST2(f0, f1); PREFQ(r7); r7 += 0x20; } while (0)
    for (;;) {                                                   /* one strip */
        r0 = 5;
        r8 = SX16(r4); r4 += 2;
        r9 = SX16(r4); r4 += 2;
        r9 <<= 5; r9 += r5; sh4_pref(c, r9);
        t = ((int32_t)r8 >= 0); if (!t) r8 = 0u - r8;
        r0 = SX16(r4); r4 += 2; r10 = SX16(r4); r4 += 2;
        fpul = r0; r0 = r4; f10 = (float)(int32_t)fpul; r0 += 6; fpul = r10; sh4_pref(c, r0); f11 = (float)(int32_t)fpul;
        r3 += r8; f10 *= f8; r2 += r8; f11 *= f8;
        LD2(f0, f1);
        r8 += 0xFFFFFFFEu;
        LD2(f2, f3);
        HEAD(r11);
        LD2(f0, f1); r0 = 5; LD2(f2, f3);
        r9 = SX16(r4); r4 += 2;
        f1 += f5; r9 <<= 5; f2 += f6; r9 += r5; f3 += f7; sh4_pref(c, r9);
        r7 += 0x20; f0 *= f4;
        TAIL();
        r0 = SX16(r4); r4 += 2; r10 = SX16(r4); r4 += 2; fpul = r0;
        LD2(f0, f1); f10 = (float)(int32_t)fpul; LD2(f2, f3);
        fpul = r10; r0 = r4; f11 = (float)(int32_t)fpul; r0 += 6; f10 *= f8; sh4_pref(c, r0); f11 *= f8;
        for (;;) {                                               /* middle vertices */
            if (sk_ok) {
                const uint32_t mb_ = g_irq_mask_back;
                if ((mb_ & (mb_ + 1u)) == 0u) {
                    StripS S_ = { r0, r4, r7, r8, r9, r10, fpul, t, f0, f1, f2, f3, f10, f11 };
                    int rc_ = strip_mid(&sk_, m, &S_, mb_ - (g_irq_div & mb_));
                    r0 = S_.r0; r4 = S_.r4; r7 = S_.r7; r8 = S_.r8; r9 = S_.r9; r10 = S_.r10; fpul = S_.fpul; t = S_.t;
                    f0 = S_.f0; f1 = S_.f1; f2 = S_.f2; f3 = S_.f3; f10 = S_.f10; f11 = S_.f11;
                    if (rc_ == 1) break;
                    if (rc_ == 0) { POLL(); continue; }
                }
            }
            HEAD(r11);
            LD2(f0, f1); r0 = 5; LD2(f2, f3);
            r9 = SX16(r4); r4 += 2;
            f1 += f5; r9 <<= 5; f2 += f6; r9 += r5; f3 += f7; sh4_pref(c, r9);
            f0 *= f4; r7 += 0x20;
            TAIL();
            r0 = SX16(r4); r4 += 2; r8--; t = (r8 == 0); r10 = SX16(r4); r4 += 2;
            fpul = r0; r4 += r6; f10 = (float)(int32_t)fpul; r0 = r4; fpul = r10; f11 = (float)(int32_t)fpul; r0 += 6; f10 *= f8; sh4_pref(c, r0); f11 *= f8;
            LD2(f0, f1);
            { uint32_t cc = t; LD2(f2, f3); if (cc) break; }
            POLL();
        }
        HEAD(r12);                                               /* last vertex of the strip */
        LD2(f0, f1); LD2(f2, f3);
        f1 += f5; f2 += f6; f3 += f7; f0 *= f4;
        r7 += 0x20;
        ST2(f2, f3); f3 += f9; ST2(f0, f1); f2 += f9;
        r1--; t = (r1 == 0);
        ST2(f2, f3); f1 += f9; ST2(f0, f1);
        PREFQ(r7); r7 += 0x20;
        if (t) break;
        POLL();
    }
#undef HEAD
#undef TAIL
    r4 = 0x8C27C9E4u; r0 = r7; r5 = 0x8C27C9E0u; r6 = rd32b(m, r4); r7 = rd32b(m, r5); r6 += r2; r7 += r3; wr32b(m, r4, r6); wr32b(m, r5, r7);
    c->fpscr ^= FPSCR_SZ;
    r12 = rd32b(m, sp); sp += 4; r11 = rd32b(m, sp); sp += 4; r10 = rd32b(m, sp); sp += 4; r9 = rd32b(m, sp); sp += 4; r8 = rd32b(m, sp); sp += 4;
    c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7;
    c->r[8] = r8; c->r[9] = r9; c->r[10] = r10; c->r[11] = r11; c->r[12] = r12; c->r[15] = sp; c->t = t; c->fpul = fpul;
    F = c->fp[c->frb];
    F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
    return 1;
}
#undef POLL
#undef ST2
#undef LD2
#undef SX16

/* ---- 8C174C6A: graphics-library table search: first index i < R5 whose record (68 bytes each, from R4) starts with R6, else -1.
   Called a few thousand times per frame with a 224-entry table (texture id lookup); 10-13% of the game thread on the Vita.
   Same final registers as the translation (R0 result, R1 last record address, R2 last word read, R3/R7 last index, T).
   Interrupt checks at the same back-edge as the translation (needed for identical timing in the PC's virtual-time mode). */
/* The game looks up the same few hundred ids thousands of times per frame (scans averaged ~100 records), so the first index of
   each id is cached per table and frame: a hit is used only if that record still holds the id (else the plain scan runs and
   the cache is dropped); misses always scan. The loop's interrupt checks are kept by advancing the same counter by the number
   of back-edges the scan would take. Assumes ids are unique in the table (a hit is not re-checked against earlier records). */
#include "ta_render.h"
static uint32_t c4c_base, c4c_cnt, c4c_frame = 0xFFFFFFFFu;
static struct { uint32_t key; int32_t idx; } c4c_map[1024];
static void c4c_build(uint8_t *m, uint32_t r4, uint32_t r5) {
    memset(c4c_map, 0xFF, sizeof c4c_map);
    for (uint32_t i = 0; i < r5; i++) { uint32_t k = rd32b(m, r4 + i * 0x44u), h = (k * 2654435761u) >> 22;
        for (unsigned j = 0; j < 1024; j++, h = (h + 1) & 1023) { if (c4c_map[h].idx < 0) { c4c_map[h].key = k; c4c_map[h].idx = (int32_t)i; break; } if (c4c_map[h].key == k) break; } }
    c4c_base = r4; c4c_cnt = r5; c4c_frame = ta_frame_count();
}
static void c4c_backedges(SH4 *c, uint32_t n) {           /* n loop back-edges: the same counter steps; the check that falls due (at most one: n < 1024 <= mask+1) */
    uint32_t mask = g_irq_mask_back, before = g_irq_div; g_irq_div += n;
    if (n && (mask + 1u) - (before & mask) <= n) sh4_irq_poll(c);
}
int ovr_8c174c6a(SH4 *c) {
    if (!native_enabled()) return 0;
    uint32_t r4 = c->r[4], r5 = c->r[5], r6 = c->r[6];
    if (r4 == 0) { c->t = 1; c->r[0] = 0xFFFFFFFFu; return 1; }
    if (r5 == 0) { c->r[7] = 0; c->r[3] = 0; c->t = 1; c->r[0] = 0xFFFFFFFFu; return 1; }
    if (r5 > 1000u || !IS_RAM(r4) || !IS_RAM(r4 + (r5 - 1u) * 0x44u)) return 0;
    uint8_t *m = g_ram;
    if (r4 != c4c_base || r5 != c4c_cnt || c4c_frame != ta_frame_count()) c4c_build(m, r4, r5);
    {   uint32_t h = (r6 * 2654435761u) >> 22;
        for (unsigned j = 0; j < 1024; j++, h = (h + 1) & 1023) {
            if (c4c_map[h].idx < 0) break;
            if (c4c_map[h].key == r6) {
                uint32_t i = (uint32_t)c4c_map[h].idx, a = r4 + i * 0x44u;
                if (rd32b(m, a) == r6) { c4c_backedges(c, i); c->r[0] = i; c->r[1] = a; c->r[2] = r6; c->r[3] = i; c->r[7] = i; c->t = 1; return 1; }
                c4c_frame = 0xFFFFFFFFu; break;                       /* the table changed: scan, rebuild next time */
            } } }
    uint32_t i, a = r4, v = 0;
    for (i = 0; i < r5; i++, a += 0x44u) { v = rd32b(m, a); if (v == r6) break; if (i + 1u < r5 && SH4_POLL_DUE()) sh4_irq_poll(c); }   /* interrupt checks at the loop's back-edge, as in the translation (r15 unchanged) */
    if (i < r5) { c4c_frame = 0xFFFFFFFFu; c->r[0] = i; c->r[1] = a; c->r[2] = v; c->r[3] = i; c->r[7] = i; c->t = 1; return 1; }   /* found but not cached: rebuild */
    c->r[0] = 0xFFFFFFFFu; c->r[1] = a - 0x44u; c->r[2] = v; c->r[3] = r5 - 1u; c->r[7] = r5; c->t = 1; return 1;
}

/* ---- 8C19714E: graphics library "write back the data cache over [R4, R4+R5]": calls 8C196D2E (ocbwb @r4; rts) through a
   register once per 32 bytes. The cache operation does nothing here, so only the visible effects are kept: the stack pushes,
   R4 = last line address, the function-entry and loop-back interrupt checks at the same points, T, restored R12-R14 / PR. */
extern uint32_t g_dispatch_site;
int ovr_8c19714e(SH4 *c) {
    if (!native_enabled()) return 0;
    uint8_t *m = g_ram;
    uint32_t sp = c->r[15], r4 = c->r[4], r5 = c->r[5], o12 = c->r[12], o13 = c->r[13], o14 = c->r[14], opr = c->pr;
    if (!IS_RAM(sp - 16u) || !IS_RAM(sp - 1u)) return 0;
    sp -= 4; wr32b(m, sp, o14); sp -= 4; wr32b(m, sp, o13); sp -= 4; wr32b(m, sp, o12); sp -= 4; wr32b(m, sp, opr);
    uint32_t r14 = r4, r13 = r4 + r5;
    c->r[15] = sp; c->r[14] = r14; c->r[13] = r13; c->r[12] = 0x8C196D2Eu;
    static int bulk_off = -1; if (bulk_off < 0) bulk_off = getenv("CWB_BULK_OFF") != NULL;
#if defined(SH4_TRACE) || defined(SH4_FAST)
    if (!(r14 > r13) && !bulk_off) {
        /* build 101: the loop's only effects are the interrupt counter steps (per line: the callee's entry step, then, except after
           the last line, the back-edge step) and the registers at a delivered interrupt. Jump the counter straight to the next step
           whose check fires (the masks are 2^k - 1), deliver it with the registers the loop would hold, carry on. */
        uint32_t n = ((r13 - r14) >> 5) + 1u;                     /* lines: r14, r14+32, ... while r14 <= r13 */
        uint32_t d0 = g_irq_div, done = 0;                         /* steps taken so far: step 2i+1 = entry of line i, 2i+2 = back-edge after it */
        const uint32_t total = 2u * n - 1u;
        c->pr = 0x8C197166u; g_dispatch_site = 0x8C197162u;
#ifdef SH4_SAMPLE
        g_cur_fn = 0x8C196D2Eu;
#endif
        for (;;) {
            uint32_t me = g_irq_mask_enter, mb = g_irq_mask_back, d = d0 + done, best = 0xFFFFFFFFu;
            uint32_t ve = (d | me) + 1u - d, vb = (d | mb) + 1u - d;          /* steps until the counter is next a multiple of mask+1 */
            if (ve == 0) ve = 0xFFFFFFFFu; if (vb == 0) vb = 0xFFFFFFFFu;      /* (mask 0xFFFFFFFF: 2^32 steps away) */
            /* a check fires at step j (counted from 'done') if (d + j) & mask == 0 and step done+j is of that kind */
            for (uint32_t j = ve; j <= total - done; j += me + 1u) { if (((done + j) & 1u) == 1u) { best = j; break; } if (((me + 1u) & 1u) == 0u) break; }
            for (uint32_t j = vb; j <= total - done && j < best; j += mb + 1u) { if (((done + j) & 1u) == 0u) { best = j; break; } if (((mb + 1u) & 1u) == 0u) break; }
            if (best == 0xFFFFFFFFu) { g_irq_div = d0 + total; break; }
            done += best; g_irq_div = d0 + done;
            uint32_t i = (done - 1u) >> 1;                         /* the line this step belongs to */
            if (done & 1u) { c->r[4] = r14 + 32u * i; c->r[14] = r14 + 32u * i; if (i) c->t = 0; }          /* entry of line i */
            else { c->r[4] = r14 + 32u * i; c->r[14] = r14 + 32u * (i + 1u); c->t = 0; }                     /* back-edge after line i */
            sh4_irq_poll(c);
            d0 = g_irq_div - done;                                 /* the interrupt's own code steps the counter too: continue from there */
            if (done == total) break;
        }
        r14 += 32u * n;
        c->r[4] = r14 - 32u; c->r[14] = r14;
    } else
#endif
    if (!(r14 > r13)) for (;;) {
        c->pr = 0x8C197166u; c->r[4] = r14; g_dispatch_site = 0x8C197162u;
#ifdef SH4_SAMPLE
        g_cur_fn = 0x8C196D2Eu;
#endif
        if (!(++g_irq_div & g_irq_mask_enter)) sh4_irq_poll(c);          /* the callee's entry check */
        r14 += 0x20u; c->r[14] = r14;
        if (r14 > r13) break;
        c->t = 0;
        if (SH4_POLL_DUE()) sh4_irq_poll(c);                               /* loop back-edge */
    }
    c->t = 1; c->pr = opr; c->r[12] = o12; c->r[13] = o13; c->r[14] = o14; c->r[15] = sp + 16u;
    return 1;
}

/* ---- 8C193178: graphics library: is id R4 still referenced? 16 groups x 8 records of 32 bytes at 8C29DF10: a record whose
   first word is R4 and whose word +24 has bit 0 or 1 set -> R0 = 0, else R0 = 1. Final R0/R1/R2/R5/R6/R7/T as the translation,
   R8-R12/R14 pushed and restored, interrupt checks at both loop back-edges. */
int ovr_8c193178(SH4 *c) {
    if (!native_enabled()) return 0;
    uint8_t *m = g_ram;
    uint32_t sp = c->r[15];
    if (!IS_RAM(sp - 24u) || !IS_RAM(sp - 1u)) return 0;
    sp -= 4; wr32b(m, sp, c->r[14]); sp -= 4; wr32b(m, sp, c->r[12]); sp -= 4; wr32b(m, sp, c->r[11]);
    sp -= 4; wr32b(m, sp, c->r[10]); sp -= 4; wr32b(m, sp, c->r[9]); sp -= 4; wr32b(m, sp, c->r[8]);
    uint32_t o8 = c->r[8], o9 = c->r[9], o10 = c->r[10], o11 = c->r[11], o12 = c->r[12], o14 = c->r[14];
    const uint32_t r4 = c->r[4], r8 = 0x8C29E110u;
    uint32_t r0, r1 = c->r[1], r2 = c->r[2], r5, r6, r7 = 0x8C29DF10u, r12 = 0x8C29DF10u; uint32_t t;
    c->r[15] = sp; c->r[8] = r8; c->r[9] = 0; c->r[10] = 8; c->r[11] = 3; c->r[14] = 0x100u;
    for (;;) {                                            /* outer: 16 groups of 0x100 bytes */
        r6 = r12; r5 = r7; r0 = 0;
        for (;;) {                                        /* inner: 8 records */
            r2 = rd32b(m, r6);
            if (r2 == r4) { r1 = rd32b(m, r5 + 24u); if (r1 & 3u) { r0 = 0; t = 0; goto done; } }
            r0++; t = (r0 >= 8u); r5 += 0x20u; r6 += 0x20u;
            if (t) break;
            if (SH4_POLL_DUE()) { c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->r[12] = r12; c->t = 0; sh4_irq_poll(c); }
        }
        r7 += 0x100u; t = (r7 >= r8); r12 += 0x100u;
        if (t) break;
        if (SH4_POLL_DUE()) { c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->r[12] = r12; c->t = 0; sh4_irq_poll(c); }
    }
    r0 = 1;
done:
    c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->t = t;
    c->r[8] = o8; c->r[9] = o9; c->r[10] = o10; c->r[11] = o11; c->r[12] = o12; c->r[14] = o14; c->r[15] = sp + 24u;
    return 1;
}

/* ---- 8C048EB8 (build 129): bit interleave of the tile position, used by the sprite-image builder 8C04477C for every 256-byte
   tile (about 400 calls per frame in a six-man match): bit i of R5 -> bit 2i, bit i of R4 -> bit 2i+1, i = 0..9. The loop has 9
   back-edges with interrupt checks; when none of them is due the result is computed directly and the counter advanced by 9,
   otherwise the translation runs. Final registers as in the translation: R0 = R1 = result, R3 = R4, R6 = 1<<20, R7 = 1<<10, T = 1. */
static inline uint32_t eb8_spread(uint32_t x) {   /* low 10 bits to the even positions */
    x &= 0x3FFu; x = (x | (x << 8)) & 0x00FF00FFu; x = (x | (x << 4)) & 0x0F0F0F0Fu; x = (x | (x << 2)) & 0x33333333u; x = (x | (x << 1)) & 0x55555555u; return x;
}
int ovr_8c048eb8(SH4 *c) {
#if defined(SH4_TRACE) || defined(SH4_FAST)
    { static int off = -1; if (off < 0) off = getenv("EB8_OFF") != NULL; if (off) return 0; }
    uint32_t m = g_irq_mask_back, d = (0u - g_irq_div) & m;   /* increments until the next back-edge check is due */
    if (!d) d = m + 1u;
    if (d <= 9u) return 0;
    g_irq_div += 9u;
#else
    { static int off = -1; if (off < 0) off = getenv("EB8_OFF") != NULL; if (off) return 0; }
#endif
    uint32_t r = eb8_spread(c->r[5]) | (eb8_spread(c->r[4]) << 1);
    c->r[0] = r; c->r[1] = r; c->r[3] = c->r[4]; c->r[6] = 0x00100000u; c->r[7] = 0x00000400u; c->t = 1;
    return 1;
}

/* ---- 8C15EEEC: copy R6 blocks of 32 bytes from R5 to R4 with 64-bit float moves (FPSCR.SZ toggled around the loop): per block
   the header word R0 goes to R4 first, then the 4 pairs are stored backwards from R4+32 (the first pair overwrites it).
   Raw 32-bit copies (no float conversion); FR0-FR7 end with the last block; interrupt checks at the back-edge. */
unsigned g_eeec_st[16]; int g_eeec_pf_mode = 1; unsigned g_eeec_seq_s, g_eeec_seq_d;   /* build 128 statistics: [2k]=calls, [2k+1]=blocks; k: 0 translated, 1 RAM bulk, 2 VRAM bulk, 3 slow dst RAM, 4 slow dst 0x04-, 5 slow dst 0x05-, 6 slow dst other, 7 slow src not RAM */
unsigned long g_eeec_tot;   /* build 138: all calls, for the per-second timeline */
static inline void eeec_st(int k, uint32_t n) { g_eeec_st[2*k]++; g_eeec_st[2*k+1] += n; g_eeec_tot++; }
int ovr_8c15eeec(SH4 *c) {
    if (!native_enabled() || (c->fpscr & FPSCR_SZ) || c->r[6] == 0) { eeec_st(0, c->r[6]); return 0; }   /* entered with single moves only; 0 = 2^32 blocks */
    uint8_t *m = g_ram;
    uint32_t r0 = c->r[0], r4 = c->r[4], r5 = c->r[5], r6 = c->r[6], w[8] = {0};
    /* build 129: the common call (8 blocks = 256 bytes, RAM to RAM, from the sprite-image builder 8C04477C about 400 times a frame)
       with no interrupt check due in its 7 back-edges: one fixed-size copy. Same result as the bulk path below (which does one
       memcpy of 256 bytes and advances the counter by 7). EEEC8_OFF=1 turns it off. */
    { static int off8 = -1; if (off8 < 0) off8 = getenv("EEEC8_OFF") != NULL;
      uint32_t so = r5 & RAM_MASK, dof = r4 & RAM_MASK;
      if (r6 == 8u && !off8 && IS_RAM(r4) && IS_RAM(r5) && so <= 0x1000000u - 256u && dof <= 0x1000000u - 256u && (so + 256u <= dof || dof + 256u <= so)) {
#if defined(SH4_TRACE) || defined(SH4_FAST)
          uint32_t mk = g_irq_mask_back, d = (0u - g_irq_div) & mk; if (!d) d = mk + 1u;
          if (d >= 8u) { g_irq_div += 7u;
#else
          { 
#endif
              eeec_st(1, 8u);
              { extern int g_eeec_pf_mode; extern unsigned g_eeec_seq_s, g_eeec_seq_d; static uint32_t ls, ld;
                if (so == ls) g_eeec_seq_s++; if (dof == ld) g_eeec_seq_d++; ls = so + 256u; ld = dof + 256u;
                if (g_eeec_pf_mode) {   /* build 133 experiment: ask for all 8 source lines (and the 8 destination lines, for writing) at once */
                    const uint8_t *ps = m + so; uint8_t *pd = m + dof;
                    for (unsigned k = 0; k < 256u; k += 32u) { __builtin_prefetch(ps + k, 0, 0); __asm__ volatile(".arch_extension mp\n\tpldw [%0]" :: "r"(pd + k)); }
                    if (g_eeec_pf_mode == 2) for (unsigned k = 256u; k < 512u && so + k < 0x1000000u; k += 32u) __builtin_prefetch(ps + k, 0, 0);
                } }
              memcpy(m + dof, m + so, 256);
              memcpy(c->fp[c->frb], m + so + 224u, 32);
              c->r[4] = r4 + 256u; c->r[5] = r5 + 256u; c->r[6] = 0; c->t = 1;
              return 1;
          }
      }
    }
    sh4_pref(c, r5);
    /* bulk path (build 83): source and destination both plain RAM, not overlapping -> the blocks between two interrupt checks go in
       one memcpy; the check counter advances by the same number of back-edges and each check sees the same registers as before.
       BLK_FAST_OFF=1 turns it off. */
    { static int off = -1; if (off < 0) off = getenv("BLK_FAST_OFF") != NULL;
      uint32_t so = r5 & RAM_MASK, dof = r4 & RAM_MASK, len = r6 * 32u;
      /* build 127: a destination in the 64-bit texture-memory view (the sprite characters' images, uploaded every frame) takes the
         same bulk path: per run of blocks the pages are marked once and one copy is made, instead of one call per 32-byte block */
      int vr = 0;
      { extern int sh4_vram_putn(uint32_t, const uint8_t *, uint32_t); uint32_t p = r4 & 0x1FFFFFFFu;
        static int voff = -1; if (voff < 0) voff = getenv("BLK_VRAM_OFF") != NULL;
        vr = !voff && !IS_RAM(r4) && p >= 0x04000000u && !(p & 31u) && p + len <= 0x04800000u && p + len > p; (void)sh4_vram_putn; }
      if (!off && r6 < 0x80000u && IS_RAM(r5) && so + len <= 0x1000000u &&
          ((IS_RAM(r4) && dof + len <= 0x1000000u && (so + len <= dof || dof + len <= so)) || vr)) {
          eeec_st(vr ? 2 : 1, r6);
          for (;;) {
#if defined(SH4_TRACE) || defined(SH4_FAST)
              uint32_t mask = g_irq_mask_back, d = (0u - g_irq_div) & mask; if (!d) d = mask + 1u;   /* back-edges until the next check is due */
#define BLK_ADV(n) (g_irq_div += (n))
#else
              uint32_t d = r6;
#define BLK_ADV(n) ((void)0)
#endif
              uint32_t k = d < r6 ? d : r6;
              if (vr) { extern int sh4_vram_putn(uint32_t, const uint8_t *, uint32_t); sh4_vram_putn(r4, m + (r5 & RAM_MASK), 32u * k);
                        memcpy(w, m + ((r5 + 32u * (k - 1u)) & RAM_MASK), 32); }   /* the last block (what FR0-FR7 hold) */
              else {
              memcpy(m + (r4 & RAM_MASK), m + (r5 & RAM_MASK), 32u * k);   /* newlib memcpy: build 88's copy_pf was slower here (5.9% vs 3.1% of the match) */
              memcpy(w, m + ((r4 + 32u * (k - 1u)) & RAM_MASK), 32);           /* the last block copied (what FR0-FR7 hold) */
              }
              r4 += 32u * k; r5 += 32u * k; r6 -= k;
              if (r6 == 0) { BLK_ADV(k - 1u); break; }                         /* no back-edge after the last block */
              BLK_ADV(k - 1u);
              if (SH4_POLL_DUE()) { c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->t = 0; float *F = c->fp[c->frb]; memcpy(F, w, 32); c->fpscr ^= FPSCR_SZ; sh4_irq_poll(c); c->fpscr ^= FPSCR_SZ; }
              if (!IS_RAM(r5) || (!vr && !IS_RAM(r4))) goto blk_slow;            /* (cannot happen: checked above) */
          }
          c->r[4] = r4; c->r[5] = r5; c->r[6] = 0; c->t = 1;
          memcpy(c->fp[c->frb], w, 32);
          return 1;
      }
#undef BLK_ADV
    }
blk_slow:
    { uint32_t p = r4 & 0x1FFFFFFFu;
      eeec_st(!IS_RAM(r5) ? 7 : IS_RAM(r4) ? 3 : (p >> 24) == 4 ? 4 : (p >> 24) == 5 ? 5 : 6, r6); }
    for (;;) {
        for (int i = 0; i < 8; i++) w[i] = rd32b(m, r5 + 4u * i);
        r5 += 32u;
        if (IS_RAM(r4) && (r4 & RAM_MASK) <= 0x1000000u - 32u) memcpy(m + (r4 & RAM_MASK), w, 32);   /* the final contents of the block are w */
        else if (!sh4_vram_put32(r4, w)) {
            wr32b(m, r4, r0);
            wr32b(m, r4 + 24u, w[6]); wr32b(m, r4 + 28u, w[7]); wr32b(m, r4 + 16u, w[4]); wr32b(m, r4 + 20u, w[5]);
            wr32b(m, r4 + 8u, w[2]); wr32b(m, r4 + 12u, w[3]); wr32b(m, r4, w[0]); wr32b(m, r4 + 4u, w[1]);
        }
        sh4_pref(c, r5);
        r6--; r4 += 0x20u;
        if (r6 == 0) break;
        if (SH4_POLL_DUE()) { c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->t = 0; float *F = c->fp[c->frb]; memcpy(F, w, 32); c->fpscr ^= FPSCR_SZ; sh4_irq_poll(c); c->fpscr ^= FPSCR_SZ; }
    }
    c->r[4] = r4; c->r[5] = r5; c->r[6] = 0; c->t = 1;
    memcpy(c->fp[c->frb], w, 32);
    return 1;
}

/* ---- 8C18D154: indexed strip sender (wrestlers / crowd): R6 low 14 bits = strip count, bits 14-15 x2 = extra bytes per entry;
   R4 = stream of signed 16-bit words: per strip a count (sign = strip direction, ignored here as in the original) and per vertex
   an index into the 32-byte vertex table at R5 (5 words at +4: x, y, z, colour, offset) and two texture coordinates scaled by FR4.
   Each vertex goes to the store queue at R7 as [control, x, y, z, u, v, colour, offset] (control E0000000, last F0000000) and is
   sent. Adds the vertex counts to [8C27C9E4] / [8C27C9E0]. Same final registers; interrupt checks at both back-edges. */
static inline uint32_t s16at(uint8_t *m, uint32_t a) { return (uint32_t)(int32_t)(int16_t)rd16b(m, a); }
static inline float u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static inline uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
extern unsigned long g_strip_calls, g_strip_strips, g_strip_verts;
int ovr_8c18d154(SH4 *c) {
    if (!native_enabled() || (c->fpscr & FPSCR_SZ)) return 0;
    uint8_t *m = g_ram;
    uint32_t r4 = c->r[4], r5 = c->r[5], r6 = c->r[6], r7 = c->r[7], sp = c->r[15];
    uint32_t r9 = ((r6 >> 14) & 3u) << 1; r6 &= 0x3FFFu;
    if (r6 == 0 || !IS_RAM(sp - 20u) || !IS_RAM(sp - 1u)) return 0;
    {   /* pre-check: every strip needs at least 3 vertices (else the original loops 2^32 times) and the stream must be in RAM */
        uint32_t a = r4;
        for (uint32_t s = 0; s < r6; s++) {
            if (!IS_RAM(a) || !IS_RAM(a + 13u)) return 0;
            uint32_t n = s16at(m, a); if ((int32_t)n < 0) n = 0u - n;
            if (n < 3u || n > 0x10000u) return 0;
            a += 14u + (n - 2u) * (6u + r9);
        }
        if (!IS_RAM(a)) return 0;
    }
    /* fast path (2026-12-08): every block goes to the polygon port and the vertex table is in RAM -> blocks are built in the
       store queue and handed over directly, and the table and the stream are read without the hardware-address check */
    int fast, sram, fram = 0; uint32_t qb[2] = {0, 0};
    {   uint32_t a = r4, nv = 0;
        for (uint32_t s = 0; s < r6; s++) { uint32_t n = s16at(m, a); if ((int32_t)n < 0) n = 0u - n; nv += n; a += 14u + (n - 2u) * (6u + r9); }
        fast = sh4_sq_ta_range(r7, r7 + 32u * nv) && IS_RAM(r5) && (r5 & RAM_MASK) >= 0x100000u && (r5 & RAM_MASK) + 0x100000u <= 0x1000000u;
        /* build 139: blocks to main RAM (translucent buffer) written there directly, as sq_flush does; SQRAM_OFF=1 turns it off */
        { static int so = -1; if (so < 0) so = getenv("SQRAM_OFF") != NULL;
          fram = !fast && !so && !(r7 & 31u) && IS_RAM(r5) && (r5 & RAM_MASK) >= 0x100000u && (r5 & RAM_MASK) + 0x100000u <= 0x1000000u && sh4_sq_ram_bases(r7, r7 + 32u * nv, qb); }
        g_strip_calls++; g_strip_strips += r6; g_strip_verts += nv;
        /* build 83: the whole stream lies in one RAM area (both ends in RAM, same top nibble) -> read it without the address check */
        static int off = -1; if (off < 0) off = getenv("STRIP_FAST_OFF") != NULL;
        sram = !off && IS_RAM(r4) && IS_RAM(a) && !((r4 ^ a) & 0xF0000000u) && a >= r4;
    }
#define S16(x) (sram ? (uint32_t)(int32_t)*(const int16_t *)(m + ((x) & RAM_MASK)) : s16at(m, (x)))
    float *F = c->fp[c->frb];
    const float f4 = F[4];
    uint32_t o8 = c->r[8], o9 = c->r[9], o10 = c->r[10], o12 = c->r[12], o13 = c->r[13];
    sp -= 4; wr32b(m, sp, o13); sp -= 4; wr32b(m, sp, o12); sp -= 4; wr32b(m, sp, o10); sp -= 4; wr32b(m, sp, o9); sp -= 4; wr32b(m, sp, o8);
    c->r[15] = sp;
    uint32_t r0, r1 = 0, r3 = 0, r12 = 0, r13 = 0, fpul = c->fpul;
    float f3 = F[3], fu = 0, fv = 0; uint32_t p[5] = {0};
#define LOADV(base) do { if (fast || fram) { const uint32_t *v_ = (const uint32_t *)(m + (((base) + 4u) & RAM_MASK)); p[0] = v_[0]; p[1] = v_[1]; p[2] = v_[2]; p[3] = v_[3]; p[4] = v_[4]; } \
                              else for (int k_ = 0; k_ < 5; k_++) p[k_] = rd32b(m, (base) + 4u + 4u * k_); r1 = (base) + 20u; } while (0)
#define UV() do { r3 = S16(r4); r4 += 2; fpul = r3; r3 = S16(r4); r4 += 2; f3 = (float)(int32_t)fpul; fpul = r3; \
                  fu = f3 * f4; f3 = (float)(int32_t)fpul; fv = f3 * f4; } while (0)
#define EMIT(ctl) do { if (fast || fram) { uint32_t *q_ = sh4_sq[(r7 >> 5) & 1]; q_[0] = (ctl); q_[1] = p[0]; q_[2] = p[1]; q_[3] = p[2]; q_[4] = f2u(fu); q_[5] = f2u(fv); q_[6] = p[3]; q_[7] = p[4]; \
                       if (fast) sh4_ta_put8(q_); else { memcpy(m + ((qb[(r7 >> 5) & 1] | (r7 & 0x03FFFFE0u)) & RAM_MASK), q_, 32); g_sq_flushes++; } break; } \
                       r7 += 0x20u; wr32b(m, r7 - 4u, p[4]); wr32b(m, r7 - 8u, p[3]); wr32b(m, r7 - 12u, f2u(fv)); wr32b(m, r7 - 16u, f2u(fu)); \
                       wr32b(m, r7 - 20u, p[2]); wr32b(m, r7 - 24u, p[1]); wr32b(m, r7 - 28u, p[0]); wr32b(m, r7 - 32u, (ctl)); r7 -= 0x20u; sh4_pref(c, r7); } while (0)
    for (;;) {
        r0 = S16(r4); r4 += 2;
        uint32_t idx = S16(r4); r4 += 2; r1 = (idx << 5) + r5;
        if ((int32_t)r0 < 0) r0 = 0u - r0;
        UV(); r3 = r4 + 6u;
        r12 += r0; r13 += r0; r0 -= 2u;
        LOADV(r1);
        idx = S16(r4); r4 += 2; uint32_t nb = (idx << 5) + r5;
        EMIT(0xE0000000u);
        r7 += 0x20u;
        UV(); r3 = r4 + 6u;
        LOADV(nb);
        for (;;) {
            idx = S16(r4); r4 += 2; nb = (idx << 5) + r5;
            EMIT(0xE0000000u);
            r7 += 0x20u;
            r3 = S16(r4); r4 += 2; fpul = r3; r3 = S16(r4); r4 += 2; f3 = (float)(int32_t)fpul; fpul = r3;
            r4 += r9; r3 = r4 + 6u;
            fu = f3 * f4; f3 = (float)(int32_t)fpul; fv = f3 * f4;
            LOADV(nb);
            r0--;
            if (r0 == 0) break;
            if (SH4_POLL_DUE()) sh4_irq_poll(c);
        }
        EMIT(0xF0000000u);
        r6--; r7 += 0x20u;
        if (r6 == 0) break;
        if (SH4_POLL_DUE()) sh4_irq_poll(c);
    }
#undef LOADV
#undef UV
#undef S16
#undef EMIT
    uint32_t r2 = rd32b(m, 0x8C27C9E4u) + r12; wr32b(m, 0x8C27C9E4u, r2);
    r3 = rd32b(m, 0x8C27C9E0u) + r13; wr32b(m, 0x8C27C9E0u, r3);
    c->r[0] = r7; c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = 0x8C27C9E0u; c->r[6] = 0; c->r[7] = r7; c->t = 1; c->fpul = fpul;
    c->r[8] = o8; c->r[9] = o9; c->r[10] = o10; c->r[12] = o12; c->r[13] = o13; c->r[15] = sp + 20u;
    F = c->fp[c->frb];
    /* final float registers as the translation leaves them: the last vertex loaded (F5 F7 F11 F6 F9), its u/v (F8 F10), F3 */
    F[3] = f3; F[5] = u2f(p[0]); F[7] = u2f(p[1]); F[11] = u2f(p[2]); F[6] = u2f(p[3]); F[9] = u2f(p[4]); F[8] = fu; F[10] = fv;
    return 1;
}

/* ---- 8C18DD64: indexed strip sender with backface culling (deathmatch props: ropes, tubes, barbed wire). Same stream as 8C18D154
   (R6 low 14 bits = strip count, bits 14-15 x2 = extra bytes per vertex; per strip a signed count, then index + u + v per vertex,
   indices into the 32-byte table at R5). For every triangle of a strip the 2D cross product of its corners (x/y at +4/+8, sign
   flipped per triangle and by [8C27C9B4] bit 31 and the count's sign) decides whether it faces the camera; visible runs go to the
   store queue at R7 as [control, x, y, z, u, v, colour, offset] (E0000000, last of a run F0000000). Adds the sent/total vertex counts
   to [8C27C9E4] / [8C27C9E0]. FPSCR.SZ toggles as the original (interrupt checks see SZ=1); same stack contents, final registers and
   interrupt-check points as the translation. DD64_OFF=1 turns it off. Added 2026-12-12 (build 99). */
int ovr_8c18dd64(SH4 *c) {
    static int off = -1; if (off < 0) off = getenv("DD64_OFF") != NULL;
    if (off || !native_enabled() || (c->fpscr & FPSCR_SZ)) return 0;
    uint8_t *m = g_ram;
    uint32_t r4 = c->r[4], r5 = c->r[5], r6 = c->r[6], r7 = c->r[7];
    const uint32_t sp0 = c->r[15], sp = sp0 - 52u;
    uint32_t r1 = r6 & 0x3FFFu; r6 = ((r6 >> 14) & 3u) << 1;
    if (r1 == 0 || !IS_RAM(sp) || !IS_RAM(sp0 - 1u)) return 0;
    uint32_t nv = 0, aend;
    {   /* pre-check: every strip has at least 3 vertices (else the original loops 2^32 times) and the stream is in RAM */
        uint32_t a = r4;
        for (uint32_t s = 0; s < r1; s++) {
            if (!IS_RAM(a) || !IS_RAM(a + 13u)) return 0;
            uint32_t n = s16at(m, a); if ((int32_t)n < 0) n = 0u - n;
            if (n < 3u || n > 0x10000u) return 0;
            nv += n; a += 14u + (n - 2u) * (6u + r6);
        }
        if (!IS_RAM(a)) return 0;
        aend = a;
    }
    const int fast = sh4_sq_ta_range(r7, r7 + 32u * nv) && IS_RAM(r5) && (r5 & RAM_MASK) >= 0x100000u && (r5 & RAM_MASK) + 0x100000u <= 0x1000000u;
    const int sram = IS_RAM(r4) && IS_RAM(aend) && !((r4 ^ aend) & 0xF0000000u) && aend >= r4;
    const int quiet = fast && sram;   /* every prefetch address is plain RAM: the prefetches do nothing */
#define S16(x) (sram ? (uint32_t)(int32_t)*(const int16_t *)(m + ((x) & RAM_MASK)) : s16at(m, (x)))
#define RV(a) (fast ? *(const uint32_t *)(m + ((a) & RAM_MASK)) : rd32b(m, (a)))
#define PF(a) do { if (!quiet) sh4_pref(c, (a)); } while (0)
#define POLL() do { if (SH4_POLL_DUE()) { c->fpscr ^= FPSCR_SZ; sh4_irq_poll(c); c->fpscr ^= FPSCR_SZ; } } while (0)
#define EMIT(base, ua, ub, ctl) do { uint32_t b_ = (base), w0_ = RV(b_), w1_ = RV(b_ + 4u), w2_ = RV(b_ + 8u), w3_ = RV(b_ + 12u), w4_ = RV(b_ + 16u), w5_ = RV(b_ + 20u); \
        f0 = u2f(w0_); f1 = u2f(w1_); f2 = u2f(w2_); f3 = u2f(w3_); f6 = u2f(w4_); f7 = u2f(w5_); \
        if (fast) { uint32_t *q_ = sh4_sq[(r7 >> 5) & 1]; q_[0] = (ctl); q_[1] = w1_; q_[2] = w2_; q_[3] = w3_; q_[4] = f2u(ua); q_[5] = f2u(ub); q_[6] = w4_; q_[7] = w5_; sh4_ta_put8(q_); } \
        else { wr32b(m, r7 + 24u, w4_); wr32b(m, r7 + 28u, w5_); wr32b(m, r7 + 16u, f2u(ua)); wr32b(m, r7 + 20u, f2u(ub)); \
               wr32b(m, r7 + 8u, w2_); wr32b(m, r7 + 12u, w3_); wr32b(m, r7, w0_); wr32b(m, r7 + 4u, w1_); wr32b(m, r7, (ctl)); sh4_pref(c, r7); } \
        r7 += 0x20u; } while (0)
    float *F = c->fp[c->frb];
    const float f4 = F[4];
    float f0 = F[0], f1 = F[1], f2 = F[2], f3 = F[3], f6 = F[6], f7 = F[7], f8 = F[8], f9 = F[9], f10 = F[10], f11 = F[11];
    float f12 = F[12], f13 = F[13], f14 = F[14], f15 = F[15];
    const uint32_t L = rd32b(m, 0x8C27C9B4u);
    wr32b(m, sp0 - 4u, c->r[8]); wr32b(m, sp0 - 8u, c->r[9]); wr32b(m, sp0 - 12u, c->r[10]); wr32b(m, sp0 - 16u, c->r[11]);
    wr32b(m, sp0 - 20u, c->r[12]); wr32b(m, sp0 - 24u, c->r[13]); wr32b(m, sp0 - 28u, c->r[14]);
    wr32b(m, sp0 - 32u, f2u(f12)); wr32b(m, sp0 - 36u, f2u(f13)); wr32b(m, sp0 - 40u, f2u(f14)); wr32b(m, sp0 - 44u, f2u(f15));
    wr32b(m, sp0 - 48u, c->pr); wr32b(m, sp, L);
    c->r[15] = sp;
    PF(r4 + 6u);
    uint32_t r0, r2 = 0, r3 = 0, r8, r9, r10, r11, r12, fpul = c->fpul;
    for (;;) {                                               /* 8C18DDA6: one strip */
        r8 = S16(r4); r4 += 2; r9 = S16(r4); r4 += 2; r9 <<= 5;
        f9 = 1.0f; if (L >> 31) f9 = -f9;
        r9 += r5; PF(r9);
        if ((int32_t)r8 < 0) { r8 = 0u - r8; f9 = -f9; }
        r3 += r8; r8 -= 2u; r12 = 0;
        r0 = S16(r4); r4 += 2; fpul = r0; r0 = S16(r4); r4 += 2; f10 = (float)(int32_t)fpul; fpul = r0; f11 = (float)(int32_t)fpul;
        r10 = S16(r4); r4 += 2; r10 <<= 5;
        f10 *= f4; r10 += r5; f11 *= f4; PF(r10);
        r0 = S16(r4); r4 += 2; fpul = r0; r0 = S16(r4); r4 += 2; f12 = (float)(int32_t)fpul; fpul = r0; f13 = (float)(int32_t)fpul;
        f12 *= f4; f13 *= f4;
        for (;;) {                                           /* 8C18DDF4: one more vertex = one triangle */
            r11 = S16(r4); r4 += 2;
            r0 = S16(r4); r4 += 2; fpul = r0; r0 = S16(r4); r4 += 2; f14 = (float)(int32_t)fpul; fpul = r0;
            f0 = u2f(RV(r9 + 4u)); f6 = u2f(RV(r9 + 8u));
            r11 <<= 5; f15 = (float)(int32_t)fpul;
            f1 = u2f(RV(r10 + 4u)); r11 += r5; f7 = u2f(RV(r10 + 8u));
            f14 *= f4; PF(r11); f15 *= f4;
            f0 -= f1; f6 -= f7;
            f2 = u2f(RV(r11 + 4u)); f8 = u2f(RV(r11 + 8u));
            f2 -= f1; f8 -= f7;
            PF(r4 + 20u);
            f8 *= f0; f6 *= f2; f7 = 0.0f; f6 -= f8; f6 *= f9;
            const int fwd = (f7 > f6);
            f9 = -f9;
            if (fwd) {
                if (r12 == 0) { EMIT(r9, f10, f11, 0xE0000000u); r12++; }
                EMIT(r10, f12, f13, 0xE0000000u); r12++;
            } else if (r12 != 0) {
                EMIT(r10, f12, f13, 0xF0000000u); r12++; r2 += r12; r12 = 0;
            }
            r9 = r10; r4 += r6; r10 = r11; r8--;
            f10 = f12; f11 = f13; f12 = f14; f13 = f15;
            if (r8 == 0) break;
            POLL();
        }
        if (r12 != 0) { EMIT(r11, f14, f15, 0xF0000000u); r2 += r12; r2 += 1u; }
        r1--;
        if (r1 == 0) break;
        POLL();
    }
#undef S16
#undef RV
#undef PF
#undef POLL
#undef EMIT
    uint32_t a6 = rd32b(m, 0x8C27C9E4u), a7 = rd32b(m, 0x8C27C9E0u);
    a6 += r2; a7 += r3;
    wr32b(m, 0x8C27C9E4u, a6); wr32b(m, 0x8C27C9E0u, a7);
    c->r[0] = r7; c->r[1] = 0; c->r[2] = r2; c->r[3] = r3; c->r[4] = 0x8C27C9E4u; c->r[5] = 0x8C27C9E0u; c->r[6] = a6; c->r[7] = a7;
    c->r[15] = sp0; c->t = 1; c->fpul = fpul;
    F = c->fp[c->frb];
    F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
    {   /* FR12-FR15 come back from the stack (the original pops them) */
        uint32_t u; u = rd32b(m, sp0 - 32u); memcpy(&F[12], &u, 4); u = rd32b(m, sp0 - 36u); memcpy(&F[13], &u, 4);
        u = rd32b(m, sp0 - 40u); memcpy(&F[14], &u, 4); u = rd32b(m, sp0 - 44u); memcpy(&F[15], &u, 4); }
    return 1;
}

/* ---- 8C160C38: palette upload. R4 = first entry, R5 = count, R6 = 16-bit colours. When the palette format word [8C27D5FC] is 16,
   each colour goes to palette RAM (A05F9000 + 4 * entry) as a 32-bit write; otherwise the original hands over to 8C15EF3C, which
   stays translated (this returns 0). Same stack writes, final registers and interrupt checks as the translation; the writes go
   through sh4_pal_wr32 (palette RAM directly, with hw_write's bookkeeping). PAL_OFF=1 turns it off. Added 2026-12-12 (build 100). */
int ovr_8c160c38(SH4 *c) {
    static int off = -1; if (off < 0) off = getenv("PAL_OFF") != NULL;
    if (off || !native_enabled()) return 0;
    uint8_t *m = g_ram;
    const uint32_t sp0 = c->r[15], sp = sp0 - 16u;
    if (!IS_RAM(sp) || !IS_RAM(sp0 - 1u)) return 0;
    const uint32_t r0 = rd32b(m, 0x8C27D5FCu);
    if (r0 != 0x10u) return 0;
    const uint32_t r4i = c->r[4], r5i = c->r[5], r6i = c->r[6];
    wr32b(m, sp0 - 4u, c->r[14]); wr32b(m, sp0 - 8u, c->r[13]); wr32b(m, sp, r5i); wr32b(m, sp + 4u, r6i);
    c->r[15] = sp;
    uint32_t r4 = r4i, r6 = r5i + r4i, r7 = r6i, r5 = (r4i << 2) + 0x005F9000u, r2 = 0x005F9000u, r3 = 0x8C27D5FCu;
    if ((int32_t)r4 < (int32_t)r6) {
        const int sram = IS_RAM(r7) && IS_RAM(r7 + 2u * (r6 - r4) - 1u) && !((r7 ^ (r7 + 2u * (r6 - r4) - 1u)) & 0xF0000000u);
        for (;;) {
            r2 = (sram ? (uint32_t)*(const uint16_t *)(m + (r7 & RAM_MASK)) : (uint32_t)rd16b(m, r7)) & 0xFFFFu; r7 += 2u;
            r3 = r5 | 0xA0000000u; r4++;
            sh4_pal_wr32(r3, r2);
            r5 += 4u;
            if ((int32_t)r4 >= (int32_t)r6) break;
            if (SH4_POLL_DUE()) sh4_irq_poll(c);
        }
    }
    c->r[0] = r0; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->t = 1; c->r[15] = sp0;
    return 1;
}

/* ---- 8C161CF0: transform R7 points (3 floats each, w = 1) from R5 to R6. R4 = 0: by the matrix in XMTRX (ftrv), the result's x/y/z
   stored; R4 != 0: by the 4x4 matrix at R4 (column-major, three dot products per point). Reads run one point ahead of the writes, as
   in the original. Same memory traffic order, final registers and interrupt checks as the translation (SZ = 0 only). PXF_OFF=1 turns
   it off. Added 2026-12-12 (build 101). */
int ovr_8c161cf0(SH4 *c) {
    static int off = -1; if (off < 0) off = getenv("PXF_OFF") != NULL;
    if (off || !native_enabled() || (c->fpscr & FPSCR_SZ)) return 0;
    uint8_t *m = g_ram;
    uint32_t r4 = c->r[4], r5 = c->r[5], r6 = c->r[6], r7 = c->r[7];
    if (!((int32_t)r7 > 0)) { c->t = 0; return 1; }
    if (r7 > 0x100000u) return 0;
    const int fast = IS_RAM(r5) && IS_RAM(r5 + 12u * (r7 + 1u)) && !((r5 ^ (r5 + 12u * (r7 + 1u))) & 0xF0000000u)
                  && IS_RAM(r6) && IS_RAM(r6 + 12u * r7 + 24u) && !((r6 ^ (r6 + 12u * r7 + 24u)) & 0xF0000000u)
                  && (r4 == 0 || (IS_RAM(r4) && IS_RAM(r4 + 63u)));
#define RF(a) (fast ? *(const float *)(m + ((a) & RAM_MASK)) : u2f(rd32b(m, (a))))
#define WF(a, v) do { if (fast) *(float *)(m + ((a) & RAM_MASK)) = (v); else wr32b(m, (a), f2u(v)); } while (0)
#define POLL() do { if (SH4_POLL_DUE()) sh4_irq_poll(c); } while (0)
    float *F = c->fp[c->frb];
    float f0 = F[0], f1 = F[1], f2 = F[2], f3 = F[3], f4 = F[4], f5 = F[5], f6 = F[6], f7 = F[7], f8 = F[8], f9 = F[9], f10 = F[10], f11 = F[11];
    uint32_t r0 = c->r[0];
    if (r4 == 0) {
        const float *X = c->fp[c->frb ^ 1];
        const float X0 = X[0], X1 = X[1], X2 = X[2], X3 = X[3], X4 = X[4], X5 = X[5], X6 = X[6], X7 = X[7];
        const float X8 = X[8], X9 = X[9], X10 = X[10], X11 = X[11], X12 = X[12], X13 = X[13], X14 = X[14], X15 = X[15];
        r6 += 12u;
        f0 = RF(r5); f1 = RF(r5 + 4u); f2 = RF(r5 + 8u); r5 += 12u; f3 = 1.0f;
        for (;;) {
            {float a_=f0, b_=f1, c_=f2, d_=f3; f0=X0*a_+X4*b_+X8*c_+X12*d_; f1=X1*a_+X5*b_+X9*c_+X13*d_; f2=X2*a_+X6*b_+X10*c_+X14*d_; f3=X3*a_+X7*b_+X11*c_+X15*d_;}
            f4 = RF(r5); f5 = RF(r5 + 4u); f6 = RF(r5 + 8u); r5 += 12u; f7 = 1.0f;
            r6 -= 4u; WF(r6, f2); r6 -= 4u; WF(r6, f1); r6 -= 4u; WF(r6, f0);
            r7--;
            if (r7 == 0) break;
            r6 += 24u;
            {float a_=f4, b_=f5, c_=f6, d_=f7; f4=X0*a_+X4*b_+X8*c_+X12*d_; f5=X1*a_+X5*b_+X9*c_+X13*d_; f6=X2*a_+X6*b_+X10*c_+X14*d_; f7=X3*a_+X7*b_+X11*c_+X15*d_;}
            f0 = RF(r5); f1 = RF(r5 + 4u); f2 = RF(r5 + 8u); r5 += 12u; f3 = 1.0f;
            r6 -= 4u; WF(r6, f6); r6 -= 4u; WF(r6, f5); r6 -= 4u; WF(r6, f4);
            r7--;
            r6 += 24u;
            if (r7 == 0) break;
            POLL();
        }
    } else {
        f4 = RF(r4); f0 = RF(r5); r5 += 4u; f5 = RF(r4 + 16u); f1 = RF(r5); r5 += 4u; f2 = RF(r5); r5 += 4u; f6 = RF(r4 + 32u); f3 = 1.0f; f7 = RF(r4 + 48u);
        for (;;) {
            f7 = f0*f4+f1*f5+f2*f6+f3*f7;
            f8 = RF(r4 + 4u); f9 = RF(r4 + 20u); f10 = RF(r4 + 36u); f11 = RF(r4 + 52u);
            WF(r6, f7);
            f11 = f0*f8+f1*f9+f2*f10+f3*f11;
            r6 += 4u;
            f4 = RF(r4 + 8u); f5 = RF(r4 + 24u); f6 = RF(r4 + 40u); f7 = RF(r4 + 56u);
            WF(r6, f11);
            r7--;
            f7 = f0*f4+f1*f5+f2*f6+f3*f7;
            r6 += 4u; WF(r6, f7);
            if (r7 == 0) break;
            f4 = RF(r4); f0 = RF(r5); r5 += 4u; f5 = RF(r4 + 16u); f1 = RF(r5); r5 += 4u; f2 = RF(r5); r5 += 4u; f6 = RF(r4 + 32u);
            r6 += 4u; f3 = 1.0f; f7 = RF(r4 + 48u);
            POLL();
        }
        r0 = 0x38u;
    }
#undef RF
#undef WF
#undef POLL
    c->r[0] = r0; c->r[5] = r5; c->r[6] = r6; c->r[7] = 0; c->t = 1;
    F = c->fp[c->frb];
    F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
    return 1;
}

void f_8c163978(SH4 *c); void f_8c010aca(SH4 *c);
#include "native_gen_spark.inc"   /* 8C032792 cage spark builder: generated, see recompiler/regen.py */


/* ---- 8C012CFA: the game's error screen (draws the message at R4, waits for A/B, returns). Not replaced: this only logs which
   message appeared and who asked for it (pr), then returns 0 so the translation runs as before. MIDI/SE errors come from the
   sound-bank helpers at 8C041E0C..8C041FCA. */
int ovr_8c012cfa(SH4 *c) {
    char msg[64]; uint32_t a = c->r[4]; int i;
    for (i = 0; i < 63; i++) { uint8_t ch = g_ram[(a + i) & 0xFFFFFF]; if (!ch) break; msg[i] = (ch >= 32 && ch < 127) ? (char)ch : '?'; }
    msg[i] = 0;
    printf("ERROR SCREEN: \"%s\" (msg at %08X, called from %08X, r5=%08X)\n", msg, a, c->pr, c->r[5]);
    fflush(stdout);
    return 0;
}

/* ---- 8C013822: LZSS decompressor. R4 = source, R5 = destination, R6 = source length. 1 KB ring buffer on the stack (zeroed,
   start 0x3BE); flag byte per 8 items, bit set = back-reference (2 bytes: offset low 8 bits, then 2 high offset bits + length-3 in
   6 bits), bit clear = literal byte. Returns R0 = bytes written. Same stack writes, final registers and interrupt-check points
   as the translation. */
int ovr_8c013822(SH4 *c) {
    if (!native_enabled()) return 0;
    uint8_t *m = g_ram;
    const uint32_t sp0 = c->r[15], spl = sp0 - 24u - 0x448u;
    if (!IS_RAM(spl) || !IS_RAM(sp0 - 1u)) return 0;
    wr32b(m, sp0 - 4u, c->r[14]); wr32b(m, sp0 - 8u, c->r[13]); wr32b(m, sp0 - 12u, c->r[12]);
    wr32b(m, sp0 - 16u, c->r[11]); wr32b(m, sp0 - 20u, c->r[9]); wr32b(m, sp0 - 24u, c->r[8]);
    const uint32_t d0 = c->r[5];
    wr32b(m, spl, d0);
    uint8_t ring[0x400]; memset(ring, 0, sizeof ring);
    c->r[15] = spl;                                   /* interrupt handlers run below the ring buffer, as in the original */
    for (int i = 0; i < 255; i++) if (SH4_POLL_DUE()) { memcpy(m + ((spl + 4u) & RAM_MASK), ring, 0x400); sh4_irq_poll(c); }
    uint32_t src = c->r[4], dst = d0, r12 = 0x3BEu, r9 = 0; int32_t r6 = (int32_t)(c->r[6] + 2u);
#define LZ_POLL() do { if (SH4_POLL_DUE()) { memcpy(m + ((spl + 4u) & RAM_MASK), ring, 0x400); sh4_irq_poll(c); } } while (0)
    for (;;) {
        r9 >>= 1;
        if (!(r9 & 0x100u)) { r9 = (uint32_t)rd8b(m, src) | 0xFF00u; src++; r6--; }
        if (!(r9 & 1u)) {                             /* literal */
            r6--; uint8_t b = rd8b(m, src); src++;
            if (r6 <= 0) break;
            uint32_t o = r12; r12 = (r12 + 1u) & 0x3FFu;
            wr8b(m, dst, b); ring[o] = b; dst++;
            LZ_POLL();
        } else {                                      /* back-reference */
            uint32_t b1 = rd8b(m, src + 1u), b0 = rd8b(m, src);
            r6 -= 2; src += 2u;
            if (r6 <= 0) break;
            uint32_t n = (b1 & 0x3Fu) + 3u, r11 = b0 + ((b1 & 0xC0u) << 2);
            for (;;) {
                r11 &= 0x3FFu; uint8_t b = ring[r11];
                uint32_t o = r12; r12 = (r12 + 1u) & 0x3FFu; n--;
                wr8b(m, dst, b); ring[o] = b; r11++; dst++;
                if (n == 0) break;
                LZ_POLL();
            }
            LZ_POLL();
        }
    }
#undef LZ_POLL
    memcpy(m + ((spl + 4u) & RAM_MASK), ring, 0x400);
    c->r[0] = dst - d0; c->r[1] = 0x448u; c->r[2] = 1u; c->r[3] = d0; c->r[4] = src; c->r[5] = dst; c->r[6] = (uint32_t)r6; c->r[7] = 0x3FFu;
    c->r[15] = sp0; c->t = 0;
    return 1;
}

/* ---- 8C190578: vertex loop for the wrestler / prop strips. Parameter block at R4: scale x,y,z (x the factor at +12), count (+20),
   source (+24, 28 bytes per vertex: position, normal, color), R7 (+28, advanced by 32 per vertex), destination (+32), then
   x scale, y scale, x offset, y offset. Per vertex: position and normal through XMTRX (ftrv), 1/w, screen x/y, and a 32-byte record
   {z, x, y, 1/w, color, -, normal x, normal y}. Returns R0 = number of vertices with w <= 1. Single-size float moves only. */
unsigned long g_vtx_calls, g_vtx_verts, g_vtx_hist[4], g_strip_calls, g_strip_strips, g_strip_verts;   /* build 105: statistics (Vita profile) */
static int vsq_off(void) { static int off = -1; if (off < 0) { off = getenv("VSQ_OFF") != NULL;
#ifdef __vita__
    { FILE *f = fopen("ux0:data/wpd/vsq_off.txt", "r"); if (f) { off = 1; fclose(f); } }
#endif
    } return off; }
static inline uint32_t f2u_(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
int ovr_8c190578(SH4 *c) {
    if (!native_enabled() || (c->fpscr & FPSCR_SZ)) return 0;
    uint8_t *m = g_ram;
    const uint32_t sp0 = c->r[15], P = c->r[4];
    if (!IS_RAM(sp0 - 16u) || !IS_RAM(sp0 - 1u) || !IS_RAM(P) || !IS_RAM(P + 51u)) return 0;
    float *F = c->fp[c->frb], *X = c->fp[c->frb ^ 1];
    uint32_t r1 = rd32b(m, P + 20u);
    if (r1 == 0) return 0;                                   /* (the original would loop 2^32 times) */
    g_vtx_calls++; g_vtx_verts += r1; g_vtx_hist[r1 < 16u ? 0 : r1 < 64u ? 1 : r1 < 256u ? 2 : 3]++;
    wrfb(m, sp0 - 4u, F[15]); wrfb(m, sp0 - 8u, F[14]); wrfb(m, sp0 - 12u, F[13]); wrfb(m, sp0 - 16u, F[12]);
    c->r[15] = sp0 - 16u;
    float f0 = rdfb(m, P + 12u);
    const float f12 = rdfb(m, P) * f0, f13 = rdfb(m, P + 4u) * f0, f14 = rdfb(m, P + 8u) * f0; (void)f12; (void)f13; (void)f14;
    uint32_t r3 = rd32b(m, P + 24u), r7 = rd32b(m, P + 28u), r2 = rd32b(m, P + 32u), r5 = r3 + 0x1Cu, r4 = 0, r6 = 0;
    sh4_pref(c, r3);
    f0 = rdfb(m, P + 36u); const float f1 = rdfb(m, P + 40u), f2 = rdfb(m, P + 44u), f3 = rdfb(m, P + 48u);
    sh4_pref(c, r5);
    const float x0 = X[0], x1 = X[1], x2 = X[2], x3 = X[3], x4 = X[4], x5 = X[5], x6 = X[6], x7 = X[7],
                x8 = X[8], x9 = X[9], x10 = X[10], x11 = X[11], x12 = X[12], x13 = X[13], x14 = X[14], x15 = X[15];
    float f4, f5, f6, f7, f8, f9, f10, f11;
    /* build 84: source (28 bytes per vertex) and destination (32 bytes per vertex) both plain RAM and apart -> direct reads and
       writes without the address check (a prefetch of RAM does nothing). VTX_FAST_OFF=1 turns it off. */
    int fv;
    { static int off = -1; if (off < 0) off = getenv("VTX_FAST_OFF") != NULL;
      uint32_t so = r3 & RAM_MASK, dof = r2 & RAM_MASK, sl = 28u * r1, dl = 32u * r1;
      fv = !off && r1 < 0x100000u && IS_RAM(r3) && IS_RAM(r2) && so + sl <= 0x1000000u && dof + dl <= 0x1000000u && (so + sl <= dof || dof + dl <= so); }
#define VRF(a) (fv_ ? ({ float f_; memcpy(&f_, m + ((a) & RAM_MASK), 4); f_; }) : rdfb(m, (a)))
#define VR32(a) (fv_ ? ({ uint32_t u_; memcpy(&u_, m + ((a) & RAM_MASK), 4); u_; }) : rd32b(m, (a)))
#define VWF(a, v) do { if (fv_) { float f_ = (v); memcpy(m + ((a) & RAM_MASK), &f_, 4); } else wrfb(m, (a), (v)); } while (0)
#define VW32(a, v) do { if (fv_) { uint32_t u_ = (v); memcpy(m + ((a) & RAM_MASK), &u_, 4); } else wr32b(m, (a), (v)); } while (0)
#define VPREF(a) do { if (!fv_) sh4_pref(c, (a)); } while (0)
    /* build 234: destination in the store queues (the records go through them to main RAM or the polygon port) and source in plain
       RAM: the 7 words go into the queue as the translation stores them, then the block is sent as sq_flush would send it -
       to RAM in one copy or to the polygon port - without the per-word address checks. VSQ_OFF=1 / vsq_off.txt turns it off. */
    int sqm = 0; uint32_t qb[2] = {0, 0};
    if (!fv && !vsq_off()) {
        uint32_t so = r3 & RAM_MASK, sl = 28u * r1;
        if (r1 < 0x100000u && !(r2 & 31u) && IS_RAM(r3) && so + sl <= 0x1000000u) {
            uint32_t e = r2 + 32u * (r1 - 1u);
            if (sh4_sq_ta_range(r2, e)) sqm = 2; else if (sh4_sq_ram_bases(r2, e, qb)) sqm = 1;
        }
    }
    if (sqm) {
    int gen_ = 0;
    for (;;) {
        float a_, b_, c_; memcpy(&a_, m + (r3 & RAM_MASK), 4); memcpy(&b_, m + ((r3 + 4u) & RAM_MASK), 4); memcpy(&c_, m + ((r3 + 8u) & RAM_MASK), 4);
        { const float d_ = 1.0f; r3 += 12u;
          f4 = x0*a_+x4*b_+x8*c_+x12*d_; f5 = x1*a_+x5*b_+x9*c_+x13*d_; f6 = x2*a_+x6*b_+x10*c_+x14*d_; f7 = x3*a_+x7*b_+x11*c_+x15*d_; }
        memcpy(&a_, m + (r3 & RAM_MASK), 4); memcpy(&b_, m + ((r3 + 4u) & RAM_MASK), 4); memcpy(&c_, m + ((r3 + 8u) & RAM_MASK), 4);
        { const float d_ = 0.0f; r3 += 12u;
          f8 = x0*a_+x4*b_+x8*c_+x12*d_; f9 = x1*a_+x5*b_+x9*c_+x13*d_; f10 = x2*a_+x6*b_+x10*c_+x14*d_; f11 = x3*a_+x7*b_+x11*c_+x15*d_; }
        memcpy(&r4, m + (r3 & RAM_MASK), 4); r3 += 4u;
        f7 = 1.0f; r5 += 0x1Cu; f7 /= f6;
        uint32_t *q_ = sh4_sq[(r2 >> 5) & 1];
        q_[0] = f2u_(f6);
        f5 *= f1; q_[7] = f2u_(f9);
        f4 *= f0; q_[6] = f2u_(f8);
        f5 *= f7; f10 = 1.0f; f4 *= f7;
        if (!(f6 > f10)) r6++;
        q_[4] = r4;
        f5 += f3; q_[3] = f2u_(f7);
        f4 += f2; q_[2] = f2u_(f5);
        r1--;
        q_[1] = f2u_(f4);
        r7 += 0x20u;
        if (gen_) sh4_sq_flush(r2 + 4u);
        else if (sqm == 2) sh4_ta_put8(q_);
        else { memcpy(m + ((qb[(r2 >> 5) & 1] | (r2 & 0x03FFFFE0u)) & RAM_MASK), q_, 32); g_sq_flushes++; }
        r2 += 0x20u;
        if (r1 == 0) break;
        if (SH4_POLL_DUE()) { F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
                              c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->t = 0; sh4_irq_poll(c);
                              F = c->fp[c->frb];
                              {   /* an interrupt handler may have changed the queue targets: check again, else send block by block */
                                  uint32_t e = r2 + 32u * (r1 - 1u);
                                  if (sqm == 2 ? !sh4_sq_ta_range(r2, e) : !sh4_sq_ram_bases(r2, e, qb)) gen_ = 1; } }
    }
    } else
    if (fv) { const int fv_ = 1;
    for (;;) {
        { float a_ = VRF(r3), b_ = VRF(r3 + 4u), c_ = VRF(r3 + 8u), d_ = 1.0f; r3 += 12u;
          f4 = x0*a_+x4*b_+x8*c_+x12*d_; f5 = x1*a_+x5*b_+x9*c_+x13*d_; f6 = x2*a_+x6*b_+x10*c_+x14*d_; f7 = x3*a_+x7*b_+x11*c_+x15*d_; }
        { float a_ = VRF(r3), b_ = VRF(r3 + 4u), c_ = VRF(r3 + 8u), d_ = 0.0f; r3 += 12u;
          f8 = x0*a_+x4*b_+x8*c_+x12*d_; f9 = x1*a_+x5*b_+x9*c_+x13*d_; f10 = x2*a_+x6*b_+x10*c_+x14*d_; f11 = x3*a_+x7*b_+x11*c_+x15*d_; }
        r4 = VR32(r3); r3 += 4u;
        f7 = 1.0f; r5 += 0x1Cu; f7 /= f6; VPREF(r5);
        VWF(r2, f6);
        f5 *= f1; VWF(r2 + 28u, f9);
        f4 *= f0; VWF(r2 + 24u, f8);
        f5 *= f7; f10 = 1.0f; f4 *= f7;
        if (!(f6 > f10)) r6++;
        VW32(r2 + 16u, r4);
        f5 += f3; VWF(r2 + 12u, f7);
        f4 += f2; VWF(r2 + 8u, f5);
        r1--;
        VWF(r2 + 4u, f4);
        r7 += 0x20u; VPREF(r2 + 4u); r2 += 0x20u;
        if (r1 == 0) break;
        if (SH4_POLL_DUE()) { F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
                              c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->t = 0; sh4_irq_poll(c);
                              F = c->fp[c->frb]; }
    }
    } else { const int fv_ = 0;
    for (;;) {
        { float a_ = VRF(r3), b_ = VRF(r3 + 4u), c_ = VRF(r3 + 8u), d_ = 1.0f; r3 += 12u;
          f4 = x0*a_+x4*b_+x8*c_+x12*d_; f5 = x1*a_+x5*b_+x9*c_+x13*d_; f6 = x2*a_+x6*b_+x10*c_+x14*d_; f7 = x3*a_+x7*b_+x11*c_+x15*d_; }
        { float a_ = VRF(r3), b_ = VRF(r3 + 4u), c_ = VRF(r3 + 8u), d_ = 0.0f; r3 += 12u;
          f8 = x0*a_+x4*b_+x8*c_+x12*d_; f9 = x1*a_+x5*b_+x9*c_+x13*d_; f10 = x2*a_+x6*b_+x10*c_+x14*d_; f11 = x3*a_+x7*b_+x11*c_+x15*d_; }
        r4 = VR32(r3); r3 += 4u;
        f7 = 1.0f; r5 += 0x1Cu; f7 /= f6; VPREF(r5);
        VWF(r2, f6);
        f5 *= f1; VWF(r2 + 28u, f9);
        f4 *= f0; VWF(r2 + 24u, f8);
        f5 *= f7; f10 = 1.0f; f4 *= f7;
        if (!(f6 > f10)) r6++;
        VW32(r2 + 16u, r4);
        f5 += f3; VWF(r2 + 12u, f7);
        f4 += f2; VWF(r2 + 8u, f5);
        r1--;
        VWF(r2 + 4u, f4);
        r7 += 0x20u; VPREF(r2 + 4u); r2 += 0x20u;
        if (r1 == 0) break;
        if (SH4_POLL_DUE()) { F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
                              c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->t = 0; sh4_irq_poll(c);
                              F = c->fp[c->frb]; }
    }
    }
    F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
    /* F12..F15 come back from the stack unchanged */
    c->r[0] = r6; c->r[1] = 0; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->t = 1;
#undef VRF
#undef VR32
#undef VWF
#undef VW32
#undef VPREF
    c->r[15] = sp0;
    return 1;
}

/* ---- 8C163978 (build 91): graphics-library vertex sender. Calls its set-up routines (8C171278 or the routine in R3, 8C171F44,
   8C17214A, then 8C17153C or 8C171490), then sends R5 (entry) vertices of 24 bytes from R4 (entry) as store-queue blocks
   [control E0000000 (F0000000 for the last), 6 words] to R0+..., then calls 8C171EFC and jumps to 8C1712D6. Same calls with the same
   registers, same stack traffic, interrupt checks at the loop back-edge with the same registers as the translation stores there.
   Only the vertex loop is faster: the source is read directly and the blocks go straight to the polygon port. */
void f_8c171278(SH4 *c); void f_8c171f44(SH4 *c); void f_8c17214a(SH4 *c); void f_8c17153c(SH4 *c); void f_8c171490(SH4 *c);
void f_8c171efc(SH4 *c); void f_8c1712d6(SH4 *c);
unsigned long g_s24_calls, g_s24_verts, g_s24_us_all, g_s24_us_loop, g_s24_spark, g_s24_spark_frame;   /* statistics (Vita profile) */
uint64_t now_us(void) __attribute__((weak));
int ovr_8c163978(SH4 *c) {
    if (!native_enabled() || c->r[5] == 0) return 0;              /* count 0: the original loops 2^32 times */
    g_s24_calls++; g_s24_verts += c->r[5];
    if (c->pr == 0x8C0329CAu) { extern unsigned long g_s24_spark, g_s24_spark_frame; g_s24_spark++; g_s24_spark_frame++; }   /* build 112: quads from the cage spark builder 8C032792 */
    { static int off = -1; if (off < 0) off = getenv("SEND24_OFF") != NULL; if (off) return 0; }
#ifdef SH4_TRACE
    { static unsigned long n; if (!(n++ & (n < 4 ? 0 : 0xFFFFF))) printf("  native 8C163978: call %lu (count %u)\n", n, c->r[5]); }
#endif
    uint8_t *m = g_ram; uint32_t *r = c->r;
    r[15] -= 4; wr32b(m, r[15], r[9]); r[15] -= 4; wr32b(m, r[15], r[8]); r[15] -= 4; wr32b(m, r[15], c->pr);
    r[15] -= 4; wr32b(m, r[15], r[4]); r[15] -= 4; wr32b(m, r[15], r[5]); r[15] -= 4; wr32b(m, r[15], r[6]);
    SAMPLE_MARK(0xF5000001u);   /* build 119 profile: pushes */
    r[3] = 0x8C171278u; c->t = (r[7] == 0);
    static int merge_off = -1; if (merge_off < 0) merge_off = getenv("SEND24_MERGE_OFF") != NULL;
    uint32_t R0m = 0;                                             /* R0 as the set-up routines leave it (store-queue address + 0x20) */
    if (!c->t && !merge_off) {
        /* build 97: the four set-up routines done here with values in locals. Only their memory traffic (same order), their entry
           steps (interrupt check + profiler mark, with R15 current) and what the vertex loop needs survive: every register they
           leave is overwritten later (8C1712D6 sets R0-R7 and T), and an interrupt saves and restores whatever the registers hold. */
        const uint32_t S = 0x8C28FAB0u; uint32_t sp = r[15];
#define ENTER_(a) do { r[15] = sp; sh4_enter(c, (a)); } while (0)
        /* 8C171278: state block <- current settings */
        ENTER_(0x8C171278u);
        for (uint32_t k = 0; k < 4; k++) { uint32_t P = rd32b(m, 0x8C27D080u); uint32_t v = rd32b(m, P + 0x90u + 4u * k); wr32b(m, S + 4u * k, v); }
        { uint32_t Q = rd32b(m, 0x8C27D0A0u); wr32b(m, S + 16u, rd32b(m, Q));
          Q = rd32b(m, 0x8C27D0A0u); wr32b(m, S + 28u, rd32b(m, Q + 4u));
          Q = rd32b(m, 0x8C27D0A0u); wr32b(m, S + 32u, rd32b(m, Q + 12u));
          uint32_t F = rd32b(m, 0x8C27C9B4u); Q = rd32b(m, 0x8C27D0A0u);
          if (!(F & 0x4000u)) { wr32b(m, S + 20u, rd32b(m, Q + 8u)); uint32_t Q2 = rd32b(m, 0x8C27D0A0u); wr32b(m, S + 24u, rd32b(m, Q2 + 16u)); }
          else { wr32b(m, S + 20u, rd32b(m, Q + 16u)); uint32_t Q2 = rd32b(m, 0x8C27D0A0u); wr32b(m, S + 24u, rd32b(m, Q2 + 8u)); } }
        SAMPLE_MARK(0xF5000002u);
        /* 8C171F44 with R4 = 0x0210000A */
        ENTER_(0x8C171F44u);
        { const uint32_t A = 0x0210000Au;
          wr32s(m, sp - 4u, r[14]); wr32s(m, sp - 8u, r[13]);
          uint32_t v5 = rd32b(m, S), v6 = rd32b(m, S + 8u);
          v5 = (v5 & 0xFDFFFF00u) | (A & 0x020000FFu); v6 = (v6 & 0xFFE7FFFFu) | (A & 0x00180000u);
          uint32_t f = rd32b(m, 0x8C27C9B4u), v7 = rd32b(m, S + 4u);
          int set80 = (f & 0x400u) ? 1 : (!(f & 0x1000u) ? 0 : ((A & 0x02100000u) ? 0 : 1));
          if (set80) v5 |= 0x80u; else v5 &= 0xFFFFFF7Fu;
          wr32b(m, S, v5); wr32b(m, S + 4u, v7); wr32b(m, S + 8u, v6);
          uint32_t d = rd32b(m, 0x8C27D09Cu); wr32b(m, d, A);
          (void)rd32s(m, sp - 8u); (void)rd32s(m, sp - 4u); }
        SAMPLE_MARK(0xF5000003u);
        /* 8C17214A with R4 = the pushed entry R6 */
        { uint32_t X = rd32b(m, sp); sp += 4u;
          ENTER_(0x8C17214Au);
          uint32_t o = 68u * X, b = rd32b(m, 0x8C1A0F78u), e = b + o;
          wr32b(m, 0x8C1A0F80u, rd32b(m, e)); wr32b(m, 0x8C1A0F84u, rd32b(m, e + 4u));
          uint32_t lo = rd32b(m, e + 8u), s8 = rd32b(m, S + 8u); wr32b(m, S + 8u, (s8 & 0xFFFFFFC0u) | (lo & 0x3Fu));
          b = rd32b(m, 0x8C1A0F78u); wr32b(m, S + 12u, rd32b(m, b + o + 12u));
          b = rd32b(m, 0x8C1A0F78u); wr32b(m, 0x8C1A0F8Cu, rd32b(m, b + o + 24u) >> 16); }
        SAMPLE_MARK(0xF5000004u);
        /* 8C17153C: polygon header from the state block into the store queue, queue areas set, sent */
        ENTER_(0x8C17153Cu);
        { uint32_t v = rd32b(m, S + 20u);
          wr32b(m, 0x8C28FAD4u, v & 0xFC000000u);
          uint32_t q = (v & 0x03FFFFFFu) | 0xE0000000u, a = ((v >> 16) >> 8) & 0x1Cu;
          wr32b(m, 0xFF00003Cu, a); wr32b(m, 0xFF000038u, a);
          wr32b(m, q + 12u, rd32b(m, S + 12u)); wr32b(m, q + 8u, rd32b(m, S + 8u)); wr32b(m, q + 4u, rd32b(m, S + 4u)); wr32b(m, q, rd32b(m, S));
          sh4_pref(c, q);
          wr32b(m, 0x8C28FAD8u, S + 0x14u);
          R0m = q + 0x20u; }
        SAMPLE_MARK(0xF5000005u);
        r[15] = sp;
#undef ENTER_
    } else if (!c->t) {
        c->pr = 0x8C16398Eu; f_8c171278(c); SAMPLE_MARK(0x8c163978u);
        r[3] = 0x8C171F44u; r[4] = 0x0210000Au; c->pr = 0x8C163996u; f_8c171f44(c); SAMPLE_MARK(0x8c163978u);
        r[3] = 0x8C17214Au; c->pr = 0x8C16399Cu; r[4] = rd32b(m, r[15]); r[15] += 4; f_8c17214a(c); SAMPLE_MARK(0x8c163978u);
        r[3] = 0x8C17153Cu; c->pr = 0x8C1639A2u; f_8c17153c(c); SAMPLE_MARK(0x8c163978u);
        R0m = r[0];
    } else {
        uint32_t t_ = r[3]; c->pr = 0x8C1639C0u; sh4_dispatch_at(c, 0x8C1639BCu, t_); SAMPLE_MARK(0x8c163978u);
        r[3] = 0x8C171F44u; r[4] = 0x0008000Au; c->pr = 0x8C1639C8u; f_8c171f44(c); SAMPLE_MARK(0x8c163978u);
        r[3] = 0x8C17214Au; c->pr = 0x8C1639CEu; r[4] = rd32b(m, r[15]); r[15] += 4; f_8c17214a(c); SAMPLE_MARK(0x8c163978u);
        r[3] = 0x8C171490u; c->pr = 0x8C1639D4u; f_8c171490(c); SAMPLE_MARK(0x8c163978u);
        R0m = r[0];
    }
    uint32_t R1 = rd32b(m, r[15]); r[15] += 4;
    uint32_t R2 = rd32b(m, r[15]); r[15] += 4;
    uint32_t R0 = R0m + 0x1Cu, R3 = 0xE0000000u, R4 = 0, R5 = 0, R6 = 0, R7 = 0, R8 = 0, R9 = 0;
    const uint32_t x0 = R0 - 0x1Cu;
    const int fastq = sh4_sq_ta_range(x0, x0 + 32u * (R1 - 1u));
    uint32_t qbq[2] = {0, 0}; int framq = 0;   /* build 139: blocks to main RAM written there directly (as sq_flush does); SQRAM_OFF=1 turns it off */
    { static int so = -1; if (so < 0) so = getenv("SQRAM_OFF") != NULL; framq = !fastq && !so && !(x0 & 31u) && sh4_sq_ram_bases(x0, x0 + 32u * (R1 - 1u), qbq); }
    const int sdir = IS_RAM(R2) && IS_RAM(R2 + 24u * R1) && !((R2 ^ (R2 + 24u * R1)) & 0xF0000000u) && R2 + 24u * R1 >= R2;
    int polled = 0;
#define RD(a) (sdir ? ({ uint32_t u_; memcpy(&u_, m + ((a) & RAM_MASK), 4); u_; }) : rd32b(m, (a)))
#define PUT(ctl) do { uint32_t x_ = R0 - 0x1Cu; \
        if (fastq) { uint32_t *q_ = sh4_sq[(x_ >> 5) & 1]; q_[0] = (ctl); q_[1] = R4; q_[2] = R5; q_[3] = R6; q_[4] = R7; q_[5] = R8; q_[6] = R9; sh4_ta_put8(q_); } \
        else if (framq) { uint32_t *q_ = sh4_sq[(x_ >> 5) & 1]; q_[0] = (ctl); q_[1] = R4; q_[2] = R5; q_[3] = R6; q_[4] = R7; q_[5] = R8; q_[6] = R9; \
               memcpy(m + ((qbq[(x_ >> 5) & 1] | (x_ & 0x03FFFFE0u)) & RAM_MASK), q_, 32); g_sq_flushes++; } \
        else { wr32b(m, x_ + 24u, R9); wr32b(m, x_ + 20u, R8); wr32b(m, x_ + 16u, R7); wr32b(m, x_ + 12u, R6); wr32b(m, x_ + 8u, R5); wr32b(m, x_ + 4u, R4); \
               wr32b(m, x_, (ctl)); sh4_pref(c, x_); } \
        R0 = x_; } while (0)
    for (;;) {
        R4 = RD(R2); R5 = RD(R2 + 4u); R6 = RD(R2 + 8u); R7 = RD(R2 + 12u); R8 = RD(R2 + 16u); R9 = RD(R2 + 20u); R2 += 24u;
        SAMPLE_MARK(0xF5000006u);
        if (!sdir) sh4_pref(c, R2);
        R1--;
        if (R1 == 0) break;
        PUT(R3);
        R0 += 0x3Cu;
        if (SH4_POLL_DUE()) { r[0] = R0; r[1] = R1; r[2] = R2; r[3] = R3; r[4] = R4; r[5] = R5; r[6] = R6; r[7] = R7; r[8] = R8; r[9] = R9; c->t = 0; polled = 1;
                              sh4_irq_poll(c); SAMPLE_MARK(0x8c163978u); }
    }
    SAMPLE_MARK(0xF5000007u);
    R3 = 0xF0000000u;
    PUT(R3);
#undef PUT
#undef RD
    R3 = 0x8C171EFCu; R0 += 0x20u;
    if (merge_off) {
        if (polled) { r[5] = R5; r[6] = R6; r[7] = R7; r[8] = R8; r[9] = R9; c->t = 0; }   /* what the translation's last interrupt-check store left */
        c->pr = 0x8C163A32u; R4 = R0; r[0] = R0; r[1] = R1; r[2] = R2; r[3] = R3; r[4] = R4;
        f_8c171efc(c); SAMPLE_MARK(0x8c163978u);
        r[3] = 0x8C1712D6u;
        c->pr = rd32b(m, r[15]); r[15] += 4;
        R8 = rd32b(m, r[15]); r[15] += 4; R9 = rd32b(m, r[15]); r[15] += 4;
        r[5] = R5; r[6] = R6; r[7] = R7; r[8] = R8; r[9] = R9; c->t = 1;
        f_8c1712d6(c);
        return 1;
    }
    /* build 97: 8C171EFC (end word of the batch) and 8C1712D6 (state block -> current settings) done here; 8C1712D6 leaves R0-R7
       and T, which are the function's final registers */
    sh4_enter(c, 0x8C171EFCu);
    { uint32_t d = rd32b(m, 0x8C28FAD8u), hi = rd32b(m, 0x8C28FAD4u); wr32b(m, d, (R0 & 0x03FFFFFFu) | hi); }
    SAMPLE_MARK(0x8c163978u);
    SAMPLE_MARK(0xF5000008u);
    c->pr = rd32b(m, r[15]); r[15] += 4;
    R8 = rd32b(m, r[15]); r[15] += 4; R9 = rd32b(m, r[15]); r[15] += 4;
    r[8] = R8; r[9] = R9;
    sh4_enter(c, 0x8C1712D6u);
    {   const uint32_t S = 0x8C28FAB0u;
        for (uint32_t k = 0; k < 4; k++) { uint32_t v = rd32b(m, S + 4u * k), P = rd32b(m, 0x8C27D080u); wr32b(m, P + 0x90u + 4u * k, v); }
        uint32_t v = rd32b(m, S + 16u), Q = rd32b(m, 0x8C27D0A0u); wr32b(m, Q, v);
        v = rd32b(m, S + 28u); Q = rd32b(m, 0x8C27D0A0u); wr32b(m, Q + 4u, v);
        v = rd32b(m, S + 32u); Q = rd32b(m, 0x8C27D0A0u); wr32b(m, Q + 12u, v);
        uint32_t f = rd32b(m, 0x8C27C9B4u), q6 = rd32b(m, 0x8C27D0A0u), v7 = rd32b(m, S + 20u), x1, x2;
        c->t = (f & 0x4000u) == 0;
        if (c->t) { wr32b(m, q6 + 8u, v7); x2 = rd32b(m, S + 24u); x1 = rd32b(m, 0x8C27D0A0u); wr32b(m, x1 + 16u, x2); }
        else { wr32b(m, q6 + 16u, v7); x1 = rd32b(m, S + 24u); x2 = rd32b(m, 0x8C27D0A0u); wr32b(m, x2 + 8u, x1); }
        r[0] = 0x9Cu; r[1] = x1; r[2] = x2; r[3] = 0x4000u; r[4] = S; r[5] = 0x8C27D0A0u; r[6] = q6; r[7] = v7;
    }
    return 1;
}

/* ---- 8C046A74: GENERATED by crowd/gen_inline.py from the translated SZ = 0 copies of 8C046A74 and of the leaf helpers
   8C0428C4, 8C0B6220, 8C162828, 8C16285C, 8C162868, 8C166A90, inlined at their call sites with the same statements, memory traffic, interrupt checks and CPU-state stores;
   other calls stay as translated. SZ = 0 only. 8C046A74_OFF=1 turns it off. */
/* ---- build 124: simpler shadows for the sprite characters drawn by 8C046A74 (wrestlers and referee in venues such as
   Spike Dome). The game draws each character twice: pass 0 the sprite (about 15 pieces), pass 1 its shadow (the same pieces
   flattened onto the mat, translucent, blended as dst * (1 - alpha)). With g_shadow_oval on (the default), pass 1 is replaced
   by one soft oval per character: the extents of the character's pieces are taken from its pass 0 (world corners handed to
   8C161CF0), mapped onto the mat with the same formulas as the game's pass 1, transformed by the current matrix (XMTRX, as
   8C161CF0 with R4 = 0), projected as 8C166A90 does, and sent as two gouraud strips (alpha 0x60 in the middle, 0 at the rim)
   with the polygon header that 8C163978 would build for the shadow, texture off. NOT exact by design: R+SELECT switches back to
   the game's own shadows. */
#ifdef __vita__
int g_shadow_oval = 1;
#else
int g_shadow_oval = -1;   /* PC: off unless SHADOW_OVAL is set */
#endif
static struct { uint32_t obj; float x0, x1, y0, y1; int n; float px[64], py[64]; } a74_ext;
static inline float a74_rdf(uint32_t a) { uint32_t w = rd32b(g_ram, a); float f; memcpy(&f, &w, 4); return f; }
static inline uint32_t a74_fbits(float f) { uint32_t w; memcpy(&w, &f, 4); return w; }
static void a74_ext_add(uint32_t obj, uint32_t buf) {   /* pass 0: 4 world corners (x, y, z) at buf */
    if (a74_ext.obj != obj) { a74_ext.obj = obj; a74_ext.n = 0; }
    for (int k = 0; k < 4; k++) {
        float x = a74_rdf(buf + 12u * k), y = a74_rdf(buf + 12u * k + 4u);
        if (a74_ext.n < 64) { a74_ext.px[a74_ext.n] = x; a74_ext.py[a74_ext.n] = y; }
        if (!a74_ext.n++) { a74_ext.x0 = a74_ext.x1 = x; a74_ext.y0 = a74_ext.y1 = y; continue; }
        if (x < a74_ext.x0) a74_ext.x0 = x; if (x > a74_ext.x1) a74_ext.x1 = x;
        if (y < a74_ext.y0) a74_ext.y0 = y; if (y > a74_ext.y1) a74_ext.y1 = y;
    }
}
static inline int a74_oval_on(void) { if (g_shadow_oval < 0) g_shadow_oval = getenv("SHADOW_OVAL") != NULL; return g_shadow_oval; }
static void a74_ext_reset(uint32_t obj) { a74_ext.obj = obj; a74_ext.n = 0; }
void sh4_ta_put8(const uint32_t *w);
/* build 125: blocks go where 8C163978 would put them: the list pointer [Q+8] or [Q+16] (Q = [8C27D0A0], by FPSCR-like flag
   0x4000 of [8C27C9B4]) names the store-queue target; translucent polygons are collected in main RAM there and DMA'd to the
   TA after the opaque list (build 124 sent them straight to the TA, inside the opaque list: solid black) */
static uint32_t a74_ptr_addr, a74_v;
static void a74_emit_begin(void) { uint32_t Q = rd32b(g_ram, 0x8C27D0A0u), F = rd32b(g_ram, 0x8C27C9B4u); a74_ptr_addr = Q + ((F & 0x4000u) ? 16u : 8u); a74_v = rd32b(g_ram, a74_ptr_addr); }
static void a74_emit(const uint32_t *blk) {
    uint32_t q = a74_v & 0x03FFFFE0u, dst = (((a74_v >> 24) & 0x1Cu) << 24) | q;
    if (dst >= 0x10000000u && dst < 0x10800000u) sh4_ta_put8(blk);
    else if ((dst & 0x1C000000u) == 0x0C000000u) memcpy(g_ram + (dst & 0x00FFFFFFu), blk, 32);
    a74_v = (a74_v & 0xFC000000u) | ((a74_v + 32u) & 0x03FFFFFFu);
}
static void a74_emit_end(void) { wr32b(g_ram, a74_ptr_addr, a74_v); }
static void a74_oval(SH4 *c, uint32_t obj) {
    if (a74_ext.obj != obj || a74_ext.n < 4) return;
    const uint32_t base = rd32b(g_ram, 0x8C26D0B0u);
    const float K = a74_rdf(base + 0x1070u), D = a74_rdf(base + 0x100Cu);
    if (!(K > 1e-6f || K < -1e-6f)) return;
    const int raised = rd32b(g_ram, obj + 28u) != 0;
    const float C = raised ? a74_rdf(0x8C046F60u) : 0.0f;
    const float o3C = a74_rdf(obj + 0x3Cu), o40 = a74_rdf(obj + 0x40u);
    /* pass 1's mapping: x stays; floor height C; depth z = o3C + (o40 + v + C) / 2 with the sprite's y = -(o40 + K * v) */
    /* Fire Pro style: an oval on the mat under the feet (z = o3C, where the game's shadow starts), as wide as the body */
    /* the feet: the corners in the lowest quarter of the sprite (world y grows upwards here) give the centre */
    float cx = 0.5f * (a74_ext.x0 + a74_ext.x1), w = a74_ext.x1 - a74_ext.x0;
    { float lim = a74_ext.y0 + 0.25f * (a74_ext.y1 - a74_ext.y0), lo = 1e30f, hi = -1e30f; int n = a74_ext.n < 64 ? a74_ext.n : 64;
      for (int k = 0; k < n; k++) if (a74_ext.py[k] <= lim) { if (a74_ext.px[k] < lo) lo = a74_ext.px[k]; if (a74_ext.px[k] > hi) hi = a74_ext.px[k]; }
      if (hi >= lo) cx = 0.5f * (lo + hi); }
    float ax = 0.38f * w; if (ax < 12.0f) ax = 12.0f; if (ax > 30.0f) ax = 30.0f;
    float az = 0.55f * ax, cz = o3C + (o40 + C) * 0.5f;
    (void)K;
    const float *X = c->fp[c->frb ^ 1];   /* XMTRX */
    const float s = a74_rdf(0x8C27C96Cu), sx = a74_rdf(0x8C27C9A0u), sy = a74_rdf(0x8C27C9A4u), ox = a74_rdf(0x8C27C978u), oy = a74_rdf(0x8C27C97Cu);
    const float zb = raised ? D * (float)(int32_t)rd32b(g_ram, obj + 28u) : 0.0f, zk = D / a74_rdf(0x8C047230u);
    /* 9 columns x 3 rows (rim, middle, rim) in world space, projected */
    enum { NC = 9 }; float px[3][NC], py[3][NC], pw[3][NC]; uint32_t al[3][NC];
    for (int j = 0; j < NC; j++) {
        float t = -1.0f + 2.0f * j / (NC - 1), h = 1.0f - t * t; h = h > 0 ? sqrtf(h) : 0.0f;
        for (int r = 0; r < 3; r++) {
            float wx = cx + ax * t, wy = C, wz = cz + az * h * (float)(r - 1);
            float vx = X[0] * wx + X[4] * wy + X[8] * wz + X[12], vy = X[1] * wx + X[5] * wy + X[9] * wz + X[13], vz = X[2] * wx + X[6] * wy + X[10] * wz + X[14];
            if (!(vz > 1e-3f)) return;     /* behind the camera: no shadow rather than a wrong one */
            float iz = 1.0f / vz;
            px[r][j] = vx * iz * s * sx + ox; py[r][j] = vy * iz * s * sy + oy; pw[r][j] = iz + zb - zk;
            al[r][j] = r == 1 ? (uint32_t)(0x30 + 0x30 * h + 0.5f) : 0x18u;   /* lighter, with a defined edge */
        }
    }
    /* polygon header as 8C163978's set-up would build it for this pass (8C171278, 8C171F44 with 0x0210000A), texture off */
    uint32_t P = rd32b(g_ram, 0x8C27D080u), A = 0x0210000Au, f = rd32b(g_ram, 0x8C27C9B4u);
    uint32_t pcw = (rd32b(g_ram, P + 0x90u) & 0xFDFFFF00u) | (A & 0x020000FFu);
    int set80 = (f & 0x400u) ? 1 : (!(f & 0x1000u) ? 0 : ((A & 0x02100000u) ? 0 : 1));
    if (set80) pcw |= 0x80u; else pcw &= ~0x80u;
    pcw &= ~0x8u; pcw |= 0x2u;              /* no texture, gouraud */
    uint32_t tsp = ((rd32b(g_ram, P + 0x98u) & 0xFFE7FFFFu) | (A & 0x00180000u)) & ~0x3Fu;
    uint32_t hdr[8] = { pcw, rd32b(g_ram, P + 0x94u), tsp, 0, 0, 0, 0, 0 };
    a74_emit_begin(); a74_emit(hdr);
    for (int strip = 0; strip < 2; strip++) {   /* top rim + middle, then middle + bottom rim */
        int ra = strip ? 1 : 0, rb = strip ? 2 : 1;
        for (int j = 0; j < NC; j++) for (int q = 0; q < 2; q++) {
            int r = q ? rb : ra; int last = (j == NC - 1 && q == 1);
            uint32_t v[8] = { last ? 0xF0000000u : 0xE0000000u, a74_fbits(px[r][j]), a74_fbits(py[r][j]), a74_fbits(pw[r][j]), 0, 0, al[r][j] << 24, 0 };
            a74_emit(v);
        }
    }
    a74_emit_end();
}

void f_8c0b67f8(SH4 *c); void f_8c161cf0(SH4 *c); void f_8c163978(SH4 *c);
#define SIF_ { R0=c->r[0]; R1=c->r[1]; R2=c->r[2]; R3=c->r[3]; R4=c->r[4]; R5=c->r[5]; R6=c->r[6]; R7=c->r[7]; R8=c->r[8]; R9=c->r[9]; R10=c->r[10]; R11=c->r[11]; R12=c->r[12]; R13=c->r[13]; R14=c->r[14]; R15=c->r[15]; T_=c->t; { float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; F0=fb_[0]; F1=fb_[1]; F2=fb_[2]; F3=fb_[3]; F4=fb_[4]; F5=fb_[5]; F6=fb_[6]; F12=fb_[12]; F13=fb_[13]; F14=fb_[14]; F15=fb_[15]; FPUL_=c->fpul; } SAMPLE_MARK(0x8c046a74u); SZCHK_(0x8c046a74u); }
#define SO_ { c->r[0]=R0; c->r[1]=R1; c->r[2]=R2; c->r[3]=R3; c->r[4]=R4; c->r[5]=R5; c->r[6]=R6; c->r[7]=R7; c->r[8]=R8; c->r[9]=R9; c->r[10]=R10; c->r[11]=R11; c->r[12]=R12; c->r[13]=R13; c->r[14]=R14; c->r[15]=R15; c->t=T_; { float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; fb_[0]=F0; fb_[1]=F1; fb_[2]=F2; fb_[3]=F3; fb_[4]=F4; fb_[5]=F5; fb_[6]=F6; fb_[12]=F12; fb_[13]=F13; fb_[14]=F14; fb_[15]=F15; c->fpul=FPUL_; } }
#define FSO_ { float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; fb_[0]=F0; fb_[1]=F1; fb_[2]=F2; fb_[3]=F3; fb_[4]=F4; fb_[5]=F5; fb_[6]=F6; fb_[12]=F12; fb_[13]=F13; fb_[14]=F14; fb_[15]=F15; c->fpul=FPUL_; }
#define FSI_ { float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; F0=fb_[0]; F1=fb_[1]; F2=fb_[2]; F3=fb_[3]; F4=fb_[4]; F5=fb_[5]; F6=fb_[6]; F12=fb_[12]; F13=fb_[13]; F14=fb_[14]; F15=fb_[15]; FPUL_=c->fpul; }
#ifdef SH4_ABICHK
#define SOC_ SO_
#else
#define SOC_ { c->r[0]=R0; c->r[1]=R1; c->r[2]=R2; c->r[3]=R3; c->r[4]=R4; c->r[5]=R5; c->r[6]=R6; c->r[7]=R7; c->r[15]=R15; c->t=T_; { float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; fb_[0]=F0; fb_[1]=F1; fb_[2]=F2; fb_[3]=F3; fb_[4]=F4; fb_[5]=F5; fb_[6]=F6; fb_[12]=F12; fb_[13]=F13; fb_[14]=F14; fb_[15]=F15; c->fpul=FPUL_; } }
#endif
#ifdef SH4_ABICHK
#define SI_ { R0=c->r[0]; R1=c->r[1]; R2=c->r[2]; R3=c->r[3]; R4=c->r[4]; R5=c->r[5]; R6=c->r[6]; R7=c->r[7]; T_=c->t; { float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; F0=fb_[0]; F1=fb_[1]; F2=fb_[2]; F3=fb_[3]; F4=fb_[4]; F5=fb_[5]; F6=fb_[6]; F12=fb_[12]; F13=fb_[13]; F14=fb_[14]; F15=fb_[15]; FPUL_=c->fpul; } SAMPLE_MARK(0x8c046a74u); SZCHK_(0x8c046a74u); if (c->r[15]!=R15) SIF_ else if (c->r[8]!=R8 || c->r[9]!=R9 || c->r[10]!=R10 || c->r[11]!=R11 || c->r[12]!=R12 || c->r[13]!=R13 || c->r[14]!=R14) sh4_abi_bad(c,0x8c046a74u,__LINE__); }
#else
#define SI_ { R0=c->r[0]; R1=c->r[1]; R2=c->r[2]; R3=c->r[3]; R4=c->r[4]; R5=c->r[5]; R6=c->r[6]; R7=c->r[7]; T_=c->t; { float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; F0=fb_[0]; F1=fb_[1]; F2=fb_[2]; F3=fb_[3]; F4=fb_[4]; F5=fb_[5]; F6=fb_[6]; F12=fb_[12]; F13=fb_[13]; F14=fb_[14]; F15=fb_[15]; FPUL_=c->fpul; } SAMPLE_MARK(0x8c046a74u); SZCHK_(0x8c046a74u); if (c->r[15]!=R15) SIF_ }
#endif
/* build 118: the fast item may run when no interrupt check can fall in the next A74_WIN counter steps (the item plus the
   back-edge after it take fewer; checked by the harness): (div & m) + A74_WIN <= m for the smaller of the two masks */
#define A74_WIN 160u
int g_a74_mode;   /* benchmark switch: 0 normal, 1 translation, 2 no fast items */
unsigned a74_d0, a74_kmax, a74_nfast;
/* div1 with Q, M, T in locals: the same steps as sh4_div1v */
#define DIV1L_(rn, rm) do { uint32_t oq_ = Q_, v_ = (rn), t0_, t1_; Q_ = v_ >> 31; v_ = (v_ << 1) | T_; \
    if (oq_ == M_) { t0_ = v_; v_ -= (rm); t1_ = (v_ > t0_); } else { t0_ = v_; v_ += (rm); t1_ = (v_ < t0_); } \
    Q_ = (Q_ ^ M_) ? (t1_ == 0) : t1_; (rn) = v_; T_ = (Q_ == M_); } while (0)   /* PC statistics: most counter steps of one fast item, fast items run */
static int a74_fast_off = -1;
static inline int a74_fast_ok(void) {
    if (a74_fast_off < 0) a74_fast_off = getenv("A74_FAST_OFF") != NULL;
    unsigned m = g_irq_mask_back < g_irq_mask_enter ? g_irq_mask_back : g_irq_mask_enter;
    return !a74_fast_off && g_a74_mode != 2 && (g_irq_div & m) + A74_WIN <= m;
}
#include "native_gen_crowd.inc"   /* 8C046A74 crowd sprite items: generated, see recompiler/regen.py */
#undef SO_
#undef SOC_
#undef SI_
#undef SIF_
#undef FSO_
#undef FSI_

/* build 116: wrapper; on the PC, A74_CAPTURE=<dir> saves the CPU state and RAM at some calls for the crowd/ check harness */
int g_sprite_pass1_off, g_sprite_pass0_off;   /* build 121 option (Vita: R+SELECT): skip the second, semi-transparent pass of the sprite characters.
                             NOT exact: that pass is simply not drawn (the call has no other effect the caller uses) */
volatile int g_a74_vcap;   /* build 123 (Vita): L+R+SELECT arms a capture of the CPU state and RAM at the next two calls (first pass, shadows) */
#ifdef __vita__
#include <psp2/io/fcntl.h>
static void a74_vcap_save(SH4 *c) {
    static int n; char p[64]; snprintf(p, sizeof p, "ux0:data/wpd/a74cap_%02d.bin", n++);
    SceUID fd = sceIoOpen(p, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777); if (fd < 0) return;
    extern unsigned g_irq_div; sceIoWrite(fd, c, sizeof *c); sceIoWrite(fd, &g_irq_div, 4); sceIoWrite(fd, g_ram, 16u << 20); sceIoClose(fd);
    fprintf(stderr, "  A74 CAPTURE %s (pass %u, object %08X)\n", p, (unsigned)rd32b(g_ram, c->r[4] + 44u), c->r[4]);
}
#endif
int ovr_8c046a74(SH4 *c) {
#ifdef __vita__
    if (g_a74_vcap > 0) { a74_vcap_save(c); g_a74_vcap--; }
#endif
    if (g_sprite_pass1_off && rd32b(g_ram, c->r[4] + 44u) == 1u) return 1;
    { uint32_t pass_ = rd32b(g_ram, c->r[4] + 44u);   /* build 124: simpler shadows */
      if (pass_ == 0u) a74_ext_reset(c->r[4]);
      else if (pass_ == 1u && a74_oval_on()) { a74_oval(c, c->r[4]); return 1; } }
    if (g_sprite_pass0_off && rd32b(g_ram, c->r[4] + 44u) == 0u) return 1;   /* build 122 test (L+SELECT): skip the first pass */
    if (g_a74_mode == 1) return 0;           /* benchmark: the translation */
#ifndef __vita__
    { static int cap = -1; static const char *dir; static unsigned long n;
      if (cap < 0) { dir = getenv("A74_CAPTURE"); cap = dir != NULL; }
      if (cap && (n++ % 97) == 5) { static int k; if (k < 40) { char p[512]; snprintf(p, sizeof p, "%s/s%02d.bin", dir, k++);
            FILE *f = fopen(p, "wb"); if (f) { extern unsigned g_irq_div; fwrite(c, sizeof *c, 1, f); fwrite(&g_irq_div, 4, 1, f); fwrite(g_ram, 1, 16u << 20, f); fclose(f); } } } }
#endif
    return a74_native(c);
}

/* ---- 8C190B58 (build 126): vertex loop with a specular term, sibling of 8C190578. Parameter block at R4: scale x,y,z (+0..8),
   factor (+12), count (+20), source (+24, 24 bytes per vertex: position, normal), R7 (+28, advanced by 32 per vertex),
   destination (+32), then x scale, y scale, x offset, y offset (+36..48). Per vertex: position (w = 1) and normal (w = 0)
   through XMTRX, d = (scaled factor) . normal, 1/w, screen x/y, and a 32-byte record {z, x, y, 1/w, d, d^17, normal x,
   normal y}. Returns R0 = number of vertices with w < 1. Same memory traffic, interrupt checks (with the registers the
   translation holds there) and final registers as the translation. Single-size float moves only. B58_OFF=1 turns it off. */
unsigned long g_b58_mode[3];   /* build 243: 8C190B58 calls by path: 0 general, 1 store queue->RAM, 2 store queue->polygon port */
int ovr_8c190b58(SH4 *c) {
    static int off = -1; if (off < 0) off = getenv("B58_OFF") != NULL;
    if (off || !native_enabled() || (c->fpscr & FPSCR_SZ)) return 0;
    uint8_t *m = g_ram;
    const uint32_t sp0 = c->r[15], P = c->r[4];
    if (!IS_RAM(sp0 - 16u) || !IS_RAM(sp0 - 1u) || !IS_RAM(P) || !IS_RAM(P + 51u)) return 0;
    uint32_t r1 = rd32b(m, P + 20u);
    if (r1 == 0) return 0;                                   /* (the original would loop 2^32 times) */
    float *F = c->fp[c->frb]; const float *X = c->fp[c->frb ^ 1];
    const float e12 = F[12], e13 = F[13], e14 = F[14], e15 = F[15];
    wrfb(m, sp0 - 4u, e15); wrfb(m, sp0 - 8u, e14); wrfb(m, sp0 - 12u, e13); wrfb(m, sp0 - 16u, e12);
    const uint32_t sp = sp0 - 16u;
    float f12 = rdfb(m, P), f13 = rdfb(m, P + 4u), f14 = rdfb(m, P + 8u), f15 = 0.0f, f0 = rdfb(m, P + 12u);
    f12 *= f0;
    uint32_t r3 = rd32b(m, P + 24u);
    f13 *= f0;
    uint32_t r7 = rd32b(m, P + 28u);
    sh4_pref(c, r3);
    uint32_t r2 = rd32b(m, P + 32u), r5 = r3;
    f14 *= f0;
    r5 += 0x18u;
    const float f8 = rdfb(m, P + 36u), f9 = rdfb(m, P + 40u), f10 = rdfb(m, P + 44u), f11 = rdfb(m, P + 48u);
    sh4_pref(c, r5);
    const uint32_t r4 = P + 52u, r6 = 0; uint32_t r0 = 0, t = 0;
    const float x0 = X[0], x1 = X[1], x2 = X[2], x3 = X[3], x4 = X[4], x5 = X[5], x6 = X[6], x7 = X[7],
                x8 = X[8], x9 = X[9], x10 = X[10], x11 = X[11], x12 = X[12], x13 = X[13], x14 = X[14], x15 = X[15];
    float f1, f2, f3, f4, f5, f6, f7;
    /* build 243: destination in the store queues and source in plain RAM (as for 8C190578 in build 234): the 8 words go into the
       queue as the translation stores them, then the block is sent the way sq_flush would send it - to RAM in one copy or to the
       polygon port - without the per-word address checks. Targets re-checked after every interrupt check. vsq_off.txt = off. */
    int sqm = 0, gen_ = 0; uint32_t qb[2] = {0, 0};
    if (!vsq_off() && r1 < 0x100000u && !(r2 & 31u) && IS_RAM(r3) && (r3 & RAM_MASK) + 24u * r1 <= 0x1000000u && IS_RAM(r5)) {
        uint32_t e_ = r2 + 32u * (r1 - 1u);
        if (sh4_sq_ta_range(r2, e_)) sqm = 2; else if (sh4_sq_ram_bases(r2, e_, qb)) sqm = 1;
    }
    g_b58_mode[sqm]++;
#define B58RF(a) ({ float f_; memcpy(&f_, m + ((a) & RAM_MASK), 4); f_; })
#define B58WF(a, v) do { uint32_t u_; float v_ = (v); memcpy(&u_, &v_, 4); sh4_sq[((a) >> 5) & 1][((a) >> 2) & 7] = u_; } while (0)
#define B58SEND(a) do { uint32_t a_ = (a); if (gen_) sh4_sq_flush(a_); else if (sqm == 2) sh4_ta_put8(sh4_sq[(a_ >> 5) & 1]); \
                        else { memcpy(m + ((qb[(a_ >> 5) & 1] | (a_ & 0x03FFFFE0u)) & RAM_MASK), sh4_sq[(a_ >> 5) & 1], 32); g_sq_flushes++; } } while (0)
    if (sqm) {
    for (;;) {
        { float a_ = B58RF(r3), b_ = B58RF(r3 + 4u), c_ = B58RF(r3 + 8u), d_ = 1.0f; r3 += 12u;
          f4 = x0*a_+x4*b_+x8*c_+x12*d_; f5 = x1*a_+x5*b_+x9*c_+x13*d_; f6 = x2*a_+x6*b_+x10*c_+x14*d_; f7 = x3*a_+x7*b_+x11*c_+x15*d_; }
        { float a_ = B58RF(r3), b_ = B58RF(r3 + 4u), c_ = B58RF(r3 + 8u), d_ = 0.0f; r3 += 12u;
          f0 = x0*a_+x4*b_+x8*c_+x12*d_; f1 = x1*a_+x5*b_+x9*c_+x13*d_; f2 = x2*a_+x6*b_+x10*c_+x14*d_; f3 = x3*a_+x7*b_+x11*c_+x15*d_; }
        r5 += 0x18u;   /* (a pref of plain RAM does nothing) */
        B58WF(r2, f6);
        r2 += 0x20u;
        r2 -= 4u; B58WF(r2, f1);
        f3 = f12*f0+f13*f1+f14*f2+f15*f3;
        r2 -= 4u; B58WF(r2, f0);
        f0 = 1.0f; f0 /= f6;
        f1 = f10; r2 += 0xFFFFFFFCu; f2 = f11; f7 = 1.0f;
        f5 *= f9; t = (f7 > f6); f7 = f3; f4 *= f8;
        r2 -= 4u; B58WF(r2, f3);
        f7 *= f7;
        { uint32_t t1_ = r0 + r6, t0_ = r0; r0 = t1_ + t; t = (t0_ > t1_); if (t1_ > r0) t = 1; }
        f7 *= f7;
        f2 = f0*f5+f2;
        r2 -= 4u; B58WF(r2, f0);
        f7 *= f7;
        r2 -= 4u; B58WF(r2, f2);
        f1 = f0*f4+f1;
        r1--; t = (r1 == 0);
        r2 -= 4u; B58WF(r2, f1);
        f7 *= f7; f7 *= f3;
        r2 += 0x10u; B58WF(r2, f7);
        r7 += 0x20u; B58SEND(r2);
        r2 += 0x0Cu;
        if (t) break;
        if (SH4_POLL_DUE()) {
            F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
            F[12] = f12; F[13] = f13; F[14] = f14; F[15] = f15;
            c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->r[15] = sp; c->t = t;
            sh4_irq_poll(c);
            F = c->fp[c->frb]; X = c->fp[c->frb ^ 1];
            {   /* an interrupt handler may have changed the queue targets: check again, else send block by block */
                uint32_t e_ = r2 + 32u * (r1 - 1u); if (sqm == 2 ? !sh4_sq_ta_range(r2, e_) : !sh4_sq_ram_bases(r2, e_, qb)) gen_ = 1; }
        }
    }
    } else {
    for (;;) {
        { float a_ = rdfb(m, r3), b_ = rdfb(m, r3 + 4u), c_ = rdfb(m, r3 + 8u), d_ = 1.0f; r3 += 12u;
          f4 = x0*a_+x4*b_+x8*c_+x12*d_; f5 = x1*a_+x5*b_+x9*c_+x13*d_; f6 = x2*a_+x6*b_+x10*c_+x14*d_; f7 = x3*a_+x7*b_+x11*c_+x15*d_; }
        { float a_ = rdfb(m, r3), b_ = rdfb(m, r3 + 4u), c_ = rdfb(m, r3 + 8u), d_ = 0.0f; r3 += 12u;
          f0 = x0*a_+x4*b_+x8*c_+x12*d_; f1 = x1*a_+x5*b_+x9*c_+x13*d_; f2 = x2*a_+x6*b_+x10*c_+x14*d_; f3 = x3*a_+x7*b_+x11*c_+x15*d_; }
        r5 += 0x18u; sh4_pref(c, r5);
        wrfb(m, r2, f6);
        r2 += 0x20u;
        r2 -= 4u; wrfb(m, r2, f1);
        f3 = f12*f0+f13*f1+f14*f2+f15*f3;
        r2 -= 4u; wrfb(m, r2, f0);
        f0 = 1.0f; f0 /= f6;
        f1 = f10; r2 += 0xFFFFFFFCu; f2 = f11; f7 = 1.0f;
        f5 *= f9; t = (f7 > f6); f7 = f3; f4 *= f8;
        r2 -= 4u; wrfb(m, r2, f3);
        f7 *= f7;
        { uint32_t t1_ = r0 + r6, t0_ = r0; r0 = t1_ + t; t = (t0_ > t1_); if (t1_ > r0) t = 1; }
        f7 *= f7;
        f2 = f0*f5+f2;
        r2 -= 4u; wrfb(m, r2, f0);
        f7 *= f7;
        r2 -= 4u; wrfb(m, r2, f2);
        f1 = f0*f4+f1;
        r1--; t = (r1 == 0);
        r2 -= 4u; wrfb(m, r2, f1);
        f7 *= f7; f7 *= f3;
        r2 += 0x10u; wrfb(m, r2, f7);
        r7 += 0x20u; sh4_pref(c, r2);
        r2 += 0x0Cu;
        if (t) break;
        if (SH4_POLL_DUE()) {
            F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
            F[12] = f12; F[13] = f13; F[14] = f14; F[15] = f15;
            c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->r[15] = sp; c->t = t;
            sh4_irq_poll(c);
            F = c->fp[c->frb]; X = c->fp[c->frb ^ 1];
        }
    }
    }
#undef B58RF
#undef B58WF
#undef B58SEND
    F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9; F[10] = f10; F[11] = f11;
    F[12] = rdfb(m, sp); F[13] = rdfb(m, sp + 4u); F[14] = rdfb(m, sp + 8u); F[15] = rdfb(m, sp + 12u);   /* popped, as the original */
    c->r[0] = r0; c->r[1] = r1; c->r[2] = r2; c->r[3] = r3; c->r[4] = r4; c->r[5] = r5; c->r[6] = r6; c->r[7] = r7; c->t = t;
    c->r[15] = sp0;
    return 1;
}

/* ---- 8C0B6220 (build 141): signed 32-bit division R1 / R0 by 32 div1 steps (R2/R3 pushed and restored). Closed form: truncated
   quotient in R0 and R1; T, Q, M as the steps leave them (checked against the steps on 2e8 inputs, ~/model/div). The divisor-0
   error path and 0x80000000 / -1 stay with the translation. DIVCF_OFF=1 turns it off. */
int ovr_8c0b6220(SH4 *c) {
    if (!native_enabled() || div_cf_off()) return 0;
    uint32_t R0 = c->r[0], R1 = c->r[1];
    if (R0 == 0u || (R1 == 0x80000000u && R0 == 0xFFFFFFFFu)) return 0;
    uint32_t sp = c->r[15]; wr32s(g_ram, sp - 4u, c->r[2]); wr32s(g_ram, sp - 8u, c->r[3]);
    int32_t A = (int32_t)R1, D = (int32_t)R0; uint32_t q = (uint32_t)(A / D), tr = (uint32_t)((A < 0) ^ (D < 0)), b = q - tr;
    c->r[0] = q; c->r[1] = q; c->t = tr && q == 0u; c->m = (uint32_t)(D < 0); c->q = (b & 1u) ? c->m : !c->m;
    return 1;
}

/* ---- build 161: Spike Dome entrance trio. 8C0AD16C (item loop: 4 points through 8C166A90, then 8C1638A4 per item) and
   8C1638A4 (block sender) only count their calls for now (they decline, the translation runs). 8C166A90: one point -> screen:
   x, y, z at R4 (R4 += 12), F3 = 1/z, x' = (x*F3)*s0*k0 + o0, y' = (y*F3)*s0*k1 + o1 stored at R5 / R6, then R0 = -1 if the point
   is outside the clip box (tests in the original order; T is the last test made) else 0. Single-size float moves only.
   ux0:data/wpd/p166_off.txt (P166_OFF) turns it off; it alternates with the translation about every second (g_p166_ab). */
unsigned long g_ad16c_calls, g_1638a4_calls, g_166a90_calls[2]; int g_p166_ab = 0, g_p166_on = 1;   /* build 162: native all the time */
int ovr_8c0ad16c(SH4 *c) { (void)c; g_ad16c_calls++; return 0; }
int ovr_8c1638a4(SH4 *c) { (void)c; g_1638a4_calls++; return 0; }
int ovr_8c166a90(SH4 *c) {
    static int off = -1; if (off < 0) { off = getenv("P166_OFF") != NULL; FILE *f_ = fopen("ux0:data/wpd/p166_off.txt", "r"); if (f_) { off = 1; fclose(f_); } }
    int on = !off && g_p166_on && !(c->fpscr & FPSCR_SZ);
#ifdef __vita__
    if (on && g_p166_ab) on = (int)((LT_NOW() >> 20) & 1u);
#else
    if (on && g_p166_ab) on = (int)((g_166a90_calls[0] + g_166a90_calls[1]) & 1u);   /* PC: every other call, for the check harness */
#endif
    g_166a90_calls[on ? 1 : 0]++;
    if (!on) return 0;
    uint8_t *m = g_ram; float *F = c->fp[c->frb];
    uint32_t r4 = c->r[4];
    float f0 = rdfb(m, r4), f1 = rdfb(m, r4 + 4u), f2 = rdfb(m, r4 + 8u); r4 += 12u;
    float f3 = 1.0f; f3 /= f2;
    float f4 = rdfb(m, 0x8C27C96Cu), f8 = rdfb(m, 0x8C27C9A0u), f6 = rdfb(m, 0x8C27C9A4u);
    f0 *= f3; f1 *= f3;
    f0 *= f4; float f9 = rdfb(m, 0x8C27C978u);
    f1 *= f4; f0 *= f8; float f7 = rdfb(m, 0x8C27C97Cu);
    f1 *= f6; f0 += f9; f1 += f7;
    wrfb(m, c->r[5], f0); wrfb(m, c->r[6], f1);
    f4 = rdfb(m, 0x8C27C988u); float f5 = rdfb(m, 0x8C27C98Cu); f9 = rdfb(m, 0x8C27C99Cu); f6 = rdfb(m, 0x8C27C990u); f8 = rdfb(m, 0x8C27C998u); f7 = rdfb(m, 0x8C27C994u);
    uint32_t t, r0 = 0xFFFFFFFFu;
    if ((t = (f8 > f2))) goto out;
    if ((t = (f2 > f9))) goto out;
    if ((t = (f4 > f0))) goto out;
    if ((t = (f0 > f6))) goto out;
    if ((t = (f5 > f1))) goto out;
    if ((t = (f1 > f7))) goto out;
    r0 = 0;
out:
    c->r[0] = r0; c->r[1] = 0x8C27C998u; c->r[2] = 0x8C27C99Cu; c->r[3] = 0x8C27C998u; c->r[4] = r4; c->t = t;
    F[0] = f0; F[1] = f1; F[2] = f2; F[3] = f3; F[4] = f4; F[5] = f5; F[6] = f6; F[7] = f7; F[8] = f8; F[9] = f9;
    return 1;
}

/* build 228: Spike's downloadable moves without a memory card. The game's cold-boot autoload (8C03E3D8) copies each FIREPROD.Wnn
   file it finds on the cards into a 0x78000-byte pool at 8C1F4040 and records a pointer per slot in a table of 100 at 8C1BBA8C
   (word 100: bytes used); move slots refer to them as 0x800 + nn. Before the autoload runs, this fills the pool and the table from
   dlc_moves.bin, which wpd_extract.py --dlc packs from the player's own move files; the game then skips card files for filled slots,
   so cards still add anything else. Nothing happens without the file, or when the table is already in use. The translation runs
   afterwards either way (returns 0).
   dlc_moves.bin: "WPDDLC1\0", u32 move count, u32 bytes used, u32 offset[100] into the pool (0xFFFFFFFF = empty), the pool bytes. */
#define DLC_POOL 0x8C1F4040u
#define DLC_POOL_SIZE 0x78000u
#define DLC_TABLE 0x8C1BBA8Cu
int ovr_8c03e3d8(SH4 *c) {
    (void)c;
    uint32_t *tab = (uint32_t *)(g_ram + (DLC_TABLE & 0xFFFFFF));
    if (tab[100] != 0) return 0;
    char p[600]; const char *f = getenv("WPD_DLC");
    if (!f) { const char *d = getenv("WPD_DISC"); snprintf(p, sizeof p, "%s/dlc_moves.bin", d ? d : "."); f = p; }
    FILE *fp = fopen(f, "rb");
    if (!fp) return 0;
    struct { char magic[8]; uint32_t count, used, off[100]; } h;
    int ok = fread(&h, sizeof h, 1, fp) == 1 && !memcmp(h.magic, "WPDDLC1", 8) && h.used <= DLC_POOL_SIZE - 0x800;
    for (int s = 0; ok && s < 100; s++) if (h.off[s] != 0xFFFFFFFFu && (h.off[s] >= h.used || (h.off[s] & 3))) ok = 0;
    if (ok) ok = fread(g_ram + (DLC_POOL & 0xFFFFFF), 1, h.used, fp) == h.used;
    fclose(fp);
    if (!ok) { memset(g_ram + (DLC_POOL & 0xFFFFFF), 0, DLC_POOL_SIZE); printf("DLC moves: %s is not a valid dlc_moves.bin, not used\n", f); return 0; }
    unsigned n = 0;
    for (int s = 0; s < 100; s++) if (h.off[s] != 0xFFFFFFFFu) { tab[s] = DLC_POOL + h.off[s]; n++; }
    tab[100] = h.used;
    printf("DLC moves: %u moves (%u bytes) from %s\n", n, (unsigned)h.used, f);
    return 0;
}

