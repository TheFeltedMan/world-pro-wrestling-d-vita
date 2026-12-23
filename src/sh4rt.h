/* sh4rt.h - runtime for statically recompiled SH-4 code (Dreamcast). */
#ifndef SH4RT_H
#define SH4RT_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#ifdef SH4_CALLLOG
#include <stdio.h>
#endif

/* the guest memory helpers must always be inlined: GCC for the Vita otherwise emits them as calls (a call per guest load/store) */
#define SH4_INL static inline __attribute__((always_inline))
#define FPSCR_SZ (1u << 20)
extern float g_fsca[65536][2];   /* fsca: sinf/cosf of (i x 2pi/65536), filled at start-up with the same expression the translation used */
#define FPSCR_FR (1u << 21)
#define FPSCR_PR (1u << 19)

typedef struct SH4 {
    uint32_t r[16];
    uint32_t pr, gbr, vbr, mach, macl, fpul, fpscr, sr_hi, ssr, spc, sgr, dbr;
    uint32_t rbank[8];         /* R0_BANK..R7_BANK (only reachable through ldc/stc; ordinary registers are not banked here) */
    uint32_t t, s, q, m;       /* SR.T, SR.S, SR.Q, SR.M kept apart for speed */
    uint32_t frb;              /* FPSCR.FR mirror: which bank is FR0..FR15 */
    float fp[2][16];           /* fp[frb] = FR, fp[!frb] = XF */
} SH4;

typedef struct { uint32_t addr; void (*fn)(SH4 *); } SH4FuncEntry;
extern const SH4FuncEntry sh4_func_table[];
extern const unsigned sh4_func_count;

/* ---- memory: 16 MB main RAM mirrored at 0x0C/0x8C/0xAC/0xCC000000 ---- */
extern uint8_t *g_ram, *g_vram, *g_aram;
#define RAM_MASK 0x00FFFFFFu
#define IS_RAM(a) (((a) & 0x1C000000u) == 0x0C000000u)

uint8_t  hw_rd8(uint32_t a);   uint16_t hw_rd16(uint32_t a);   uint32_t hw_rd32(uint32_t a);
void     hw_wr8(uint32_t a, uint8_t v);  void hw_wr16(uint32_t a, uint16_t v);  void hw_wr32(uint32_t a, uint32_t v);

SH4_INL uint8_t  rd8(uint32_t a)  { return IS_RAM(a) ? g_ram[a & RAM_MASK] : hw_rd8(a); }
SH4_INL uint16_t rd16(uint32_t a) { return IS_RAM(a) ? *(uint16_t *)(g_ram + (a & RAM_MASK)) : hw_rd16(a); }
SH4_INL uint32_t rd32(uint32_t a) { return IS_RAM(a) ? *(uint32_t *)(g_ram + (a & RAM_MASK)) : hw_rd32(a); }
#ifdef SH4_WATCH   /* debugging aid: log writes to [g_watch_lo, g_watch_lo+16); set with env WATCH_ADDR=<hex> */
extern uint32_t g_watch_lo;
void sh4_watch_hit(uint32_t a, uint32_t v, int size);
#define WATCH_CHECK(a, v, sz) do { if (g_watch_lo && IS_RAM(a) && ((a) & RAM_MASK) >= (g_watch_lo & RAM_MASK) && ((a) & RAM_MASK) < (g_watch_lo & RAM_MASK) + 16) sh4_watch_hit((a), (v), (sz)); } while (0)
#else
#define WATCH_CHECK(a, v, sz) ((void)0)
#endif
SH4_INL void wr8(uint32_t a, uint8_t v)   { WATCH_CHECK(a, v, 1); if (IS_RAM(a)) g_ram[a & RAM_MASK] = v; else hw_wr8(a, v); }
SH4_INL void wr16(uint32_t a, uint16_t v) { WATCH_CHECK(a, v, 2); if (IS_RAM(a)) *(uint16_t *)(g_ram + (a & RAM_MASK)) = v; else hw_wr16(a, v); }
extern uint32_t sh4_sq[2][8];   /* store queues: 32-bit writes to 0xE0000000.. go straight in (polygon data for the graphics chip) */
SH4_INL void wr32(uint32_t a, uint32_t v) { WATCH_CHECK(a, v, 4); if (IS_RAM(a)) *(uint32_t *)(g_ram + (a & RAM_MASK)) = v;
    else if ((a & 0xFC000000u) == 0xE0000000u) (&sh4_sq[0][0])[(a >> 2) & 15] = v; else hw_wr32(a, v); }

/* the same accesses with the RAM base passed in: translated functions keep g_ram in a local (ram_), so the compiler need not reload
   the global after every store (guest stores may alias anything: the build uses -fno-strict-aliasing) */
SH4_INL uint8_t  rd8b(uint8_t *m, uint32_t a)  { return IS_RAM(a) ? m[a & RAM_MASK] : hw_rd8(a); }
SH4_INL uint16_t rd16b(uint8_t *m, uint32_t a) { return IS_RAM(a) ? *(uint16_t *)(m + (a & RAM_MASK)) : hw_rd16(a); }
SH4_INL uint32_t rd32b(uint8_t *m, uint32_t a) { return IS_RAM(a) ? *(uint32_t *)(m + (a & RAM_MASK)) : hw_rd32(a); }
SH4_INL void wr8b(uint8_t *m, uint32_t a, uint8_t v)   { WATCH_CHECK(a, v, 1); if (IS_RAM(a)) m[a & RAM_MASK] = v; else hw_wr8(a, v); }
SH4_INL void wr16b(uint8_t *m, uint32_t a, uint16_t v) { WATCH_CHECK(a, v, 2); if (IS_RAM(a)) *(uint16_t *)(m + (a & RAM_MASK)) = v; else hw_wr16(a, v); }
SH4_INL void wr32b(uint8_t *m, uint32_t a, uint32_t v) { WATCH_CHECK(a, v, 4); if (IS_RAM(a)) *(uint32_t *)(m + (a & RAM_MASK)) = v;
    else if ((a & 0xFC000000u) == 0xE0000000u) (&sh4_sq[0][0])[(a >> 2) & 15] = v; else hw_wr32(a, v); }
SH4_INL float rdfb(uint8_t *m, uint32_t a) { uint32_t b = rd32b(m, a); float f; memcpy(&f, &b, 4); return f; }
SH4_INL void wrfb(uint8_t *m, uint32_t a, float f) { uint32_t b; memcpy(&b, &f, 4); wr32b(m, a, b); }
/* stack accesses (lift.py: address = R15 [+ constant]): the stack is always in main RAM, so no hardware-address check.
   SH4_STACKCHK (debug builds) verifies that assumption on every access. */
#ifdef SH4_STACKCHK
#define STK_CHK(a) do { if (!IS_RAM(a)) { extern void sh4_stack_bad(uint32_t); sh4_stack_bad(a); } } while (0)
#else
#define STK_CHK(a) ((void)0)
#endif
SH4_INL uint8_t  rd8s(uint8_t *m, uint32_t a)  { STK_CHK(a); return m[a & RAM_MASK]; }
SH4_INL uint16_t rd16s(uint8_t *m, uint32_t a) { STK_CHK(a); return *(uint16_t *)(m + (a & RAM_MASK)); }
SH4_INL uint32_t rd32s(uint8_t *m, uint32_t a) { STK_CHK(a); return *(uint32_t *)(m + (a & RAM_MASK)); }
SH4_INL void wr8s(uint8_t *m, uint32_t a, uint8_t v)   { STK_CHK(a); WATCH_CHECK(a, v, 1); m[a & RAM_MASK] = v; }
SH4_INL void wr16s(uint8_t *m, uint32_t a, uint16_t v) { STK_CHK(a); WATCH_CHECK(a, v, 2); *(uint16_t *)(m + (a & RAM_MASK)) = v; }
SH4_INL void wr32s(uint8_t *m, uint32_t a, uint32_t v) { STK_CHK(a); WATCH_CHECK(a, v, 4); *(uint32_t *)(m + (a & RAM_MASK)) = v; }
SH4_INL float rdfs(uint8_t *m, uint32_t a) { uint32_t b = rd32s(m, a); float f; memcpy(&f, &b, 4); return f; }
SH4_INL void wrfs(uint8_t *m, uint32_t a, float f) { uint32_t b; memcpy(&b, &f, 4); wr32s(m, a, b); }

#ifdef SH4_TRACE
typedef struct { uint32_t f, r4, r5, r6; } TraceEnt;   /* one recent function entry with its first arguments */
#endif
/* ---- control ---- */
void sh4_dispatch(SH4 *c, uint32_t addr);          /* call guest function by address */
extern uint32_t g_dispatch_site;                   /* guest address of the instruction that made the latest run-time-resolved call/jump */
#define sh4_dispatch_at(c, site, addr) (g_dispatch_site = (site), sh4_dispatch((c), (addr)))
void sh4_unimpl(SH4 *c, uint32_t op, uint32_t pc);
#define SH4_UNIMPL(c, op, pc) sh4_unimpl((c), (op), (pc))
extern volatile uint32_t g_cur_fn;   /* sampling profiler (-DSH4_SAMPLE): the guest function currently running */
extern volatile uint32_t g_region;   /* build 110: the frame phase (callee of a REGION_PARENTS function) currently running */
/* the FPSCR.SZ = 0 copy of a function (lift.py) assumes every callee returns with SZ as it found it; -DSH4_SZCHK checks that */
#ifdef SH4_SZCHK
void sh4_sz_bad(SH4 *c, uint32_t fn);
#define SZCHK_(a) do { if (c->fpscr & FPSCR_SZ) sh4_sz_bad(c, (a)); } while (0)
#else
#define SZCHK_(a) ((void)0)
#endif
#ifdef SH4_SAMPLE
#define SAMPLE_MARK(a) (g_cur_fn = (a))
#else
#define SAMPLE_MARK(a) ((void)0)
#endif
#ifdef SH4_TRACE
extern volatile uint32_t g_cur_fn;
extern TraceEnt g_trace[512]; extern unsigned g_trace_i; extern unsigned long g_enter_count;
extern unsigned g_irq_div, g_irq_mask_enter, g_irq_mask_back; void sh4_irq_poll(SH4 *c);   /* virtual interrupt delivery: checked every 2^17 function entries */
extern uint8_t g_hit_filter[1024]; void sh4_hit(uint32_t a, const SH4 *c);   /* optional per-function call counters (env FUNC_HITS) */
void sh4_strarg(uint32_t a, const SH4 *c);                      /* functions called with a pointer into the game's string region */
static inline void sh4_enter(SH4 *c, uint32_t a) {
    TraceEnt *t = &g_trace[g_trace_i++ & 511]; t->f = a; t->r4 = c->r[4]; t->r5 = c->r[5]; t->r6 = c->r[6]; g_enter_count++;
    if (++g_irq_div & g_irq_mask_enter) {} else sh4_irq_poll(c);
    if (g_hit_filter[(a >> 1) & 1023]) sh4_hit(a, c);
    { uint32_t s4 = c->r[4] - 0x8C0C2800u, s5 = c->r[5] - 0x8C0C2800u, s6 = c->r[6] - 0x8C0C2800u; if (s4 < 0x9400u || s5 < 0x9400u || s6 < 0x9400u) sh4_strarg(a, c); }
#ifdef SH4_CALLLOG   /* debugging aid: log the first SH4_CALLLOG function entries with their arguments */
    if (g_enter_count <= SH4_CALLLOG) printf("enter f_%08x r4=%08x r5=%08x r6=%08x r7=%08x r14=%08x r15=%08x pr=%08x\n", a, c->r[4], c->r[5], c->r[6], c->r[7], c->r[14], c->r[15], c->pr);
#endif
}
#elif defined(SH4_FAST)          /* release-style game code: no tracing, but the same virtual-interrupt cadence as the debug build */
extern unsigned g_irq_div, g_irq_mask_enter, g_irq_mask_back; void sh4_irq_poll(SH4 *c);
extern volatile uint32_t g_cur_fn;
#ifdef SH4_SAMPLE   /* sampling profiler support: remember the guest function entered last */
void sh4_bgm_fix(SH4 *c);   /* build 218/223: the music fix in sh4rt.c, at each entry of the CD-audio request status 8C15B30C */
SH4_INL void sh4_enter(SH4 *c, uint32_t a) { g_cur_fn = a; if (__builtin_expect(a == 0x8C15B30Cu, 0)) sh4_bgm_fix(c); if (!(++g_irq_div & g_irq_mask_enter)) sh4_irq_poll(c); }
#else
SH4_INL void sh4_enter(SH4 *c, uint32_t a) { (void)a; if (!(++g_irq_div & g_irq_mask_enter)) sh4_irq_poll(c); }
#endif
#else
#define sh4_enter(c, a) ((void)0)
#endif

/* loops: deliver virtual interrupts from backward jumps too (tight waiting loops never call anything) */
#ifdef SH4_TRACE
void sh4_sp_mismatch(SH4 *c, uint32_t fn, uint32_t sp0);
#define SH4_RETCHK(c, sp0, fn) do { if ((c)->r[15] != (sp0)) sh4_sp_mismatch((c), (fn), (sp0)); } while (0)
#else
#define SH4_RETCHK(c, sp0, fn) ((void)0)
#endif
#if defined(SH4_TRACE) || defined(SH4_FAST)
#define SH4_BACKEDGE(c) do { if ((++g_irq_div & g_irq_mask_back) == 0) sh4_irq_poll(c); } while (0)
#define SH4_POLL_DUE() ((++g_irq_div & g_irq_mask_back) == 0)
#else
#define SH4_BACKEDGE(c) ((void)0)
#define SH4_POLL_DUE() 0
#endif
SH4_INL uint32_t sr_get(SH4 *c) { return (c->sr_hi & ~0x303u) | c->t | (c->s << 1) | (c->q << 8) | (c->m << 9); }
SH4_INL void sr_set(SH4 *c, uint32_t v) { c->sr_hi = v & ~0x303u; c->t = v & 1; c->s = (v >> 1) & 1; c->q = (v >> 8) & 1; c->m = (v >> 9) & 1; }
SH4_INL void fpscr_set(SH4 *c, uint32_t v) { c->fpscr = v & 0x003FFFFFu; c->frb = (v >> 21) & 1; }

/* ---- floating point ---- */
#define FR(c, n) ((c)->fp[(c)->frb][n])
#define XF(c, n) ((c)->fp[!(c)->frb][n])
SH4_INL void sh4_frchg(SH4 *c) { c->fpscr ^= FPSCR_FR; c->frb ^= 1; }
SH4_INL float sh4_bits_f(uint32_t b) { float f; memcpy(&f, &b, 4); return f; }
SH4_INL uint32_t sh4_f_bits(float f) { uint32_t b; memcpy(&b, &f, 4); return b; }
SH4_INL uint32_t sh4_ftrc(float f) {
    if (f != f) return 0x80000000u;
    if (f >= 2147483648.0f) return 0x7FFFFFFFu;
    if (f <= -2147483648.0f) return 0x80000000u;
    return (uint32_t)(int32_t)f;
}
SH4_INL float rdf(uint32_t a) { return sh4_bits_f(rd32(a)); }
SH4_INL void wrf(uint32_t a, float f) { wr32(a, sh4_f_bits(f)); }
/* with SZ=1 a register number selects a 64-bit pair: even -> DRn (current bank), odd -> XDn-1 (other bank) */
static inline float *fpair(SH4 *c, int n) { return (n & 1) ? &c->fp[!c->frb][n & ~1] : &c->fp[c->frb][n]; }
static inline void fmov_rr(SH4 *c, int m, int n) {
    if (!(c->fpscr & FPSCR_SZ)) FR(c, n) = FR(c, m);
    else { float *s = fpair(c, m), *d = fpair(c, n); float a = s[0], b = s[1]; d[0] = a; d[1] = b; }
}
static inline void fmov_ld(SH4 *c, int rm, int n) {          /* fmov @Rm,FRn */
    uint32_t a = c->r[rm];
    if (!(c->fpscr & FPSCR_SZ)) FR(c, n) = rdf(a); else { float *d = fpair(c, n); d[0] = rdf(a); d[1] = rdf(a + 4); }
}
static inline void fmov_ldi(SH4 *c, int rm, int n) {         /* fmov @Rm+,FRn */
    uint32_t a = c->r[rm];
    if (!(c->fpscr & FPSCR_SZ)) { FR(c, n) = rdf(a); c->r[rm] = a + 4; }
    else { float *d = fpair(c, n); d[0] = rdf(a); d[1] = rdf(a + 4); c->r[rm] = a + 8; }
}
static inline void fmov_st(SH4 *c, int m, int rn) {          /* fmov FRm,@Rn */
    uint32_t a = c->r[rn];
    if (!(c->fpscr & FPSCR_SZ)) wrf(a, FR(c, m)); else { float *s = fpair(c, m); wrf(a, s[0]); wrf(a + 4, s[1]); }
}
static inline void fmov_std(SH4 *c, int m, int rn) {         /* fmov FRm,@-Rn */
    if (!(c->fpscr & FPSCR_SZ)) { c->r[rn] -= 4; wrf(c->r[rn], FR(c, m)); }
    else { float *s = fpair(c, m); c->r[rn] -= 8; wrf(c->r[rn], s[0]); wrf(c->r[rn] + 4, s[1]); }
}
static inline void fmov_ldr0(SH4 *c, int rm, int n) {        /* fmov @(R0,Rm),FRn */
    uint32_t a = c->r[0] + c->r[rm];
    if (!(c->fpscr & FPSCR_SZ)) FR(c, n) = rdf(a); else { float *d = fpair(c, n); d[0] = rdf(a); d[1] = rdf(a + 4); }
}
static inline void fmov_str0(SH4 *c, int m, int rn) {        /* fmov FRm,@(R0,Rn) */
    uint32_t a = c->r[0] + c->r[rn];
    if (!(c->fpscr & FPSCR_SZ)) wrf(a, FR(c, m)); else { float *s = fpair(c, m); wrf(a, s[0]); wrf(a + 4, s[1]); }
}
/* value forms used by translated code that keeps the guest registers in C locals: addresses come in, updated addresses go out */
void sh4_abi_bad(SH4 *c, uint32_t fn, int line);   /* -DSH4_ABICHK: a call changed R8..R15 */
SH4_INL uint32_t sr_get_t(SH4 *c, uint32_t t) { return (c->sr_hi & ~0x303u) | t | (c->s << 1) | (c->q << 8) | (c->m << 9); }
SH4_INL void fmov_ldv(SH4 *c, uint32_t a, int n) {                  /* fmov @Rm,FRn / @(R0,Rm),FRn */
    if (!(c->fpscr & FPSCR_SZ)) FR(c, n) = rdf(a); else { float *d = fpair(c, n); d[0] = rdf(a); d[1] = rdf(a + 4); }
}
SH4_INL uint32_t fmov_ldiv(SH4 *c, uint32_t a, int n) {             /* fmov @Rm+,FRn -> new Rm */
    if (!(c->fpscr & FPSCR_SZ)) { FR(c, n) = rdf(a); return a + 4; }
    float *d = fpair(c, n); d[0] = rdf(a); d[1] = rdf(a + 4); return a + 8;
}
SH4_INL void fmov_stv(SH4 *c, int m, uint32_t a) {                  /* fmov FRm,@Rn / FRm,@(R0,Rn) */
    if (!(c->fpscr & FPSCR_SZ)) wrf(a, FR(c, m)); else { float *s = fpair(c, m); float x = s[0], y = s[1]; wrf(a, x); wrf(a + 4, y); }
}
SH4_INL uint32_t fmov_stdv(SH4 *c, int m, uint32_t a) {             /* fmov FRm,@-Rn -> new Rn */
    if (!(c->fpscr & FPSCR_SZ)) { a -= 4; wrf(a, FR(c, m)); return a; }
    float *s = fpair(c, m); float x = s[0], y = s[1]; a -= 8; wrf(a, x); wrf(a + 4, y); return a;
}
SH4_INL void sh4_div1v(SH4 *c, uint32_t *rn, uint32_t rm, uint32_t *t) {   /* div1 Rm,Rn with Rn and T in locals (Q and M stay in the structure) */
    uint32_t q = c->q, mm = c->m, oq = q, v = *rn, tmp0, tmp1;
    q = v >> 31; v = (v << 1) | *t;
    if (oq == mm) { tmp0 = v; v -= rm; tmp1 = (v > tmp0); } else { tmp0 = v; v += rm; tmp1 = (v < tmp0); }
    q = (q ^ mm) ? (tmp1 == 0) : tmp1;
    *rn = v; c->q = q; *t = (q == mm);
}
static inline void sh4_fsca(SH4 *c, int n) {
    float ang = (float)(c->fpul & 0xFFFFu) * (6.28318530717958647692f / 65536.0f);
    FR(c, n) = sinf(ang); FR(c, n + 1) = cosf(ang);
}
static inline void sh4_ftrv(SH4 *c, int n) {                 /* FVn = XMTRX * FVn */
    float *x = c->fp[!c->frb], *v = &c->fp[c->frb][n];
    float a = v[0], b = v[1], cc = v[2], d = v[3];
    v[0] = x[0] * a + x[4] * b + x[8]  * cc + x[12] * d;
    v[1] = x[1] * a + x[5] * b + x[9]  * cc + x[13] * d;
    v[2] = x[2] * a + x[6] * b + x[10] * cc + x[14] * d;
    v[3] = x[3] * a + x[7] * b + x[11] * cc + x[15] * d;
}
static inline void sh4_fipr(SH4 *c, int m, int n) {
    float *a = &FR(c, m * 4), *b = &FR(c, n * 4);
    FR(c, n * 4 + 3) = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
}

/* ---- rarely used integer helpers ---- */
void sh4_div1(SH4 *c, int m, int n);
void sh4_macl(SH4 *c, int m, int n);
void sh4_macw(SH4 *c, int m, int n);
void sh4_sq_flush(uint32_t a);
void sh4_pal_wr32(uint32_t a, uint32_t v);   /* palette RAM write for the native palette upload (sh4rt.c) */
SH4_INL void sh4_pref(SH4 *c, uint32_t a) { (void)c; if ((a & 0xFC000000u) == 0xE0000000u) sh4_sq_flush(a); }   /* pref on a store queue sends it */
#endif
