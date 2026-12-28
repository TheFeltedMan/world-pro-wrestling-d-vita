/* sh4rt.c - hardware stand-ins and helpers for the recompiled Dreamcast code.
   Everything here is a first-pass stub for the PC test harness: registers read back what
   was written, a fake scanline counter drives the vblank flag, and every access is counted. */
#include "sh4rt.h"
#include "sh4copy.h"
#include "ta_render.h"
#include <stdio.h>
#include <stdlib.h>

uint8_t *g_ram, *g_vram, *g_aram;
#include "aica.h"   /* build 164: the sound chip (g_aica_on) */
#ifndef __vita__
static int aica_pc_on(void) { static int on = -1; if (on < 0) { on = getenv("AICA_ON") != NULL; if (on) { aica_init(); g_aica_on = 1; } } return on; }
#else
#define aica_pc_on() 0
#endif
uint32_t g_watch_lo;
uint32_t g_dispatch_site;
#ifdef SH4_TRACE
TraceEnt g_trace[512]; unsigned g_trace_i; unsigned long g_enter_count;
#endif

/* ---- access statistics: address -> count (open addressing) ---- */
#define HS 4096
static struct { uint32_t a; uint32_t n; uint8_t w; } hs[HS];
unsigned long g_hw_reads, g_hw_writes, g_ta_words, g_sq_flushes;
static unsigned long rd_region[512], wr_region[512];   /* accesses per 1 MB of physical address space */
static int hw_stats_on = -1;
static void hw_count(uint32_t a, int w) {
    if (hw_stats_on <= 0) { if (hw_stats_on < 0) hw_stats_on = getenv("HW_STATS") != NULL; if (!hw_stats_on) return; }   /* per-address access statistics only on request (HW_STATS=1): they cost a lot */
    uint32_t k = (a * 2654435761u) >> 20;
    for (int i = 0; i < 16; i++, k++) {        /* at most 16 probes: once the table is crowded, new addresses are simply not counted */
        k &= HS - 1;
        if (hs[k].n == 0) { hs[k].a = a; hs[k].w = w; hs[k].n = 1; return; }
        if (hs[k].a == a && hs[k].w == (uint8_t)w) { hs[k].n++; return; }
    }
}
static void region_report(const char *what, unsigned long *tab) {
    printf("  %s by 1 MB physical region:", what);
    for (int k = 0; k < 6; k++) {
        int best = -1;
        for (int i = 0; i < 512; i++) if (tab[i] && (best < 0 || tab[i] > tab[best])) best = i;
        if (best < 0) break;
        printf(" %08X:%lu", (unsigned)best << 20, tab[best]);
        tab[best] = 0;
    }
    printf("\n");
}
static uint32_t sr32(uint32_t p);
void sh4_hit_report(void);
void sh4_strarg_report(void);
void hw_report(void) {
    sh4_hit_report();
    printf("  ASIC status/mask regs: ISTNRM(6900)=%08X ISTEXT(6904)=%08X ISTERR(6908)=%08X IML2(6910/14/18)=%08X/%08X/%08X IML4(6920/24/28)=%08X/%08X/%08X IML6(6930/34/38)=%08X/%08X/%08X\n",
           sr32(0x005F6900u), sr32(0x005F6904u), sr32(0x005F6908u), sr32(0x005F6910u), sr32(0x005F6914u), sr32(0x005F6918u),
           sr32(0x005F6920u), sr32(0x005F6924u), sr32(0x005F6928u), sr32(0x005F6930u), sr32(0x005F6934u), sr32(0x005F6938u));
    region_report("reads ", rd_region);
    region_report("writes", wr_region);
    printf("hardware accesses: %lu reads, %lu writes, TA words %lu, store-queue flushes %lu\n",
           g_hw_reads, g_hw_writes, g_ta_words, g_sq_flushes);
    printf("  TA stream: %lu parameters, %lu polygon/sprite headers, %lu vertices, %lu sprites, %lu end-of-list markers\n", ta_stat_params, ta_stat_polys, ta_stat_verts, ta_stat_sprites, ta_stat_eol);
    for (int rank = 0; rank < 25; rank++) {
        int best = -1;
        for (int i = 0; i < HS; i++) if (hs[i].n && (best < 0 || hs[i].n > hs[best].n)) best = i;
        if (best < 0) break;
        printf("  %08X %s x%u\n", hs[best].a, hs[best].w ? "write" : "read ", hs[best].n);
        hs[best].n = 0;
    }
}

/* ---- backing stores ---- */
static uint8_t sysreg[0x4000];          /* 0x005F6000 - 0x005F9FFF */
static uint8_t aicareg[0x11000];        /* 0x00700000 - 0x00710FFF */
/* build 184: the AICA real-time clock (0x00710000 high 16 bits, 0x00710004 low 16 bits; seconds since 1950-01-01, local time).
   It read 0 before, so saves were dated 1950/1/1 0:00. The Vita supplies local time through host_local_unix_time. */
#include <time.h>
long long host_local_unix_time(void) __attribute__((weak));
static uint32_t rtc_now(int high) {
    long long t;
    if (host_local_unix_time) t = host_local_unix_time();
    else {
#ifdef __vita__
        t = (long long)time(NULL);
#else
        time_t u = time(NULL); struct tm lt; localtime_r(&u, &lt); t = (long long)u + lt.tm_gmtoff;
#endif
    }
    uint32_t v = (uint32_t)(t + 631152000LL);                  /* 1950-01-01 -> 1970-01-01 is 631152000 s */
    return high ? (v >> 16) : (v & 0xFFFFu);
}
static uint8_t onchip[0x100000];        /* 0xFF000000 - 0xFF0FFFFF */
static uint8_t dmac[0x50];              /* 0xFFA00000 - 0xFFA0004F: the CPU's own DMA controller (channel 2 feeds the graphics chip) */
uint32_t sh4_sq[2][8] __attribute__((aligned(32)));   /* the two store queues (written inline by wr32, flushed by pref) */
#define sq sh4_sq
static unsigned spg_reads;
unsigned long g_stall_limit = 4000000;

static void stall(void) {
    printf("STALL: %lu hardware reads without progress. last functions entered:\n", g_hw_reads);
#ifdef SH4_TRACE
    for (int i = 0; i < 16; i++) printf("  f_%08x\n", g_trace[(g_trace_i - 1 - i) & 511].f);
#endif
    hw_report();
    exit(3);
}


/* ---- SH-4 timer unit (TMU): three down-counters; reading a running counter advances it so waits finish ---- */
static struct { uint32_t cor[3], cnt[3]; uint16_t cr[3]; uint8_t str, ocr; int init; } tmu;
static void tmu_init(void) { if (tmu.init) return; tmu.init = 1; for (int i = 0; i < 3; i++) tmu.cor[i] = tmu.cnt[i] = 0xFFFFFFFFu; }
/* ---- time base: "virtual" (default on the PC: time advances with executed code, deterministic) or "real" (VBLANK_REALTIME=1,
   default on the Vita: 60 Hz vblank and the timer unit follow the host clock, so the game's frame waits really wait) ---- */
#ifdef __vita__
#include <psp2/kernel/processmgr.h>
static uint64_t host_us(void) { return sceKernelGetProcessTimeWide(); }
#else
#include <time.h>
static uint64_t host_us(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u; }
#endif
static int realtime = -1;
static int rt_on(void) {
    if (realtime < 0) {
#ifdef __vita__
        realtime = 1;
#else
        realtime = getenv("VBLANK_REALTIME") != NULL;
#endif
    }
    return realtime;
}
static uint64_t tmu_pending;                    /* virtual time (in peripheral-clock cycles, 50 MHz) that has passed since the last timer read */
static void tmu_advance(void) {                 /* apply virtual time to every running channel: each ticks at Pclk / (4, 16, 64, 256 or 1024) */
    if (rt_on()) { static uint64_t last; uint64_t now = host_us(); if (!last) last = now; tmu_pending += (now - last) * 50u; last = now; }   /* real time: 50 peripheral-clock cycles per microsecond */
    if (!tmu_pending) return;
    /* the peripheral-clock cycles that do not make a whole tick are kept per channel: a game polling the counter every
       microsecond would otherwise lose them on every read and the timer would almost stop (the match ran at half rate) */
    static uint64_t frac[3];
    for (int n = 0; n < 3; n++) if (tmu.str & (1u << n)) {
        unsigned tp = tmu.cr[n] & 7u; if (tp > 4u) continue;
        uint64_t div = 4ull << (2 * tp); frac[n] += tmu_pending;
        uint64_t ticks = frac[n] / div, period = (uint64_t)tmu.cor[n] + 1ull, pos = tmu.cnt[n]; frac[n] -= ticks * div;
        if (period == 0) continue;
        if (ticks > pos) tmu.cr[n] |= 0x100;                                    /* the counter wrapped: underflow flag */
        tmu.cnt[n] = (uint32_t)((pos + period - (ticks % period)) % period);
    }
    tmu_pending = 0;
}
static uint32_t tmu_read(uint32_t a) {
    tmu_init(); tmu_advance();
    switch (a - 0xFFD80000u) {
    case 0x00: return tmu.ocr;   case 0x04: return tmu.str;
    case 0x08: return tmu.cor[0]; case 0x14: return tmu.cor[1]; case 0x20: return tmu.cor[2];
    case 0x10: return tmu.cr[0];  case 0x1C: return tmu.cr[1];  case 0x28: return tmu.cr[2];
    case 0x0C: case 0x18: case 0x24: {
        int n = (a - 0xFFD8000Cu) / 12;
        if ((tmu.str & (1u << n)) && !rt_on()) {
            if (tmu.cnt[n] <= 64) { tmu.cnt[n] = tmu.cor[n]; tmu.cr[n] |= 0x100; }   /* underflow: reload, set UNF */
            else tmu.cnt[n] -= 64;                                                     /* 64 ticks pass per read */
        }
        return tmu.cnt[n]; }
    }
    return 0;
}
static void tmu_write(uint32_t a, uint32_t v) {
    tmu_init();
    switch (a - 0xFFD80000u) {
    case 0x00: tmu.ocr = (uint8_t)v; break;   case 0x04: tmu.str = (uint8_t)v; break;
    case 0x08: tmu.cor[0] = v; break; case 0x14: tmu.cor[1] = v; break; case 0x20: tmu.cor[2] = v; break;
    case 0x0C: tmu.cnt[0] = v; break; case 0x18: tmu.cnt[1] = v; break; case 0x24: tmu.cnt[2] = v; break;
    case 0x10: case 0x1C: case 0x28: { int n = (a - 0xFFD80010u) / 12; tmu.cr[n] = (uint16_t)((v & ~0x100u) | (tmu.cr[n] & v & 0x100u)); break; }
    }
}

static uint32_t phys(uint32_t a) { return a & 0x1FFFFFFFu; }
/* Video memory is 8 MB behind two views: the 64-bit area (0x04000000, what the graphics chip and the display use) and the 32-bit area
   (0x05000000, what the CPU uses). The 32-bit view alternates between the two 4 MB banks every 4 bytes. g_vram holds the 64-bit view. */
static uint32_t vram_off(uint32_t p) {
    uint32_t o = p & 0x7FFFFFu;
    if ((p & 0x1F000000u) == 0x05000000u) o = (o & 3u) | ((o & 0x3FFFFCu) << 1) | ((o & 0x400000u) ? 4u : 0u);
    return o;
}

/* texture-memory write tracking for the GPU texture cache: a generation number per 4 KB page */
uint32_t g_vram_page_gen[2048], g_vram_gen = 1;
/* called BEFORE every write into texture memory: pages still waiting to be copied into a frame's texture snapshot are copied first
   (copy-on-write, ta_render.c: the snapshot copy itself runs on another core) */
volatile uint8_t g_vram_cow_any[2048]; void vram_cow(uint32_t page) __attribute__((weak));
int tex_dma_async(uint8_t *dst, const uint8_t *src, uint32_t len) __attribute__((weak)); int tex_dma_done(void) __attribute__((weak)); void tex_dma_wait(void) __attribute__((weak));
void *fast_memcpy(void *d, const void *s, size_t n) __attribute__((weak));   /* Vita: the system's optimized copy (sceClibMemcpy) */
static int texdma_pending;                                   /* an asynchronous texture DMA (ta_render.c) whose end is not reported yet */
static void texdma_finish(void);
static inline void texdma_sync(void) { if (texdma_pending) { tex_dma_wait(); texdma_finish(); } }   /* before any other texture-memory access */
static inline void vram_touch(uint32_t off, uint32_t len) {
    texdma_sync();
    uint32_t g = ++g_vram_gen, p1 = (off + len - 1u) >> 12;
    for (uint32_t p = off >> 12; p <= p1 && p < 2048u; p++) { if (g_vram_cow_any[p] && vram_cow) vram_cow(p); g_vram_page_gen[p] = g; }
}
/* ---- G2 DMA (channel 0 = sound chip): a started transfer finishes immediately ---- */
static uint32_t sr32(uint32_t p) { uint32_t v; memcpy(&v, sysreg + (p - 0x005F6000u), 4); return v; }
static int ta_inited;
static void vb_dbg(const char *what, uint32_t x);
/* real-time mode: after a list-end event, check for interrupts at the next function entry / loop back-edge instead of up to
   2^12 / 2^10 of them later (the game marks a frame "rendered" in that interrupt; a late delivery made it miss the refresh) */
void frame_mark(int what) __attribute__((weak));   /* Vita: per-frame timing (0 = STARTRENDER, 1 = first list end) */
volatile int g_work_win; unsigned long g_work_c0, g_work_calls, g_work_frames;   /* PC: guest calls made during the work window */   /* 1 from STARTRENDER until the next list end: the frame's own work (read by the Vita profiler) */
static unsigned irq_soon;
#define IRQ_SOON() (g_irq_div |= g_irq_mask_enter | g_irq_mask_back)
/* list end: deliver at the next check (build 65 did this for every ISTNRM event - DMA ends, render done, Maple, G2 - and the
   game dropped to single-digit frame rates; only the list end is safe so far) */
static void irq_raise_soon(void) { static int on = -1; if (on < 0) on = getenv("NO_IRQ_SOON") == NULL; if (on && rt_on()) { irq_soon = 64; IRQ_SOON(); } }
static void on_ta_eol(int list) {                                  /* the chip reports each finished list in ISTNRM: opaque 7, opaque mod 8, translucent 9, translucent mod 10, punch-through 21 */
    static const int bit[5] = { 7, 8, 9, 10, 21 };
    if (list < 0 || list > 4) return;
    vb_dbg("eol", (uint32_t)list); if (g_work_win) { g_work_calls += g_enter_count - g_work_c0; g_work_frames++; if (frame_mark) frame_mark(1); } g_work_win = 0;
    uint32_t s = sr32(0x005F6900u) | (1u << bit[list]); memcpy(sysreg + 0x900, &s, 4);
    irq_raise_soon();
}
static void ta_lazy(void) { if (!ta_inited) { ta_init(g_vram, sysreg); ta_eol_cb = on_ta_eol; ta_inited = 1; } }
/* ---- YUV converter (0x10800000): YUV420 macroblocks (U 64, V 64, Y 4x64 bytes = 16x16 pixels) become a YUV422 texture at TA_YUV_TEX_BASE ---- */
static uint32_t yuv_dest, yuv_x, yuv_y, yuv_xs, yuv_ys; static uint8_t yuv_buf[512]; static unsigned yuv_n, yuv_inited;
static void yuv_init(void) {
    uint32_t base = sr32(0x005F8148u), ctl = sr32(0x005F814Cu);
    yuv_dest = base & 0x7FFFF8u; yuv_xs = ((ctl & 0x3Fu) + 1u) * 16u; yuv_ys = (((ctl >> 8) & 0x3Fu) + 1u) * 16u;
    yuv_x = yuv_y = 0; yuv_n = 0; yuv_inited = 1;
    static unsigned shown; if (shown++ < 4) printf("  YUV converter: base %06X, %ux%u, ctrl %08X\n", yuv_dest, yuv_xs, yuv_ys, ctl);
}
static void yuv_block8(const uint8_t *uv, const uint8_t *y, uint32_t out) {      /* one 8x8 luma block with its 4x4 chroma -> YUYV pairs */
    for (int r = 0; r < 8; r += 2) {
        for (int x = 0; x < 8; x += 2) {
            uint8_t u = uv[0], v = uv[64];
            uint32_t o0 = out + (uint32_t)r * yuv_xs * 2u + (uint32_t)x * 2u, o1 = o0 + yuv_xs * 2u;
            uint8_t p0[4] = { u, y[0], v, y[1] }, p1[4] = { u, y[8], v, y[9] };
            vram_touch(o0 & 0x7FFFFFu, 4); vram_touch(o1 & 0x7FFFFFu, 4); memcpy(g_vram + (o0 & 0x7FFFFFu), p0, 4); memcpy(g_vram + (o1 & 0x7FFFFFu), p1, 4);
            uv += 1; y += 2;
        }
        y += 8; uv += 4;
    }
}
static void yuv_macroblock(const uint8_t *in) {
    uint32_t out = yuv_dest + yuv_x * 2u + yuv_y * yuv_xs * 2u;
    const uint8_t *uv = in, *y = in + 128;
    yuv_block8(uv + 0, y + 0, out);
    yuv_block8(uv + 4, y + 64, out + 16);
    yuv_block8(uv + 32, y + 128, out + yuv_xs * 16u);
    yuv_block8(uv + 36, y + 192, out + yuv_xs * 16u + 16);
    yuv_x += 16;
    if (yuv_x >= yuv_xs) { yuv_x = 0; yuv_y += 16;
        if (yuv_y >= yuv_ys) { yuv_y = 0; uint32_t s = sr32(0x005F6900u) | (1u << 6); memcpy(sysreg + 0x900, &s, 4); } }   /* ISTNRM bit 6: YUV conversion done */
}
static void yuv_feed(const uint8_t *d, unsigned len) {
    if (!yuv_inited) yuv_init();
    if ((sr32(0x005F814Cu) >> 16) & 1u) return;                       /* YUV422 input: not handled yet */
    while (len) { unsigned k = 384 - yuv_n; if (k > len) k = len; memcpy(yuv_buf + yuv_n, d, k); yuv_n += k; d += k; len -= k;
        if (yuv_n == 384) { yuv_macroblock(yuv_buf); yuv_n = 0; } }
}
/* ---- channel-2 DMA (RAM -> graphics chip): the game programs the CPU's DMAC, then starts it through SB_C2DST ---- */
static void texdma_finish(void) {
    texdma_pending = 0;
    memset(sysreg + 0x808, 0, 4); memset(sysreg + 0x804, 0, 4);
    uint32_t s = sr32(0x005F6900u) | (1u << 19); memcpy(sysreg + 0x900, &s, 4); irq_raise_soon();   /* ISTNRM bit 19: channel-2 DMA end */
}
static inline void texdma_poll(void) { if (texdma_pending && tex_dma_done()) texdma_finish(); }
uint64_t now_us(void) __attribute__((weak));   /* Vita: microsecond clock for the timings below */
unsigned long g_tadma_us, g_tadma_kb;   /* build 144: polygon-list DMAs (time on the game thread, KB) */
unsigned long g_texdma_n, g_texdma_bytes, g_texdma_us, g_texdma_cow, g_texdma_async, g_texdma_copied;
/* build 86: newlib's memcmp on the Vita compares byte by byte (2.7 ms per render for 192 KB in build 85): compare 64 bytes per step
   as 64-bit words (both pointers 8-byte aligned here: 4 KB pieces of 32-byte aligned DMAs), a byte compare only for a tail */
static int blk_differs(const uint8_t *a, const uint8_t *b, uint32_t n) {
    if (((uintptr_t)a | (uintptr_t)b) & 7u) return memcmp(a, b, n) != 0;
    const uint64_t *x = (const uint64_t *)a, *y = (const uint64_t *)b; uint32_t k = n / 64u;
    for (uint32_t i = 0; i < k; i++, x += 8, y += 8) {
        /* build 87: prefetch 256 bytes ahead on both sides: without it every 32-byte cache line waits the full memory latency
           (build 86 compared at only ~200 MB/s) */
        __builtin_prefetch(x + 32); __builtin_prefetch(x + 36); __builtin_prefetch(y + 32); __builtin_prefetch(y + 36);
        if ((x[0] ^ y[0]) | (x[1] ^ y[1]) | (x[2] ^ y[2]) | (x[3] ^ y[3]) | (x[4] ^ y[4]) | (x[5] ^ y[5]) | (x[6] ^ y[6]) | (x[7] ^ y[7])) return 1;
    }
    return (n & 63u) ? memcmp(a + 64u * k, b + 64u * k, n & 63u) != 0 : 0;
}
/* build 98: per 4 KB texture-memory page, the hash of what the channel-2 texture path last copied there and the page generation right
   after that copy (any other write to the page changes the generation and so forces a copy) */
static uint64_t th_hash[2048]; static uint32_t th_gen[2048]; static uint16_t th_len[2048]; static uint8_t th_valid[2048];
static inline uint64_t piece_hash(const uint8_t *p, uint32_t n) {   /* two independent 32-bit multiplicative lanes = 64 bits */
    uint32_t h1 = 0x9E3779B9u ^ n, h2 = 0x85EBCA6Bu; const uint32_t *w = (const uint32_t *)p; uint32_t k = n / 4u, i = 0;
    for (; i + 8u <= k; i += 8u) { __builtin_prefetch(w + i + 64);
        h1 = (h1 ^ w[i]) * 0x01000193u; h2 = (h2 ^ w[i + 1]) * 0xC2B2AE35u; h1 = (h1 ^ w[i + 2]) * 0x01000193u; h2 = (h2 ^ w[i + 3]) * 0xC2B2AE35u;
        h1 = (h1 ^ w[i + 4]) * 0x01000193u; h2 = (h2 ^ w[i + 5]) * 0xC2B2AE35u; h1 = (h1 ^ w[i + 6]) * 0x01000193u; h2 = (h2 ^ w[i + 7]) * 0xC2B2AE35u;
        h1 ^= h1 >> 15; h2 ^= h2 >> 13; }
    for (; i < k; i++) h1 = (h1 ^ w[i]) * 0x01000193u ^ (h2 = h2 * 0xC2B2AE35u + w[i]);
    for (uint32_t b = 4u * k; b < n; b++) h2 = (h2 ^ p[b]) * 0xC2B2AE35u;
    return ((uint64_t)h1 << 32) | h2;
}
static int texdma_hash_on(void) {   /* on unless env TEXDMA_NOHASH (PC) or ux0:data/wpd/texdma_nohash.txt (Vita) */
    static int on = -1;
    if (on < 0) { on = getenv("TEXDMA_NOHASH") == NULL;
#ifdef __vita__
        { FILE *f = fopen("ux0:data/wpd/texdma_nohash.txt", "r"); if (f) { on = 0; fclose(f); } }
#endif
    }
    return on;
}
static int texdma_cmp_on(void) {   /* build 89: off by default (the comparison cost 0.9 ms per render on the game thread, the plain copy
                                      0.65); on with env TEXDMA_CMP (PC) or ux0:data/wpd/texdma_cmp.txt (Vita) */
    static int on = -1;
    if (on < 0) { on = getenv("TEXDMA_CMP") != NULL;
#ifdef __vita__
        { FILE *f = fopen("ux0:data/wpd/texdma_cmp.txt", "r"); if (f) { on = 1; fclose(f); } }
#endif
    }
    return on;
}   /* texture-memory DMAs and bytes (printed with the Vita profile) */
static void ta_batch_flush(void);   /* build 148 (below) */
static void ch2_dma(void) {
    texdma_sync();                                           /* one channel-2 transfer at a time, in order */
    uint32_t dst = sr32(0x005F6800u) & 0x1FFFFFFFu, len = sr32(0x005F6804u) & 0x00FFFFFFu, src;
    memcpy(&src, dmac + 0x20, 4); src &= 0x1FFFFFFFu;                                  /* SAR2 */
    static unsigned n; const char *what = "ignored";
    if (dst >= 0x10000000u && dst < 0x10800000u) {
        g_ta_words += len / 4; what = "polygon FIFO (decoded)";
        if ((src & 0x1C000000u) == 0x0C000000u && (src & RAM_MASK) + len <= 0x1000000u) { uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000002u; ta_batch_flush(); ta_lazy(); vb_dbg("dma", len >> 5); { uint64_t d0_ = now_us ? now_us() : 0; ta_submit((const uint32_t *)(g_ram + (src & RAM_MASK)), len / 4); if (now_us) g_tadma_us += now_us() - d0_; g_tadma_kb += len >> 10; } vb_dbg("dmaend", len >> 5); g_cur_fn = sv_; }
    }
    else if (dst >= 0x10800000u && dst < 0x11000000u && (src & 0x1C000000u) == 0x0C000000u && (src & RAM_MASK) + len <= 0x1000000u) {
        yuv_feed(g_ram + (src & RAM_MASK), len); what = "YUV converter";
    }
    else if (((dst >= 0x04000000u && dst < 0x04800000u) || (dst >= 0x05000000u && dst < 0x05800000u) || (dst >= 0x11000000u && dst < 0x12000000u)) && (src & 0x1C000000u) == 0x0C000000u) {
        uint32_t so = src & RAM_MASK, dof = dst & 0x7FFFFFu;
        uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000004u;                                  /* profiler: texture-memory DMA copy */
        { extern unsigned long g_texdma_n, g_texdma_bytes; g_texdma_n++; g_texdma_bytes += len; }
        uint64_t tdma0_ = now_us ? now_us() : 0; uint32_t tpg0_ = 0; { extern unsigned long ta_cow_game_pages __attribute__((weak)); if (&ta_cow_game_pages) tpg0_ = (uint32_t)ta_cow_game_pages; }
        if (so + len <= 0x1000000u && dof + len <= 0x800000u) {
            if ((dst & 0x1F000000u) == 0x05000000u) for (uint32_t i = 0; i < len; i += 4) { vram_touch(vram_off(dst + i), 4); memcpy(g_vram + vram_off(dst + i), g_ram + so + i, 4); }   /* 32-bit view */
            else if (texdma_hash_on() && !(dof & 4095u)) {   /* build 98: skip 4 KB pieces whose source hash matches what this path last
                                             wrote there (and nothing else wrote the page since): only the source is read */
                for (uint32_t o = 0; o < len; o += 4096u) { uint32_t n = len - o < 4096u ? len - o : 4096u, pg = (dof + o) >> 12;
                    uint64_t h = piece_hash(g_ram + so + o, n);
                    if (pg < 2048u && th_valid[pg] && th_gen[pg] == g_vram_page_gen[pg] && th_hash[pg] == h && th_len[pg] == n) continue;
                    vram_touch(dof + o, n); memcpy(g_vram + dof + o, g_ram + so + o, n);
                    { extern unsigned long g_texdma_copied; g_texdma_copied += n; }
                    if (pg < 2048u) { th_hash[pg] = h; th_len[pg] = (uint16_t)n; th_gen[pg] = g_vram_page_gen[pg]; th_valid[pg] = 1; } }
            }
            else if (texdma_cmp_on()) {   /* build 85: ~92% of these DMAs re-send what texture memory already holds (bench84) -> compare
                                             4 KB at a time and copy (and mark for the texture snapshot) only the pieces that differ */
                for (uint32_t o = 0; o < len; o += 4096u) { uint32_t n = len - o < 4096u ? len - o : 4096u;
                    if (blk_differs(g_vram + dof + o, g_ram + so + o, n)) { vram_touch(dof + o, n); copy_pf(g_vram + dof + o, g_ram + so + o, n); extern unsigned long g_texdma_copied; g_texdma_copied += n; } }
            }
            else { vram_touch(dof, len);
                if (len >= 4096u && tex_dma_async && tex_dma_async(g_vram + dof, g_ram + so, len)) {   /* copy on the copier's core; end reported later */
                    texdma_pending = 1; extern unsigned long g_texdma_async; g_texdma_async++;
                    if (now_us) { extern unsigned long g_texdma_us; g_texdma_us += now_us() - tdma0_; }
                    g_cur_fn = sv_; return; }
                if (fast_memcpy) fast_memcpy(g_vram + dof, g_ram + so, len); else memcpy(g_vram + dof, g_ram + so, len); }
            what = "texture memory (copied)"; }
        if (now_us) { extern unsigned long g_texdma_us, g_texdma_cow; extern unsigned long ta_cow_game_pages __attribute__((weak)); g_texdma_us += now_us() - tdma0_; if (&ta_cow_game_pages) g_texdma_cow += (uint32_t)ta_cow_game_pages - tpg0_; }
        g_cur_fn = sv_;
    }
    if (n++ < 12) printf("  CH2 DMA: RAM %08X -> %08X, %u bytes: %s\n", src, dst, len, what);
    memset(sysreg + 0x808, 0, 4); memset(sysreg + 0x804, 0, 4);                       /* transfer done: busy flag and remaining length cleared */
    uint32_t s = sr32(0x005F6900u) | (1u << 19); memcpy(sysreg + 0x900, &s, 4); { static int on19 = -1; if (on19 < 0) on19 = getenv("NO_IRQ_SOON_DMA") == NULL; if (on19) irq_raise_soon(); }   /* the game queues DMA jobs (8C192E20) and starts the next one in this interrupt: deliver it at once */       /* ISTNRM bit 19: channel-2 DMA end */
}
/* ---- Maple bus (controllers): one standard pad in port A; button presses come from the PAD_SCRIPT environment variable ---- */
/* PAD_SCRIPT="300:start:10,500:a" = at render 300 hold START for 10 renders, at render 500 press A (default length 6). Buttons: a b x y start up down left right */
uint16_t host_pad(uint8_t *ltrig, uint8_t *rtrig) __attribute__((weak));
void host_stick(uint8_t *x, uint8_t *y) __attribute__((weak));   /* host analog stick for the Dreamcast stick (0..255, 128 = centre) */   /* host controller: pressed Dreamcast buttons (bit set = pressed) and triggers */
static uint8_t pad_ltrig, pad_rtrig;                     /* analog triggers L / R of the latest condition read (0 released .. 255 fully pressed) */
static uint16_t pad_buttons(void) {                      /* Dreamcast buttons are active-low: a clear bit means pressed */
    static int parsed, n; static struct { unsigned at, len; uint32_t mask; } ev[64];   /* mask bits 16/17: L / R trigger */
    if (!parsed) {
        parsed = 1; const char *s = getenv("PAD_SCRIPT");
        while (s && *s && n < 64) {
            unsigned at = 0, len = 6; char name[16] = {0}; int k = 0, used = 0;
            if (sscanf(s, "%u:%15[a-z]%n", &at, name, &used) >= 2) {
                s += used; if (*s == ':') { s++; len = (unsigned)strtoul(s, (char **)&s, 10); }
                uint32_t m = 0; static const struct { const char *nm; uint32_t b; } t[] = { {"c",1},{"b",2},{"a",4},{"start",8},{"up",16},{"down",32},{"left",64},{"right",128},{"z",256},{"y",512},{"x",1024},{"l",0x10000u},{"r",0x20000u} };
                for (k = 0; k < 13; k++) if (!strcmp(name, t[k].nm)) m = t[k].b;
                ev[n].at = at; ev[n].len = len; ev[n].mask = m; n++;
            } else break;
            while (*s == ',') s++;
        }
    }
    unsigned fr = ta_frame_count(); uint32_t sp = 0;
    for (int i = 0; i < n; i++) if (fr >= ev[i].at && fr < ev[i].at + ev[i].len) sp |= ev[i].mask;
    uint16_t pressed = (uint16_t)sp; uint8_t lt = (sp & 0x10000u) ? 255 : 0, rt = (sp & 0x20000u) ? 255 : 0;
    if (host_pad) { uint8_t l = 0, r = 0; static int script_off; uint16_t m = host_pad(&l, &r);
        if ((m || l || r) && !script_off) { script_off = 1; printf("  a real button was pressed: scripted presses off\n"); }   /* the player took over */
        if (script_off) { pressed = m; lt = l; rt = r; } else { pressed |= m; if (l > lt) lt = l; if (r > rt) rt = r; } }
    pad_ltrig = lt; pad_rtrig = rt;
    return (uint16_t)~pressed;
}
/* ---- Visual Memory unit in port A, slot 1 (Maple address 0x01): 128 KB storage kept in a file (WPD_VMU, default vmu_A1.bin;
   the same raw 128 KB layout as Flycast's vmu_save_A1.bin). A missing file starts as a freshly formatted card. Storage commands
   follow the Dreamcast Maple protocol: 10 media info, 11 block read, 12 block write (4 phases of 128 bytes), 13 write complete;
   LCD and clock writes are accepted and ignored. Off unless VMU_ON=1: with the card present the game's Memory Card menu
   deadlocks (frame wait with SR.IMASK=15 inside an interrupt handler; see STATUS.md). ---- */
#define VMU_SIZE 0x20000u
static uint8_t vmu[VMU_SIZE]; static int vmu_state;          /* 0 = not loaded yet, 1 = ready */
static FILE *vmu_f; static unsigned vmu_writes;
static void vmu_format(void) {
    memset(vmu, 0, VMU_SIZE);
    uint8_t *root = vmu + 255 * 512; uint16_t *fat = (uint16_t *)(vmu + 254 * 512);
    memset(root, 0x55, 16);
    root[0x40] = 0xFF; root[0x44] = 0xFF;                       /* total size 255, system area at block 255 (as the media info) */
    static const uint8_t ts[8] = {0x20, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x05};   /* BCD 2000-01-01 00:00:00, Saturday */
    memcpy(root + 0x30, ts, 8);
    root[0x46] = 254; root[0x48] = 1; root[0x4A] = 253; root[0x4C] = 13; root[0x50] = 200;
    for (int b = 0; b < 256; b++) fat[b] = 0xFFFCu;              /* free */
    fat[255] = 0xFFFAu; fat[254] = 0xFFFAu;                     /* root, FAT */
    for (int b = 253; b > 241; b--) fat[b] = (uint16_t)(b - 1); /* directory chain 253 -> 241 */
    fat[241] = 0xFFFAu;
}
static const char *vmu_path(void) { const char *p = getenv("WPD_VMU"); return p ? p : "vmu_A1.bin"; }
static void vmu_load(void) {
    if (vmu_state) return;
    vmu_state = 1;
    FILE *f = fopen(vmu_path(), "rb");
    if (f && fread(vmu, 1, VMU_SIZE, f) == VMU_SIZE) { fclose(f); fprintf(stderr, "  memory card A1: %s\n", vmu_path()); }
    else {
        if (f) fclose(f);
        vmu_format(); fprintf(stderr, "  memory card A1: new formatted card %s\n", vmu_path());
        f = fopen(vmu_path(), "wb"); if (f) { fwrite(vmu, 1, VMU_SIZE, f); fclose(f); }
    }
    vmu_f = fopen(vmu_path(), "r+b");
}
static void vmu_save(uint32_t off, uint32_t len) {
    if (!vmu_f) vmu_f = fopen(vmu_path(), "r+b");
    if (!vmu_f) { if (vmu_writes++ < 3) fprintf(stderr, "  memory card A1: cannot write %s\n", vmu_path()); return; }
    fseek(vmu_f, (long)off, SEEK_SET); fwrite(vmu + off, 1, len, vmu_f); fflush(vmu_f);
}
static inline uint32_t bswap32_(uint32_t v) { return (v >> 24) | ((v >> 8) & 0xFF00u) | ((v << 8) & 0xFF0000u) | (v << 24); }
/* r = reply buffer, d = request data words (after the frame word), n = their count; returns the reply frame word */
static uint32_t vmu_request(unsigned op, uint32_t from, uint32_t *r, const uint32_t *d, unsigned n) {
    uint32_t hdr = (from << 8) | (0x01u << 16);
    vmu_load();
    switch (op) {
    case 1: case 2: {                                              /* device information */
        r[1] = 0x0E000000u;                                        /* storage | LCD | clock */
        r[2] = 0x403F7E7Eu; r[3] = 0x00100500u; r[4] = 0x00410F00u;  /* function data: clock, LCD, storage */
        uint8_t *b = (uint8_t *)&r[5]; b[0] = 0xFF; b[1] = 0;      /* area code, connector direction */
        memset(b + 2, ' ', 30); memcpy(b + 2, "Visual Memory", 13);
        memset(b + 32, ' ', 60); memcpy(b + 32, "Produced By or Under License From SEGA ENTERPRISES,LTD.", 55);
        b[92] = 0x7C; b[93] = 0x00; b[94] = 0x82; b[95] = 0x00;    /* standby / max current */
        return 5u | hdr | (28u << 24); }
    case 10: {                                                     /* get media info */
        if (n < 1 || d[0] != 0x02000000u) return 0xFFu | hdr;    /* 0xFF: function not supported */
        r[1] = 0x02000000u;
        uint16_t *h = (uint16_t *)&r[2];
        h[0] = 0xFF; h[1] = 0; h[2] = 0xFF; h[3] = 0xFE; h[4] = 1; h[5] = 0xFD; h[6] = 13; h[7] = 0; h[8] = 0xC8; h[9] = 0x1F; h[10] = 0; h[11] = 0;
        return 8u | hdr | (7u << 24); }
    case 11: {                                                     /* block read */
        if (n < 2 || d[0] != 0x02000000u) return 0xFFu | hdr;
        uint32_t blk = bswap32_(d[1]) & 0xFFFFu; if (blk > 255) blk = 255;
        { static unsigned nr; if (nr++ < 400) fprintf(stderr, "  memory card A1: read block %u\n", (unsigned)blk); }
        r[1] = 0x02000000u; r[2] = d[1]; memcpy(&r[3], vmu + blk * 512, 512);
        return 8u | hdr | (130u << 24); }
    case 12: {                                                     /* block write: one phase of 128 bytes (LCD frames ignored) */
        if (n < 2) return 0xFCu | hdr;
        if (d[0] == 0x02000000u) {
            uint32_t a = bswap32_(d[1]), blk = a & 0xFFFFu, ph = (a >> 16) & 0xFFu, len = (n - 2) * 4u, off = blk * 512u + ph * 128u;
            if (blk <= 255 && off + len <= VMU_SIZE) { memcpy(vmu + off, &d[2], len); vmu_save(off, len); }
            if (vmu_writes++ < 2000) fprintf(stderr, "  memory card A1: write block %u phase %u (%u bytes)\n", blk, ph, len);
        }
        return 7u | hdr; }                                         /* device reply (OK) */
    case 13: case 14: return 7u | hdr;                             /* write complete / set condition (clock, LCD) */
    case 9: {                                                      /* get condition: only the clock answers */
        if (n >= 1 && d[0] == 0x08000000u) { r[1] = 0x08000000u; r[2] = 0; r[3] = 0; return 8u | hdr | (3u << 24); }
        return 0xFFu | hdr; }
    default: return 0xFEu | hdr;                                   /* unknown request */
    }
}
static unsigned maple_runs;
static void maple_dma(void) {
    uint32_t list = sr32(0x005F6C04u) & 0x1FFFFFFFu;
    if ((list & 0x1C000000u) != 0x0C000000u) return;
    uint32_t *w = (uint32_t *)(g_ram + (list & RAM_MASK)); unsigned guard = 0;
    static int vmu_off = -1; if (vmu_off < 0) { vmu_off = getenv("VMU_ON") == NULL; fprintf(stderr, "  memory card A1: %s\n", vmu_off ? "off" : "on"); }   /* experimental: the Memory Card menu deadlocks with the card present (2026-12-08) */
    uint32_t pad_addr = vmu_off ? 0x20u : 0x21u;                   /* controller address with the "sub-unit 1 present" bit */
    { static int dat = -2; static unsigned dn; if (dat == -2) dat = getenv("MAPLE_DUMP_AT") ? atoi(getenv("MAPLE_DUMP_AT")) : -1;
      if (dat >= 0 && ta_frame_count() >= (unsigned)dat && dn < 6) { dn++; printf("  maple list %08X at render %u:", list, ta_frame_count()); for (int i = 0; i < 24; i++) printf(" %08X", w[i]); printf("\n"); } }
    for (;;) {
        if (((w[0] >> 8) & 7u) == 7u) {                                          /* pattern 7 = NOP: a one-word entry */
            if ((w[0] & 0x80000000u) || ++guard > 64) break;
            w += 1; continue;
        }
        uint32_t h = w[0], recv = w[1] & 0x1FFFFFFFu, fr = w[2];
        unsigned port = (h >> 16) & 3, len = h & 0xFF, op = fr & 0xFF, to = (fr >> 8) & 0x3F, from = (fr >> 16) & 0xFF;
        uint32_t *r = (uint32_t *)(g_ram + (recv & RAM_MASK));
        { static int ml = -1; static unsigned mn; if (ml < 0) ml = getenv("MAPLE_LOG") != NULL;
          if (ml && mn < 400 && to != 0x20) { mn++; printf("  maple: port %u op %u to %02X from %02X len %u | raw %08X %08X %08X %08X %08X\n", port, op, to, from, len, h, w[1], fr, w[3], w[4]); } }
        if (port != 0) r[0] = 0xFFFFFFFFu;                                       /* nothing plugged in */
        else if (to == 0x01) { r[0] = vmu_off ? 0xFFFFFFFFu : vmu_request(op, from, r, &w[3], len);   /* port A slot 1: memory card */
            static unsigned on_; if (!vmu_off && op != 11 && op != 12 && on_++ < 300) fprintf(stderr, "  memory card A1: op %u len %u data %08X %08X reply %08X %08X\n", op, len, len > 0 ? w[3] : 0, len > 1 ? w[4] : 0, r[0], r[1]); }
        else if (to != 0x20 && to != 0x00) r[0] = 0xFFFFFFFFu;                   /* other slots: empty */
        else if (op == 1 || op == 2) {                                           /* request device information / all status */
            r[0] = 5u | (from << 8) | (pad_addr << 16) | (28u << 24);
            r[1] = 0x01000000u; r[2] = 0xFE060F00u; r[3] = 0; r[4] = 0; r[5] = 0xFF;
            memset(&r[6], ' ', 30); memcpy(&r[6], "Dreamcast Controller", 20);
            memset((char *)&r[6] + 30, ' ', 60); memcpy((char *)&r[6] + 30, "Produced By or Under License From SEGA ENTERPRISES,LTD.", 55);
            r[27] = 0x01AE | (0x01F4u << 16);
        } else if (op == 9) {                                                    /* get condition (button state) */
            r[0] = 8u | (from << 8) | (pad_addr << 16) | (3u << 24);
            r[1] = 0x01000000u; r[2] = (uint32_t)pad_buttons(); r[2] |= ((uint32_t)pad_rtrig << 16) | ((uint32_t)pad_ltrig << 24); r[3] = 0x80808080u; if (host_stick) { uint8_t sx = 128, sy = 128; host_stick(&sx, &sy); r[3] = 0x80800000u | ((uint32_t)sy << 8) | sx; }   /* condition: buttons, R trigger, L trigger, then the stick x, y (second stick centred) */
        } else r[0] = 0xFFFFFFFEu;                                               /* unsupported request */
        if ((h & 0x80000000u) || ++guard > 64) break;
        w += 3 + len;
    }
    if (maple_runs++ < 3) printf("  Maple DMA #%u: command list at %08X\n", maple_runs, list);
    memset(sysreg + 0xC18, 0, 4);                                                 /* MDST: done */
    uint32_t s = sr32(0x005F6900u) | (1u << 12); memcpy(sysreg + 0x900, &s, 4);  /* ISTNRM bit 12: Maple DMA end */
}
/* optional widescreen: the game's horizontal 3D scale at 8C1A39C0 (1.0) set to 0.75 at every vblank, as the cheat device does
   (Flycast widescreen chart, Fire Pro Wrestling D JP: 021A39C0 3F400000). Off by default (4:3); the Vita reads ux0:data/wpd/widescreen.txt. */
int g_widescreen;
#ifndef __vita__
/* build 164 (PC): with AICA_ON=1 the sound chip runs at every vblank (735 samples = 1/60 s), written to AICA_WAV if set */
static void aica_pc_vblank(void) {
    static FILE *w; static int init; static unsigned long frames;
    if (!init) { init = 1; const char *p = getenv("AICA_WAV"); if (p) { w = fopen(p, "wb"); if (w) { uint8_t h[44] = {0}; fwrite(h, 1, 44, w); } } }
    int16_t buf[735 * 2]; aica_render(buf, 735); frames += 735;
    if (w) { fwrite(buf, 4, 735, w); if ((frames % (44100u * 5u)) < 735u) {   /* keep the header valid every ~5 s */
        long len = (long)frames * 4; uint8_t h[44]; memcpy(h, "RIFF", 4); uint32_t x = (uint32_t)(36 + len); memcpy(h + 4, &x, 4); memcpy(h + 8, "WAVEfmt ", 8);
        x = 16; memcpy(h + 16, &x, 4); uint16_t y = 1; memcpy(h + 20, &y, 2); y = 2; memcpy(h + 22, &y, 2); x = 44100; memcpy(h + 24, &x, 4); x = 44100 * 4; memcpy(h + 28, &x, 4);
        y = 4; memcpy(h + 32, &y, 2); y = 16; memcpy(h + 34, &y, 2); memcpy(h + 36, "data", 4); x = (uint32_t)len; memcpy(h + 40, &x, 4);
        long pos = ftell(w); fseek(w, 0, SEEK_SET); fwrite(h, 1, 44, w); fseek(w, pos, SEEK_SET); fflush(w); } }
    if (frames % (44100u * 10u) < 735u) { char d_[256]; aica_debug(d_, sizeof d_); printf("  AICA: %lu s, key-ons %lu, ARM instructions %lu, most voices at once %lu | %s\n", frames / 44100u, g_aica_keyons, g_aica_arm_instr, g_aica_active_max, d_); }
}
#endif
static void maple_vblank(void) {                                                  /* the game usually starts Maple DMA on vblank (MDTSEL bit 0) */
#ifndef __vita__
    if (aica_pc_on()) aica_pc_vblank();
#endif
    { static int ws_was; if (g_widescreen) { uint32_t v = 0x3F400000u; memcpy(g_ram + 0x1A39C0u, &v, 4); }
      else if (ws_was) { uint32_t v = 0x3F800000u; memcpy(g_ram + 0x1A39C0u, &v, 4); }   /* build 193: switched back to 4:3 -> the game's 1.0 */
      ws_was = g_widescreen; }
    if ((sr32(0x005F6C14u) & 1u) && (sr32(0x005F6C10u) & 1u)) maple_dma();
}
static void g2_dma(int ch) {
    uint32_t b = 0x005F7800u + 0x20u * (uint32_t)ch;
    uint32_t tag = sr32(b), star = sr32(b + 4), len = sr32(b + 8) & 0x7FFFFFFFu, dir = sr32(b + 12) & 1u;
    uint32_t tp = tag & 0x1FFFFFFFu, done = 0;
    static unsigned n;
    if (tp >= 0x00800000u && tp < 0x00A00000u && (star & 0x1C000000u) == 0x0C000000u) {
        uint32_t ao = tp - 0x00800000u, ro = star & RAM_MASK;
        if (ao + len <= 0x200000u && ro + len <= 0x1000000u) {
            if (dir == 0) memcpy(g_aram + ao, g_ram + ro, len); else memcpy(g_ram + ro, g_aram + ao, len);
            done = len;
        }
    }
    if (n++ < 20) printf("  G2 DMA ch%d %s: sound-chip address %08X <-> RAM %08X, %u bytes (%s)\n", ch, dir ? "to RAM" : "to chip", tag, star, len, done ? "done" : "IGNORED");
    memset(sysreg + (b + 0x18 - 0x005F6000u), 0, 4);        /* transfer complete: clear the start/busy bit */
    { uint32_t s = sr32(0x005F6900u) | (1u << (15 + ch)); memcpy(sysreg + 0x900, &s, 4); }   /* ISTNRM bit 15+ch: G2 DMA end (15 = sound chip) */
}
static uint32_t hw_read(uint32_t a, int size) {
    ta_batch_flush();
    g_hw_reads++; rd_region[(a & 0x1FFFFFFFu) >> 20]++;
    hw_count(a, 0);
    if (g_hw_reads > g_stall_limit) stall();
    uint32_t p = phys(a), v = 0;
    if ((a & 0xFC000000u) == 0xE0000000u) return sq[(a >> 5) & 1][(a >> 2) & 7];
    if (a >= 0xFFA00000u && a < 0xFFA00050u) { memcpy(&v, dmac + (a & 0xFF), size); return v; }
    if (a >= 0xFFD80000u && a < 0xFFD80030u) return tmu_read(a);
    if (a >= 0xFF000000u && a < 0xFF100000u) { memcpy(&v, onchip + (a & 0xFFFFF), size); return v; }
    if (p >= 0x005F6000u && p < 0x005FA000u) {
        if (p == 0x005F8000u) return 0x17FD11DBu;                 /* PVR core ID */
        if (p == 0x005F8004u) return 0x11u;                       /* PVR revision */
        if (p == 0x005F689Cu) return 0x0Bu;                       /* SB_SBREV: system bus revision of a retail console (0 = early dev hardware: the game then uses dev-kit video memory rules) */
        if (p == 0x005F6900u) {                                    /* ISTNRM: a polling game sees a vblank-in event every 2048 polls */
            static unsigned polls;
            if ((++polls & 0x7FFu) == 0) { uint32_t s = sr32(p) | 8u; memcpy(sysreg + (p - 0x005F6000u), &s, 4); }
        }
        if (p == 0x005F810Cu) {                                    /* SPG_STATUS: fake scanline counter */
            unsigned cnt = spg_reads++, line = (cnt / 6) % 525;
            return line | (line >= 480 ? (1u << 11) : 0u) | (line < 3 ? (1u << 13) : 0u) | (((cnt / 6 / 525) & 1u) << 10);
        }
        memcpy(&v, sysreg + (p - 0x005F6000u), size); return v;
    }
    if (p == 0x00710000u || p == 0x00710004u) return rtc_now(p == 0x00710000u);   /* real-time clock (seconds since 1950) */
    if (p >= 0x00700000u && p < 0x00711000u) { if (g_aica_on || aica_pc_on()) return aica_sh4_read(p - 0x00700000u, size); memcpy(&v, aicareg + (p - 0x00700000u), size); return v; }
    if ((g_aica_on || aica_pc_on()) && p >= 0x00800000u && p < 0x00A00000u) { memcpy(&v, g_aram + (p - 0x00800000u), size); return v; }   /* build 164: the real sound program answers */
    if (p == 0x00812418u) { static uint32_t heartbeat; return ++heartbeat; }   /* stand-in for the sound program's tick counter (the game waits for it to reach 10) */
    if (p == 0x008000F8u) return 0x43455845u;                                  /* 'EXEC': the sound program announcing that it is running */
    if ((p & ~3u) == 0x00812400u) {   /* command mailbox flag (sound library [base+0x8C] = 0x12400): the game sets byte 0 to 1 after sending a block of
                                         sound commands and the sound program clears it when done. Nothing runs that program, so it stayed 1, every
                                         later flush was refused (0x0B000003), the 256-entry command queue filled and the next MIDI call failed
                                         ("MIDI FADE ERROR" screen). Always report it as consumed. */
        uint8_t t[4]; memcpy(t, g_aram + 0x12400u, 4); t[0] = 0; memcpy(&v, t + (p & 3u), size); return v; }
    if (p >= 0x00800000u && p < 0x00A00000u) { memcpy(&v, g_aram + (p - 0x00800000u), size); return v; }
    if ((p >= 0x04000000u && p < 0x04800000u) || (p >= 0x05000000u && p < 0x05800000u)) { texdma_sync(); memcpy(&v, g_vram + vram_off(p), size); return v; }
    return 0;
}
static void vb_dbg(const char *what, uint32_t x);
static uint64_t rdone_at; static int rdone_delay(void); static void rdone_raise(void);   /* build 108 (below) */
static void hw_write(uint32_t a, uint32_t v, int size);
/* build 148: polygon-port blocks are collected (up to 64) and handed to the decoder ring in one bulk ta_submit. The batch is
   flushed before anything that could observe or reorder the stream: every hardware register read or write (list starts, frame
   start, status reads), every interrupt check, every list DMA. Same words in the same order; a list end in the data sets its
   status bit at the flush, which happens at the latest at the next interrupt check - where it was delivered before too.
   ux0:data/wpd/tabatch_off.txt (or TA_BATCH_OFF) turns it off. */
static uint32_t tab_w[64 * 8] __attribute__((aligned(32))); static unsigned tab_n; static int tab_on = -1;
static void ta_batch_flush(void) {
    if (!tab_n) return;
    uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000002u; unsigned n = tab_n; tab_n = 0; ta_lazy(); ta_submit(tab_w, n * 8u); g_cur_fn = sv_;
}
static int ta_batch_enabled(void) {
    if (tab_on < 0) { tab_on = getenv("TA_BATCH_OFF") == NULL;
#ifdef __vita__
        { FILE *f = fopen("ux0:data/wpd/tabatch_off.txt", "r"); if (f) { tab_on = 0; fclose(f); } }
#endif
    }
    return tab_on;
}
static inline void ta_batch_put8(const uint32_t *w) {
    if (!ta_batch_enabled()) { uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000002u; ta_lazy(); ta_submit8(w); g_cur_fn = sv_; return; }
    memcpy(tab_w + 8u * tab_n, w, 32); if (++tab_n == 64u) ta_batch_flush();
}
static void sq_flush(uint32_t a) {
    uint32_t qacr; memcpy(&qacr, onchip + 0x38 + 4 * ((a >> 5) & 1), 4);
    uint32_t dst = ((qacr & 0x1C) << 24) | (a & 0x03FFFFE0u);
    g_sq_flushes++;
    if (dst >= 0x10000000u && dst < 0x10800000u) { ta_batch_put8(sq[(a >> 5) & 1]); g_ta_words += 8; return; }
    if (dst >= 0x10800000u && dst < 0x11000000u) { yuv_feed((const uint8_t *)sq[(a >> 5) & 1], 32); return; }
    if (dst >= 0x11000000u && dst < 0x12000000u) { vram_touch(dst & 0x7FFFE0u, 32); memcpy(g_vram + (dst & 0x7FFFE0u), sq[(a >> 5) & 1], 32); return; }   /* texture path (64-bit) */
    if ((dst & 0x1C000000u) == 0x0C000000u) { memcpy(g_ram + (dst & RAM_MASK), sq[(a >> 5) & 1], 32); return; }   /* build 130: main RAM (the game's translucent
                                         polygon buffer) in one copy - the same 8 words the loop below would store one at a time */
    for (int i = 0; i < 8; i++) {
        uint32_t w = sq[(a >> 5) & 1][i], p = dst + 4 * i;
        if (p >= 0x10000000u && p < 0x10800000u) g_ta_words++;                              /* TA FIFO */
        else if ((p >= 0x04000000u && p < 0x04800000u) || (p >= 0x05000000u && p < 0x05800000u))
            { vram_touch(vram_off(p), 4); memcpy(g_vram + vram_off(p), &w, 4); }           /* texture RAM */
        else if ((p & 0x1C000000u) == 0x0C000000u) memcpy(g_ram + (p & RAM_MASK), &w, 4);       /* main RAM (QACR area 3): the game buffers translucent polygons here, then DMAs them to the TA */
        else if (p < 0x01000000u) hw_write(p, w, 4);                                       /* registers, palette RAM, sound RAM */
        else if (p < 0x20000000u) { /* other targets: ignored in the harness */ }
    }
}
void sh4_sq_flush(uint32_t a) { sq_flush(a); }
/* native strip senders: 1 if every store-queue block from a0 to a1 (both queues) goes to the polygon port, so the sender may hand
   its blocks straight to sh4_ta_put8 instead of writing the queue word by word and flushing it */
int sh4_sq_ta_range(uint32_t a0, uint32_t a1) {
    if ((a0 & 0xFC000000u) != 0xE0000000u || (a1 & 0xFC000000u) != 0xE0000000u || a1 < a0) return 0;
    for (int q = 0; q < 2; q++) { uint32_t qacr; memcpy(&qacr, onchip + 0x38 + 4 * q, 4); if (((qacr & 0x1C) << 24) != 0x10000000u) return 0; }
    return (a0 & 0x03FFFFE0u) < 0x00800000u && (a1 & 0x03FFFFE0u) < 0x00800000u;
}
/* build 139: 1 if every store-queue block from a0 to a1 (both queues) goes to main RAM (QACR area 3, the game's translucent polygon
   buffer); b[q] = the RAM area base of queue q. A native sender may then write its block straight to RAM, as sq_flush would. */
int sh4_sq_ram_bases(uint32_t a0, uint32_t a1, uint32_t *b) {
    if ((a0 & 0xFC000000u) != 0xE0000000u || (a1 & 0xFC000000u) != 0xE0000000u || a1 < a0) return 0;
    for (int q = 0; q < 2; q++) { uint32_t qacr; memcpy(&qacr, onchip + 0x38 + 4 * q, 4); if ((qacr & 0x1Cu) != 0x0Cu) return 0; b[q] = (qacr & 0x1Cu) << 24; }
    return 1;
}
/* native block copies: a 32-byte block to the 64-bit texture-memory view in one step (page marked once, one copy); 0 = not that case */
/* build 127: len bytes (a multiple of 32) to the 64-bit texture-memory view in one step: the pages marked once, one copy.
   Same final texture memory as len/32 calls of sh4_vram_put32; 0 = not that case (nothing done) */
int sh4_vram_putn(uint32_t a, const uint8_t *src, uint32_t len) {
    uint32_t p = a & 0x1FFFFFFFu;
    if (p < 0x04000000u || (p & 31u) || (len & 31u) || p + len > 0x04800000u || p + len < p) return 0;
    uint32_t off = p & 0x7FFFFFu; vram_touch(off, len); memcpy(g_vram + off, src, len); g_hw_writes += len / 4u; return 1;
}
/* build 170: n 32-bit writes w[0..n-1] to a, a+4, ... in one texture-memory view (64-bit 0x04xxxxxx or 32-bit 0x05xxxxxx, not
   crossing its end): the same texture memory, write counts and copy-on-write copies as n hw_write(.., 4) calls; the pages are
   marked once (one generation number instead of n). 0 = not that case (nothing done). */
int sh4_vram_w32n(uint32_t a, const uint32_t *w, uint32_t n) {
    uint32_t p = phys(a), e = p + 4u * n;
    if (!n || (a & 3u) || n > 0x100000u) return 0;
    if (!((p >= 0x04000000u && e <= 0x04800000u) || (p >= 0x05000000u && e <= 0x05800000u))) return 0;
    if ((p >> 20) != ((e - 4u) >> 20)) return 0;                     /* one wr_region counter */
    ta_batch_flush();
    g_hw_writes += n; wr_region[(a & 0x1FFFFFFFu) >> 20] += n;
    uint32_t o0 = vram_off(p), o1 = vram_off(e - 4u);
    if ((p & 0x1F000000u) == 0x05000000u && ((p ^ (e - 4u)) & 0x400000u)) return 0;   /* (cannot happen with e <= 0x05800000 and one MB) */
    vram_touch(o0 < o1 ? o0 : o1, (o0 < o1 ? o1 - o0 : o0 - o1) + 4u);
    if ((p & 0x1F000000u) == 0x04000000u) memcpy(g_vram + o0, w, 4u * n);
    else for (uint32_t i = 0; i < n; i++) memcpy(g_vram + vram_off(p + 4u * i), &w[i], 4);
    return 1;
}
int sh4_vram_put32(uint32_t a, const uint32_t *w) {
    uint32_t p = a & 0x1FFFFFFFu;
    if (p < 0x04000000u || p >= 0x04800000u || (p & 31u)) return 0;
    uint32_t off = p & 0x7FFFFFu; vram_touch(off, 32); memcpy(g_vram + off, w, 32); g_hw_writes += 8; return 1;
}
/* native palette upload (8C160C38, build 100): one 32-bit write to palette RAM (0x005F9000-0x005F9FFF) with the same bookkeeping
   as hw_write; anything else, or per-address statistics on, goes through hw_write itself */
void sh4_pal_wr32(uint32_t a, uint32_t v) {
    uint32_t p = a & 0x1FFFFFFFu;
    if (hw_stats_on != 0 || p < 0x005F9000u || p >= 0x005FA000u || (p & 3u)) { hw_write(a, v, 4); return; }
    g_hw_writes++; wr_region[p >> 20]++;
    memcpy(sysreg + (p - 0x005F6000u), &v, 4);
}
void sh4_ta_put8(const uint32_t *w) { g_sq_flushes++; ta_batch_put8(w); g_ta_words += 8; }

static int qacr_noflush(void) {   /* build 239: on unless env QACR_FLUSH (PC) or ux0:data/wpd/qacr_flush.txt (Vita) */
    static int on = -1;
    if (on < 0) { on = getenv("QACR_FLUSH") == NULL;
#ifdef __vita__
        { FILE *f = fopen("ux0:data/wpd/qacr_flush.txt", "r"); if (f) { on = 0; fclose(f); } }
#endif
    }
    return on;
}
static void hw_write(uint32_t a, uint32_t v, int size) {
    /* build 239: a write to QACR0/1 (the store queues' target areas, SH-4 on-chip) cannot observe or reorder the polygon stream -
       blocks already batched were routed when they were flushed from the queue - so it no longer hands the batch over. The quad
       sender 8C163978 writes both on every call, which cut the 64-block batches (build 148) to ~5 blocks. The batch still goes
       before every other hardware access and every interrupt check, so list-end interrupts are raised at the same points. */
    if (!((a == 0xFF000038u || a == 0xFF00003Cu) && qacr_noflush())) ta_batch_flush();
    g_hw_writes++; wr_region[(a & 0x1FFFFFFFu) >> 20]++;
    uint32_t p = phys(a);
    if (!((p >= 0x04000000u && p < 0x04800000u) || (p >= 0x05000000u && p < 0x05800000u) || (p >= 0x00800000u && p < 0x00A00000u)))
        hw_count(a, 1);          /* bulk memory writes are not tracked individually */
    if ((a & 0xFC000000u) == 0xE0000000u) { sq[(a >> 5) & 1][(a >> 2) & 7] = v; return; }
    if (a >= 0xFFA00000u && a < 0xFFA00050u) { memcpy(dmac + (a & 0xFF), &v, size); return; }
    if (a >= 0xFFD80000u && a < 0xFFD80030u) { tmu_write(a, v); return; }
    if (a >= 0xFF000000u && a < 0xFF100000u) { memcpy(onchip + (a & 0xFFFFF), &v, size); return; }
    if (p >= 0x005F6000u && p < 0x005FA000u) {
        if (p >= 0x005F6900u && p <= 0x005F6908u && (p & 3u) == 0) {           /* interrupt status registers: writing 1 clears a bit */
            uint32_t old = sr32(p) & ~v; memcpy(sysreg + (p - 0x005F6000u), &old, 4); return;
        }
        memcpy(sysreg + (p - 0x005F6000u), &v, size);
        if (p == 0x005F8014u) { texdma_sync(); if (frame_mark) frame_mark(0); g_work_win = 1; g_work_c0 = g_enter_count; vb_dbg("START", 0); uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000001u; ta_lazy(); ta_frame_end(); g_cur_fn = sv_;
            if (rdone_at) { rdone_at = 0; rdone_raise(); }                       /* (a still-pending completion of the previous render) */
            if (rdone_delay() > 0 && rt_on()) rdone_at = host_us() + (uint64_t)rdone_delay(); else rdone_raise(); }   /* STARTRENDER: draw the collected frame; rendering "finishes" at once (end-of-render status bits 0-2) */
        if (p == 0x005F8144u) { ta_lazy(); ta_list_init(); }
        if (p == 0x005F8148u || p == 0x005F814Cu) yuv_init();                                           /* TA_YUV_TEX_BASE / CTRL: restart the converter */                                                  /* TA_LIST_INIT */
        if (p == 0x005F6808u && (v & 1u)) ch2_dma();                                                      /* SB_C2DST: start channel-2 DMA */
        if (p == 0x005F6C18u && (v & 1u)) maple_dma();                                                   /* MDST: start Maple DMA */
        if (p >= 0x005F7800u && p < 0x005F7880u && ((p - 0x005F7800u) & 0x1Fu) == 0x18u && (v & 1u)) g2_dma((int)((p - 0x005F7800u) >> 5));
        return;
    }
    if (p >= 0x00700000u && p < 0x00711000u) { if (g_aica_on || aica_pc_on()) { aica_sh4_write(p - 0x00700000u, v, size); return; } memcpy(aicareg + (p - 0x00700000u), &v, size); return; }
    if (p >= 0x00800000u && p < 0x00A00000u) { memcpy(g_aram + (p - 0x00800000u), &v, size); return; }
    if ((p >= 0x04000000u && p < 0x04800000u) || (p >= 0x05000000u && p < 0x05800000u)) { vram_touch(vram_off(p), (uint32_t)size); memcpy(g_vram + vram_off(p), &v, size); return; }
    if (p >= 0x10000000u && p < 0x10800000u) { uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000002u; g_ta_words++; ta_lazy(); ta_submit(&v, 1); g_cur_fn = sv_; return; }
    if (p >= 0x10800000u && p < 0x11000000u) { yuv_feed((const uint8_t *)&v, (unsigned)size); return; }
}

uint8_t  hw_rd8(uint32_t a)  { return (uint8_t)hw_read(a, 1); }
uint16_t hw_rd16(uint32_t a) { return (uint16_t)hw_read(a, 2); }
uint32_t hw_rd32(uint32_t a) { return hw_read(a, 4); }
void hw_wr8(uint32_t a, uint8_t v)   { hw_write(a, v, 1); }
void hw_wr16(uint32_t a, uint16_t v) { hw_write(a, v, 2); }
void hw_wr32(uint32_t a, uint32_t v) { hw_write(a, v, 4); }

/* ---- BIOS system calls: the game jumps through vectors stored in RAM at 0x8C0000B0.. ---- */
#ifdef SH4_WATCH
static int in_irq;   /* (defined with the interrupt code below) */
void sh4_watch_hit(uint32_t a, uint32_t v, int size) {
    static unsigned n;
    static int skip8 = -1; if (skip8 < 0) skip8 = getenv("WATCH_NO8") != NULL;
    if (skip8 && size == 1) return;
    if (n++ >= 80) return;
    printf("WATCH write%d %08X = %08X at render %u, in irq %d; entered recently:", size * 8, a, v, ta_frame_count(), in_irq);
#ifdef SH4_TRACE
    for (int i = 0; i < 14; i++) printf(" %08x", g_trace[(g_trace_i - 1 - i) & 511].f);
#endif
    printf("\n");
}
#endif

/* ---- BIOS system calls: the game jumps through vectors stored in RAM at 0x8C0000B0.. ---- */
static unsigned bios_log;
static const char *bios_name(uint32_t addr) {
    switch (addr) {
        case 0x8C000B00u: return "sysinfo (vector B0)";
        case 0x8C000B10u: return "romfont (vector B4)";
        case 0x8C000B20u: return "flashrom (vector B8)";
        case 0x8C000B30u: return "gdrom (vector BC)";
        case 0x8C000B40u: return "vector C0";
        case 0x8C000BE0u: return "misc (vector E0)";
    }
    return "unknown BIOS address";
}

/* ---- stand-in GD-ROM drive: serves 2048-byte sectors from the disc image's track files ---- */
#include <sys/stat.h>
#define T3_LBA   45000u
#define T50_LBA  501527u
#define FAD(lba) ((lba) + 150u)
/* disc track files: plain stdio on the PC; the Vita uses sceIo directly (newlib's stdio file reads stalled there) */
#ifdef __vita__
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
typedef SceUID trk_t;
#define TRK_NONE (-1)
static trk_t trk_open(const char *p) { SceUID f = sceIoOpen(p, SCE_O_RDONLY, 0); return f < 0 ? TRK_NONE : f; }
static int trk_read(trk_t f, long off, void *out, unsigned n) { if (sceIoLseek(f, off, SCE_SEEK_SET) < 0) return 0; return sceIoRead(f, out, n) == (int)n; }
static long long trk_size(const char *p) { SceIoStat st; return sceIoGetstat(p, &st) < 0 ? -1 : (long long)st.st_size; }
#else
typedef FILE *trk_t;
#define TRK_NONE NULL
static trk_t trk_open(const char *p) { return fopen(p, "rb"); }
static int trk_read(trk_t f, long off, void *out, unsigned n) { fseek(f, off, SEEK_SET); return fread(out, 1, n, f) == n; }
static long long trk_size(const char *p) { struct stat st; return stat(p, &st) == 0 ? (long long)st.st_size : -1; }
#endif
static trk_t t3 = TRK_NONE, t50 = TRK_NONE; static uint32_t t3_sec, t50_sec; static int disc_ready;
static uint32_t trk_start[51], trk_sec[51];    /* start LBA and length (sectors) of each track (3..50 are the high-density area) */
/* build 163: CD audio. The drive commands below hand play / pause / resume / stop requests to the platform's player (Vita:
   main_vita.c streams the raw track files); the player reports the end of a play, and the drive then reports paused, as a
   real drive does. Without a player (the PC) nothing ends and nothing is heard, as before. */
volatile uint32_t g_cdda_seq, g_cdda_op, g_cdda_lba0, g_cdda_lba1, g_cdda_rep;   /* op: 1 play [lba0, lba1) rep times (15 = for ever), 2 pause, 3 resume, 4 stop */
volatile uint32_t g_cdda_ended_seq;            /* the player sets it to g_cdda_seq when that play has finished */
volatile uint32_t g_cdda_pos;                  /* the player: LBA being heard */
static void cdda_req(uint32_t op, uint32_t a, uint32_t b, uint32_t r) { g_cdda_op = op; g_cdda_lba0 = a; g_cdda_lba1 = b; g_cdda_rep = r; __sync_synchronize(); g_cdda_seq++; }
/* where LBA lies: track number and byte offset in its file, sectors left in that track; 0 if not in an audio track */
int sh4_cdda_locate(uint32_t lba, int *track, long *off, uint32_t *left) {
    for (int t = 4; t <= 49; t++) if (trk_sec[t] && lba >= trk_start[t] && lba < trk_start[t] + trk_sec[t]) {
        *track = t; *off = (long)(lba - trk_start[t]) * 2352; *left = trk_start[t] + trk_sec[t] - lba; return 1; }
    return 0;
}
static void disc_open(void) {
    if (disc_ready) return;
    disc_ready = 1;
    const char *d = getenv("WPD_DISC"); if (!d) d = ".";
    char p[600]; struct stat st; uint32_t lba = T3_LBA;
    for (int t = 3; t <= 50; t++) {
        { const char *fmt = getenv("WPD_TRACK_FMT"); if (!fmt) fmt = "%s/World Pro Wrestling D (Japan) (Track %02d).bin";   /* the Vita copy uses short names: track03.bin */
          snprintf(p, sizeof p, fmt, d, t); }
        trk_start[t] = (t == 50) ? T50_LBA : lba;
        long long sz = trk_size(p);
        if (sz >= 0) {
            trk_sec[t] = (uint32_t)(sz / 2352);
            if (t != 50) lba += (uint32_t)(sz / 2352);
            if (t == 3)  { t3 = trk_open(p);  t3_sec = (uint32_t)(sz / 2352); }
            if (t == 50) { t50 = trk_open(p); t50_sec = (uint32_t)(sz / 2352); }
        }
    }
    printf("disc: track 3 %s (%u sectors), track 50 %s (%u sectors)\n", t3 != TRK_NONE ? "open" : "MISSING", t3_sec, t50 != TRK_NONE ? "open" : "MISSING", t50_sec);
}
static int disc_read(uint32_t lba, uint8_t *out) {
    disc_open();
    if (t3 != TRK_NONE && lba >= T3_LBA && lba < T3_LBA + t3_sec) return trk_read(t3, (long)(lba - T3_LBA) * 2352 + 16, out, 2048);
    if (t50 != TRK_NONE && lba >= T50_LBA && lba < T50_LBA + t50_sec) return trk_read(t50, (long)(lba - T50_LBA) * 2352 + 16, out, 2048);
    return 0;
}
static void gd_toc(SH4 *c, uint32_t session, uint32_t dst) {
    disc_open();
    uint32_t w[102]; for (int i = 0; i < 102; i++) w[i] = 0xFFFFFFFFu;
    uint32_t first, last, leadout;
    if (session == 0) {                       /* low-density area: tracks 1 and 2 */
        w[0] = (4u << 28) | (1u << 24) | FAD(0); w[1] = (0u << 28) | (1u << 24) | FAD(849);
        first = 1; last = 2; leadout = FAD(849 + 888);
    } else {                                  /* high-density area: tracks 3..50 */
        for (int t = 3; t <= 50; t++) w[t - 1] = (((t == 3 || t == 50) ? 4u : 0u) << 28) | (1u << 24) | FAD(trk_start[t] + ((t != 3 && t != 50 && trk_sec[t] > 150u) ? 150u : 0u));
        /* build 166: a drive's TOC gives each track's index 1 (where the audio starts). The audio track files hold the 2-second
           pregap first, so add it: before, plays the game made from the TOC by FAD began 2 s early, in the pregap's silence. */
        first = 3; last = 50; leadout = 549300u;
    }
    w[99]  = (4u << 28) | (1u << 24) | (first << 16);
    w[100] = (((session && 0) ? 4u : 4u) << 28) | (1u << 24) | (last << 16);
    w[101] = (1u << 24) | leadout;
    for (int i = 0; i < 102; i++) wr32(dst + 4u * i, w[i]);
    (void)c;
}
static uint32_t gd_req, gd_xfer;
static int cd_state = 1;                       /* drive status as the game sees it: 1 = paused/standby, 3 = playing CD audio */
static unsigned gd_log;
static int gd_dma_irq_on(void) { static int v = -1; if (v < 0) v = getenv("GD_DMA_IRQ") != NULL; return v; }
static void hle_gdrom(SH4 *c) {
    uint32_t r4 = c->r[4], r5 = c->r[5];
    { static unsigned n; static int tr = -1; if (tr < 0) tr = getenv("GD_TRACE") != NULL; if (tr && n++ < 120) printf("  gd sel=%u r4=%08X r5=%08X r6=%08X\n", c->r[7], c->r[4], c->r[5], c->r[6]); }
    switch (c->r[7]) {
    case 0: {                                 /* send command: r4 = command, r5 = pointer to 4 parameter words */
        uint32_t p0 = rd32(r5), p1 = rd32(r5 + 4), p2 = rd32(r5 + 8);
        gd_xfer = 0;
        if (r4 == 16 || r4 == 17) {           /* PIO/DMA read: p0 = first FAD, p1 = sector count, p2 = destination */
            uint8_t buf[2048]; unsigned ok = 0;
            /* fast path: the whole run of raw sectors in one file read, copied straight into main RAM (one seek and one read instead of one per sector) */
            if (p1 && p1 <= 8192 && (p2 & 0x1C000000u) == 0x0C000000u && (p2 & RAM_MASK) + p1 * 2048u <= 0x1000000u) {
                uint32_t lba = p0 - 150u; trk_t f = TRK_NONE; long off = 0; disc_open();
                if (t3 != TRK_NONE && lba >= T3_LBA && lba + p1 <= T3_LBA + t3_sec) { f = t3; off = (long)(lba - T3_LBA) * 2352; }
                else if (t50 != TRK_NONE && lba >= T50_LBA && lba + p1 <= T50_LBA + t50_sec) { f = t50; off = (long)(lba - T50_LBA) * 2352; }
                static uint8_t *raw; if (!raw) raw = malloc(512u * 2352u);
                uint32_t done = 0;
                while (f != TRK_NONE && raw && done < p1) {   /* in runs of up to 512 sectors (1.2 MB buffer) */
                    uint32_t n = p1 - done < 512u ? p1 - done : 512u;
                    if (!trk_read(f, off + (long)done * 2352, raw, n * 2352u)) break;
                    for (uint32_t i = 0; i < n; i++) memcpy(g_ram + (p2 & RAM_MASK) + (done + i) * 2048u, raw + i * 2352u + 16, 2048);
                    done += n;
                }
                if (done == p1) { ok = p1; p1 = 0; }   /* done: skip the per-sector loop below (which redoes a failed run) */
            }
            for (uint32_t i = 0; i < p1; i++) {
                if (!disc_read(p0 - 150u + i, buf)) { memset(buf, 0, sizeof buf); }
                else ok++;
                for (int k = 0; k < 2048; k += 4) { uint32_t v; memcpy(&v, buf + k, 4); wr32(p2 + i * 2048u + k, v); }
            }
            if (!p1) p1 = ok;
            gd_xfer = p1 * 2048u;
            if (gd_log++ < 600) printf("  GD read FAD %u x%u -> %08X (%u sectors found on disc)\n", p0, p1, p2, ok);
            /* no ISTNRM bit 14 (G1 DMA end): the BIOS drive code polls instead, and the game's level-4 handler never clears that bit,
               so leaving it set made the handler fire at every interrupt check with spurious transfer-complete events */
            if (r4 == 17 && gd_dma_irq_on()) { uint32_t s = sr32(0x005F6900u) | (1u << 14); memcpy(sysreg + 0x900, &s, 4); }
        } else if (r4 == 18 || r4 == 19) {    /* get TOC: p0 = session, p1 = destination */
            gd_toc(c, p0, p1);
            if (gd_log++ < 600) printf("  GD TOC session %u -> %08X\n", p0, p1);
        } else if (r4 == 40) {                /* get version: p0 = destination for the drive's version text */
            static const char ver[32] = "GDC Version 1.10 1999-03-31";
            for (int k = 0; k < 32; k += 4) { uint32_t v; memcpy(&v, ver + k, 4); wr32(p0 + k, v); }
            if (gd_log++ < 600) printf("  GD get-version -> %08X\n", p0);
        } else if (r4 == 20 || r4 == 21) {    /* play CD audio: 20 = tracks p0..p1, 21 = FAD p0..p1; p2 = repeat count (15 = for ever) */
            disc_open();
            uint32_t a = 0, b = 0;
            if (r4 == 20) { if (p0 >= 4 && p0 <= 49 && p1 >= p0 && p1 <= 49) { a = trk_start[p0] + (trk_sec[p0] > 150u ? 150u : 0u); b = trk_start[p1] + trk_sec[p1]; } }   /* (from index 1: after the 2-second pregap) */
            else if (p0 >= 150u && p1 >= p0) { a = p0 - 150u; b = p1 - 150u + 1u; }
            if (b > a) cdda_req(1, a, b, p2 & 15u);
            cd_state = 3;
            if (gd_log++ < 600) printf("  GD play audio: %08X %08X %08X (LBA %u-%u)\n", p0, p1, p2, a, b);
        } else if (r4 == 22 || r4 == 33) {    /* pause / stop */
            cdda_req(r4 == 22 ? 2u : 4u, 0, 0, 0);
            cd_state = 1;
            if (gd_log++ < 600) printf("  GD pause/stop (cmd %u)\n", r4);
        } else if (r4 == 23) {                /* release: resume after a pause */
            cdda_req(3, 0, 0, 0);
            cd_state = 3;
            if (gd_log++ < 600) printf("  GD release\n");
        } else if (r4 == 36) {                /* request status: the game passes three pointers; report the drive state in the last one */
            if (cd_state == 3 && g_cdda_seq && g_cdda_ended_seq == g_cdda_seq) cd_state = 1;   /* the play has finished */
            wr32(p2, (uint32_t)cd_state);
            if (gd_log++ < 600) printf("  GD request-status -> %08X = %d\n", p2, cd_state);
        } else if (gd_log++ < 600) printf("  GD command %u params %08X %08X %08X\n", r4, p0, p1, p2);
        c->r[0] = ++gd_req; return; }
    case 1:                                   /* check command: r4 = request id, r5 = 4-word status */
        wr32(r5, 0); wr32(r5 + 4, 0); wr32(r5 + 8, gd_xfer); wr32(r5 + 12, 0);   /* status[2] = bytes transferred (the game reads it from there) */
        c->r[0] = 2; return;                  /* 2 = completed */
    case 4:                                   /* check drive: r4 = pointer to {status, disc type} */
        if (cd_state == 3 && g_cdda_seq && g_cdda_ended_seq == g_cdda_seq) cd_state = 1;
        wr32(r4, (uint32_t)cd_state); wr32(r4 + 4, 0x80); c->r[0] = 0; return;   /* paused or playing, GD-ROM */
    default: c->r[0] = 0; return;             /* init, mainloop, reset, abort, sector mode: nothing to do */
    }
}

static void hle_bios(SH4 *c, uint32_t addr) {
    if (bios_log++ < 60 && addr != 0x8C000B30u)
        printf("BIOS call %08X %-22s r4=%08X r5=%08X r6=%08X r7=%08X\n", addr, bios_name(addr), c->r[4], c->r[5], c->r[6], c->r[7]);
    c->r[0] = 0;
    if (addr == 0x8C000B00u) {                 /* sysinfo: r7 = function number */
        if (c->r[7] == 0) {                    /* init: build the system ID block in RAM */
            memset(g_ram + (0x8C000068u & RAM_MASK), 0, 16);
            g_ram[(0x8C000068u & RAM_MASK) + 12] = '0';   /* language digit the game reads (0 = Japanese) */
        } else if (c->r[7] == 3) {             /* id: pointer to the block */
            c->r[0] = 0x8C000068u;
        }
    } else if (addr == 0x8C000B30u) {
        { uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000003u;
          struct timespec a_, b_; clock_gettime(CLOCK_MONOTONIC, &a_); hle_gdrom(c); clock_gettime(CLOCK_MONOTONIC, &b_);
          uint64_t dt_ = (uint64_t)(b_.tv_sec - a_.tv_sec) * 1000000u + (uint64_t)((b_.tv_nsec - a_.tv_nsec) / 1000);
          if (dt_ > 50000) { static unsigned nslow; if (nslow++ < 200) fprintf(stderr, "  SLOW DISC call: %.1f ms (render %u)\n", dt_ / 1000.0, ta_frame_count()); }
          g_cur_fn = sv_; }
    } else if (addr == 0x8C000B20u) {          /* flashrom (selector in r7): 0 partition info, 1 read, 2 write, 3 erase */
        static uint8_t *flash; static int tried;
        if (!tried) { tried = 1; const char *fp = getenv("WPD_FLASH"); if (!fp) fp = "flash.bin";
#ifdef __vita__
            FILE *ff = NULL; (void)fp;      /* the port uses built-in defaults: no flash dump on the Vita */
#else
            FILE *ff = fopen(fp, "rb");
#endif
            flash = (uint8_t *)malloc(0x20000); memset(flash, 0xFF, 0x20000);
            if (ff) { size_t n = fread(flash, 1, 0x20000, ff); fclose(ff); printf("  flash image for the experiment: %zu bytes from %s\n", n, fp); } else printf("  no flash image found: flash reads return erased data\n"); }
        static const uint32_t part[5][2] = { {0x1A000, 0x2000}, {0x18000, 0x2000}, {0x1C000, 0x4000}, {0x10000, 0x8000}, {0x00000, 0x10000} };
        static unsigned nlog;
        if (c->r[7] == 0 && c->r[4] < 5) { wr32(c->r[5], part[c->r[4]][0]); wr32(c->r[5] + 4, part[c->r[4]][1]); c->r[0] = 0; }
        else if (c->r[7] == 1 && c->r[4] < 0x20000 && c->r[6] <= 0x20000 - c->r[4]) { for (uint32_t k = 0; k < c->r[6]; k++) wr8(c->r[5] + k, flash[c->r[4] + k]); c->r[0] = 0; }
        else if (c->r[7] == 2 || c->r[7] == 3) c->r[0] = 0;                 /* writes and erases are accepted and ignored */
        else c->r[0] = 0xFFFFFFFFu;
        if (nlog++ < 12) printf("  flashrom sel=%u r4=%08X r5=%08X r6=%08X -> %d\n", c->r[7], c->r[4], c->r[5], c->r[6], (int)c->r[0]);
    } else if (addr == 0x8C000BE0u && (c->r[4] == 1 || c->r[4] == 3)) {
        printf("GAME REQUESTED EXIT TO THE BIOS MENU (misc call r4=%u). last functions entered (newest first, repeats collapsed):\n", c->r[4]);
#ifdef SH4_TRACE
        { uint32_t prev = 0; int rep = 0;
          for (int i = 0; i < 400; i++) { uint32_t f = g_trace[(g_trace_i - 1 - i) & 511].f;
              if (f == prev) { rep++; continue; }
              if (rep) printf("    (x%d)\n", rep + 1);
              printf("  f_%08x\n", f); prev = f; rep = 0; }
          if (rep) printf("    (x%d)\n", rep + 1); }
#endif
        hw_report(); fflush(stdout); exit(6);
    }
}

/* ---- optional per-function call counters: FUNC_HITS="8c0255b6,8c03c022,..." (debug builds) ---- */
uint8_t g_hit_filter[1024];
static struct { uint32_t a; unsigned long n, first_render; unsigned printed; } hits[48]; static int nhits;
void sh4_hit_init(void) {
    const char *s = getenv("FUNC_HITS"); if (!s) return;
    while (*s && nhits < 48) { char *e; unsigned long v = strtoul(s, &e, 16); if (e == s) break; hits[nhits].a = (uint32_t)v; g_hit_filter[(v >> 1) & 1023] = 1; nhits++; s = e; while (*s == ',') s++; }
}
void sh4_hit(uint32_t a, const SH4 *c) {
    static int want = -1; static unsigned from; if (want < 0) { want = getenv("FUNC_ARGS") != NULL; from = want ? (unsigned)atoi(getenv("FUNC_ARGS")) : 0; }   /* FUNC_ARGS=N: log calls from render N on */
    for (int i = 0; i < nhits; i++) if (hits[i].a == a) {
        if (!hits[i].n) hits[i].first_render = ta_frame_count();
        hits[i].n++;
        if (want && ta_frame_count() >= from && hits[i].printed < 150) { hits[i].printed++; printf("  call f_%08x #%lu render %u: r4=%08X r5=%08X r6=%08X r7=%08X\n", a, hits[i].n, ta_frame_count(), c->r[4], c->r[5], c->r[6], c->r[7]); }
    }
}
static struct { uint32_t f, arg; unsigned long n, first_render; int which; } sargs[64]; static int nsargs;
void sh4_strarg(uint32_t a, const SH4 *c) {
    int i; for (i = 0; i < nsargs; i++) if (sargs[i].f == a) { sargs[i].n++; return; }
    if (nsargs >= 64) return;
    uint32_t r[3] = { c->r[4], c->r[5], c->r[6] }; int w = 0; for (int k = 0; k < 3; k++) if (r[k] - 0x8C0C2800u < 0x9400u) { w = k; break; }
    sargs[nsargs].f = a; sargs[nsargs].arg = r[w]; sargs[nsargs].which = 4 + w; sargs[nsargs].n = 1; sargs[nsargs].first_render = ta_frame_count(); nsargs++;
}
void sh4_strarg_report(void) {
    printf("  functions called with a pointer into the string region (%d):", nsargs);
    for (int i = 0; i < nsargs; i++) printf(" f_%08x(r%d=%08X)x%lu@%lu", sargs[i].f, sargs[i].which, sargs[i].arg, sargs[i].n, sargs[i].first_render);
    printf("\n");
}
void sh4_hit_report(void) {
    sh4_strarg_report();
    if (!nhits) return;
    printf("  watched function call counts:");
    for (int i = 0; i < nhits; i++) printf(" f_%08x=%lu%s", hits[i].a, hits[i].n, hits[i].n ? "" : "(never)");
    printf("\n  first call at render:"); for (int i = 0; i < nhits; i++) if (hits[i].n) printf(" f_%08x@%lu", hits[i].a, hits[i].first_render);
    printf("\n");
}


/* VB_DBG=<render>: log vblanks, render starts and interrupts (with the game's frame-sync words) for 120 events from that render on */
extern volatile uint32_t g_cur_fn;
/* build 108: render completion a set time after STARTRENDER instead of at once (real-time mode only; 0 = at once, the old way).
   Suspected cause of the 183/200 ms freezes: the end-of-render interrupt, raised at once, can be delivered before the game clears its
   "previous render finished" flag ([[8C1A3A00]+0x2AC], cleared by 8C0100C8, set by the end-of-render callback 8C010D7E); the game
   then waits for it in 8C010D44 until its 167 ms timeout. RDONE_DELAY_US (PC) or ux0:data/wpd/rdone_delay.txt (Vita; 0 = at once) = microseconds; the Vita default is 1500 (build 109). */
static int rdone_us = -1;
static int rdone_delay(void) {
    if (rdone_us < 0) { rdone_us = getenv("RDONE_DELAY_US") ? atoi(getenv("RDONE_DELAY_US")) : 0;
#ifdef __vita__
        rdone_us = 1500;   /* build 109: on by default on the Vita (build 108 test: no freeze in a 15-minute tag match; 107 had 14 in 23) */
#endif
#ifdef __vita__
        { FILE *f = fopen("ux0:data/wpd/rdone_delay.txt", "r"); if (f) { int v = 0; if (fscanf(f, "%d", &v) == 1) rdone_us = v; fclose(f); } }
#endif
        if (rdone_us > 0) fprintf(stderr, "render completion %d us after render start (real-time mode only)\n", rdone_us); }
    return rdone_us;
}
static void rdone_raise(void) { uint32_t s = sr32(0x005F6900u) | 7u; memcpy(sysreg + 0x900, &s, 4); }
/* build 107: the same events also go into an always-on ring of the last 512; sh4_vbring_dump() prints it (the Vita calls it when a
   render start comes over 150 ms after the previous one: the mid-match 183/200 ms freezes) */
#define VBR 512u
static struct { uint64_t t; unsigned r; const char *w; uint32_t x, fe64, fe68, st[4], fe50, fn, fcd4, rdy; } vbr[VBR]; static unsigned vbr_n;
void sh4_vbring_dump(const char *why) {
    unsigned n = vbr_n < VBR ? vbr_n : VBR, i0 = vbr_n - n;
    fprintf(stderr, "VBRING %s: the last %u timing events (vblank = refresh raised, irq/irqend = the game's interrupt handler, START = render start, eol = list end)\n", why, n);
    for (unsigned k = 0; k < n; k++) { unsigned i = (i0 + k) % VBR;
        fprintf(stderr, "VBR %9.3f ms r%u %-6s %03X ready=%u FE64=%u FE68=%X bufs=%d,%d,%d,%d cur=%u FCD4=%d game_in=%08X\n", -(double)(vbr[(i0 + n - 1) % VBR].t - vbr[i].t) / 1000.0, vbr[i].r, vbr[i].w, vbr[i].x,
            vbr[i].rdy, vbr[i].fe64, vbr[i].fe68, (int)vbr[i].st[0], (int)vbr[i].st[1], (int)vbr[i].st[2], (int)vbr[i].st[3], vbr[i].fe50, (int)vbr[i].fcd4, vbr[i].fn); }
}
static void vb_dbg(const char *what, uint32_t x) {   /* VB_DBG=<render>: 240 events buffered in memory (printing each one would distort the timing), then printed */
    {   unsigned i = vbr_n++ % VBR;
        vbr[i].t = host_us(); vbr[i].r = ta_frame_count(); vbr[i].w = what; vbr[i].x = x; vbr[i].fe64 = rd32(0x8C28FE64u); vbr[i].fe68 = rd32(0x8C28FE68u);
        for (int k = 0; k < 4; k++) vbr[i].st[k] = rd32(0x8C28FE40u + 4u * k);
        vbr[i].fe50 = rd32(0x8C28FE50u); vbr[i].fn = g_cur_fn; vbr[i].fcd4 = rd32(0x8C28FCD4u);
        {   uint32_t b = rd32(0x8C1A3A00u); vbr[i].rdy = (b >= 0x8C000000u && b < 0x8CFFF000u) ? rd32(b + 0x2ACu) : 0xEEu; } }   /* the flag 8C010D44 waits for */
    static int from = -2, every; static unsigned n;   /* VB_DBG=<render>[/<every>]: with <every>, a new 240-event trace is taken every <every> renders */
    if (from == -2) { const char *e = getenv("VB_DBG"); from = e ? atoi(e) : -1; every = (e && strchr(e, '/')) ? atoi(strchr(e, '/') + 1) : 0; }
    if (from < 0 || ta_frame_count() < (unsigned)from || n >= 240) return;
    static struct { uint64_t t; unsigned r; const char *w; uint32_t x, fe64, fe68, st[4], fe50, fn, fcd4; } ev[240];
    ev[n].t = host_us(); ev[n].r = ta_frame_count(); ev[n].w = what; ev[n].x = x; ev[n].fe64 = rd32(0x8C28FE64u); ev[n].fe68 = rd32(0x8C28FE68u);
    for (int i = 0; i < 4; i++) ev[n].st[i] = rd32(0x8C28FE40u + 4u * i);
    ev[n].fe50 = rd32(0x8C28FE50u); ev[n].fn = g_cur_fn; ev[n].fcd4 = rd32(0x8C28FCD4u);
    if (++n == 240) for (unsigned i = 0; i < 240; i++)
        fprintf(stderr, "VBDBG %8.3f ms r%u %-6s %03X FE64=%u FE68=%X bufs=%d,%d,%d,%d cur=%u FCD4=%d game_in=%08X\n", (ev[i].t - ev[0].t) / 1000.0, ev[i].r, ev[i].w, ev[i].x,
            ev[i].fe64, ev[i].fe68, (int)ev[i].st[0], (int)ev[i].st[1], (int)ev[i].st[2], (int)ev[i].st[3], ev[i].fe50, (int)ev[i].fcd4, ev[i].fn);
    if (n == 240 && every > 0) { from = (int)ta_frame_count() + every; n = 0; }
}
/* ---- virtual interrupts: the BIOS would deliver the screen-refresh (vblank) interrupt; we call the game's own handler ---- */
volatile uint32_t g_region;   /* build 110 (sh4rt.h) */
volatile uint32_t g_cur_fn;   /* guest function entered last (with -DSH4_SAMPLE) or a runtime phase F000000x: read by the Vita sampling profiler */
unsigned g_irq_div, g_irq_mask_enter = 0x1FFFFu, g_irq_mask_back = 0x3FFFu;   /* interrupt checks every 2^17 function entries / 2^14 loop back-edges (finer in real-time mode) */
unsigned g_vb_polls, g_vb_delivered;
static int in_irq; static unsigned irq_count;
int sh4_in_irq(void) { return in_irq; }
uintptr_t g_min_sp = ~(uintptr_t)0;   /* lowest host stack address seen at an interrupt check (stack-depth measurement) */
static void sh4_irq_poll_(SH4 *c);
void sh4_irq_poll(SH4 *c) {
    ta_batch_flush();
    sh4_irq_poll_(c);
    if (irq_soon && !in_irq) {   /* an enabled interrupt still pending after a list end: check again right away (at most 64 times) */
        irq_soon--;
        if (sr32(0x005F6900u) & (sr32(0x005F6930u) | sr32(0x005F6920u) | sr32(0x005F6910u))) IRQ_SOON(); else irq_soon = 0;
    }
}
static void sh4_irq_poll_(SH4 *c) {
    { char here; if ((uintptr_t)&here < g_min_sp) g_min_sp = (uintptr_t)&here; }
    texdma_poll();
    if (in_irq) return;
    if (rdone_at && host_us() >= rdone_at) { rdone_at = 0; rdone_raise(); vb_dbg("rdone", 0); }   /* build 108: delayed render completion */
    ta_dump_pending();
    { static int f1 = -1; if (f1 < 0) f1 = getenv("FORCE_VSYNC1") != NULL; if (f1) { uint32_t z = 0; memcpy(g_ram + 0x28FCD8u, &z, 4); } }   /* experiment: ignore the game's 2-refresh frame interval */
    {   /* events are delivered at every poll, but a vblank happens only every VB_PERIOD polls (default 6): one vblank per game frame, like the real 60 Hz display */
        static unsigned vb_div, vb_period; if (!vb_period) vb_period = getenv("VB_PERIOD") ? (unsigned)atoi(getenv("VB_PERIOD")) : 6u;
        if (rt_on()) {                                    /* real time: a vblank every 16.683 ms of host time */
            static uint64_t next; uint64_t now = host_us();
            if (!next) { next = now + 16683u; g_irq_mask_enter = 0xFFFu; g_irq_mask_back = 0x3FFu; }
            if (now >= next) { next += 16683u; if (now > next + 100000u) next = now + 16683u;   /* far behind (a long load): do not replay missed frames */
                g_vb_polls++; uint32_t s = sr32(0x005F6900u) | 8u; memcpy(sysreg + 0x900, &s, 4); maple_vblank(); vb_dbg("vblank", 0); }
        } else if (++vb_div >= vb_period) { vb_div = 0; g_vb_polls++; tmu_pending += 833333u; uint32_t s = sr32(0x005F6900u) | 8u; memcpy(sysreg + 0x900, &s, 4); maple_vblank(); }
    }
    uint32_t ist = sr32(0x005F6900u), iml6 = sr32(0x005F6930u), iml4 = sr32(0x005F6920u), iml2 = sr32(0x005F6910u), intevt = 0;   /* level 6/4/2 masks live at 6930/6920/6910 */
    if (ist & iml6) intevt = 0x320; else if (ist & iml4) intevt = 0x360; else if (ist & iml2) intevt = 0x3A0;   /* highest enabled level wins */
    if (!intevt) return;
    unsigned level = 15u - ((intevt - 0x200u) >> 5);
    { static int once; if (!once++) printf("  handler table (BIOS: 0x8C0001C8 + 4*((INTEVT>>5)-2)): 320=%08X 360=%08X 3A0=%08X; SR.IMASK=%u; first event INTEVT %03X status %08X\n", rd32(0x8C000224u), rd32(0x8C00022Cu), rd32(0x8C000234u), (c->sr_hi >> 4) & 15u, intevt, ist); }
    if (((c->sr_hi >> 4) & 15u) >= level) return;                 /* masked by the game (IMASK >= level) */
    uint32_t handler = rd32(0x8C0001C8u + 4u * ((intevt >> 5) - 2u));        /* exactly the BIOS vector code's lookup */
    if (!handler) return;
    memcpy(onchip + 0x28, &intevt, 4);                                          /* INTEVT */
    if (irq_count++ < 6) printf("  virtual interrupt #%u: INTEVT %03X status %08X -> handler %08X\n", irq_count, intevt, ist, handler);
    g_vb_delivered++; vb_dbg("irq", intevt);
    SH4 saved = *c;                                                             /* interrupt entry/exit saves and restores everything */
    in_irq = 1; c->r[4] = intevt; c->pr = 0xDEAD0010u;
    fpscr_set(c, 0x00040001u);                                            /* the BIOS vector leaves FPSCR in single-move mode (SZ=0, FR=0) before calling a handler */
    c->ssr = sr_get(c); c->spc = saved.pr; c->sgr = saved.r[15];          /* what the hardware would have latched on interrupt entry */
    unsigned tr0 = g_trace_i;
    uint32_t rg_sv = g_region; g_region = 0xF0000010u;                  /* build 110: interrupt handlers are their own frame phase */
    sh4_dispatch(c, handler);
    g_region = rg_sv;
    if (irq_count <= 2) { printf("  functions run by interrupt #%u:", irq_count); for (unsigned i = tr0; i != g_trace_i && i - tr0 < 40; i++) printf(" %08x", g_trace[i & 511].f); printf(" (%u total)\n", g_trace_i - tr0); }
    in_irq = 0; *c = saved; vb_dbg("irqend", ist & 0xFFF);
}

/* ---- dispatch ---- */
void ta_print_recent(void) {                                        /* debugging aid: the most recent guest function entries (newest first) */
    extern SH4 *g_cpu_for_report;
#ifdef SH4_TRACE
    uint32_t prev = 0; int rep = 0, shown = 0;
    for (int i = 0; i < 120 && shown < 50; i++) {
        TraceEnt *te = &g_trace[(g_trace_i - 1 - i) & 511];
        if (te->f == prev) { rep++; continue; }
        if (rep) { printf("    (x%d)\n", rep + 1); rep = 0; }
        printf("    f_%08x r4=%08x r5=%08x r6=%08x\n", te->f, te->r4, te->r5, te->r6); prev = te->f; shown++;
    }
    if (g_cpu_for_report) {
        printf("    return addresses on the stack (callers, innermost first):");
        for (int i = 0; i < 160; i++) { uint32_t v = *(uint32_t *)(g_ram + ((g_cpu_for_report->r[15] + 4u * i) & RAM_MASK)); if (v >= 0x8C010000u && v < 0x8C1A3A00u && !(v & 1u)) printf(" %08X", v); }
        printf("\n");
    }
#endif
}

void sh4_sp_mismatch(SH4 *c, uint32_t fn, uint32_t sp0) {            /* a function returned with a different stack pointer than it was entered with */
    static uint32_t seen[64]; static unsigned n; unsigned i;
    for (i = 0; i < n; i++) if (seen[i] == fn) return;
    if (n < 64) seen[n++] = fn;
    printf("STACK MISMATCH: f_%08X returned with r15=%08X, entered with %08X (delta %d bytes); caller return address %08X\n", fn, c->r[15], sp0, (int)(c->r[15] - sp0), c->pr);
}

/* ---- dispatch ---- */
void sh4_bgm_fix(SH4 *c) {   /* called at each entry of 8C15B30C (the CD-audio request status) */
    if (c->r[4] == 0x8C1B4E20u) {   /* build 218: BGM fix. The music library's cancel (8C15B33A) leaves the CD-audio
           request handle at status 0, and the game's music manager then waits for status 1 ("previous request done") forever - no music
           for the rest of the session. It happens when the game asks for new music while a pause is still in flight (a time-up at high
           match speed). A handle that is ready and idle after a cancel is reported as done (1), so the manager carries on. */
        uint16_t *st_ = (uint16_t *)(g_ram + ((0x8C1B4E20u + 0x50u) & RAM_MASK)), rd_ = *(uint16_t *)(g_ram + ((0x8C1B4E20u + 0x4Cu) & RAM_MASK));
        uint32_t cur_ = *(uint32_t *)(g_ram + (((*(uint32_t *)(g_ram + (0x8C1B4E20u & RAM_MASK))) + 28u) & RAM_MASK));
        if (*st_ == 0 && rd_ && cur_ != 0x8C1B4E20u) { *st_ = 1; static unsigned nfix_; if (nfix_++ < 10) fprintf(stderr, "BGM fix: idle music request after a cancel reported as done\n"); } }
}
void sh4_dispatch(SH4 *c, uint32_t addr) {
    if (addr == 0 && in_irq) {                                         /* an interrupt arrived before the game registered this callback: ignore it (on hardware the timing differs) */
        static int warned; if (!warned++) printf("  (note: null callback called from an interrupt handler at %08X was ignored)\n", g_dispatch_site);
        return;
    }
    if ((addr & 0x1C000000u) == 0x0C000000u) addr = 0x8C000000u | (addr & RAM_MASK);   /* P0/P1/P2/P3 mirrors of RAM */
    if (addr >= 0x8C000000u && addr < 0x8C010000u) { hle_bios(c, addr); return; }
    {   /* direct-mapped lookup for the game's code range (built once from the sorted function table) */
        static void (**direct)(SH4 *); 
        if (!direct) { direct = calloc((0x8C1A4000u - 0x8C010000u) / 2, sizeof *direct);
            for (unsigned i = 0; i < sh4_func_count; i++) { uint32_t a = sh4_func_table[i].addr; if (a >= 0x8C010000u && a < 0x8C1A4000u) direct[(a - 0x8C010000u) >> 1] = sh4_func_table[i].fn; } }
        if (addr >= 0x8C010000u && addr < 0x8C1A4000u && !(addr & 1)) { void (*fn)(SH4 *) = direct[(addr - 0x8C010000u) >> 1]; if (fn) { fn(c); return; } }
    }
    unsigned lo = 0, hi = sh4_func_count;
    while (lo < hi) {
        unsigned mid = (lo + hi) / 2;
        if (sh4_func_table[mid].addr == addr) { sh4_func_table[mid].fn(c); return; }
        if (sh4_func_table[mid].addr < addr) lo = mid + 1; else hi = mid;
    }
    if (addr >= 0x8C010000u && addr < 0x8C1A3A00u && (addr & 1) == 0) {
        /* inside the game's code but not a known function start: record it for the translator and carry on */
        static uint32_t seen[4096]; static unsigned nseen;
        unsigned i; for (i = 0; i < nseen; i++) if (seen[i] == addr) break;
        if (i == nseen && nseen < 4096) {
            seen[nseen++] = addr;
#ifdef __vita__
            FILE *f = NULL;
#else
            FILE *f = fopen("unknown_targets.txt", "a");
#endif
            if (f) { fprintf(f, "%08X\n", addr); fclose(f); }
            printf("new function target %08X (made by %08X; pr=%08X); recorded in unknown_targets.txt\n", addr, g_dispatch_site, c->pr);
#ifdef __vita__
            fprintf(stderr, "CRASH CLUE: new function target %08X (made by %08X; pr=%08X)\n", addr, g_dispatch_site, c->pr); fflush(stderr);
#endif
        }
        c->r[0] = 0;
        return;
    }
    if (addr == 0 || addr == 0xFFFFFFFFu) {   /* pointer-chain probe for the driver-object pattern seen in the game: obj=*r14, ops=obj[12], fn=ops[64] */
        uint32_t o = rd32(c->r[14]), t = rd32(o + 12), f = rd32(t + 64);
        printf("  (null call) r14=%08X obj=%08X ops=%08X ops[64] at %08X = %08X\n", c->r[14], o, t, t + 64, f);
    }
    printf("DISPATCH to unknown guest address %08X (made by the instruction at %08X; pr=%08X r4=%08X r5=%08X). last functions entered:\n", addr, g_dispatch_site, c->pr, c->r[4], c->r[5]);
#ifdef __vita__
    fprintf(stderr, "CRASH: dispatch to unknown guest address %08X (made by %08X; pr=%08X r4=%08X r5=%08X)\n", addr, g_dispatch_site, c->pr, c->r[4], c->r[5]); fflush(stderr);
#endif
    printf("  registers:"); for (int i = 0; i < 16; i++) printf(" r%d=%08X", i, c->r[i]); printf("\n");
#ifdef SH4_TRACE
    { uint32_t prev = 0; int rep = 0;
      for (int i = 0; i < 300; i++) { TraceEnt *te = &g_trace[(g_trace_i - 1 - i) & 511]; uint32_t f = te->f;
          if (f == prev) { rep++; continue; }
          if (rep) printf("    (x%d)\n", rep + 1);
          printf("  f_%08x r4=%08x r5=%08x r6=%08x\n", f, te->r4, te->r5, te->r6); prev = f; rep = 0; }
      if (rep) printf("    (x%d)\n", rep + 1); }
#endif
    hw_report();
    exit(2);
}
void sh4_unimpl(SH4 *c, uint32_t op, uint32_t pc) {
    (void)c;
    printf("UNIMPLEMENTED instruction %04X at %08X\n", op, pc);
    hw_report();
    exit(4);
}

void sh4_abi_bad(SH4 *c, uint32_t fn, int line) {   /* translated code assumes callees preserve R8..R15; report calls that do not */
    static unsigned n; if (n++ < 40) printf("  ABI check: a call inside f_%08x (generated line %d) changed R8..R15 (r8..r15 now %08X %08X %08X %08X %08X %08X %08X %08X)\n",
        fn, line, c->r[8], c->r[9], c->r[10], c->r[11], c->r[12], c->r[13], c->r[14], c->r[15]);
}
/* ---- integer helpers ---- */
void sh4_div1(SH4 *c, int m, int n) {
    uint32_t tmp0, *rn = &c->r[n], rm = c->r[m]; uint8_t old_q = c->q, tmp1;
    c->q = (*rn >> 31) & 1;
    *rn = (*rn << 1) | c->t;
    if (old_q == 0) {
        if (c->m == 0) { tmp0 = *rn; *rn -= rm; tmp1 = (*rn > tmp0); c->q = c->q ? (tmp1 == 0) : tmp1; }
        else           { tmp0 = *rn; *rn += rm; tmp1 = (*rn < tmp0); c->q = c->q ? tmp1 : (tmp1 == 0); }
    } else {
        if (c->m == 0) { tmp0 = *rn; *rn += rm; tmp1 = (*rn < tmp0); c->q = c->q ? (tmp1 == 0) : tmp1; }
        else           { tmp0 = *rn; *rn -= rm; tmp1 = (*rn > tmp0); c->q = c->q ? tmp1 : (tmp1 == 0); }
    }
    c->t = (c->q == c->m);
}
void sh4_macl(SH4 *c, int m, int n) {
    int32_t a = (int32_t)rd32(c->r[n]); c->r[n] += 4;
    int32_t b = (int32_t)rd32(c->r[m]); c->r[m] += 4;
    int64_t acc = (int64_t)(((uint64_t)c->mach << 32) | c->macl) + (int64_t)a * b;
    if (c->s) { if (acc > 0x00007FFFFFFFFFFFLL) acc = 0x00007FFFFFFFFFFFLL; if (acc < -0x0000800000000000LL) acc = -0x0000800000000000LL; }
    c->mach = (uint32_t)((uint64_t)acc >> 32); c->macl = (uint32_t)acc;
}
void sh4_macw(SH4 *c, int m, int n) {
    int32_t a = (int16_t)rd16(c->r[n]); c->r[n] += 2;
    int32_t b = (int16_t)rd16(c->r[m]); c->r[m] += 2;
    int64_t prod = (int64_t)a * b;
    if (!c->s) {
        int64_t acc = (int64_t)(((uint64_t)c->mach << 32) | c->macl) + prod;
        c->mach = (uint32_t)((uint64_t)acc >> 32); c->macl = (uint32_t)acc;
    } else {
        int64_t r = (int64_t)(int32_t)c->macl + prod;
        if (r > 2147483647LL) { r = 2147483647LL; c->mach |= 1; }
        if (r < -2147483648LL) { r = -2147483648LL; c->mach |= 1; }
        c->macl = (uint32_t)r;
    }
}

float g_fsca[65536][2];
__attribute__((constructor)) static void fsca_init(void) {
    for (unsigned i = 0; i < 65536u; i++) { float ang_ = (float)i * (6.28318530717958647692f / 65536.0f); g_fsca[i][0] = sinf(ang_); g_fsca[i][1] = cosf(ang_); }
}
void sh4_sz_bad(SH4 *c, uint32_t fn) { static unsigned n; if (n++ < 20) printf("  SZ CHANGED BY A CALLEE in the SZ=0 copy of f_%08X (pr %08X)\n", fn, c->pr); }
void sh4_stack_bad(uint32_t a) { static unsigned n; if (n++ < 20) printf("  STACK ACCESS OUTSIDE RAM: %08X (in %08X)\n", a, g_cur_fn); }

/* ---- build 143: texture-DMA hash variants for a one-off speed test on the Vita (vita/main_vita.c, ux0:data/wpd/hashbench.txt) ---- */
#if defined(__arm__)
#include <arm_neon.h>
#endif
uint64_t sh4_hash_bench(int v, const uint8_t *p, uint32_t n) {
    if (v == 0) return piece_hash(p, n);
    if (v == 1) { const uint32_t *w = (const uint32_t *)p; uint32_t s0 = 0, s1 = 0, s2 = 0, s3 = 0;   /* read-only baseline */
        for (uint32_t i = 0; i + 4 <= n / 4; i += 4) { s0 += w[i]; s1 += w[i + 1]; s2 += w[i + 2]; s3 += w[i + 3]; } return s0 ^ s1 ^ s2 ^ s3; }
#if defined(__arm__)
    if (v == 2) {   /* NEON: 8 lanes, (h ^ w) * K then h ^= h >> 15 per 32 bytes */
        uint32x4_t a = vdupq_n_u32(0x9E3779B9u ^ n), b = vdupq_n_u32(0x85EBCA6Bu), ka = vdupq_n_u32(0x01000193u), kb = vdupq_n_u32(0xC2B2AE35u);
        const uint32_t *w = (const uint32_t *)p; uint32_t k = n / 32u;
        for (uint32_t i = 0; i < k; i++, w += 8) { __builtin_prefetch(w + 64);
            a = vmulq_u32(veorq_u32(a, vld1q_u32(w)), ka); b = vmulq_u32(veorq_u32(b, vld1q_u32(w + 4)), kb);
            a = veorq_u32(a, vshrq_n_u32(a, 15)); b = veorq_u32(b, vshrq_n_u32(b, 13)); }
        uint32_t t[8]; vst1q_u32(t, a); vst1q_u32(t + 4, b); uint64_t h = 0x9E3779B97F4A7C15ull;
        for (int i = 0; i < 8; i++) { h ^= t[i]; h *= 0x100000001B3ull; h ^= h >> 29; }
        return h;
    }
    if (v == 3) {   /* NEON, no per-step shift */
        uint32x4_t a = vdupq_n_u32(0x9E3779B9u ^ n), b = vdupq_n_u32(0x85EBCA6Bu), ka = vdupq_n_u32(0x01000193u), kb = vdupq_n_u32(0xC2B2AE35u);
        const uint32_t *w = (const uint32_t *)p; uint32_t k = n / 32u;
        for (uint32_t i = 0; i < k; i++, w += 8) { __builtin_prefetch(w + 64);
            a = vmulq_u32(veorq_u32(a, vld1q_u32(w)), ka); b = vmulq_u32(veorq_u32(b, vld1q_u32(w + 4)), kb); }
        uint32_t t[8]; vst1q_u32(t, a); vst1q_u32(t + 4, b); uint64_t h = 0; for (int i = 0; i < 8; i++) { h ^= t[i]; h *= 0x100000001B3ull; } return h;
    }
#endif
    return 0;
}
