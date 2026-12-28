/* main_vita.c - CPU benchmark of the recompiled game on the PS Vita (no graphics, no sound yet).
   Boots the game from ux0:data/wpd, presses buttons from a fixed script to reach a match, and logs how many
   renders (game frames handed to the graphics chip) per second the Vita CPU manages. Log: ux0:data/wpd/bench.txt */
#include "sh4rt.h"
#include "aica.h"
#include <arm_neon.h>
#include <malloc.h>
#include "arm7.h"
#include "ta_render.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/power.h>
#include <psp2/audioout.h>
#include <psp2/io/fcntl.h>
#include <pthread.h>
#include <psp2/ctrl.h>

int _newlib_heap_size_user = 128 * 1024 * 1024;     /* game RAM/VRAM copies, triangle buffers; vitaGL takes its own memory blocks */
unsigned long g_aica_cpu_us, g_aica_wall_us;   /* build 190 (defined here, used by the profiler line) */
SH4 *g_cpu_for_report;
static uintptr_t g_stack_top;   /* game thread stack start (for the stack-depth measurement) */
extern unsigned long g_stall_limit;
static SceUInt64 t0, tlast; static unsigned nlast;
#define BENCH_SECONDS 240

/* sampling profiler: a thread on core 1 reads g_cur_fn (the guest function entered last, or a runtime phase F000000x) every 0.5 ms
   from PROF_FROM_RENDER on, and the ranking goes to bench.txt at the end */
#define PROF_FROM_RENDER 5100
#define PSLOTS 8192
static struct { uint32_t a; uint32_t n; } ptab[PSLOTS];
/* build 227: vitaShaRK calls these two functions of SceShaccCgExt (GPL-3.0), which patches the shader compiler with extra
   language features. The port's shaders don't use them, and linking a GPL-3.0 library would put the whole VPK under the GPL,
   so the port provides empty versions and does not link SceShaccCgExt: the compiler runs as Sony shipped it. */
int sceShaccCgExtEnableExtensions(void) { return 0; }
void sceShaccCgExtDisableExtensions(void) { }
static volatile int prof_on; static unsigned prof_total, prof_lost;
int g_log_verbose;   /* build 224: ux0:data/wpd/debug_log.txt present = full diagnostics in bench.txt (per-second timelines, GPU timing,
                        sampling profiler, frame-pacing trace); otherwise only start-up information, warnings, stalls and hang reports */
static struct { uint32_t a; uint32_t n; } wtab[PSLOTS]; static unsigned w_total;
static struct { uint32_t a; uint32_t n; } rtab[PSLOTS];   /* build 110: work-window samples by frame phase (g_region) */
/* build 111: inclusive cost by caller. At each work-window sample, every value in the live part of the guest stack (its stack
   pointer up to the top, at most 4 KB) that looks like a return address into the game's code is counted once: a caller whose
   return address is on the stack in X% of the samples has X% of the frame's work below it. */
#define STSLOTS 4096u
static struct { uint32_t a; uint32_t n; } sttab[STSLOTS];   /* the same, only samples between STARTRENDER and the next frame's list end */
extern volatile int g_work_win;
/* per-frame timing (build 80): work = STARTRENDER -> first list end, interval = STARTRENDER -> next STARTRENDER, both in 1 ms buckets.
   Samples of frames whose work took over 16 ms go into a table of their own, to see what the slow frames do. */
static unsigned hist_int[64], hist_work[64], late_short; static SceUInt64 fm_start, fm_prev; static volatile unsigned g_fid; static volatile uint8_t fslow[64]; static unsigned fwork[64];
uint64_t now_us(void) { return sceKernelGetProcessTimeWide(); }
#include <psp2/kernel/clib.h>
static int fastcpy_on = -1;
void *fast_memcpy(void *d, const void *s, size_t n) {   /* texture DMA copy: sceClibMemcpy only if ux0:data/wpd/clib_memcpy.txt exists (build 82: no faster than memcpy) */
    if (fastcpy_on < 0) { FILE *f = fopen("ux0:data/wpd/clib_memcpy.txt", "r"); fastcpy_on = f != NULL; if (f) fclose(f); }
    return fastcpy_on ? sceClibMemcpy(d, s, n) : memcpy(d, s, n);
}
static unsigned long spk_frames, spk_sum, spk_max;   /* build 112: renders with cage-spark quads, their total and the most in one render */
void frame_mark(int what) {
    SceUInt64 t = sceKernelGetProcessTimeWide();
    if (what == 0) {
        { extern unsigned long g_s24_spark_frame; unsigned long n = g_s24_spark_frame; g_s24_spark_frame = 0;
          if (n) { spk_frames++; spk_sum += n; if (n > spk_max) spk_max = n; } }
        if (fm_prev) { unsigned d = (unsigned)((t - fm_prev) / 1000); hist_int[d < 63 ? d : 63]++; if (t - fm_prev > 20000 && fwork[g_fid & 63] < 16000) late_short++; }
        {   /* build 138: one timeline line per 60 renders (about a second): renders/s, frame work average and maximum, lit model
               vertices and sprite tile copies per render - to find short stretches like the match opening */
            static unsigned tl_n, tl_wmax; static unsigned long tl_wsum, tl_lit0, tl_til0; static SceUInt64 tl_t0; static unsigned tl_r;
            extern unsigned long g_lit_verts, g_eeec_tot; unsigned pw = fwork[g_fid & 63];
            if (tl_t0) { tl_n++; tl_wsum += pw; if (pw > tl_wmax) tl_wmax = pw; }
            if (g_log_verbose && (!tl_t0 || tl_n >= 60)) {
                { extern unsigned long g_tadma_us, g_tadma_kb; static unsigned long d0, k0;
                if (tl_t0) fprintf(stderr, "TL r%u %.1f/s work avg %.1f max %.1f ms, lit %lu, tiles %lu per render, list DMA %.2f ms %lu KB\n", tl_r, tl_n * 1e6 / (double)(t - tl_t0),
                                   tl_wsum / 1000.0 / tl_n, tl_wmax / 1000.0, (g_lit_verts - tl_lit0) / tl_n, (g_eeec_tot - tl_til0) / tl_n, (g_tadma_us - d0) / 1000.0 / tl_n, (g_tadma_kb - k0) / tl_n);
                d0 = g_tadma_us; k0 = g_tadma_kb; }
                { extern unsigned long g_litchk_n, g_litchk_bad; static unsigned long n0;
                  extern unsigned long g_litneon_why[4], g_litneon_n; static unsigned long v0;
                  static unsigned long w0; unsigned long wsum = g_litneon_why[0] + g_litneon_why[1] + g_litneon_why[2] + g_litneon_why[3];
                  if (tl_t0 && (g_litchk_n != n0 || g_litneon_n != v0 || wsum != w0)) fprintf(stderr, "TC r%u NEON lighting: %lu vertices this second; check %lu compared, %lu differ (total); scalar because of calls %lu / matrix %lu / lights %lu / vertex %lu (total)\n",
                      tl_r, (g_litneon_n - v0) , g_litchk_n, g_litchk_bad, g_litneon_why[0], g_litneon_why[1], g_litneon_why[2], g_litneon_why[3]);
                  n0 = g_litchk_n; v0 = g_litneon_n; w0 = wsum;
                  { extern unsigned long g_lit_calls, g_lit_ramq, g_lit_other; static unsigned long a0, b0, c0;
                    if (tl_t0 && g_lit_calls != a0) fprintf(stderr, "TQ r%u lighting calls %lu: queue to RAM %lu, other non-TA %lu\n", tl_r, g_lit_calls - a0, g_lit_ramq - b0, g_lit_other - c0);
                    a0 = g_lit_calls; b0 = g_lit_ramq; c0 = g_lit_other; } }
                { extern unsigned long g_lt_us[2], g_lt_setup_us[2], g_lt_poll_us[2], g_lt_polls[2], g_lt_calls[2], g_lt_verts[2], g_ls_us, g_ls_calls;
                  static unsigned long u0[2], s0[2], p0[2], q0[2], c0[2], v0[2], lu0, lc0;   /* build 152: measured times (us) */
                  if (tl_t0 && (g_lt_calls[0] + g_lt_calls[1] != c0[0] + c0[1])) {
                      double n_ = tl_n ? (double)tl_n : 1.0;
                      fprintf(stderr, "TW r%u lighting NEON: %lu calls %lu verts %.2f ms/render (set-up %.2f, interrupts %.2f in %lu) | scalar: %lu calls %lu verts %.2f ms/render (set-up %.2f, interrupts %.2f in %lu) | strips 8C17959C: %lu calls %.2f ms/render\n",
                          tl_r, g_lt_calls[0] - c0[0], g_lt_verts[0] - v0[0], (g_lt_us[0] - u0[0]) / 1000.0 / n_, (g_lt_setup_us[0] - s0[0]) / 1000.0 / n_, (g_lt_poll_us[0] - p0[0]) / 1000.0 / n_, g_lt_polls[0] - q0[0],
                          g_lt_calls[1] - c0[1], g_lt_verts[1] - v0[1], (g_lt_us[1] - u0[1]) / 1000.0 / n_, (g_lt_setup_us[1] - s0[1]) / 1000.0 / n_, (g_lt_poll_us[1] - p0[1]) / 1000.0 / n_, g_lt_polls[1] - q0[1],
                          g_ls_calls - lc0, (g_ls_us - lu0) / 1000.0 / n_); }
                  for (int k_ = 0; k_ < 2; k_++) { u0[k_] = g_lt_us[k_]; s0[k_] = g_lt_setup_us[k_]; p0[k_] = g_lt_poll_us[k_]; q0[k_] = g_lt_polls[k_]; c0[k_] = g_lt_calls[k_]; v0[k_] = g_lt_verts[k_]; }
                  lu0 = g_ls_us; lc0 = g_ls_calls; }
                { extern unsigned long g_ls_ab_us[2], g_ls_ab_calls[2], g_strip_k_its, g_strip_qkind[3]; static unsigned long a0[2], b0[2], k0, q0[3];
                  if (tl_t0 && g_ls_ab_calls[0] + g_ls_ab_calls[1] != b0[0] + b0[1]) fprintf(stderr, "TS r%u strips old loop: %lu calls %.2f us/call | kernel: %lu calls %.2f us/call, %lu kernel vertices | queues: polygon port %lu, RAM %lu, other %lu\n", tl_r,
                      g_ls_ab_calls[0] - b0[0], (g_ls_ab_calls[0] - b0[0]) ? (double)(g_ls_ab_us[0] - a0[0]) / (g_ls_ab_calls[0] - b0[0]) : 0.0,
                      g_ls_ab_calls[1] - b0[1], (g_ls_ab_calls[1] - b0[1]) ? (double)(g_ls_ab_us[1] - a0[1]) / (g_ls_ab_calls[1] - b0[1]) : 0.0, g_strip_k_its - k0,
                      g_strip_qkind[0] - q0[0], g_strip_qkind[1] - q0[1], g_strip_qkind[2] - q0[2]);
                  for (int k_ = 0; k_ < 2; k_++) { a0[k_] = g_ls_ab_us[k_]; b0[k_] = g_ls_ab_calls[k_]; } k0 = g_strip_k_its; for (int k_ = 0; k_ < 3; k_++) q0[k_] = g_strip_qkind[k_]; }
                { extern unsigned long g_cdda_frames, g_cdda_reads, g_cdda_us; static unsigned long cf0, cr0, cu0, ak0, ai0, au0; if (tl_t0) fprintf(stderr, "TA r%u audio: CD %lu frames, %lu file reads; sound chip %lu key-ons, %lu ARM instructions (%.2f ms per render), up to %lu voices; native %.1f%%%s (hand-written %.1f%%%s); mixer %.2f ms per render%s (fast blocks %lu, exact %lu, ADPCM cache %lu); sound chip CPU time %.2f ms (wall %.2f); audio thread %.2f ms per render\n", tl_r, g_cdda_frames - cf0, g_cdda_reads - cr0, g_aica_keyons - ak0, g_aica_arm_instr - ai0, (g_aica_arm_us - au0) / 1000.0 / (tl_n ? tl_n : 1), g_aica_active_max, ({ extern unsigned long g_arm_nat_instr; static unsigned long ni0_, ai1_; double p_ = (g_aica_arm_instr - ai1_) ? 100.0 * (g_arm_nat_instr - ni0_) / (g_aica_arm_instr - ai1_) : 0.0; ni0_ = g_arm_nat_instr; ai1_ = g_aica_arm_instr; p_; }), ({ extern int g_arm_nat_os; g_arm_nat_os ? " (-Os copy)" : ""; }), ({ extern unsigned long g_arm_hand_instr; static unsigned long hi0_, ai2_; double p_ = (g_aica_arm_instr - ai2_) ? 100.0 * (g_arm_hand_instr - hi0_) / (g_aica_arm_instr - ai2_) : 0.0; hi0_ = g_arm_hand_instr; ai2_ = g_aica_arm_instr; p_; }), ({ extern int g_arm_hand_on, g_arm_hand_ok; !g_arm_hand_on ? ", off" : g_arm_hand_ok ? "" : ", code differs"; }), ({ extern unsigned long g_aica_mix_us; static unsigned long mu0_; double r_ = (g_aica_mix_us - mu0_) / 1000.0 / (tl_n ? tl_n : 1); mu0_ = g_aica_mix_us; r_; }), ({ extern int g_aica_batch; g_aica_batch ? "" : " (old mixer)"; }), ({ extern unsigned long g_aica_fast_blocks; static unsigned long f0_; unsigned long d_ = g_aica_fast_blocks - f0_; f0_ = g_aica_fast_blocks; d_; }), ({ extern unsigned long g_aica_slow_blocks; static unsigned long s0_; unsigned long d_ = g_aica_slow_blocks - s0_; s0_ = g_aica_slow_blocks; d_; }), ({ extern unsigned long g_aica_adc_used; static unsigned long a0_; unsigned long d_ = g_aica_adc_used - a0_; a0_ = g_aica_adc_used; d_; }), ({ static unsigned long c0_; double r_ = (g_aica_cpu_us - c0_) / 1000.0 / (tl_n ? tl_n : 1); c0_ = g_aica_cpu_us; r_; }), ({ static unsigned long w0_; double r_ = (g_aica_wall_us - w0_) / 1000.0 / (tl_n ? tl_n : 1); w0_ = g_aica_wall_us; r_; }), (g_cdda_us - cu0) / 1000.0 / (tl_n ? tl_n : 1)); { extern unsigned long g_natstrip_calls[2], g_natstrip_decl[2]; static unsigned long n0_, n1_, d0_, d1_; if (tl_t0 && (g_natstrip_calls[0] != n0_ || g_natstrip_calls[1] != n1_ || g_natstrip_decl[0] != d0_ || g_natstrip_decl[1] != d1_)) { extern unsigned long g_natstrip_uv_calls[2], g_natstrip_uv_decl[2]; static unsigned long u0_, u1_, v0_, v1_;   /* build 244: the textured pair */
                  fprintf(stderr, "TN r%u strip senders: 8C189E88 %lu native, %lu translated; 8C189B34 %lu native, %lu translated; 8C18DF24 %lu native, %lu translated; 8C18E2E0 %lu native, %lu translated\n", tl_r, g_natstrip_calls[0] - n0_, g_natstrip_decl[0] - d0_, g_natstrip_calls[1] - n1_, g_natstrip_decl[1] - d1_,
                          g_natstrip_uv_calls[0] - u0_, g_natstrip_uv_decl[0] - v0_, g_natstrip_uv_calls[1] - u1_, g_natstrip_uv_decl[1] - v1_);
                  u0_ = g_natstrip_uv_calls[0]; u1_ = g_natstrip_uv_calls[1]; v0_ = g_natstrip_uv_decl[0]; v1_ = g_natstrip_uv_decl[1]; } n0_ = g_natstrip_calls[0]; n1_ = g_natstrip_calls[1]; d0_ = g_natstrip_decl[0]; d1_ = g_natstrip_decl[1]; } { extern unsigned long g_l464_calls, g_l464_words, g_l464_bulk, g_l464_vram, g_l464_us, g_l464_chkn, g_l464_chkbad; static unsigned long lc0, lw0, lb0, lv0, lu0; if (tl_t0 && g_l464_calls != lc0) fprintf(stderr, "TC r%u copy loop 8C04B464: %lu runs, %lu words, %lu bulk chunks (%lu to texture memory), %.3f ms per render inside; NEON check %lu of %lu differ\n", tl_r, g_l464_calls - lc0, g_l464_words - lw0, g_l464_bulk - lb0, g_l464_vram - lv0, (g_l464_us - lu0) / 1000.0 / (tl_n ? tl_n : 1), g_l464_chkbad, g_l464_chkn); lc0 = g_l464_calls; lu0 = g_l464_us; lw0 = g_l464_words; lb0 = g_l464_bulk; lv0 = g_l464_vram; } { extern unsigned long g_cdda_late, g_cdda_short, g_cdda_ring_min; static unsigned long lt0; if (tl_t0) fprintf(stderr, "TA r%u audio: %lu late hand-offs, %lu CD starved blocks, ring low %lu frames\n", tl_r, g_cdda_late - lt0, g_cdda_short, g_cdda_ring_min == ~0ul ? 0ul : g_cdda_ring_min); lt0 = g_cdda_late; g_cdda_ring_min = ~0ul; }
                  ak0 = g_aica_keyons; ai0 = g_aica_arm_instr; au0 = g_aica_arm_us;
                  cf0 = g_cdda_frames; cr0 = g_cdda_reads; cu0 = g_cdda_us; }
                { extern unsigned long g_ad16c_calls, g_1638a4_calls, g_166a90_calls[2]; static unsigned long x0, x1, x2, x3;
                  if (tl_t0 && g_ad16c_calls != x0) fprintf(stderr, "TX r%u per render: 8C0AD16C %.1f calls, 8C1638A4 %.1f, 8C166A90 %.1f (native %.1f, translation %.1f)\n", tl_r,
                      (g_ad16c_calls - x0) / (double)tl_n, (g_1638a4_calls - x1) / (double)tl_n, (g_166a90_calls[0] + g_166a90_calls[1] - x2 - x3) / (double)tl_n, (g_166a90_calls[1] - x3) / (double)tl_n, (g_166a90_calls[0] - x2) / (double)tl_n);
                  x0 = g_ad16c_calls; x1 = g_1638a4_calls; x2 = g_166a90_calls[0]; x3 = g_166a90_calls[1]; }

                tl_t0 = t; tl_n = 0; tl_wsum = 0; tl_wmax = 0; tl_lit0 = g_lit_verts; tl_til0 = g_eeec_tot; tl_r = g_fid + 1; } }
        fm_prev = t; fm_start = t; unsigned id = g_fid + 1; fslow[id & 63] = 0; fwork[id & 63] = 0; g_fid = id;
    } else if (fm_start) {
        unsigned w = (unsigned)(t - fm_start); hist_work[w / 1000 < 63 ? w / 1000 : 63]++; fwork[g_fid & 63] = w; if (w > 16000) fslow[g_fid & 63] = 1; fm_start = 0;
    }
}
static struct { uint32_t a; uint32_t n; } stab[PSLOTS]; static unsigned s_total, s_frames; static uint32_t fbuf[512]; static unsigned fcount, fcur = ~0u;
static void slow_take(void) {
    if (fcur != ~0u && fslow[fcur & 63]) { s_frames++;
        for (unsigned j = 0; j < fcount; j++) { uint32_t a = fbuf[j], h = (a >> 1) * 2654435761u >> 19; s_total++;
            for (unsigned k = 0; k < PSLOTS; k++) { unsigned i = (h + k) & (PSLOTS - 1); if (stab[i].a == a) { stab[i].n++; break; } if (!stab[i].a) { stab[i].a = a; stab[i].n = 1; break; } } } }
    fcount = 0;
}
/* build 104: bench.txt without blocking. Every thread's log lines only go into a 1 MB memory ring (stderr's write function is
   replaced in place); the profiler thread alone writes the ring to the memory card. Before this, the 2-second fflush held stderr's
   lock during the card write, so any thread printing at that moment waited for the card: the drawing thread's periodic status
   lines then blocked the drawing hand-off for ~183 ms (the mid-match "freezes"). Writes slower than 30 ms are logged. */
#define LRING (1u << 20)
static char lring[LRING]; static volatile unsigned lhead, ltail, lspin; static unsigned long ldropped;
static _READ_WRITE_RETURN_TYPE (*l_orig_write)(struct _reent *, void *, const char *, _READ_WRITE_BUFSIZE_TYPE); static void *l_orig_cookie;
static _READ_WRITE_RETURN_TYPE l_ring_write(struct _reent *r, void *ck, const char *b, _READ_WRITE_BUFSIZE_TYPE n) {
    (void)r; (void)ck;
    while (__atomic_exchange_n(&lspin, 1u, __ATOMIC_ACQUIRE)) {}
    unsigned h = lhead, t = __atomic_load_n(&ltail, __ATOMIC_ACQUIRE);
    if (LRING - (h - t) > (unsigned)n) { for (unsigned i = 0; i < (unsigned)n; i++) lring[(h + i) & (LRING - 1)] = b[i]; __atomic_store_n(&lhead, h + (unsigned)n, __ATOMIC_RELEASE); }
    else ldropped += (unsigned)n;
    __atomic_store_n(&lspin, 0u, __ATOMIC_RELEASE);
    return n;
}
static void log_drain(void);
static void log_atexit(void) { log_drain(); log_drain(); }   /* exit() from any thread (crash reports): the ring reaches the card */
static void log_ring_init(void) {
    l_orig_write = stderr->_write; l_orig_cookie = stderr->_cookie;
    stderr->_write = l_ring_write;
    atexit(log_atexit);
}
static void log_drain(void) {                            /* profiler thread only: ring -> memory card, outside stderr's lock */
    fflush(stderr);                                      /* stderr's own buffer -> ring (memory only) */
    unsigned h = __atomic_load_n(&lhead, __ATOMIC_ACQUIRE), t = ltail;
    while (t != h) {
        unsigned o = t & (LRING - 1), n = h - t; if (n > LRING - o) n = LRING - o;
        SceUInt64 w0 = sceKernelGetProcessTimeWide();
        l_orig_write(_REENT, l_orig_cookie, lring + o, (_READ_WRITE_BUFSIZE_TYPE)n);
        SceUInt64 w1 = sceKernelGetProcessTimeWide();
        t += n; __atomic_store_n(&ltail, t, __ATOMIC_RELEASE);
        if (ldropped) { unsigned long d = ldropped; ldropped = 0; fprintf(stderr, "  (log ring full: %lu bytes of log lines dropped)\n", d); }
        if (w1 - w0 > 30000) fprintf(stderr, "  LOG WRITE %.0f ms for %u bytes (memory card; no game or drawing thread waits on it now)\n", (w1 - w0) / 1000.0, n);
    }
}
static int prof_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    for (unsigned it = 0;; it++) {
        sceKernelDelayThread(500);
        if (!(it % 4000)) log_drain();   /* every 2 s: bench.txt is buffered in memory (an unbuffered fprintf costs ~5 ms on the game thread;
                                               the 30-second profile report alone stalled the game ~200 ms - the mid-match "freezes") */
        if (!(it % 2000)) sceKernelPowerTick(SCE_KERNEL_POWER_TICK_DEFAULT);   /* once a second: keep the Vita from dimming/suspending (no input, no picture yet) */
        if (!(it % 2000)) {   /* build 203: once a second - if no frame has been drawn for 2 s, say what the other threads are doing */
            static unsigned lf_ = ~0u, same_; extern unsigned g_aud_blocks; extern unsigned long g_aica_samples, g_aica_arm_instr, g_arm_hand_calls, g_arm_hand_instr; uint32_t aica_arm_pc(void);
            if (g_fid == lf_ && !({ extern volatile int g_menu_open; g_menu_open; })) { if (++same_ >= 2 && same_ <= 30) { unsigned q_, d_; ta_thread_stats(&q_, &d_);
                fprintf(stderr, "HANG? no frame for %u s at render %u: audio thread blocks %u, sound samples %lu, ARM instructions %lu, ARM pc %08X, hand-written calls %lu (%lu instructions), decoder %u/%u, game thread at %08X; drawing thread step %u.%u (texture %08X), progress %u, frames drawn %u; free GPU memory %u KB, RAM pool %u KB\n",
                    same_, g_fid, g_aud_blocks, g_aica_samples, g_aica_arm_instr, aica_arm_pc(), g_arm_hand_calls, g_arm_hand_instr, d_, q_, (unsigned)g_cur_fn, ({ extern volatile uint32_t g_gpu_where; g_gpu_where; }), ({ extern volatile uint32_t g_gpu_sub; g_gpu_sub; }), ({ extern volatile uint32_t g_gpu_where_tcw; g_gpu_where_tcw; }), ({ extern volatile uint32_t g_gpu_prog; g_gpu_prog; }), ({ extern volatile uint32_t g_gpu_draws_done; g_gpu_draws_done; }), ({ unsigned gpu_mem_free_kb(int); gpu_mem_free_kb(0); }), ({ unsigned gpu_mem_free_kb(int); gpu_mem_free_kb(1); })); log_drain(); } }
            else same_ = 0;
            lf_ = g_fid; }
        if (!prof_on) continue;
        {   /* build 142: per-second top functions of the work window ("TP"), to compare short stretches (the match opening) */
            static struct { uint32_t a, n; } sec[128]; static unsigned sec_n, sec_it;
            if (g_work_win) { uint32_t a0 = g_cur_fn; unsigned i0 = (a0 * 2654435761u) >> 25; sec_n++;
                for (unsigned k = 0; k < 128; k++) { unsigned i = (i0 + k) & 127; if (sec[i].a == a0) { sec[i].n++; break; } if (!sec[i].a) { sec[i].a = a0; sec[i].n = 1; break; } } }
            if (++sec_it >= 2000) { sec_it = 0;
                if (sec_n) { fprintf(stderr, "TP r%u %u:", g_fid, sec_n);
                    for (int t = 0; t < 8; t++) { int b = -1; for (int i = 0; i < 128; i++) if (sec[i].n && (b < 0 || sec[i].n > sec[b].n)) b = i;
                        if (b < 0) break; fprintf(stderr, " %08X:%u", (unsigned)sec[b].a, sec[b].n); sec[b].n = 0; }
                    fprintf(stderr, "\n"); }
                memset(sec, 0, sizeof sec); sec_n = 0; } }
        uint32_t a = g_cur_fn, h = (a >> 1) * 2654435761u >> 19; prof_total++;
        for (unsigned k = 0; k < PSLOTS; k++) { unsigned i = (h + k) & (PSLOTS - 1);
            if (ptab[i].a == a) { ptab[i].n++; goto done; }
            if (!ptab[i].a) { ptab[i].a = a; ptab[i].n = 1; goto done; } }
        prof_lost++;
    done:;
        { unsigned id = g_fid; if (id != fcur) { slow_take(); fcur = id; } if (g_work_win && fcount < 512) fbuf[fcount++] = a; }
        if (g_work_win && g_cpu_for_report) {
            uint32_t sp = g_cpu_for_report->r[15], seen[160]; unsigned ns = 0;
            if (sp >= 0x8C000000u && sp < 0x8C00F400u) for (uint32_t a = sp & ~3u; a < 0x8C00F400u && a < sp + 4096u && ns < 160; a += 4u) {
                uint32_t w; memcpy(&w, g_ram + (a & 0xFFFFFFu), 4);
                if (w < 0x8C010000u || w >= 0x8C1A3A00u || (w & 1u)) continue;
                unsigned d = 0; while (d < ns && seen[d] != w) d++; if (d < ns) continue; seen[ns++] = w;
                unsigned hh = (w >> 1) * 2654435761u >> 20;
                for (unsigned k = 0; k < STSLOTS; k++) { unsigned i = (hh + k) & (STSLOTS - 1); if (sttab[i].a == w) { sttab[i].n++; break; } if (!sttab[i].a) { sttab[i].a = w; sttab[i].n = 1; break; } } } }
        if (g_work_win) { uint32_t rg = g_region ? g_region : 1u, hr = (rg >> 1) * 2654435761u >> 19;
            for (unsigned k = 0; k < PSLOTS; k++) { unsigned i = (hr + k) & (PSLOTS - 1); if (rtab[i].a == rg) { rtab[i].n++; break; } if (!rtab[i].a) { rtab[i].a = rg; rtab[i].n = 1; break; } } }
        if (g_work_win) { w_total++; for (unsigned k = 0; k < PSLOTS; k++) { unsigned i = (h + k) & (PSLOTS - 1);
            if (wtab[i].a == a) { wtab[i].n++; break; } if (!wtab[i].a) { wtab[i].a = a; wtab[i].n = 1; break; } } }
    }
    return 0;
}
static int pcmp(const void *x, const void *y) { return (int)((const typeof(ptab[0]) *)y)->n - (int)((const typeof(ptab[0]) *)x)->n; }
static void prof_report(unsigned n0, unsigned n1, double secs) {   /* ranking of one window, then a fresh window starts */
    prof_on = 0; sceKernelDelayThread(2000);
    qsort(ptab, PSLOTS, sizeof ptab[0], pcmp);
    fprintf(stderr, "profile renders %u-%u (%.1f renders/s): %u samples every 0.5 ms of the game thread; F0000001 = drawing hand-off, F0000002 = polygon stream parsing, F0000003 = disc reads, F0000004 = texture DMA copies, F0000005 = texture snapshot copies by the game thread\n", n0, n1, (n1 - n0) / secs, prof_total);
    for (int i = 0; i < 25 && ptab[i].n; i++) fprintf(stderr, "  %5.1f%%  %08X  (%u)\n", 100.0 * ptab[i].n / prof_total, (unsigned)ptab[i].a, (unsigned)ptab[i].n);
    { extern unsigned g_eeec_st[16]; unsigned nr = n1 > n0 ? n1 - n0 : 1; static const char *nm[8] = {"translated","RAM bulk","VRAM bulk","slow dst RAM","slow dst 04","slow dst 05","slow dst other","slow src not RAM"};
      fprintf(stderr, "  block copier 8C15EEEC per render:"); for (int k = 0; k < 8; k++) if (g_eeec_st[2*k]) fprintf(stderr, " %s %.1f calls %.0f blocks;", nm[k], (double)g_eeec_st[2*k] / nr, (double)g_eeec_st[2*k+1] / nr);
      { extern int g_eeec_pf_mode; extern unsigned g_eeec_seq_s, g_eeec_seq_d; unsigned nc = g_eeec_st[2] ? g_eeec_st[2] : 1;
        fprintf(stderr, " prefetch mode %d; source follows the previous %.0f%%, destination %.0f%%", g_eeec_pf_mode, 100.0 * g_eeec_seq_s / nc, 100.0 * g_eeec_seq_d / nc);
        g_eeec_seq_s = g_eeec_seq_d = 0; }   /* build 134: prefetch mode fixed at 1 (bench133: ~0.1 ms) */
      fprintf(stderr, "\n"); memset(g_eeec_st, 0, sizeof g_eeec_st); }
    { extern unsigned long g_lit_calls, g_lit_verts, g_lit_dir, g_lit_dir_lit, g_lit_pt, g_lit_pt_lit; unsigned nr = n1 > n0 ? n1 - n0 : 1;
      fprintf(stderr, "  lit vertices (8C1798B4): %lu calls, %lu vertices per render; per vertex %.2f directional lights (%.2f facing), %.2f point lights (%.2f in reach)\n",
              g_lit_calls / nr, g_lit_verts / nr, g_lit_verts ? (double)g_lit_dir / g_lit_verts : 0.0, g_lit_verts ? (double)g_lit_dir_lit / g_lit_verts : 0.0,
              g_lit_verts ? (double)g_lit_pt / g_lit_verts : 0.0, g_lit_verts ? (double)g_lit_pt_lit / g_lit_verts : 0.0);
      g_lit_calls = g_lit_verts = g_lit_dir = g_lit_dir_lit = g_lit_pt = g_lit_pt_lit = 0; }
    { extern unsigned long g_texdma_n, g_texdma_bytes; unsigned nr = n1 > n0 ? n1 - n0 : 1;
      extern unsigned long g_texdma_us, g_texdma_cow, g_texdma_async;
      fprintf(stderr, "  texture DMAs: %lu per render, %lu KB per render, %.2f ms per render on the game thread, %.1f snapshot pages copied by the game thread per render, %.1f per render copied on another core\n", g_texdma_n / nr, g_texdma_bytes / nr / 1024, g_texdma_us / 1000.0 / nr, (double)g_texdma_cow / nr, (double)g_texdma_async / nr);
      { extern unsigned long g_texdma_copied; fprintf(stderr, "  texture DMAs: %lu KB per render actually changed (copied)\n", g_texdma_copied / nr / 1024); g_texdma_copied = 0; }
      g_texdma_n = g_texdma_bytes = g_texdma_us = g_texdma_cow = g_texdma_async = 0; }
    unsigned all_ = prof_total;
    memset(ptab, 0, sizeof ptab); prof_total = prof_lost = 0;
    if (w_total) {   /* where the frame's own work goes (STARTRENDER -> list end of the next frame): what decides 60 vs 30 */
        qsort(wtab, PSLOTS, sizeof wtab[0], pcmp);
        fprintf(stderr, "  work window only (STARTRENDER to the next list end): %u samples = %.1f%% of all\n", w_total, 100.0 * w_total / (all_ ? all_ : 1));
        for (int i = 0; i < 60 && wtab[i].n; i++) fprintf(stderr, "    %5.1f%%  %08X  (%u)\n", 100.0 * wtab[i].n / w_total, (unsigned)wtab[i].a, (unsigned)wtab[i].n);
        qsort(rtab, PSLOTS, sizeof rtab[0], pcmp);
        fprintf(stderr, "  work window by frame phase (callee of a REGION_PARENTS function; F0000010 = interrupt handlers, 00000001 = outside every phase):\n");
        for (int i = 0; i < 40 && rtab[i].n; i++) fprintf(stderr, "    %5.1f%%  phase %08X  (%u)\n", 100.0 * rtab[i].n / w_total, (unsigned)rtab[i].a, (unsigned)rtab[i].n);
        memset(rtab, 0, sizeof rtab);
        qsort(sttab, STSLOTS, sizeof sttab[0], pcmp);
        fprintf(stderr, "  work window, inclusive by return address on the guest stack (caller's call site + 4; %% of work samples with it on the stack):\n");
        for (int i = 0; i < 60 && sttab[i].n; i++) fprintf(stderr, "    %5.1f%%  ret %08X  (%u)\n", 100.0 * sttab[i].n / w_total, (unsigned)sttab[i].a, (unsigned)sttab[i].n);
        memset(sttab, 0, sizeof sttab);
        memset(wtab, 0, sizeof wtab); w_total = 0;
    }
    { fprintf(stderr, "  frame work (STARTRENDER -> list end), ms: frames"); for (int i = 0; i < 64; i++) if (hist_work[i]) fprintf(stderr, " %d:%u", i, hist_work[i]);
      fprintf(stderr, "\n  frame interval (STARTRENDER -> STARTRENDER), ms: frames"); for (int i = 0; i < 64; i++) if (hist_int[i]) fprintf(stderr, " %d:%u", i, hist_int[i]);
      fprintf(stderr, "\n  intervals over 20 ms after a frame with under 16 ms of work: %u\n", late_short);
      { extern unsigned long g_vtx_calls, g_vtx_verts, g_vtx_hist[4], g_strip_calls, g_strip_strips, g_strip_verts; unsigned nr = n1 > n0 ? n1 - n0 : 1;
        fprintf(stderr, "  8C190578: %lu calls, %lu vertices per render (calls with <16: %lu, 16-63: %lu, 64-255: %lu, 256+: %lu per render); 8C18D154: %lu calls, %lu strips, %lu vertices per render\n",
            g_vtx_calls / nr, g_vtx_verts / nr, g_vtx_hist[0] / nr, g_vtx_hist[1] / nr, g_vtx_hist[2] / nr, g_vtx_hist[3] / nr, g_strip_calls / nr, g_strip_strips / nr, g_strip_verts / nr);
        g_vtx_calls = g_vtx_verts = g_strip_calls = g_strip_strips = g_strip_verts = 0; g_vtx_hist[0] = g_vtx_hist[1] = g_vtx_hist[2] = g_vtx_hist[3] = 0; }
      { extern unsigned long g_s24_calls, g_s24_verts; unsigned nr = n1 > n0 ? n1 - n0 : 1;
        fprintf(stderr, "  8C163978: %lu calls, %lu vertices per render\n", g_s24_calls / nr, g_s24_verts / nr); g_s24_calls = g_s24_verts = 0;
        { extern unsigned long g_s24_spark; fprintf(stderr, "  cage sparks (8C163978 called by 8C032792): %lu quads in %lu renders (avg %.0f per such render, max %lu)\n",
            g_s24_spark, spk_frames, spk_frames ? (double)spk_sum / spk_frames : 0.0, spk_max); g_s24_spark = 0; spk_frames = spk_sum = spk_max = 0; } }
      memset(hist_work, 0, sizeof hist_work); memset(hist_int, 0, sizeof hist_int); late_short = 0; }
    if (s_total) {
        qsort(stab, PSLOTS, sizeof stab[0], pcmp);
        fprintf(stderr, "  slow frames only (work over 16 ms): %u frames, %u samples (%.1f ms each on average)\n", s_frames, s_total, 0.5 * s_total / (s_frames ? s_frames : 1));
        for (int i = 0; i < 25 && stab[i].n; i++) fprintf(stderr, "    %5.1f%%  %08X  (%u)\n", 100.0 * stab[i].n / s_total, (unsigned)stab[i].a, (unsigned)stab[i].n);
        memset(stab, 0, sizeof stab); s_total = s_frames = 0;
    }
    prof_on = g_log_verbose;
}

void host_frame_hook(unsigned n) {
    static SceUInt64 pw0; static unsigned pn0; if (!pw0) { pw0 = sceKernelGetProcessTimeWide(); pn0 = n; prof_on = g_log_verbose; }
    SceUInt64 now = sceKernelGetProcessTimeWide();
    {   /* hitches: the longest gap between two renders in each 300-render window, frames over 50 ms, and every stall over 100 ms with
           the guest function the game thread was in when the stall ended (g_cur_fn) */
        static SceUInt64 prev; static unsigned max_us, over50, stalls; extern unsigned g_vb_polls;
        if (prev) { unsigned d = (unsigned)(now - prev); if (d > max_us) max_us = d; if (d > 50000) over50++;
            if (d > 100000 && stalls++ < 400) fprintf(stderr, "  STALL %.0f ms before render %u (game in %08X)\n", d / 1000.0, n, (unsigned)g_cur_fn);
            {   /* build 107: a stall of 150-400 ms after render 1000 (not loading screens' longer waits): dump the timing-event ring, up to 8 times */
                extern void sh4_vbring_dump(const char *why); static unsigned dumps;
                if (g_log_verbose && d > 150000 && d < 400000 && n > 1000 && dumps < 8) { char why[64]; snprintf(why, sizeof why, "stall %.0f ms before render %u", d / 1000.0, n); dumps++; sh4_vbring_dump(why); } } }
        prev = now;
        if (g_log_verbose && n % 300 == 0) { fprintf(stderr, "  hitches: longest frame %.1f ms, %u frames over 50 ms in the last 300\n", max_us / 1000.0, over50); max_us = 0; over50 = 0; }
    }
    if (g_log_verbose && n % 300 == 0) {
        double dt = (now - tlast) / 1e6, total = (now - t0) / 1e6;
        unsigned q, d; ta_thread_stats(&q, &d); extern uintptr_t g_min_sp; extern unsigned g_vb_polls, g_vb_delivered; static unsigned lvp, lvd;
        fprintf(stderr, "  vblanks: %.1f per second raised, %.1f interrupts per second taken by the game\n", (g_vb_polls - lvp) / dt, (g_vb_delivered - lvd) / dt); lvp = g_vb_polls; lvd = g_vb_delivered;
        fprintf(stderr, "t=%7.1fs render %6u  %.1f renders/s over the last %u  [frame rate: slowest of game thread and drawing thread, see GPU timing]  decoder %u/%u  stack used %u KB\n", total, n, (n - nlast) / dt, n - nlast, d, q, (unsigned)((g_stack_top - g_min_sp) >> 10));
        { extern unsigned long ta_vs_pages; extern unsigned long long ta_vs_us; static unsigned long lp; static unsigned long long lu;
          extern unsigned long ta_cow_game_pages; static unsigned long lcg;
          fprintf(stderr, "  texture-memory snapshots: %.1f pages (4 KB) marked, %.3f ms per frame on the game thread, %.1f pages copied by the game thread itself (copy-on-write)\n", (ta_vs_pages - lp) / (double)(n - nlast ? n - nlast : 1), (ta_vs_us - lu) / 1000.0 / (n - nlast ? n - nlast : 1), (ta_cow_game_pages - lcg) / (double)(n - nlast ? n - nlast : 1)); lp = ta_vs_pages; lu = ta_vs_us; lcg = ta_cow_game_pages; }
        {   /* the game's own frame pacing: refreshes per frame (graphics library) and the game's requested / applied value */
            uint32_t G = *(uint32_t *)(g_ram + (0x8C1A3A00u & RAM_MASK)) & RAM_MASK;
            fprintf(stderr, "  frame interval: %u refreshes (game wants %u, applied %u, lock flag %u)\n", *(uint32_t *)(g_ram + 0x28FCD8u) + 1u,
                *(uint32_t *)(g_ram + G + 32), *(uint32_t *)(g_ram + G + 36), *(uint32_t *)(g_ram + G + 0x2A4)); }
        tlast = now; nlast = n;
    }
    if (g_log_verbose && now - pw0 > 30000000u) { prof_report(pn0, n, (now - pw0) / 1e6); pw0 = sceKernelGetProcessTimeWide(); pn0 = n; }   /* a profile every 30 s */
}

/* ---- build 212: the port's options menu. Hold L+R and press START: the game waits while it is open (the drawing thread
   shows the last frame with the menu over it); choices are saved as the files the port already reads at start-up. ---- */
extern volatile int g_menu_open, g_menu_sel, g_menu_n; extern volatile unsigned g_menu_redraw; extern char g_menu_lines[8][2][40], g_menu_hint[96];
static void opt_file(const char *p, int present) {
    if (present) { SceUID f = sceIoOpen(p, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0666); if (f >= 0) { sceIoWrite(f, "1\n", 2); sceIoClose(f); } }
    else sceIoRemove(p);
}
static void menu_fill(void) {
    extern int g_widescreen, g_ws_backdrops, g_shadow_oval;
    snprintf(g_menu_lines[0][0], 40, "Screen");       snprintf(g_menu_lines[0][1], 40, "%s", g_widescreen ? "16:9 widescreen" : "4:3");
    snprintf(g_menu_lines[1][0], 40, "Menu sides");   snprintf(g_menu_lines[1][1], 40, "%s%s", g_ws_backdrops ? "Custom art" : "Black", g_widescreen ? "" : " (16:9)");
    snprintf(g_menu_lines[2][0], 40, "Shadows");      snprintf(g_menu_lines[2][1], 40, "%s", g_shadow_oval ? "Simple (faster)" : "Original");
    snprintf(g_menu_lines[3][0], 40, "Resume game");  g_menu_lines[3][1][0] = 0;
    g_menu_n = 4;
}
static void menu_change(int item) {
    extern int g_widescreen, g_ws_backdrops, g_shadow_oval;
    if (item == 0) { g_widescreen = !g_widescreen; SceUID f = sceIoOpen("ux0:data/wpd/widescreen.txt", SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0666);
                     if (f >= 0) { sceIoWrite(f, g_widescreen ? "1\n" : "0\n", 2); sceIoClose(f); } }
    else if (item == 1) { g_ws_backdrops = !g_ws_backdrops; opt_file("ux0:data/wpd/backdrops_off.txt", !g_ws_backdrops); }
    else if (item == 2) { g_shadow_oval = !g_shadow_oval; opt_file("ux0:data/wpd/shadows_original.txt", !g_shadow_oval); }
}
static unsigned menu_buttons(void) {
    SceCtrlData d; memset(&d, 0, sizeof d); sceCtrlPeekBufferPositive(0, &d, 1); unsigned b = d.buttons;
    if (d.ly < 64) b |= SCE_CTRL_UP; if (d.ly > 192) b |= SCE_CTRL_DOWN; if (d.lx < 64) b |= SCE_CTRL_LEFT; if (d.lx > 192) b |= SCE_CTRL_RIGHT;
    return b;
}
static void menu_run(void) {
    g_menu_sel = 0; menu_fill(); snprintf(g_menu_hint, sizeof g_menu_hint, "Up/Down: choose   Left/Right/X: change   O or START: resume");
    g_menu_open = 1; g_menu_redraw++;
    fprintf(stderr, "OPTIONS menu opened\n");
    unsigned prev = menu_buttons(), rep = 0;
    for (;;) {
        sceKernelDelayThread(16000);
        unsigned b = menu_buttons(), pr = b & ~prev; prev = b;
        if ((b & (SCE_CTRL_UP | SCE_CTRL_DOWN)) && !pr) { if (++rep > 20 && !(rep % 5)) pr |= b & (SCE_CTRL_UP | SCE_CTRL_DOWN); } else rep = 0;   /* held: repeat */
        int n = g_menu_n, sel = g_menu_sel;
        if (pr & SCE_CTRL_UP) sel = (sel + n - 1) % n;
        if (pr & SCE_CTRL_DOWN) sel = (sel + 1) % n;
        g_menu_sel = sel;
        if (pr & (SCE_CTRL_CIRCLE | SCE_CTRL_START)) break;
        if (pr & (SCE_CTRL_LEFT | SCE_CTRL_RIGHT | SCE_CTRL_CROSS)) { if (sel == n - 1) { if (pr & SCE_CTRL_CROSS) break; } else { menu_change(sel); menu_fill(); } }
        g_menu_redraw++;
    }
    for (int k = 0; k < 200 && menu_buttons(); k++) sceKernelDelayThread(10000);   /* let go of the buttons first: the game does not see them */
    g_menu_open = 0; g_menu_redraw++;
    { extern int g_widescreen, g_ws_backdrops, g_shadow_oval; fprintf(stderr, "OPTIONS menu closed: screen %s, menu sides %s, shadows %s\n", g_widescreen ? "16:9" : "4:3", g_ws_backdrops ? "custom art" : "black", g_shadow_oval ? "simple" : "original"); }
}
/* the Vita's buttons as a Dreamcast pad: Cross=A, Circle=B, Square=X, Triangle=Y, START, D-pad; L/R = the analog triggers */
static volatile uint8_t g_rx = 128, g_ry = 128;
void host_stick(uint8_t *x, uint8_t *y) { *x = g_rx; *y = g_ry; }
uint16_t host_pad(uint8_t *ltrig, uint8_t *rtrig) {
    static int mode_set; if (!mode_set) { mode_set = 1; sceCtrlSetSamplingMode(SCE_CTRL_MODE_ANALOG); }
    SceCtrlData d; memset(&d, 0, sizeof d); sceCtrlPeekBufferPositive(0, &d, 1);
    {   /* build 212: L+R+START opens the options menu (the game waits until it is closed) */
        static int st_was; int st = (d.buttons & SCE_CTRL_START) != 0, lr = (d.buttons & (SCE_CTRL_LTRIGGER | SCE_CTRL_L1)) && (d.buttons & (SCE_CTRL_RTRIGGER | SCE_CTRL_R1));
        if (st && !st_was && lr) { st_was = 1; menu_run(); *ltrig = *rtrig = 0; return 0; }
        st_was = st; }
    g_rx = d.rx; g_ry = d.ry;                                                     /* right stick: the Dreamcast's analog stick (host_stick) */
    uint16_t m = 0; unsigned b = d.buttons;
    if (b & SCE_CTRL_CROSS) m |= 4; if (b & SCE_CTRL_CIRCLE) m |= 2; if (b & SCE_CTRL_SQUARE) m |= 1024; if (b & SCE_CTRL_TRIANGLE) m |= 512;
    if (d.lx < 64) b |= SCE_CTRL_LEFT; if (d.lx > 192) b |= SCE_CTRL_RIGHT;   /* left stick acts as the D-pad (dead zone in the middle) */
    if (d.ly < 64) b |= SCE_CTRL_UP; if (d.ly > 192) b |= SCE_CTRL_DOWN;
    if (b & SCE_CTRL_START) m |= 8; if (b & SCE_CTRL_UP) m |= 16; if (b & SCE_CTRL_DOWN) m |= 32; if (b & SCE_CTRL_LEFT) m |= 64; if (b & SCE_CTRL_RIGHT) m |= 128;
    *ltrig = (b & (SCE_CTRL_LTRIGGER | SCE_CTRL_L1)) ? 255 : 0; *rtrig = (b & (SCE_CTRL_RTRIGGER | SCE_CTRL_R1)) ? 255 : 0;   /* the shoulder buttons report as L/R trigger or as L1/R1 depending on the call */
    {   /* SELECT (not a Dreamcast button): capture the next drawn frame + its draw list (gpu_vita.inc) */
        extern volatile int g_gpu_shot; static int was;
        int sel = (d.buttons & SCE_CTRL_SELECT) != 0;
        if (sel && !was) {   /* build 121: R + SELECT toggles the sprite characters' second (semi-transparent) pass; SELECT alone: screenshot */
            if ((d.buttons & (SCE_CTRL_RTRIGGER | SCE_CTRL_R1)) && (d.buttons & (SCE_CTRL_LTRIGGER | SCE_CTRL_L1))) {   /* build 193: L+R+SELECT switches 4:3 / 16:9 (was the build 123 A74 capture) */
                extern int g_widescreen; g_widescreen = !g_widescreen;
                SceUID f_ = sceIoOpen("ux0:data/wpd/widescreen.txt", SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0666);   /* remembered for the next launch */
                if (f_ >= 0) { sceIoWrite(f_, g_widescreen ? "1\n" : "0\n", 2); sceIoClose(f_); }
                fprintf(stderr, "  DISPLAY %s (L+R+SELECT)\n", g_widescreen ? "16:9" : "4:3"); }
            else if (d.buttons & (SCE_CTRL_RTRIGGER | SCE_CTRL_R1)) { extern int g_shadow_oval; g_shadow_oval = !g_shadow_oval;   /* build 124: simple / original shadows */
                fprintf(stderr, "  SHADOWS %s (R+SELECT)\n", g_shadow_oval ? "SIMPLE (oval)" : "ORIGINAL"); }
            else if (g_log_verbose && (d.buttons & (SCE_CTRL_LTRIGGER | SCE_CTRL_L1))) { extern int g_sprite_pass0_off; g_sprite_pass0_off = !g_sprite_pass0_off;   /* build 122: L+SELECT, first pass (debug_log.txt only since build 225) */
                fprintf(stderr, "  SPRITE PASS 1 %s (L+SELECT)\n", g_sprite_pass0_off ? "OFF" : "ON"); }
            else if (g_log_verbose) g_gpu_shot = 1; }   /* screenshot + draw list: debug_log.txt only (build 225) */
        was = sel; }
    return m;
}
static void *game_thread(void *p) {
    { char here; g_stack_top = (uintptr_t)&here; }
    sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_0);   /* game on core 0; profiler core 1; polygon decoder core 2 */
    t0 = tlast = sceKernelGetProcessTimeWide();
    sh4_dispatch((SH4 *)p, 0x8C010000u);
    fprintf(stderr, "startup function returned\n");
    return NULL;
}


/* build 118 benchmark (runs instead of the game when ux0:data/wpd/a74b/s00.bin exists): 8C046A74 on captured PC snapshots,
   translated (mode 1) / native without fast items (mode 2) / native with fast items (mode 0); "hot" = the same call repeated,
   "cold" = 4 MB of other memory touched before each call (like the game, where much other code and data runs in between) */
extern int g_a74_mode; void f_8c046a74(SH4 *c);
static void *a74_bench(void *arg) {
    (void)arg; static uint8_t *ram0; static uint8_t *junk; ram0 = malloc(16u << 20); junk = malloc(4u << 20);
    for (int s = 0; s < 3; s++) {
        char p[64]; snprintf(p, sizeof p, "ux0:data/wpd/a74b/s%02d.bin", s); SceUID fd = sceIoOpen(p, SCE_O_RDONLY, 0); if (fd < 0) continue;
        SH4 c0; unsigned d; sceIoRead(fd, &c0, sizeof c0); sceIoRead(fd, &d, 4);
        size_t n = 0; for (;;) { int r = sceIoRead(fd, ram0 + n, (16u << 20) - n); if (r <= 0) break; n += (size_t)r; } sceIoClose(fd);
        for (int cold = 0; cold < 2; cold++) for (int mode = 1; mode >= 0; mode = mode == 1 ? 2 : mode - 2) {
            g_a74_mode = mode; extern unsigned g_irq_div, g_irq_mask_enter, g_irq_mask_back; g_irq_mask_enter = g_irq_mask_back = 0xFFFFFFFFu;
            memcpy(g_ram, ram0, 16u << 20); uint64_t tot = 0; int reps = 40;
            for (int r = 0; r < reps; r++) { SH4 c = c0; g_irq_div = 1000;
                if (cold) for (unsigned k = 0; k < (4u << 20); k += 32) junk[k]++;
                uint64_t t0 = now_us(); f_8c046a74(&c); tot += now_us() - t0; }
            fprintf(stderr, "A74BENCH snapshot %d %s mode %d (%s): %.1f us per call\n", s, cold ? "cold" : "hot ", mode,
                    mode == 1 ? "translated" : mode == 2 ? "native, no fast items" : "native + fast items", (double)tot / reps);
            if (mode == 0) break;
        }
    }
    fprintf(stderr, "A74BENCH done\n"); return NULL;
}
/* build 163: CD-audio player. The drive commands (sh4rt.c) post play / pause / resume / stop; this thread streams the raw track
   files (2352-byte sectors = 588 stereo 16-bit frames at 44.1 kHz, the format the Vita plays directly) to a BGM output port,
   repeats as asked, and reports the end of a play back to the drive. Core 1, high priority, ~37 KB file read every ~0.2 s. */
extern volatile uint32_t g_cdda_seq, g_cdda_op, g_cdda_lba0, g_cdda_lba1, g_cdda_rep, g_cdda_ended_seq, g_cdda_pos;
extern int sh4_cdda_locate(uint32_t lba, int *track, long *off, uint32_t *left);
volatile int g_cdda_vol = 32768;
unsigned long aica_now_us(void) { return (unsigned long)sceKernelGetProcessTimeWide(); }              /* 32768 = as recorded */
unsigned long g_cdda_frames, g_cdda_reads, g_cdda_us;
/* build 165: the file reads moved to their own thread (wpd_cdrd, core 2), which keeps up to ~3 s of decoded frames in a
   ring; the mixing thread (wpd_cdda) never touches the file system, so a slow memory-card read can no longer stop the
   output. Two output buffers alternate (the port plays one while the next is mixed). */
unsigned long g_cdda_short, g_cdda_late, g_cdda_ring_min = ~0ul;
#define CR_N 131072u                                    /* ring frames (power of two), ~2.97 s */
static uint32_t cr_buf[CR_N];                           /* stereo 16-bit frames */
static volatile uint32_t cr_head, cr_tail;              /* written by the reader / the mixer */
static volatile uint32_t cr_gen, cr_flush_at;           /* a new play or a stop: the mixer drops what is buffered */
static volatile int cr_paused, cr_end_pending, cr_playing; static volatile uint32_t cr_end_at, cr_end_seq;
static int cdrd_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    enum { NS = 16 };
    static uint8_t buf[NS * 2352];
    uint32_t seen = 0, a0 = 0, pos = 0, end = 0, rep = 0; int playing = 0, ftrack = -1; SceUID fh = -1;
    const char *dir = getenv("WPD_DISC"), *fmt = getenv("WPD_TRACK_FMT");
    for (;;) {
        uint32_t sq = g_cdda_seq;
        if (sq != seen) {
            __sync_synchronize(); uint32_t op = g_cdda_op;
            if (op == 1 || op == 4) {                    /* play / stop: drop the buffered frames */
                cr_end_pending = 0; cr_flush_at = cr_head; __sync_synchronize(); cr_gen++; cr_paused = 0;
                if (op == 1) { a0 = pos = g_cdda_lba0; end = g_cdda_lba1; rep = g_cdda_rep; playing = 1; } else { playing = 0; end = 0; }
                cr_playing = playing;
            }
            else if (op == 2) cr_paused = 1;
            else if (op == 3) { if (playing || cr_head != cr_tail) cr_paused = 0; else g_cdda_ended_seq = sq; }
            seen = sq;
            fprintf(stderr, "CD audio: op %u, LBA %u-%u, repeat %u\n", (unsigned)op, (unsigned)g_cdda_lba0, (unsigned)g_cdda_lba1, (unsigned)g_cdda_rep);
        }
        if (!playing || CR_N - (cr_head - cr_tail) < NS * 588u + 2048u) { sceKernelDelayThread(4000); continue; }
        if (pos >= end) {
            if (rep == 15u || rep > 0u) { if (rep != 15u) rep--; pos = a0; }
            else { playing = 0; cr_playing = 0; cr_end_at = cr_head; cr_end_seq = seen; __sync_synchronize(); cr_end_pending = 1; continue; }
        }
        int t; long off; uint32_t left;
        if (!sh4_cdda_locate(pos, &t, &off, &left)) { pos = end; continue; }   /* not audio: treat as the end */
        if (t != ftrack) { if (fh >= 0) sceIoClose(fh); char p[256]; snprintf(p, sizeof p, fmt ? fmt : "%s/track%02d.bin", dir ? dir : "ux0:data/wpd", t); fh = sceIoOpen(p, SCE_O_RDONLY, 0); ftrack = t;
            if (fh < 0) fprintf(stderr, "CD audio: %s missing\n", p); }
        uint32_t k = NS; if (k > left) k = left; if (k > end - pos) k = end - pos;
        if (fh < 0 || sceIoLseek(fh, off, SCE_SEEK_SET) < 0 || sceIoRead(fh, buf, k * 2352u) != (int)(k * 2352u)) memset(buf, 0, k * 2352u);
        g_cdda_reads++; pos += k; g_cdda_pos = pos;
        uint32_t h = cr_head, nf = k * 588u;
        for (uint32_t i = 0; i < nf; i++) { uint32_t f; memcpy(&f, buf + i * 4u, 4); cr_buf[(h + i) & (CR_N - 1u)] = f; }
        __sync_synchronize(); cr_head = h + nf;
    }
    return 0;
}

unsigned g_aud_blocks;   /* build 203: audio thread heartbeat */
#define AUD_BLK 2048u   /* build 176: frames per output block (46 ms; was 1024): room for the audio thread to wait behind the polygon decoder */
static int cdda_thread(SceSize args, void *argp) {
    (void)args; (void)argp;
    int port = sceAudioOutOpenPort(SCE_AUDIO_OUT_PORT_TYPE_BGM, AUD_BLK, 44100, SCE_AUDIO_OUT_MODE_STEREO);
    if (port < 0) { fprintf(stderr, "CD audio: output port not opened (%08X)\n", port); return 0; }
    { int v[2] = { SCE_AUDIO_VOLUME_0DB, SCE_AUDIO_VOLUME_0DB }; sceAudioOutSetVolume(port, SCE_AUDIO_VOLUME_FLAG_L_CH | SCE_AUDIO_VOLUME_FLAG_R_CH, v); }
    static int16_t outb[2][AUD_BLK * 2]; int ob = 0; uint32_t gen = 0; SceUInt64 last = 0;
    for (;;) {
        int16_t *out = outb[ob]; ob ^= 1;
        SceUInt64 t0 = sceKernelGetProcessTimeWide();
        { static SceKernelThreadInfo ti_; ti_.size = sizeof ti_; SceUInt64 c0_ = 0, w0_ = sceKernelGetProcessTimeWide(); if (sceKernelGetThreadInfo(sceKernelGetThreadId(), &ti_) == 0) c0_ = ti_.runClocks;
        { extern unsigned g_aud_blocks; g_aud_blocks++; }
        if (g_aica_on) aica_render(out, AUD_BLK); else memset(out, 0, AUD_BLK * 4);
          extern unsigned long g_aica_cpu_us, g_aica_wall_us; if (sceKernelGetThreadInfo(sceKernelGetThreadId(), &ti_) == 0 && c0_) g_aica_cpu_us += (unsigned long)(ti_.runClocks - c0_); g_aica_wall_us += (unsigned long)(sceKernelGetProcessTimeWide() - w0_); }   /* build 190: CPU time of the sound chip work vs wall time (preemption on core 2) */   /* the sound chip, then the CD audio mixed in */
        uint32_t g = cr_gen; if (g != gen) { __sync_synchronize(); cr_tail = cr_flush_at; gen = g; }
        uint32_t tl = cr_tail, avail = cr_head - tl, n = 0;
        if (avail < g_cdda_ring_min && (cr_head != tl || !cr_end_pending)) g_cdda_ring_min = avail;
        if (!cr_paused) {
            n = avail < AUD_BLK ? avail : AUD_BLK;
            if (cr_end_pending) { uint32_t lim = cr_end_at - tl; if ((int32_t)lim < 0) lim = 0; if (n > lim) n = lim; }
            int v = g_cdda_vol;
            for (uint32_t i = 0; i < n; i++) { uint32_t f = cr_buf[(tl + i) & (CR_N - 1u)];
                int32_t l = out[2 * i] + (((int16_t)(f & 0xFFFFu) * v) >> 15), r = out[2 * i + 1] + (((int16_t)(f >> 16) * v) >> 15);
                out[2 * i] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l); out[2 * i + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r); }
            __sync_synchronize(); cr_tail = tl + n;
            if (cr_end_pending && tl + n == cr_end_at) { cr_end_pending = 0; g_cdda_ended_seq = cr_end_seq; }
            else if (n < AUD_BLK && cr_playing) g_cdda_short++;   /* a play is on but the ring ran dry: the reader fell behind */
        }
        g_cdda_frames += n; SceUInt64 t1 = sceKernelGetProcessTimeWide(); g_cdda_us += (unsigned long)(t1 - t0);
        if (last && t1 - last > (AUD_BLK * 1000000u / 44100u) * 3u / 2u) g_cdda_late++;   /* more than ~1.5 blocks since the last hand-off: the port may have run dry */
        sceAudioOutOutput(port, out); last = sceKernelGetProcessTimeWide();
    }
    return 0;
}
/* build 182: the game's task contexts run as fibers (src/ctxsw.c); each fiber thread joins the game's core */
void sh4_fiber_thread_init(void) { sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_0); }
int main(void) {
    sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_0);   /* game on core 0; profiler core 1; polygon decoder core 2 */
    { extern int g_l464_on; SceUID f_ = sceIoOpen("ux0:data/wpd/l464_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_l464_on = 0; } }   /* build 170 A/B */
    { extern int g_natstrip_on; SceUID f_ = sceIoOpen("ux0:data/wpd/natstrip_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_natstrip_on = 0; } }
    { extern int g_aica_fast; SceUID f_ = sceIoOpen("ux0:data/wpd/aica_fast_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_aica_fast = 0; } }
    { extern int g_arm_nat_on; SceUID f_ = sceIoOpen("ux0:data/wpd/arm_nat_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_arm_nat_on = 0; } }   /* build 187 A/B: interpreter only */
    { extern int g_aica_adc; SceUID f_ = sceIoOpen("ux0:data/wpd/adpcm_cache_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_aica_adc = 0; } }   /* build 189 A/B: decode ADPCM every time */
    { extern int g_arm_nat_os; SceUID f_ = sceIoOpen("ux0:data/wpd/arm_nat_os.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_arm_nat_os = 1; } }
    { extern int g_arm_hand_on; SceUID f_ = sceIoOpen("ux0:data/wpd/arm_hand_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_arm_hand_on = 0; } }
    { extern int g_aica_batch, g_aica_vset; SceUID f_ = sceIoOpen("ux0:data/wpd/aica_mix_old.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_aica_batch = 0; g_aica_vset = 0; } }   /* build 205 A/B: the mixer without cached settings and runs of blocks */   /* build 202 A/B: no hand-written sound driver code */   /* build 191 A/B: the -Os copy of the sound program */
    { extern int g_ws_backdrops; SceUID f_ = sceIoOpen("ux0:data/wpd/backdrops_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_ws_backdrops = 0; } }
    { extern int g_shadow_oval; SceUID f_ = sceIoOpen("ux0:data/wpd/shadows_original.txt", SCE_O_RDONLY, 0); if (f_ >= 0) { sceIoClose(f_); g_shadow_oval = 0; } }   /* build 212: options menu choice */   /* build 194: no custom 16:9 backdrops */   /* build 171 A/B */
    /* 500 MHz CPU (overclock: more heat and battery wear than the stock 444 MHz maximum); 222 MHz bus and GPU */
    int arm_rc = scePowerSetArmClockFrequency(500); scePowerSetBusClockFrequency(222); scePowerSetGpuClockFrequency(222);
    if (arm_rc < 0) scePowerSetArmClockFrequency(444);   /* the system call stops at 444 MHz; 500 needs an overclocking plugin */
    freopen("ux0:data/wpd/log.txt", "w", stdout);
    sceIoRemove("ux0:data/wpd/bench_prev.txt"); sceIoRename("ux0:data/wpd/bench.txt", "ux0:data/wpd/bench_prev.txt");   /* build 174: keep the previous session (crashes) */
    freopen("ux0:data/wpd/bench.txt", "w", stderr);
    { static char errbuf[64 * 1024]; setvbuf(stderr, errbuf, _IOFBF, sizeof errbuf); }   /* flushed every 2 s by the profiler thread (core 1) */
    log_ring_init();   /* build 104: log lines go to a memory ring; only the profiler thread writes to the card */
    setvbuf(stdout, NULL, _IOLBF, 0);   /* every line reaches log.txt at once: a crash would otherwise lose the buffered messages */
    setenv("WPD_DISC", "ux0:data/wpd", 1);
    setenv("WPD_VMU", "ux0:data/wpd/vmu_A1.bin", 1);
    { SceUID f_ = sceIoOpen("ux0:data/wpd/vmu_off.txt", SCE_O_RDONLY, 0); if (f_ >= 0) sceIoClose(f_); else setenv("VMU_ON", "1", 1); }   /* build 181: memory card on (vmu_off.txt = off) */   /* memory card file (raw 128 KB, Flycast-compatible); only used with VMU_ON=1 (not yet) */
    setenv("WPD_TRACK_FMT", "%s/track%02d.bin", 1);
    setenv("FAST_SKIP_RASTER", "1", 1);
    setenv("FRAME_EVERY", "0", 1); setenv("FRAME_MAX", "0", 1); setenv("FRAME_DIR", "ux0:data/wpd/frames", 1);
    { FILE *df = fopen("ux0:data/wpd/debug_log.txt", "r"); if (df) { g_log_verbose = 1; fclose(df); } }
    fprintf(stderr, "log: %s\n", g_log_verbose ? "full diagnostics (debug_log.txt)" : "normal (create ux0:data/wpd/debug_log.txt for full diagnostics)");
    if (g_log_verbose) setenv("VB_DBG", "7900", 1);   /* frame-pacing trace (240 events) in bench.txt; ux0:data/wpd/vbdbg.txt can give another render number */
    { FILE *vf = fopen("ux0:data/wpd/vbdbg.txt", "r"); char b[32]; if (vf) { if (fgets(b, sizeof b, vf)) { b[strcspn(b, "\r\n")] = 0; if (b[0]) setenv("VB_DBG", b, 1); } fclose(vf); } }
    /* no scripted presses any more (the old benchmark script pressed START at render 300/700/1300 and skipped the intro while
       nobody touched the Vita). To run the SWA benchmark again: ux0:data/wpd/pad_script.txt holding the script line. */
    {   /* widescreen option: ux0:data/wpd/widescreen.txt containing 1 (default 4:3 with black bars) */
        extern int g_widescreen; FILE *ws = fopen("ux0:data/wpd/widescreen.txt", "r");
        if (ws) { int v = 0; if (fscanf(ws, "%d", &v) == 1) g_widescreen = v == 1; fclose(ws); }
        fprintf(stderr, "display: %s\n", g_widescreen ? "16:9 (L+R+SELECT switches)" : "4:3 with black bars (L+R+SELECT switches)"); }
    { FILE *ps = fopen("ux0:data/wpd/pad_script.txt", "r"); static char line[1024];
      if (ps) { if (fgets(line, sizeof line, ps)) { line[strcspn(line, "\r\n")] = 0; if (line[0]) setenv("PAD_SCRIPT", line, 1); } fclose(ps); } }
    fprintf(stderr, "ARM clock %d MHz (requested 500, result %08X), bus %d MHz, GPU %d MHz\n", scePowerGetArmClockFrequency(), (unsigned)arm_rc, scePowerGetBusClockFrequency(), scePowerGetGpuClockFrequency());
    fprintf(stderr, "step: memory\n");
    g_stall_limit = ~0ul;
    g_ram = calloc(1, 16 << 20); g_vram = calloc(1, 8 << 20); g_aram = calloc(1, 2 << 20);
    if (!g_ram || !g_vram || !g_aram) { fprintf(stderr, "out of memory\n"); return 1; }
    {   /* build 143: one-off speed test of texture-DMA hash variants (ux0:data/wpd/hashbench.txt present): 6 x 32 KB like a match
           frame, warm (just written) and cold (after touching 8 MB), then the app exits */
        FILE *hb = fopen("ux0:data/wpd/hashbench.txt", "r");
        if (hb) { fclose(hb); sceIoRemove("ux0:data/wpd/hashbench.txt");
            extern uint64_t sh4_hash_bench(int v, const uint8_t *p, uint32_t n);
            uint8_t *src = malloc(192 * 1024 + 64); src = (uint8_t *)(((uintptr_t)src + 63) & ~(uintptr_t)63); uint8_t *big = malloc(8 << 20); uint32_t x = 12345; volatile uint64_t sink = 0;
            static const char *nm[4] = { "current 2-lane", "read-only baseline", "NEON 8 lanes + shift", "NEON 8 lanes" };
            for (int v = 0; v < 4; v++) for (int cold = 0; cold < 2; cold++) {
                uint64_t tot = 0; int reps = 30;
                for (int r = 0; r < reps; r++) {
                    for (int i = 0; i < 192 * 1024; i += 4) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; memcpy(src + i, &x, 4); }
                    if (cold) for (int i = 0; i < (8 << 20); i += 32) big[i]++;
                    uint64_t t0 = sceKernelGetProcessTimeWide();
                    for (int k = 0; k < 6; k++) sink ^= sh4_hash_bench(v, src + k * 32768, 32768);
                    tot += sceKernelGetProcessTimeWide() - t0; }
                fprintf(stderr, "HASHBENCH %-22s %s: %.3f ms per 192 KB\n", nm[v], cold ? "cold" : "warm", tot / 1000.0 / reps); }
            fprintf(stderr, "HASHBENCH done (%llu)\n", (unsigned long long)sink); exit(0); } }
    {   /* build 154: one-off speed test of the lighting native 8C1798B4 on made-up data shaped like a Spike Dome entrance frame
           (225 calls x 36 vertices, 4 directional lights, blocks to main RAM); parts left out one at a time to see what costs.
           ux0:data/wpd/litbench.txt present: runs, writes LITBENCH lines, exits */
        FILE *lb = fopen("ux0:data/wpd/litbench.txt", "r");
        if (lb) { fclose(lb); sceIoRemove("ux0:data/wpd/litbench.txt");
            extern int ovr_8c1798b4(SH4 *c); extern int g_lit_var, g_lt_force; extern unsigned g_irq_div, g_irq_mask_back;
            extern uint32_t sh4_sq[2][8];
            uint32_t x = 777; float fr_; uint32_t u_;
#define LB_R() (x ^= x << 13, x ^= x >> 17, x ^= x << 5, x)
#define LB_F(a) (((int32_t)LB_R() / 2147483648.0f) * (a))
#define LB_WF(ad, f) (fr_ = (f), memcpy(&u_, &fr_, 4), memcpy(g_ram + ((ad) & 0xFFFFFFu), &u_, 4))
#define LB_W32(ad, v) (u_ = (v), memcpy(g_ram + ((ad) & 0xFFFFFFu), &u_, 4))
            {   /* CPU calibration: 10M dependent integer adds (1 cycle each on a Cortex-A9), 10M dependent float adds, 10M float mul-adds */
                uint64_t t0 = sceKernelGetProcessTimeWide(); uint32_t acc = 1; for (uint32_t i = 0; i < 10000000u; i++) { __asm__ volatile("add %0, %0, %1" : "+r"(acc) : "r"(i)); }
                uint64_t t1 = sceKernelGetProcessTimeWide(); float fa = 1.0f, fb = 1e-7f; for (uint32_t i = 0; i < 10000000u; i++) { __asm__ volatile("vadd.f32 %0, %0, %1" : "+t"(fa) : "t"(fb)); }
                uint64_t t2 = sceKernelGetProcessTimeWide(); float fc = 1.0f; for (uint32_t i = 0; i < 10000000u; i++) { __asm__ volatile("vmla.f32 %0, %1, %2" : "+t"(fc) : "t"(fb), "t"(fb)); }
                uint64_t t3 = sceKernelGetProcessTimeWide();
                {   /* memory: 16 KB read 1000 times (L1), 256 KB read 64 times (L2), from the emulated RAM and from a fresh malloc block */
                    uint8_t *mb = malloc(512 * 1024); memset(mb, 1, 512 * 1024); volatile uint32_t sink2 = 0;
                    for (int w = 0; w < 2; w++) { uint8_t *base = w ? mb : g_ram + 0x400000; for (int z = 0; z < 2; z++) { uint32_t sz = z ? 256u * 1024u : 16u * 1024u; int reps = z ? 64 : 1000;
                        uint64_t ta = sceKernelGetProcessTimeWide(); uint32_t acc2 = 0;
                        for (int r = 0; r < reps; r++) for (uint32_t i = 0; i < sz; i += 4) acc2 += *(volatile uint32_t *)(base + i);
                        uint64_t tb = sceKernelGetProcessTimeWide(); sink2 += acc2;
                        fprintf(stderr, "LITBENCH memory %s, %u KB block: %.2f ns per 4-byte read\n", w ? "malloc block" : "emulated RAM", sz / 1024u, (tb - ta) * 1000.0 / (reps * (double)(sz / 4u))); } }
                    free(mb); }
                fprintf(stderr, "LITBENCH calibration: int add %.2f ns, float add %.2f ns, float mul-add %.2f ns per loop (%u %g %g)\n", (t1 - t0) / 1e4, (t2 - t1) / 1e4, (t3 - t2) / 1e4, (unsigned)acc, fa, fc); }
            { uint32_t fs_; __asm__ volatile("vmrs %0, fpscr" : "=r"(fs_)); fprintf(stderr, "LITBENCH FPSCR %08X (flush-to-zero %u, default NaN %u, rounding %u)\n", (unsigned)fs_, (unsigned)(fs_ >> 24) & 1u, (unsigned)(fs_ >> 25) & 1u, (unsigned)(fs_ >> 22) & 3u); }
            wr32(0xFF000038u, 0x0Cu); wr32(0xFF00003Cu, 0x0Cu);
            g_irq_mask_back = 0xFFFFFFFFu; g_irq_div = 0;
            LB_W32(0x8C2CB290u, 1u | (1u << 3) | (1u << 6) | (5u << 9));          /* 4 directional records, the last marked */
            for (int i = 0; i < 4; i++) { float lx = LB_F(1.0f), ly = LB_F(1.0f), lz = LB_F(1.0f), l = sqrtf(lx * lx + ly * ly + lz * lz) + 1e-3f;
                uint32_t r = 0x8C2CB2A0u + 32u * i; LB_WF(r, lx / l); LB_WF(r + 4, ly / l); LB_WF(r + 8, lz / l); LB_WF(r + 0x14, 0.3f + LB_F(0.2f)); LB_WF(r + 0x18, 0.3f + LB_F(0.2f)); LB_WF(r + 0x1C, 0.3f + LB_F(0.2f)); }
            LB_WF(0x8C179A14u, 1.0f / 255.0f);
            for (uint32_t v = 0; v < 36u * 225u; v++) { uint32_t a = 0x8C400000u + 28u * v;
                LB_WF(a, LB_F(60.0f)); LB_WF(a + 4, LB_F(60.0f)); LB_WF(a + 8, LB_F(60.0f));
                float nx = LB_F(1.0f), ny = LB_F(1.0f), nz = LB_F(1.0f), l = sqrtf(nx * nx + ny * ny + nz * nz) + 1e-3f;
                LB_WF(a + 12, nx / l); LB_WF(a + 16, ny / l); LB_WF(a + 20, nz / l); LB_W32(a + 24, LB_R()); }
            SH4 *c0 = calloc(1, sizeof(SH4));
            float M[16] = { 0.9f, 0.1f, -0.3f, 0.0f,  -0.1f, 0.95f, 0.2f, 0.0f,  0.3f, -0.2f, 0.9f, 0.0f,  5.0f, -3.0f, 300.0f, 1.0f };
            for (int k = 0; k < 16; k++) { c0->fp[1][k] = M[k]; c0->fp[0][k] = LB_F(3.0f); }
            c0->r[15] = 0x8C7F0000u; c0->fpscr = 0; c0->frb = 0;
            extern int g_lit4_on; extern unsigned long g_lit4_chk_n, g_lit4_chk_bad;
            /* special values in 1 of 16 vertices: denormals, -0, huge, z near 0 (flush-to-zero equality check) */
            for (uint32_t v = 0; v < 36u * 225u; v += 16u) { uint32_t a = 0x8C400000u + 28u * v; uint32_t kind = LB_R() % 6u;
                if (kind == 0) LB_W32(a + 4, 0x00000123u); else if (kind == 1) LB_W32(a + 12, 0x80000000u); else if (kind == 2) LB_WF(a, 1e30f);
                else if (kind == 3) LB_WF(a + 8, -300.0f / 0.3f); else if (kind == 4) LB_W32(a + 16, 0x80000777u); else LB_WF(a + 20, 1e-38f); }
            SH4 *c = malloc(sizeof(SH4));
            int lb_hot = 0;   /* 1: every call reuses the same source vertices and blocks (all in cache) */
#define LB_FRAME(NV_, NC_) do { for (uint32_t k = 0; k < (NC_); k++) { uint32_t P = 0x8C300000u, kk_ = lb_hot ? 0u : k; LB_W32(P, (NV_)); LB_W32(P + 4, 0x8C400000u + 28u * (NV_) * kk_); LB_W32(P + 8, 0x8C500000u); \
                    LB_W32(P + 12, 0xE0800000u + 32u * (NV_) * kk_); LB_WF(P + 16, 320.0f); LB_WF(P + 20, -240.0f); LB_WF(P + 24, 320.0f); LB_WF(P + 28, 240.0f); \
                    memcpy(c, c0, sizeof(SH4)); c->r[4] = P; ovr_8c1798b4(c); rs8 += c->r[0]; } } while (0)
            /* exactness: the same frame through the old code, the run kernel and the 4-vertex kernel - blocks, store queues, counts */
            {   uint8_t *ref = malloc(36u * 225u * 32u); uint32_t sqr[2][8]; unsigned long rs8 = 0, r0s; const uint32_t D = 0x0C800000u & 0xFFFFFFu;
                g_lt_force = 1; g_lit4_on = 0; LB_FRAME(36u, 225u); memcpy(ref, g_ram + D, 36u * 225u * 32u); memcpy(sqr, sh4_sq, sizeof sqr); r0s = rs8;
                for (int t = 0; t < 2; t++) { g_lt_force = 0; g_lit4_on = t; rs8 = 0; memset(g_ram + D, 0xEE, 36u * 225u * 32u); g_lit4_chk_n = 0; g_lit4_chk_bad = 0; LB_FRAME(36u, 225u);
                    unsigned nd = 0; for (uint32_t b = 0; b < 36u * 225u; b++) if (memcmp(ref + 32u * b, g_ram + D + 32u * b, 32)) nd++;
                    fprintf(stderr, "LITBENCH exactness %s vs old code: %u of %u blocks differ, store queues %s, counts %s; lane check %lu compared, %lu differ\n", t ? "4-vertex kernel" : "run kernel",
                            nd, 36u * 225u, memcmp(sqr, sh4_sq, sizeof sqr) ? "DIFFER" : "same", r0s == rs8 ? "same" : "DIFFER", g_lit4_chk_n, g_lit4_chk_bad); }
                g_lit4_chk_n = 1000000u; free(ref); }
            static const struct { int var, mode, l4; const char *nm; } V[] = {
                { 0, 1, 0, "old code" }, { 0, 0, 0, "run kernel (build 155)" }, { 0, 0, 1, "4-vertex kernel (build 156)" },
                { 1000, 1, 0, "old code, timers off" }, { 1000, 0, 1, "4-vertex kernel, timers off" },
                { 2000, 0, 0, "run kernel, 4 vertices per call" }, { 2000, 0, 1, "4-vertex kernel, 4 vertices per call" },
                { 5000, 1, 0, "old code, data in cache" }, { 5000, 0, 0, "run kernel, data in cache" }, { 5000, 0, 1, "4-vertex kernel, data in cache" } };
            for (unsigned vi = 0; vi < sizeof V / sizeof V[0]; vi++) {
                extern int g_lt_on; int var_ = V[vi].var; uint32_t NV = 36, NC = 225; g_lt_on = 1; unsigned long rs8 = 0;
                lb_hot = 0; if (var_ >= 5000) { lb_hot = 1; var_ -= 5000; }
                if (var_ >= 2000) { NV = 4; NC = 2025; var_ -= 2000; } else if (var_ >= 1000) { g_lt_on = 0; var_ -= 1000; }
                g_lit_var = var_ & 63; g_lt_force = V[vi].mode; g_lit4_on = V[vi].l4; uint64_t tot = 0; int frames = 0;
                for (int f = 0; f < 23; f++) {
                    uint64_t t0 = sceKernelGetProcessTimeWide();
                    LB_FRAME(NV, NC);
                    uint64_t d = sceKernelGetProcessTimeWide() - t0; if (f >= 3) { tot += d; frames++; } }
                fprintf(stderr, "LITBENCH %-36s %.2f ms per frame, %.3f us per vertex\n", V[vi].nm, tot / 1000.0 / frames, (double)tot / frames / (NV * NC)); }
            { extern unsigned long lit_kernel_bench(int which, uint32_t src, uint32_t nv, int reps);
              for (int w = 0; w < 2; w++) for (int n = 0; n < 3; n++) { static const uint32_t NVs[3] = { 36u, 360u, 8100u }; uint32_t nv = NVs[n]; int reps = (int)(81000u / nv);
                  unsigned long us = lit_kernel_bench(w, 0x8C400000u, nv, reps);
                  fprintf(stderr, "LITBENCH kernel alone: %s, %u vertices per call: %.3f us per vertex\n", w ? "4-vertex" : "run kernel", (unsigned)nv, (double)us / (reps * (double)nv)); } }
              { extern unsigned long lit_kernel_bench(int which, uint32_t src, uint32_t nv, int reps); static const char *vn[16] = { "all", "no writes", "no lights", "no writes or lights", "no divide", "", "", "", "", "", "", "", "", "", "", "only reads + transforms + color" };
                static const int vv[6] = { 0, 1, 2, 3, 4, 7 };
                for (int q = 0; q < 6; q++) { unsigned long us = lit_kernel_bench(vv[q] << 1, 0x8C400000u, 360u, 225); fprintf(stderr, "LITBENCH run kernel parts: %-32s %.3f us per vertex\n", vv[q] == 7 ? vn[15] : vn[vv[q]], (double)us / (225.0 * 360.0)); } }
              { extern unsigned long lit_kernel_bench(int which, uint32_t src, uint32_t nv, int reps);
                static const struct { int v; const char *n; } V4[] = { { 0, "all" }, { 1, "blocks to one sink" }, { 8, "blocks to a private buffer" }, { 2, "no lights" }, { 4, "no divide" }, { 1 | 2 | 4, "sink, no lights, no divide" } };
                for (int q = 0; q < 6; q++) { unsigned long us = lit_kernel_bench((V4[q].v << 1) | 1, 0x8C400000u, 360u, 225); fprintf(stderr, "LITBENCH 4-vertex parts: %-32s %.3f us per vertex\n", V4[q].n, (double)us / (225.0 * 360.0)); } }
            {   /* build 158: polygon sender 8C17959C, a frame shaped like the entrances: 221 calls x 3 strips x 20 vertices from 8068
                   32-byte vertices, blocks to main RAM; old loop vs middle-vertex kernel, exactness on the blocks and store queues */
                extern int ovr_8c17959c(SH4 *c); extern int g_strip_k_on, g_strip_ab; g_strip_ab = 0;
                for (uint32_t i = 0; i < 8068u * 8u; i++) LB_WF(0x8C600000u + 4u * i, LB_F(400.0f));
                uint32_t sa = 0x8C200000u, starts[221];
                for (int k = 0; k < 221; k++) { starts[k] = sa;
                    for (int st = 0; st < 3; st++) { LB_W32(sa, 0); { int16_t n = 20; memcpy(g_ram + (sa & 0xFFFFFFu), &n, 2); } sa += 2;
                        for (int q = 0; q < 6 + 3 * 18; q++) { int16_t w = (q % 3 == 0) ? (int16_t)(LB_R() % 8068u) : (int16_t)(LB_R() & 0x3FFFu); memcpy(g_ram + (sa & 0xFFFFFFu), &w, 2); sa += 2; } } }
                SH4 *cs = calloc(1, sizeof(SH4)); for (int q = 0; q < 16; q++) cs->fp[0][q] = 0.5f + LB_F(0.4f);
                const uint32_t D = 0x0CA00000u & 0xFFFFFFu, DL = 221u * 60u * 64u;
#define LS_FRAME() do { for (int k = 0; k < 221; k++) { SH4 cc_ = *cs; cc_.r[4] = starts[k]; cc_.r[5] = 0x8C600000u; cc_.r[6] = 3u; cc_.r[7] = 0xE0A00000u + 3840u * (uint32_t)k; cc_.r[15] = 0x8C7F0000u; ovr_8c17959c(&cc_); } } while (0)
                uint8_t *ref = malloc(DL); uint32_t sqr[2][8];
                g_strip_k_on = 0; LS_FRAME(); memcpy(ref, g_ram + D, DL); memcpy(sqr, sh4_sq, sizeof sqr);
                g_strip_k_on = 1; memset(g_ram + D, 0xEE, DL); LS_FRAME();
                { unsigned nd = 0; for (uint32_t b = 0; b < DL / 32u; b++) if (memcmp(ref + 32u * b, g_ram + D + 32u * b, 32)) nd++;
                  fprintf(stderr, "LITBENCH strips exactness: %u of %u blocks differ, store queues %s\n", nd, DL / 32u, memcmp(sqr, sh4_sq, sizeof sqr) ? "DIFFER" : "same"); }
                free(ref);
                for (int on = 0; on < 2; on++) { g_strip_k_on = on; uint64_t tot = 0; for (int f = 0; f < 23; f++) { uint64_t t0 = sceKernelGetProcessTimeWide(); LS_FRAME(); if (f >= 3) tot += sceKernelGetProcessTimeWide() - t0; }
                    fprintf(stderr, "LITBENCH strips %-24s %.2f ms per frame (13260 vertices)\n", on ? "middle-vertex kernel" : "old loop", tot / 1000.0 / 20); }
                {   /* same, every call writing the same blocks (destination stays in cache) */
                    int hot_ = 1;
#undef LS_FRAME
#define LS_FRAME() do { for (int k = 0; k < 221; k++) { SH4 cc_ = *cs; cc_.r[4] = starts[k]; cc_.r[5] = 0x8C600000u; cc_.r[6] = 3u; cc_.r[7] = 0xE0A00000u + (hot_ ? 0u : 3840u * (uint32_t)k); cc_.r[15] = 0x8C7F0000u; ovr_8c17959c(&cc_); } } while (0)
                    for (int on = 0; on < 2; on++) { g_strip_k_on = on; uint64_t tot = 0; for (int f = 0; f < 23; f++) { uint64_t t0 = sceKernelGetProcessTimeWide(); LS_FRAME(); if (f >= 3) tot += sceKernelGetProcessTimeWide() - t0; }
                        fprintf(stderr, "LITBENCH strips %-24s %.2f ms per frame, destination in cache\n", on ? "middle-vertex kernel" : "old loop", tot / 1000.0 / 20); } }
                g_strip_k_on = 0; g_strip_ab = 0;
#undef LS_FRAME
            }
            {   /* build 161: 8C166A90 one million calls, translation vs native */
                extern void f_8c166a90(SH4 *c); extern int g_p166_ab, g_p166_on;
                LB_WF(0x8C27C96Cu, 1.1f); LB_WF(0x8C27C9A0u, 0.9f); LB_WF(0x8C27C9A4u, 0.95f); LB_WF(0x8C27C978u, 320.0f); LB_WF(0x8C27C97Cu, 240.0f);
                LB_WF(0x8C27C988u, 0.0f); LB_WF(0x8C27C98Cu, 0.0f); LB_WF(0x8C27C990u, 640.0f); LB_WF(0x8C27C994u, 480.0f); LB_WF(0x8C27C998u, 1.0f); LB_WF(0x8C27C99Cu, 5000.0f);
                for (int i = 0; i < 4096; i++) { LB_WF(0x8C210000u + 12u * i, LB_F(300.0f)); LB_WF(0x8C210004u + 12u * i, LB_F(200.0f)); LB_WF(0x8C210008u + 12u * i, 400.0f + LB_F(300.0f)); }
                g_p166_ab = 0; SH4 *cp = calloc(1, sizeof(SH4)); cp->r[15] = 0x8C7F0000u;
                for (int on = 0; on < 2; on++) { g_p166_on = on; uint64_t t0 = sceKernelGetProcessTimeWide();
                    for (int i = 0; i < 1000000; i++) { cp->r[4] = 0x8C210000u + 12u * (i & 4095); cp->r[5] = 0x8C230000u; cp->r[6] = 0x8C230004u; f_8c166a90(cp); }
                    fprintf(stderr, "LITBENCH 8C166A90 %s: %.3f us per call\n", on ? "native" : "translation", (sceKernelGetProcessTimeWide() - t0) / 1e6); }
                g_p166_on = 1; g_p166_ab = 0; }
            {   /* build 165: ARM7 interpreter speed on the compiled test program (ux0:data/wpd/armtest.bin, from recomp\snd) */
                FILE *af = fopen("ux0:data/wpd/armtest.bin", "rb");
                if (af) { uint8_t *mem = calloc(1, 2u << 20); size_t n = fread(mem, 1, 2u << 20, af); fclose(af);
                    extern uint8_t *arm7_ram; uint8_t *sv = g_aram; g_aram = mem; arm7_ram = mem;
                    static ARM7 as; arm7_reset(&as); uint64_t t0 = sceKernelGetProcessTimeWide(); unsigned long done = 0;
                    while (done < 900000ul) done += (unsigned long)arm7_run(&as, 4096);
                    uint64_t t1 = sceKernelGetProcessTimeWide(); uint32_t res; memcpy(&res, mem + 0x1E0000, 4);
                    fprintf(stderr, "LITBENCH ARM7 interpreter: %lu instructions in %.2f ms = %.1f ns per instruction (%zu bytes, result %08X)\n", done, (t1 - t0) / 1000.0, (t1 - t0) * 1000.0 / done, n, (unsigned)res);
                    g_aram = sv; arm7_ram = sv; free(mem); } }
            {   /* build 174: the copy pattern of 8C04B464 (575 runs of 64 words per frame: sources sequential, destinations scattered
                   256-byte blocks of a 256 KB buffer) with several copy methods, to see why it costs ~1.5 ms */
                uint8_t *sb = memalign(64, 4u << 20), *db = memalign(64, 256u << 10); uint32_t *dsts = malloc(575 * 4);
                for (uint32_t i = 0; i < (4u << 20); i += 4) { uint32_t v = i * 2654435761u; memcpy(sb + i, &v, 4); }
                uint32_t rr = 1; for (int i = 0; i < 575; i++) { rr = rr * 1103515245u + 12345u; dsts[i] = ((rr >> 8) % 1024u) * 256u; }
                const char *nm[6] = { "scalar OR", "prefetch + scalar OR", "NEON OR", "prefetch + NEON OR", "scalar OR, dest sequential", "scalar OR, sources scattered" };
                for (int v = 0; v < 6; v++) {
                    uint64_t t0 = sceKernelGetProcessTimeWide(); uint32_t so = 0, chk = 0;
                    for (int fr = 0; fr < 60; fr++) for (int r = 0; r < 575; r++) {
                        const uint32_t *sp = (const uint32_t *)(sb + (v == 5 ? (dsts[r] * 13u) % (4u << 20) & ~255u : so)); uint32_t *dp = (uint32_t *)(db + (v == 4 ? (r * 256u) % (256u << 10) : dsts[r]));
                        so = (so + 256u) % (4u << 20); uint32_t msk = 0x00C0C0C0u;
                        if (v == 1 || v == 3) for (int i = 0; i < 64; i += 8) { __builtin_prefetch(sp + i, 0, 0); __builtin_prefetch(dp + i, 1, 0); }
                        if (v == 2 || v == 3) { uint32x4_t mm = vdupq_n_u32(msk); for (int i = 0; i < 64; i += 4) vst1q_u32(dp + i, vorrq_u32(vld1q_u32(sp + i), mm)); }
                        else for (int i = 0; i < 64; i++) dp[i] = sp[i] | msk;
                        chk += dp[r & 63];
                    }
                    uint64_t t1 = sceKernelGetProcessTimeWide();
                    fprintf(stderr, "LITBENCH copy pattern (%s): %.3f ms per frame (check %08X)\n", nm[v], (t1 - t0) / 1000.0 / 60.0, chk);
                }
                free(sb); free(db); free(dsts);
            }
            g_lit4_on = 1;
#undef LB_FRAME
            g_lit_var = 0; g_lt_force = -1; { extern int g_lt_on; g_lt_on = 1; }
            fprintf(stderr, "LITBENCH done\n"); exit(0); } }
    fprintf(stderr, "step: memory ok, reading code\n");
    SceUID fd = sceIoOpen("ux0:data/wpd/1ST_READ.BIN", SCE_O_RDONLY, 0);
    if (fd < 0) { fprintf(stderr, "ux0:data/wpd/1ST_READ.BIN missing (%08X)\n", fd); return 1; }
    size_t n = 0; for (;;) { int r = sceIoRead(fd, g_ram + 0x10000 + n, 65536); if (r <= 0) break; n += (size_t)r; }
    sceIoClose(fd);
    fprintf(stderr, "loaded %u bytes of game code\n", (unsigned)n); fprintf(stderr, "step: reading IP.BIN from track 3\n");
    {   SceUID t = sceIoOpen("ux0:data/wpd/track03.bin", SCE_O_RDONLY, 0);
        if (t < 0) { fprintf(stderr, "track 3 missing\n"); return 1; }
        for (int s = 0; s < 16; s++) { sceIoLseek(t, (SceOff)s * 2352 + 16, SCE_SEEK_SET); if (sceIoRead(t, g_ram + 0x8000 + s * 2048, 2048) != 2048) break; }
        sceIoClose(t); memset(g_ram + 0xF400, 0, 0xC00); }
    {   static const struct { uint32_t vec, target; } v[] = {
            {0x8C0000B0u, 0x8C000B00u}, {0x8C0000B4u, 0x8C000B10u}, {0x8C0000B8u, 0x8C000B20u},
            {0x8C0000BCu, 0x8C000B30u}, {0x8C0000C0u, 0x8C000B40u}, {0x8C0000E0u, 0x8C000BE0u}};
        for (unsigned i = 0; i < sizeof v / sizeof v[0]; i++) memcpy(g_ram + (v[i].vec & RAM_MASK), &v[i].target, 4); }
    static SH4 cpu; memset(&cpu, 0, sizeof cpu); g_cpu_for_report = &cpu;
    cpu.r[15] = 0x8C00F400u; sr_set(&cpu, 0x400000F0u); fpscr_set(&cpu, 0x00040001u);
    cpu.pr = 0xDEAD0000u; cpu.vbr = 0x8C000000u; cpu.gbr = 0x8C000000u;
    {   SceUID th = sceKernelCreateThread("wpd_prof", prof_thread, 0x10000100, 0x4000, 0, SCE_KERNEL_CPU_MASK_USER_1, NULL);
        if (th >= 0) sceKernelStartThread(th, 0, NULL); else fprintf(stderr, "profiler thread not started (%08X)\n", th); }
    if (!getenv("AICA_OFF")) { FILE *af_ = fopen("ux0:data/wpd/aica_off.txt", "r"); if (af_) fclose(af_); else { aica_init(); g_aica_on = 1; fprintf(stderr, "sound chip: emulated (ux0:data/wpd/aica_off.txt turns it off)\n"); } }
    {   SceUID th = sceKernelCreateThread("wpd_cdrd", cdrd_thread, 120, 0x4000, 0, SCE_KERNEL_CPU_MASK_USER_1, NULL);   /* build 167: core 1 (was core 2, the polygon decoder's); 165b: CD file reader (mostly waiting on the card); absolute priority 120 (default 160, lower = sooner) */
        if (th >= 0) sceKernelStartThread(th, 0, NULL); else fprintf(stderr, "CD reader thread not started (%08X)\n", th); }
    {   SceUID th = sceKernelCreateThread("wpd_cdda", cdda_thread, 120, 0x8000, 0, ({ SceUID f_ = sceIoOpen("ux0:data/wpd/audio_core1.txt", SCE_O_RDONLY, 0); int c1_ = f_ >= 0; if (c1_) sceIoClose(f_); fprintf(stderr, "audio thread on core %d\n", c1_ ? 1 : 2); c1_ ? SCE_KERNEL_CPU_MASK_USER_1 : SCE_KERNEL_CPU_MASK_USER_2; }), NULL);   /* build 169: core 2 (polygon decoder's core; core 1 draws); audio_core1.txt = core 1 */   /* build 165: above the GPU thread */
        if (th >= 0) sceKernelStartThread(th, 0, NULL); else fprintf(stderr, "CD audio thread not started (%08X)\n", th); }
    { SceUID tf_ = sceIoOpen("ux0:data/wpd/a74b/s00.bin", SCE_O_RDONLY, 0); if (tf_ >= 0) { sceIoClose(tf_);
        pthread_t bt; pthread_attr_t ba; pthread_attr_init(&ba); pthread_attr_setstacksize(&ba, 16u << 20);
        if (!pthread_create(&bt, &ba, a74_bench, NULL)) pthread_join(bt, NULL); log_drain(); log_drain(); return 0; } }
    fprintf(stderr, "step: starting the game\n");
    /* the game runs on its own thread with a 16 MB stack: translated functions have large frames, and interrupt handlers run on top of
       whatever depth the game is at, so the default main-thread stack could overflow depending on timing */
    pthread_t gt; pthread_attr_t at; pthread_attr_init(&at); pthread_attr_setstacksize(&at, 16u << 20);
    if (pthread_create(&gt, &at, game_thread, &cpu)) { fprintf(stderr, "game thread not started\n"); return 1; }
    pthread_join(gt, NULL);
    log_drain(); log_drain();
    return 0;
}
__attribute__((used)) static const char wpd_seg_pad[4096] = "build 136: shifts the code segment size (vita-elf-create: segment 1 overlaps)";

/* build 184: local time for the Dreamcast real-time clock (save dates) */
#include <psp2/rtc.h>
long long host_local_unix_time(void) {
    SceDateTime dt; if (sceRtcGetCurrentClockLocalTime(&dt) < 0) return 0;
    struct tm tm_ = {0}; tm_.tm_year = dt.year - 1900; tm_.tm_mon = dt.month - 1; tm_.tm_mday = dt.day; tm_.tm_hour = dt.hour; tm_.tm_min = dt.minute; tm_.tm_sec = dt.second;
    long long days = 0; int y = dt.year, m = dt.month;          /* days since 1970-01-01 (civil calendar) */
    y -= m <= 2; long long era = (y >= 0 ? y : y - 399) / 400; unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153u * (unsigned)(m + (m > 2 ? -3 : 9)) + 2u) / 5u + (unsigned)dt.day - 1u; unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    days = era * 146097LL + (long long)doe - 719468LL; (void)tm_;
    return days * 86400LL + dt.hour * 3600LL + dt.minute * 60LL + dt.second;
}
/* build 184: keeps vita-elf-create from running the import data into segment 1 ("segment 1 overlaps") */
__attribute__((used)) const char g_seg_pad_[8192] = {1};
