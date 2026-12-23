/* aica.c - AICA sound chip + ARM7 (see aica.h). Voices: 16-bit / 8-bit PCM and Yamaha 4-bit ADPCM, forward loops, linear
   interpolation, attack/decay/sustain/release envelope (rates approximate), total level, direct send level and pan, master
   volume. Timers A/B/C, the ARM's interrupt controller (FIQ), the channel monitor (EG/SGC/LP, CA). Not yet: the effect DSP,
   LFOs, the resonant filter, MIDI, the chip's DMA. */
#include "aica.h"
#include "arm7.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
int g_aica_on, g_aica_arm_per_sample = 64;
unsigned long g_aica_arm_us, g_aica_mix_us;   /* time in the ARM (needs aica_now_us from the platform) */
unsigned long aica_now_us(void) __attribute__((weak));
unsigned long g_aica_keyons, g_aica_arm_instr, g_aica_active_max;
static uint8_t regs[0x11000];
static ARM7 arm; static int arm_run_ok;
int g_arm_dirty;   /* build 189: global so the translated sound program (arm7_nat.c) can mark it on inlined stores */
#define arm_dirty g_arm_dirty
static int idle_pc_ok = -1, arm_idle;   /* idle skip (see arm_slice); arm_dirty: a non-stack write since the last pass through the main loop */               /* 0 while the SH-4 holds the ARM in reset */
#define R16(off) (*(uint16_t *)(regs + (off)))
typedef struct {
    int on;                       /* playing (key on until the envelope ends) */
    uint32_t pos, frac;           /* sample position, 16.16 */
    int eg;                       /* attenuation 0 (loud) .. 0x3FF (silent) << 16 (fixed) */
    int stage;                    /* 0 attack, 1 decay 1, 2 decay 2, 3 release */
    int lp;                       /* loop-end flag for the monitor */
    int16_t prev, cur;            /* interpolation */
    int32_t ad_s, ad_step;        /* ADPCM decoder */
    int32_t ad_ls, ad_lstep; int ad_lsaved;   /* ADPCM state at the loop start */
    uint32_t ad_pos;              /* ADPCM: next sample index the decoder will produce */
    int adc; uint32_t adc_gen;    /* build 189: ADPCM decode cache entry (-1 none) and the cache generation it belongs to */
} Voice;
static uint32_t vgen[64];   /* build 205: bumped on every write to a channel's registers (voice_block_fast's cached settings) */
static uint64_t on_mask;   /* build 191: voices with on != 0 (set at key-on, cleared where a voice ends: every such place calls vlog_end) */
static Voice v[64];
static uint8_t keyed[64];   /* build 164b: the chip's key latch - a one-shot sample that has ended stays keyed on until a key off, so a later KYONEX for other voices does not restart it */
static int32_t gain_tab[1024 + 1024];   /* attenuation (0.09375 dB units) -> gain 1.15 */
static uint32_t eg_rate[64];            /* attenuation change per sample, 16.16 (decay/release) */
static uint32_t ar_rate[64];
static uint32_t tim_div[3];
/* build 185: timer catch-up. The driver's interrupt handler reloads the timer it serves; here the ARM only runs at block starts
   (every 8 samples), so it reloads up to 8 samples after the overflow and the samples counted in between were thrown away:
   every tick of the music sequencer came late and the menu music's tempo dragged. tim_since[t] counts samples since the
   overflow (-1 = none pending); an ARM write to the timer then keeps the ticks already counted since the overflow. */
static int tim_since[3] = {-1, -1, -1};
extern int g_arm_nat_on __attribute__((weak)); extern unsigned long g_arm_nat_instr __attribute__((weak)), g_arm_nat_bad __attribute__((weak));
int g_aica_timfix = 1; unsigned long g_aica_tim_ovf[3], g_aica_tim_fixed[3], g_aica_tim_wr[3]; unsigned g_aica_tim_lastw[3];
/* ---- queued SH-4 register writes (applied by the renderer, in order) ---- */
#define WQ 1024
static volatile uint32_t wq_off[WQ], wq_val[WQ]; static volatile uint8_t wq_size[WQ]; static volatile unsigned wq_head, wq_tail;
static void reg_write(uint32_t off, uint32_t val, int size, int from_arm);
uint32_t aica_arm_pc(void) { return arm.r[15]; }   /* build 203: for the hang report */
void aica_snap(int restore) {   /* build 202, PC check: the voices and registers before a stretch of the sound program (the check re-runs it) */
    static Voice sv[64]; static uint8_t sr[sizeof regs], sk[64]; static uint64_t sm;
    if (!restore) { memcpy(sv, v, sizeof v); memcpy(sr, regs, sizeof regs); sm = on_mask; memcpy(sk, keyed, sizeof keyed); } else { memcpy(v, sv, sizeof v); memcpy(keyed, sk, sizeof keyed); memcpy(regs, sr, sizeof regs); on_mask = sm; for (int c_ = 0; c_ < 64; c_++) vgen[c_]++; }
}
void aica_init(void) {
    memset(regs, 0, sizeof regs); memset(v, 0, sizeof v); on_mask = 0; for (int c_ = 0; c_ < 64; c_++) vgen[c_]++;
    for (int i = 0; i < 2048; i++) gain_tab[i] = (int32_t)(32768.0 * pow(10.0, -(i * 0.09375) / 20.0));
    for (int r = 0; r < 64; r++) {
        double t_dec = 118.2 * pow(2.0, -r / 4.0), t_att = 8.0 * pow(2.0, -r / 4.0);   /* seconds over the full 0x3FF range (approximate) */
        eg_rate[r] = r < 2 ? 0 : (uint32_t)((double)(0x3FF << 16) / (t_dec * 44100.0) + 1.0);
        ar_rate[r] = r < 2 ? 0 : (uint32_t)((double)(0x3FF << 16) / (t_att * 44100.0) + 1.0);
    }
    for (int i = 0; i < 64; i++) { v[i].eg = 0x3FF << 16; v[i].stage = 3; keyed[i] = 0; }
    arm7_reset(&arm); arm_run_ok = 0; arm7_ram = g_aram;
    R16(0x2C00) = 1;              /* ARM held in reset */
}
/* ---- interrupts for the ARM: pending & enabled -> FIQ; L = level of the lowest pending enabled source ---- */
static void irq_update(void) {
    uint32_t pend = R16(0x28A0) & R16(0x289C) & 0x7FFu;
    arm.fiq_line = pend != 0;
    uint32_t L = 0;
    if (pend) { int i = __builtin_ctz(pend); int b = i > 7 ? 7 : i; L = ((R16(0x28A8) >> b) & 1u) | (((R16(0x28AC) >> b) & 1u) << 1) | (((R16(0x28B0) >> b) & 1u) << 2); }
    R16(0x2D00) = (uint16_t)L;
}
static void irq_raise(int bit) { R16(0x28A0) |= (uint16_t)(1u << bit); R16(0x28B8) |= (uint16_t)(1u << bit); irq_update(); }
/* ---- voices ---- */
static inline int ch_reg(int c, int r) { return R16(c * 0x80 + r); }
static uint32_t ch_sa(int c) { return ((uint32_t)(ch_reg(c, 0x00) & 0x7F) << 16 | (uint32_t)ch_reg(c, 0x04)) & 0x1FFFFFu; }
static int eff_rate(int c, int rate) {
    if (!rate) return 0;
    int krs = (ch_reg(c, 0x14) >> 10) & 15, oct = (ch_reg(c, 0x18) >> 11) & 15; if (oct & 8) oct -= 16;
    int r = rate * 2; if (krs != 15) r += (krs + oct) * 2 + ((ch_reg(c, 0x18) >> 9) & 1);
    return r < 0 ? 0 : r > 63 ? 63 : r;
}
unsigned long g_aica_samples; static unsigned long kon_at[64]; static int vlog_on = -1;
static void vlog_end(int c, const char *why) { on_mask &= ~(1ull << c); if (vlog_on > 0) printf("    voice %2d ends (%s) after %.2f s\n", c, why, (g_aica_samples - kon_at[c]) / 44100.0); }
static void adc_attach(Voice *x, int c);
static void key_on(int c) {
    if (vlog_on < 0) vlog_on = getenv("AICA_VLOG") != NULL;
    if (vlog_on > 0) { int r0 = ch_reg(c, 0); printf("    voice %2d on at %.2f s: fmt %d loop %d SA %06X LSA %u LEA %u AR %d D1R %d D2R %d DL %d RR %d KRS %d OCT %d TL %d DISDL %d\n", c, g_aica_samples / 44100.0,
        (r0 >> 7) & 3, (r0 >> 9) & 1, ch_sa(c), ch_reg(c, 8), ch_reg(c, 12), ch_reg(c, 0x10) & 31, (ch_reg(c, 0x10) >> 6) & 31, (ch_reg(c, 0x10) >> 11) & 31, (ch_reg(c, 0x14) >> 5) & 31, ch_reg(c, 0x14) & 31,
        (ch_reg(c, 0x14) >> 10) & 15, (ch_reg(c, 0x18) >> 11) & 15, (ch_reg(c, 0x28) >> 8) & 255, (ch_reg(c, 0x24) >> 8) & 15); kon_at[c] = g_aica_samples; }
    Voice *x = &v[c]; memset(x, 0, sizeof *x);
    x->on = 1; on_mask |= 1ull << c; x->eg = 0x3FF << 16; x->stage = 0; x->ad_step = 127; x->ad_s = 0; x->ad_pos = 0;
    adc_attach(x, c);
    g_aica_keyons++;
}
static void key_off(int c) { if (v[c].on && v[c].stage != 3) { v[c].stage = 3; if (vlog_on > 0) printf("    voice %2d key off after %.2f s\n", c, (g_aica_samples - kon_at[c]) / 44100.0); } }
static void kyonex(void) {
    for (int c = 0; c < 64; c++) { int kb = (ch_reg(c, 0) >> 14) & 1;
        if (kb) { if (!keyed[c]) { keyed[c] = 1; key_on(c); } }
        else if (keyed[c]) { keyed[c] = 0; key_off(c); } }
}
static const int ad_q[8] = { 0x0E6, 0x0E6, 0x0E6, 0x0E6, 0x133, 0x199, 0x200, 0x266 };
static inline int16_t fetch(int c, uint32_t idx) {         /* sample idx of channel c (PCM formats) */
    uint32_t sa = ch_sa(c); int fmt = (ch_reg(c, 0) >> 7) & 3;
    if (fmt == 0) { uint32_t a = (sa + idx * 2u) & 0x1FFFFEu; return (int16_t)(g_aram[a] | (g_aram[a + 1] << 8)); }
    return (int16_t)((int8_t)g_aram[(sa + idx) & 0x1FFFFFu] << 8);
}
static int16_t adpcm_next(int c) {                         /* next ADPCM sample (sequential) */
    Voice *x = &v[c]; uint32_t sa = ch_sa(c);
    uint8_t b = g_aram[(sa + (x->ad_pos >> 1)) & 0x1FFFFFu]; int n = (x->ad_pos & 1u) ? (b >> 4) : (b & 15);
    int mag = n & 7; int32_t d = (x->ad_step * (2 * mag + 1)) >> 3;
    x->ad_s += (n & 8) ? -d : d; if (x->ad_s > 32767) x->ad_s = 32767; if (x->ad_s < -32768) x->ad_s = -32768;
    x->ad_step = (x->ad_step * ad_q[mag]) >> 8; if (x->ad_step < 127) x->ad_step = 127; if (x->ad_step > 24576) x->ad_step = 24576;
    x->ad_pos++;
    return (int16_t)x->ad_s;
}
/* one output sample of voice c, already scaled by envelope / level; l, r: send */
static inline void voice_sample(int c, int32_t *l, int32_t *r) {
    Voice *x = &v[c];
    int r0 = ch_reg(c, 0x00), lsa = ch_reg(c, 0x08), lea = ch_reg(c, 0x0C), fmt = (r0 >> 7) & 3, loop = (r0 >> 9) & 1;
    /* envelope */
    int a = ch_reg(c, 0x10), b = ch_reg(c, 0x14);
    switch (x->stage) {
    case 0: { uint32_t rt = ar_rate[eff_rate(c, a & 31)]; if ((a & 31) == 31) x->eg = 0; else { x->eg -= (int)rt; if (x->eg <= 0) x->eg = 0; } if (x->eg == 0) x->stage = 1; break; }
    case 1: { x->eg += (int)eg_rate[eff_rate(c, (a >> 6) & 31)]; int dl = ((b >> 5) & 31) << 5; if ((x->eg >> 16) >= dl) x->stage = 2; break; }
    case 2: x->eg += (int)eg_rate[eff_rate(c, (a >> 11) & 31)]; break;
    default: x->eg += (int)eg_rate[eff_rate(c, b & 31)]; break;
    }
    if (x->eg >= (0x3FF << 16)) { x->eg = 0x3FF << 16; if (x->stage == 3 || x->stage == 2) { x->on = 0; vlog_end(c, x->stage == 3 ? "released" : "decayed"); return; } }
    /* sample with linear interpolation */
    int32_t s;
    if (fmt >= 2) {                                         /* ADPCM: decode sequentially up to pos+1 */
        while (x->ad_pos <= x->pos + 1u) { if (x->ad_pos == (uint32_t)lsa && !x->ad_lsaved) { x->ad_ls = x->ad_s; x->ad_lstep = x->ad_step; x->ad_lsaved = 1; }
            x->prev = x->cur; x->cur = adpcm_next(c); }
        s = x->prev + (((x->cur - x->prev) * (int32_t)(x->frac >> 1)) >> 15);
    } else { int32_t s0 = fetch(c, x->pos), s1 = fetch(c, x->pos + 1u); s = s0 + (((s1 - s0) * (int32_t)(x->frac >> 1)) >> 15); }
    /* step */
    int oct = (ch_reg(c, 0x18) >> 11) & 15; if (oct & 8) oct -= 16;
    uint32_t step = (uint32_t)(1024 + (ch_reg(c, 0x18) & 0x3FF)) << 6; step = oct >= 0 ? step << oct : step >> -oct;
    uint32_t f = x->frac + step; x->pos += f >> 16; x->frac = f & 0xFFFFu;
    if (x->pos >= (uint32_t)lea && lea) {
        x->lp = 1;
        if (loop && lea > lsa) { x->pos = (uint32_t)lsa + (x->pos - (uint32_t)lea) % (uint32_t)(lea - lsa);
            if (fmt == 2 && x->ad_lsaved) { x->ad_s = x->ad_ls; x->ad_step = x->ad_lstep; x->ad_pos = (uint32_t)lsa; x->cur = x->prev = (int16_t)x->ad_s; } }
        else { x->on = 0; x->eg = 0x3FF << 16; vlog_end(c, "sample end"); return; }
    }
    /* levels: envelope + total level, direct send, pan */
    int tl = (ch_reg(c, 0x28) >> 8) & 0xFF, disdl = (ch_reg(c, 0x24) >> 8) & 15, pan = ch_reg(c, 0x24) & 0x1F;
    if (!disdl) { int imxl = (ch_reg(c, 0x20) >> 4) & 15; if (!imxl) return; disdl = imxl; }   /* (no effect DSP yet: its send is used as a dry level) */
    int att = (x->eg >> 16) + tl * 4 + (15 - disdl) * 32; if (att > 2047) return;
    int32_t g = gain_tab[att]; int32_t sv = (s * g) >> 15;
    int pa = (pan & 15) * 32; int32_t gp = pa >= 2048 ? 0 : gain_tab[pa];
    if (pan & 0x10) { *l += (sv * gp) >> 15; *r += sv; } else { *l += sv; *r += (sv * gp) >> 15; }
}
/* build 168: voice_sample() for n consecutive samples. The registers cannot change inside a block (SH-4 writes and the ARM
   both run at the block start), so everything voice_sample() reads from them is decoded once; the per-sample work, its order
   and its arithmetic are unchanged, so the output is identical (checked on the PC against the per-sample version). */
static void voice_block(int c, int32_t *L, int32_t *R, int n) {
    Voice *x = &v[c];
    int r0 = ch_reg(c, 0x00), lsa = ch_reg(c, 0x08), lea = ch_reg(c, 0x0C), fmt = (r0 >> 7) & 3, loop = (r0 >> 9) & 1;
    int a = ch_reg(c, 0x10), b = ch_reg(c, 0x14);
    int ar31 = (a & 31) == 31; uint32_t art = ar_rate[eff_rate(c, a & 31)];
    int d1 = (int)eg_rate[eff_rate(c, (a >> 6) & 31)], d2 = (int)eg_rate[eff_rate(c, (a >> 11) & 31)], rr = (int)eg_rate[eff_rate(c, b & 31)];
    int dl = ((b >> 5) & 31) << 5;
    int oct = (ch_reg(c, 0x18) >> 11) & 15; if (oct & 8) oct -= 16;
    uint32_t step = (uint32_t)(1024 + (ch_reg(c, 0x18) & 0x3FF)) << 6; step = oct >= 0 ? step << oct : step >> -oct;
    int tl = (ch_reg(c, 0x28) >> 8) & 0xFF, disdl = (ch_reg(c, 0x24) >> 8) & 15, pan = ch_reg(c, 0x24) & 0x1F, silent = 0;
    if (!disdl) { int imxl = (ch_reg(c, 0x20) >> 4) & 15; if (!imxl) silent = 1; disdl = imxl; }
    int attb = tl * 4 + (15 - disdl) * 32;
    int pa = (pan & 15) * 32; int32_t gp = pa >= 2048 ? 0 : gain_tab[pa]; int panr = (pan & 0x10) != 0;
    uint32_t sa = ch_sa(c);
    /* build 169: the voice state lives in locals for the block (written back on every exit) and ADPCM is decoded inline */
    int eg = x->eg, stage = x->stage; uint32_t pos = x->pos, frac = x->frac;
    int32_t prev = x->prev, cur = x->cur, ad_s = x->ad_s, ad_step = x->ad_step; uint32_t ad_pos = x->ad_pos;
#define VB_SAVE() do { x->eg = eg; x->stage = stage; x->pos = pos; x->frac = frac; x->prev = (int16_t)prev; x->cur = (int16_t)cur; \
                       x->ad_s = ad_s; x->ad_step = ad_step; x->ad_pos = ad_pos; } while (0)
    for (int i = 0; i < n; i++) {
        switch (stage) {
        case 0: if (ar31) eg = 0; else { eg -= (int)art; if (eg <= 0) eg = 0; } if (eg == 0) stage = 1; break;
        case 1: eg += d1; if ((eg >> 16) >= dl) stage = 2; break;
        case 2: eg += d2; break;
        default: eg += rr; break;
        }
        if (eg >= (0x3FF << 16)) { eg = 0x3FF << 16; if (stage == 3 || stage == 2) { VB_SAVE(); x->on = 0; vlog_end(c, stage == 3 ? "released" : "decayed"); return; } }
        int32_t s;
        if (fmt >= 2) {
            while (ad_pos <= pos + 1u) {
                if (ad_pos == (uint32_t)lsa && !x->ad_lsaved) { x->ad_ls = ad_s; x->ad_lstep = ad_step; x->ad_lsaved = 1; }
                prev = cur;
                uint8_t bb = g_aram[(sa + (ad_pos >> 1)) & 0x1FFFFFu]; int nn = (ad_pos & 1u) ? (bb >> 4) : (bb & 15);
                int mag = nn & 7; int32_t d = (ad_step * (2 * mag + 1)) >> 3;
                ad_s += (nn & 8) ? -d : d; if (ad_s > 32767) ad_s = 32767; if (ad_s < -32768) ad_s = -32768;
                ad_step = (ad_step * ad_q[mag]) >> 8; if (ad_step < 127) ad_step = 127; if (ad_step > 24576) ad_step = 24576;
                ad_pos++; cur = (int16_t)ad_s;
            }
            s = prev + (((cur - prev) * (int32_t)(frac >> 1)) >> 15);
        } else if (fmt == 0) { uint32_t a0 = (sa + pos * 2u) & 0x1FFFFEu, a1 = (sa + (pos + 1u) * 2u) & 0x1FFFFEu;
            int32_t s0 = (int16_t)(g_aram[a0] | (g_aram[a0 + 1] << 8)), s1 = (int16_t)(g_aram[a1] | (g_aram[a1 + 1] << 8)); s = s0 + (((s1 - s0) * (int32_t)(frac >> 1)) >> 15); }
        else { int32_t s0 = (int16_t)((int8_t)g_aram[(sa + pos) & 0x1FFFFFu] << 8), s1 = (int16_t)((int8_t)g_aram[(sa + pos + 1u) & 0x1FFFFFu] << 8); s = s0 + (((s1 - s0) * (int32_t)(frac >> 1)) >> 15); }
        uint32_t f = frac + step; pos += f >> 16; frac = f & 0xFFFFu;
        if (pos >= (uint32_t)lea && lea) {
            x->lp = 1;
            if (loop && lea > lsa) { pos = (uint32_t)lsa + (pos - (uint32_t)lea) % (uint32_t)(lea - lsa);
                if (fmt == 2 && x->ad_lsaved) { ad_s = x->ad_ls; ad_step = x->ad_lstep; ad_pos = (uint32_t)lsa; cur = prev = (int16_t)ad_s; } }
            else { VB_SAVE(); x->on = 0; x->eg = 0x3FF << 16; vlog_end(c, "sample end"); return; }
        }
        if (silent) continue;
        int att = (eg >> 16) + attb; if (att > 2047) continue;
        int32_t sv = (s * gain_tab[att]) >> 15;
        if (panr) { L[i] += (sv * gp) >> 15; R[i] += sv; } else { L[i] += sv; R[i] += (sv * gp) >> 15; }
    }
    VB_SAVE();
#undef VB_SAVE
}


/* build 189: ADPCM decode cache. A Yamaha ADPCM sample always decodes to the same values from its start (the decoder starts
   at step 127, value 0 at key-on, and a loop restarts it with the state saved at the loop start, i.e. the same values again),
   so each sample start address keeps its decoded values (and the decoder step after each) the first time they are decoded;
   voice_block_fast() then reads them instead of decoding. A cache entry belongs to a voice from its key-on, after a check that
   the compressed bytes it was decoded from are unchanged; the voice state (prev/cur, decoder value/step/position, loop save)
   is set exactly as decoding would leave it. Only 4-bit ADPCM with loop restart (format 2). AICA_ADC_OFF / g_aica_adc = 0. */
#define ADC_N 256
#define ADC_POOL (1u << 20)                                       /* samples in all entries together (4.5 bytes each) */
typedef struct { uint32_t sa, n, cap, off; int32_t s, step; } AdcEnt;   /* n decoded; s/step = decoder state after n samples */
static AdcEnt adc_e[ADC_N]; static int adc_used; static uint32_t adc_pool_used, adc_gen = 1;
static int16_t *adc_s; static uint16_t *adc_st; static uint8_t *adc_src;   /* pool: values, steps, compressed bytes (n/2+1) */
int g_aica_adc = 1; unsigned long g_aica_adc_used, g_aica_adc_hits, g_aica_adc_new, g_aica_adc_stale, g_aica_adc_resets;
static void adc_attach(Voice *x, int c) {                     /* at key-on */
    x->adc = -1;
    if (!g_aica_adc) return;
    int r0 = ch_reg(c, 0x00); if (((r0 >> 7) & 3) != 2) return;
    uint32_t lea = (uint32_t)ch_reg(c, 0x0C); if (!lea) return;
    if (!adc_s) { adc_s = malloc(ADC_POOL * 2u); adc_st = malloc(ADC_POOL * 2u); adc_src = malloc(ADC_POOL / 2u + ADC_N * 2u); if (!adc_s || !adc_st || !adc_src) { g_aica_adc = 0; fprintf(stderr, "  ADPCM cache: no memory, off\n"); return; } fprintf(stderr, "  ADPCM cache: on (%u samples)\n", ADC_POOL); }
    uint32_t sa = ch_sa(c), cap = lea + 2u;
    for (int i = 0; i < adc_used; i++) if (adc_e[i].sa == sa) {
        AdcEnt *e = &adc_e[i]; uint32_t nb = (e->n + 1u) / 2u;
        if (e->cap >= cap && !memcmp(adc_src + e->off / 2u + (uint32_t)i * 2u, g_aram + sa, nb) ) { x->adc = i; x->adc_gen = adc_gen; g_aica_adc_hits++; return; }
        /* changed data or a longer sample: the entry starts over (if it fits) */
        if (e->cap >= cap) { e->n = 0; e->s = 0; e->step = 127; x->adc = i; x->adc_gen = adc_gen; g_aica_adc_stale++; return; }
        break;
    }
    if (adc_used >= ADC_N || adc_pool_used + cap > ADC_POOL || sa + cap / 2u + 1u > 0x200000u) {   /* full: start the cache over */
        adc_used = 0; adc_pool_used = 0; adc_gen++; g_aica_adc_resets++;
        if (cap > ADC_POOL || sa + cap / 2u + 1u > 0x200000u) return;
    }
    int i = adc_used++; AdcEnt *e = &adc_e[i];
    e->sa = sa; e->cap = cap; e->off = adc_pool_used; e->n = 0; e->s = 0; e->step = 127; adc_pool_used += cap;
    x->adc = i; x->adc_gen = adc_gen; g_aica_adc_new++;
}
/* the entry's values up to index last (decoding on from where it stopped); 0 if it cannot */
static int adc_fill(Voice *x, uint32_t sa, uint32_t last) {
    if (x->adc < 0 || x->adc_gen != adc_gen) return 0;
    AdcEnt *e = &adc_e[x->adc];
    if (e->sa != sa || last >= e->cap) return 0;
    int32_t ad_s = e->s, ad_step = e->step; int16_t *ps = adc_s + e->off; uint16_t *pt = adc_st + e->off; uint8_t *src = adc_src + e->off / 2u + (uint32_t)x->adc * 2u;
    for (uint32_t k = e->n; k <= last; k++) {
        uint8_t bb = g_aram[(sa + (k >> 1)) & 0x1FFFFFu]; if (!(k & 1u)) src[k >> 1] = bb;
        int nn = (k & 1u) ? (bb >> 4) : (bb & 15);
        int mag = nn & 7; int32_t d = (ad_step * (2 * mag + 1)) >> 3;
        ad_s += (nn & 8) ? -d : d; if (ad_s > 32767) ad_s = 32767; if (ad_s < -32768) ad_s = -32768;
        ad_step = (ad_step * ad_q[mag]) >> 8; if (ad_step < 127) ad_step = 127; if (ad_step > 24576) ad_step = 24576;
        ps[k] = (int16_t)ad_s; pt[k] = (uint16_t)ad_step;
    }
    if (last + 1u > e->n) { e->n = last + 1u; e->s = ad_s; e->step = ad_step; }
    return 1;
}
/* build 186: fast voice path for 8-sample blocks (NEON on the Vita; the same arithmetic in plain C elsewhere).
   Approved change (2026-12-19): the envelope gain is taken once per 8-sample block (after the block's first envelope step)
   instead of every sample. Everything else is unchanged: the envelope state still steps per sample, and the interpolation,
   gain and pan arithmetic are the scalar path's. Blocks where the voice ends, the sample loops or ends, or ADPCM needs more
   than 64 decoded samples go to voice_block() (the exact path). g_aica_fast = 0 or AICA_FAST_OFF uses voice_block() only. */
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#define AICA_NEON 1
#endif
int g_aica_fast = 1; unsigned long g_aica_fast_blocks, g_aica_slow_blocks;
/* build 205: what voice_block_fast() derives from a channel's registers, kept until one of them is written (vgen) */
typedef struct { uint32_t gen; int lsa, lea, fmt, ar31, art, d1, d2, rr, dl; uint32_t step, sa; int tl, disdl, silent, pan; int32_t gp; } VSet;
static VSet vset[64];
int g_aica_vset = 1; unsigned long g_aica_vset_fills;
static void vset_fill(int c, VSet *k) {
    int r0 = ch_reg(c, 0x00), a = ch_reg(c, 0x10), b = ch_reg(c, 0x14);
    k->lsa = ch_reg(c, 0x08); k->lea = ch_reg(c, 0x0C); k->fmt = (r0 >> 7) & 3;
    int oct = (ch_reg(c, 0x18) >> 11) & 15; if (oct & 8) oct -= 16;
    uint32_t step = (uint32_t)(1024 + (ch_reg(c, 0x18) & 0x3FF)) << 6; k->step = oct >= 0 ? step << oct : step >> -oct;
    k->ar31 = (a & 31) == 31; k->art = (int)ar_rate[eff_rate(c, a & 31)];
    k->d1 = (int)eg_rate[eff_rate(c, (a >> 6) & 31)]; k->d2 = (int)eg_rate[eff_rate(c, (a >> 11) & 31)]; k->rr = (int)eg_rate[eff_rate(c, b & 31)];
    k->dl = ((b >> 5) & 31) << 5;
    k->sa = ch_sa(c);
    k->tl = (ch_reg(c, 0x28) >> 8) & 0xFF; k->disdl = (ch_reg(c, 0x24) >> 8) & 15; k->pan = ch_reg(c, 0x24) & 0x1F; k->silent = 0;
    if (!k->disdl) { int imxl = (ch_reg(c, 0x20) >> 4) & 15; if (!imxl) k->silent = 1; k->disdl = imxl; }
    int pa = (k->pan & 15) * 32; k->gp = pa >= 2048 ? 0 : gain_tab[pa];
    k->gen = vgen[c]; g_aica_vset_fills++;
}
static int voice_block_fast(int c, int32_t *L, int32_t *R) {
    Voice *x = &v[c];
    VSet *K = &vset[c]; if (K->gen != vgen[c] || !g_aica_vset) vset_fill(c, K);
    int lsa = K->lsa, lea = K->lea, fmt = K->fmt;
    uint32_t step = K->step;
    uint32_t pos = x->pos, frac = x->frac;
    uint32_t pos_end = pos + ((frac + 8u * step) >> 16);
    if (lea && pos_end >= (uint32_t)lea) return 0;              /* the sample loops or ends inside the block */
    /* envelope: per-sample steps as in voice_block(); a voice that ends inside the block takes the exact path */
    int eg = x->eg, stage = x->stage, eg0 = 0, egs[8];
    if (stage >= 2) {                                           /* build 188: decay 2 / release only add (one rate, no stage change): closed form */
        int rt = stage == 2 ? K->d2 : K->rr;
        if (eg + 8 * rt >= (0x3FF << 16)) return 0;              /* reaches the end inside the block: exact path */
        eg0 = eg + rt; eg += 8 * rt;
        for (int i = 0; i < 8; i++) egs[i] = eg0 + i * rt;
    } else
    {   int ar31 = K->ar31, art = K->art, d1 = K->d1, d2 = K->d2, rr = K->rr, dl = K->dl;
        for (int i = 0; i < 8; i++) {
            switch (stage) {
            case 0: if (ar31) eg = 0; else { eg -= art; if (eg <= 0) eg = 0; } if (eg == 0) stage = 1; break;
            case 1: eg += d1; if ((eg >> 16) >= dl) stage = 2; break;
            case 2: eg += d2; break;
            default: eg += rr; break;
            }
            if (eg >= (0x3FF << 16)) { eg = 0x3FF << 16; if (stage == 3 || stage == 2) return 0; }
            if (i == 0) eg0 = eg;
            egs[i] = eg;
        }
    }
    uint32_t sa = K->sa;
    int32_t s0[8], s1[8], fr[8];
    for (int k = 0; k < 8; k++) fr[k] = (int32_t)(((frac + (uint32_t)k * step) & 0xFFFFu) >> 1);
    if (fmt >= 2) {                                             /* ADPCM: decode the samples the block needs into a window */
        int32_t win[72]; uint32_t base = x->ad_pos - 2u;         /* win[i] = sample at base + i; prev/cur are base, base + 1 */
        uint32_t need = pos + ((frac + 7u * step) >> 16) + 1u;  /* the last sample read: pos_7 + 1 (decoding stops there, as per sample) */
        if (x->ad_pos > pos + 1u) {                              /* nothing to decode for the first sample: prev/cur must be pos, pos + 1 */
            if (x->ad_pos != pos + 2u) return 0;
        } else if (pos < base) return 0;
        if (need + 1u - base > 72u) return 0;
        int32_t ad_s = x->ad_s, ad_step = x->ad_step; uint32_t ad_pos = x->ad_pos;
        win[0] = x->prev; win[1] = x->cur;
        if (ad_pos <= need && adc_fill(x, sa, need)) {          /* build 189: decoded values from the cache */
            AdcEnt *e = &adc_e[x->adc]; const int16_t *ps = adc_s + e->off; const uint16_t *pt = adc_st + e->off;
            if (!x->ad_lsaved && (uint32_t)lsa >= ad_pos && (uint32_t)lsa <= need) {   /* the decoder passes the loop start: its state then */
                if ((uint32_t)lsa == ad_pos) { x->ad_ls = ad_s; x->ad_lstep = ad_step; } else { x->ad_ls = ps[lsa - 1]; x->ad_lstep = pt[lsa - 1]; } x->ad_lsaved = 1; }
            for (; ad_pos <= need; ad_pos++) win[ad_pos - base] = ps[ad_pos];
            ad_s = ps[need]; ad_step = pt[need]; g_aica_adc_used++;
        }
        while (ad_pos <= need) {
            if (ad_pos == (uint32_t)lsa && !x->ad_lsaved) { x->ad_ls = ad_s; x->ad_lstep = ad_step; x->ad_lsaved = 1; }
            uint8_t bb = g_aram[(sa + (ad_pos >> 1)) & 0x1FFFFFu]; int nn = (ad_pos & 1u) ? (bb >> 4) : (bb & 15);
            int mag = nn & 7; int32_t d = (ad_step * (2 * mag + 1)) >> 3;
            ad_s += (nn & 8) ? -d : d; if (ad_s > 32767) ad_s = 32767; if (ad_s < -32768) ad_s = -32768;
            ad_step = (ad_step * ad_q[mag]) >> 8; if (ad_step < 127) ad_step = 127; if (ad_step > 24576) ad_step = 24576;
            win[ad_pos - base] = (int16_t)ad_s; ad_pos++;
        }
        for (int k = 0; k < 8; k++) { uint32_t pk = pos + ((frac + (uint32_t)k * step) >> 16); s0[k] = win[pk - base]; s1[k] = win[pk + 1u - base]; }
        /* state as the per-sample path leaves it: decoded up to pos_end + 1, prev/cur = the last two decoded */
        x->ad_s = ad_s; x->ad_step = ad_step; x->ad_pos = ad_pos; x->prev = (int16_t)win[ad_pos - 2u - base]; x->cur = (int16_t)win[ad_pos - 1u - base];
    } else if (fmt == 0) {
        for (int k = 0; k < 8; k++) { uint32_t pk = pos + ((frac + (uint32_t)k * step) >> 16);
            uint32_t a0 = (sa + pk * 2u) & 0x1FFFFEu, a1 = (sa + (pk + 1u) * 2u) & 0x1FFFFEu;
            s0[k] = (int16_t)(g_aram[a0] | (g_aram[a0 + 1] << 8)); s1[k] = (int16_t)(g_aram[a1] | (g_aram[a1 + 1] << 8)); }
    } else {
        for (int k = 0; k < 8; k++) { uint32_t pk = pos + ((frac + (uint32_t)k * step) >> 16);
            s0[k] = (int16_t)((int8_t)g_aram[(sa + pk) & 0x1FFFFFu] << 8); s1[k] = (int16_t)((int8_t)g_aram[(sa + pk + 1u) & 0x1FFFFFu] << 8); }
    }
    { uint32_t f = frac + 8u * step; x->pos = pos + (f >> 16); x->frac = f & 0xFFFFu; }
    x->eg = eg; x->stage = stage;
    /* levels: as voice_block(), with the gain of the block's first sample */
    int tl = K->tl, disdl = K->disdl, pan = K->pan;
    if (K->silent) return 1;
    int att = (eg0 >> 16) + tl * 4 + (15 - disdl) * 32; if (att > 2047) { att = 2047;
#ifndef AICA_NEON
        if (!getenv("AICA_FAST_PERSAMPLE"))
#endif
        return 1; }
    int32_t g = gain_tab[att]; int32_t gp = K->gp;
    int32_t *SD = (pan & 0x10) ? R : L, *SP = (pan & 0x10) ? L : R;   /* direct side, panned side */
#ifdef AICA_NEON
    for (int h = 0; h < 8; h += 4) {
        int32x4_t a0 = vld1q_s32(s0 + h), a1 = vld1q_s32(s1 + h), m = vld1q_s32(fr + h);
        int32x4_t sm = vaddq_s32(a0, vshrq_n_s32(vmulq_s32(vsubq_s32(a1, a0), m), 15));
        int32x4_t sv = vshrq_n_s32(vmulq_n_s32(sm, g), 15);
        vst1q_s32(SD + h, vaddq_s32(vld1q_s32(SD + h), sv));
        vst1q_s32(SP + h, vaddq_s32(vld1q_s32(SP + h), vshrq_n_s32(vmulq_n_s32(sv, gp), 15)));
    }
#else
    static int ps_ = -1; if (ps_ < 0) ps_ = getenv("AICA_FAST_PERSAMPLE") != NULL;   /* PC check: per-sample gain = bit-identical to voice_block() */
    for (int k = 0; k < 8; k++) { int32_t gk = g;
        if (ps_) { int ak = (egs[k] >> 16) + tl * 4 + (15 - disdl) * 32; if (ak > 2047) continue; gk = gain_tab[ak]; }
        int32_t sm = s0[k] + (((s1[k] - s0[k]) * fr[k]) >> 15); int32_t sv = (sm * gk) >> 15; SD[k] += sv; SP[k] += (sv * gp) >> 15; }
#endif
    return 1;
}
/* build 205: voice_block_fast() for a run of blocks of one ADPCM voice whose decoded values are in the cache - the same
   decisions and arithmetic block by block, with the voice state in locals and the values read from the cache directly (no
   window copy). Stops before the first block voice_block_fast() would not take this way (the caller does that block) and
   returns the blocks done. Block-gain mode only (not with AICA_FAST_PERSAMPLE). */
int g_aica_run = 1; unsigned long g_aica_run_blocks;
static int voice_run_adc(int c, int32_t *L, int32_t *R, int nbk) {
    Voice *x = &v[c];
    VSet *K = &vset[c]; if (K->gen != vgen[c] || !g_aica_vset) vset_fill(c, K);
    if (K->fmt < 2 || x->adc < 0 || x->adc_gen != adc_gen) return 0;
    AdcEnt *e = &adc_e[x->adc]; if (e->sa != K->sa) return 0;
    const int16_t *ps = adc_s + e->off; const uint16_t *pt = adc_st + e->off;
    const uint32_t lsa = (uint32_t)K->lsa, lea = (uint32_t)K->lea, step = K->step, sa = K->sa;
    const int ar31 = K->ar31, art = K->art, d1 = K->d1, d2 = K->d2, rr = K->rr, dl = K->dl;
    const int attb = K->tl * 4 + (15 - K->disdl) * 32, silent = K->silent; const int32_t gp = K->gp; const int panr = (K->pan & 0x10) != 0;
    uint32_t pos = x->pos, frac = x->frac, ad_pos = x->ad_pos; int eg = x->eg, stage = x->stage; int32_t ad_s = x->ad_s, ad_step = x->ad_step, prev = x->prev, cur = x->cur;
    /* prev/cur are the cached values at ad_pos - 2, ad_pos - 1 (not after a loop restart): then every value read is ps[] */
    int pcok = ad_pos >= 2u && ad_pos - 1u < e->n && prev == ps[ad_pos - 2u] && cur == ps[ad_pos - 1u];
    int j;
    for (j = 0; j < nbk; j++) {
        uint32_t pos_end = pos + ((frac + 8u * step) >> 16);
        if (lea && pos_end >= lea) break;
        int neg = eg, nst = stage, eg0 = 0;
        if (nst >= 2) { int rt = nst == 2 ? d2 : rr; if (neg + 8 * rt >= (0x3FF << 16)) break; eg0 = neg + rt; neg += 8 * rt; }
        else { int end_ = 0;
            for (int i = 0; i < 8; i++) {
                switch (nst) {
                case 0: if (ar31) neg = 0; else { neg -= art; if (neg <= 0) neg = 0; } if (neg == 0) nst = 1; break;
                case 1: neg += d1; if ((neg >> 16) >= dl) nst = 2; break;
                case 2: neg += d2; break;
                default: neg += rr; break;
                }
                if (neg >= (0x3FF << 16)) { neg = 0x3FF << 16; if (nst == 3 || nst == 2) { end_ = 1; break; } }
                if (i == 0) eg0 = neg;
            }
            if (end_) break; }
        uint32_t base = ad_pos - 2u, need = pos + ((frac + 7u * step) >> 16) + 1u;
        if (ad_pos > pos + 1u) { if (ad_pos != pos + 2u) break; } else if (pos < base) break;
        if (need + 1u - base > 72u) break;
        uint32_t nap = ad_pos; int32_t nas = ad_s, nst2 = ad_step;
        if (ad_pos <= need) {
            if (need >= e->n && !adc_fill(x, sa, need)) break;   /* (adc_fill: values up to need; it fails the same way in voice_block_fast) */
            if (!x->ad_lsaved && lsa >= ad_pos && lsa <= need) { if (lsa == ad_pos) { x->ad_ls = ad_s; x->ad_lstep = ad_step; } else { x->ad_ls = ps[lsa - 1]; x->ad_lstep = pt[lsa - 1]; } x->ad_lsaved = 1; }
            nap = need + 1u; nas = ps[need]; nst2 = pt[need]; g_aica_adc_used++;
        }
#define VAL_(i_) ((i_) >= ad_pos ? (int32_t)ps[i_] : ((i_) == base ? prev : cur))
        int32_t s0[8], s1[8], fr[8], np, nc;
        if (pcok) { for (int k = 0; k < 8; k++) { uint32_t fk = frac + (uint32_t)k * step, pk = pos + (fk >> 16); fr[k] = (int32_t)((fk & 0xFFFFu) >> 1); s0[k] = ps[pk]; s1[k] = ps[pk + 1u]; }
            np = ps[nap - 2u]; nc = ps[nap - 1u]; }
        else { for (int k = 0; k < 8; k++) { uint32_t fk = frac + (uint32_t)k * step, pk = pos + (fk >> 16); fr[k] = (int32_t)((fk & 0xFFFFu) >> 1); s0[k] = VAL_(pk); s1[k] = VAL_(pk + 1u); }
            np = VAL_(nap - 2u); nc = VAL_(nap - 1u); if (nap >= ad_pos + 2u) pcok = 1; }
#undef VAL_
        { uint32_t f = frac + 8u * step; pos += f >> 16; frac = f & 0xFFFFu; }
        eg = neg; stage = nst; ad_pos = nap; ad_s = nas; ad_step = nst2; prev = (int16_t)np; cur = (int16_t)nc;
        g_aica_fast_blocks++; g_aica_run_blocks++;
        if (silent) continue;
        int att = (eg0 >> 16) + attb; if (att > 2047) continue;
        int32_t g = gain_tab[att];
        int32_t *SD = panr ? R + 8 * j : L + 8 * j, *SP = panr ? L + 8 * j : R + 8 * j;
#ifdef AICA_NEON
        for (int h = 0; h < 8; h += 4) {
            int32x4_t a0 = vld1q_s32(s0 + h), a1 = vld1q_s32(s1 + h), m = vld1q_s32(fr + h);
            int32x4_t sm = vaddq_s32(a0, vshrq_n_s32(vmulq_s32(vsubq_s32(a1, a0), m), 15));
            int32x4_t sv = vshrq_n_s32(vmulq_n_s32(sm, g), 15);
            vst1q_s32(SD + h, vaddq_s32(vld1q_s32(SD + h), sv));
            vst1q_s32(SP + h, vaddq_s32(vld1q_s32(SP + h), vshrq_n_s32(vmulq_n_s32(sv, gp), 15)));
        }
#else
        for (int k = 0; k < 8; k++) { int32_t sm = s0[k] + (((s1[k] - s0[k]) * fr[k]) >> 15); int32_t sv = (sm * g) >> 15; SD[k] += sv; SP[k] += (sv * gp) >> 15; }
#endif
    }
    x->pos = pos; x->frac = frac; x->eg = eg; x->stage = stage; x->ad_pos = ad_pos; x->ad_s = ad_s; x->ad_step = ad_step; x->prev = (int16_t)prev; x->cur = (int16_t)cur;
    return j;
}
int g_aica_block = 1;   /* build 168: 0 = the per-sample path (comparison) */
static int g_aica_mask_check;   /* PC check: AICA_MASK_CHECK=1 compares on_mask with a scan of every voice */
static inline uint64_t act_mask(void) { if (g_aica_mask_check) { uint64_t m = 0; for (int c = 0; c < 64; c++) m |= (uint64_t)(v[c].on != 0) << c; if (m != on_mask) { fprintf(stderr, "  ACTIVE MASK MISMATCH %016llX vs %016llX\n", (unsigned long long)m, (unsigned long long)on_mask); on_mask = m; } } return on_mask; }
/* ---- timers (count output samples) ---- */
static void timers_tick(void) {
    { static int init_; if (!init_) { init_ = 1; if (getenv("AICA_TIMFIX_OFF")) g_aica_timfix = 0; if (getenv("ARM_NAT_OFF") && &g_arm_nat_on) g_arm_nat_on = 0; } }
    for (int t = 0; t < 3; t++) {
        uint32_t off = 0x2890u + 4u * t; uint16_t rv = R16(off); int pre = (rv >> 8) & 7;
        if (tim_since[t] >= 0 && ++tim_since[t] > 64) tim_since[t] = -1;   /* (a driver that does not reload: stop tracking) */
        if (++tim_div[t] >= (1u << pre)) { tim_div[t] = 0; uint16_t cnt = (uint16_t)((rv + 1) & 0xFF); R16(off) = (uint16_t)((rv & 0xFF00) | cnt); if (cnt == 0) { irq_raise(6 + t); tim_since[t] = 0; g_aica_tim_ovf[t]++; } }
    }
    if (R16(0x289C) & (1u << 10)) irq_raise(10);           /* one-sample interrupt (if enabled) */
}
/* build 191: timers_tick() nb times in one step (same counts, overflow interrupts, catch-up tracking and divider state) */
int g_aica_tim_batch = 1;
static void timers_tick_n(unsigned nb) {
    { static int init_; if (!init_) { init_ = 1; if (getenv("AICA_TIMFIX_OFF")) g_aica_timfix = 0; if (getenv("ARM_NAT_OFF") && &g_arm_nat_on) g_arm_nat_on = 0; if (getenv("AICA_TIMBATCH_OFF")) g_aica_tim_batch = 0; { extern int g_arm_hand_on __attribute__((weak)); if (getenv("ARM_HAND_OFF") && &g_arm_hand_on) g_arm_hand_on = 0; } if (getenv("AICA_MASK_CHECK")) g_aica_mask_check = 1; } }
    for (int t = 0; t < 3; t++) {
        uint32_t off = 0x2890u + 4u * t; uint16_t rv = R16(off); unsigned pre = (rv >> 8) & 7u, period = 1u << pre;
        unsigned d0 = tim_div[t], ticks = (d0 + nb) >> pre; tim_div[t] = (d0 + nb) & (period - 1u);
        int since = tim_since[t]; if (since >= 0) { since += (int)nb; if (since > 64) since = -1; }
        if (ticks) {
            unsigned cnt = rv & 0xFFu, j = 256u - cnt;           /* the tick that overflows (1-based), if it comes in this block */
            if (ticks >= j) {                                    /* (at most once: 8 samples are < 256 ticks) */
                unsigned sj = j * period - d0 - 1u;              /* its sample index in the block */
                irq_raise(6 + t); since = (int)(nb - 1u - sj); g_aica_tim_ovf[t]++;
            }
            R16(off) = (uint16_t)((rv & 0xFF00u) | ((cnt + ticks) & 0xFFu));
        }
        tim_since[t] = since;
    }
    if (R16(0x289C) & (1u << 10)) irq_raise(10);
}
/* ---- registers ---- */
static uint32_t reg_read(uint32_t off, int size) {
    off &= ~(uint32_t)(size >= 2 ? 1 : 0);
    if (off >= 0x2810u && off < 0x2818u) {                  /* channel monitor of MSLC */
        int c = (R16(0x280C) >> 8) & 63; Voice *x = &v[c];
        if (off < 0x2814u) { uint32_t eg = x->on ? (uint32_t)(x->eg >> 16) << 3 : 0x1FFFu; uint32_t r = ((uint32_t)x->lp << 15) | ((uint32_t)(x->on ? x->stage : 3) << 13) | (eg & 0x1FFFu); x->lp = 0;
                            return size == 1 ? ((off & 1u) ? r >> 8 : r & 0xFF) : r; }
        uint32_t ca = x->pos & 0xFFFFu; return size == 1 ? ((off & 1u) ? ca >> 8 : ca & 0xFF) : ca;
    }
    uint32_t r = 0; memcpy(&r, regs + off, size == 4 ? 4u : (unsigned)size); return r;
}
static unsigned long dbg_pass, dbg_pass_fiq, dbg_pass_dirty, dbg_vw, dbg_kx, dbg_cw, dbg_sh, dbg_fiq;
static void reg_write(uint32_t off, uint32_t val, int size, int from_arm) {
    if (from_arm) { if (off < 0x2000u) dbg_vw++; else dbg_cw++; } else dbg_sh++;
    if (size == 4) { reg_write(off, val & 0xFFFF, 2, from_arm); return; }   /* registers are 16 bits wide; the upper half is ignored */
    if (size == 1) { uint16_t cur = R16(off & ~1u); if (off & 1u) cur = (uint16_t)((cur & 0x00FF) | ((val & 0xFF) << 8)); else cur = (uint16_t)((cur & 0xFF00) | (val & 0xFF)); off &= ~1u; val = cur; }
    off &= ~1u; val &= 0xFFFFu;
    if (off < 0x2000u) {                                     /* voice registers */
        vgen[off >> 7]++;
        if ((off & 0x7Fu) == 0) { R16(off) = (uint16_t)(val & ~0x8000u); if (val & 0x8000u) { dbg_kx++; kyonex(); } return; }
        R16(off) = (uint16_t)val; return;
    }
    switch (off) {
    case 0x28A0: R16(0x28A0) |= (uint16_t)(val & (1u << 5)); irq_update(); return;          /* SCIPD: only bit 5 (host interrupt) can be set */
    case 0x28A4: R16(0x28A0) &= (uint16_t)~val; irq_update(); return;                        /* SCIRE: clear pending */
    case 0x28B8: R16(0x28B8) |= (uint16_t)(val & (1u << 5)); return;                         /* MCIPD */
    case 0x28BC: R16(0x28B8) &= (uint16_t)~val; return;                                      /* MCIRE */
    case 0x289C: case 0x28A8: case 0x28AC: case 0x28B0: R16(off) = (uint16_t)val; irq_update(); return;
    case 0x2890: case 0x2894: case 0x2898: {                 /* timer A/B/C: prescale (bits 8-10) and count */
        int t = (int)(off - 0x2890u) / 4; g_aica_tim_wr[t]++; g_aica_tim_lastw[t] = val;
        if (from_arm && g_aica_timfix && tim_since[t] >= 0) {
            uint32_t ticks = R16(off) & 0xFFu;                   /* counted since the overflow (the count wrapped to 0 there) */
            if ((((R16(off) >> 8) & 7) == ((val >> 8) & 7)) && ticks) {
                uint32_t c = (val & 0xFFu) + ticks; g_aica_tim_fixed[t]++;
                if (c > 0xFFu) { c &= 0xFFu; R16(off) = (uint16_t)((val & 0xFF00u) | c); tim_since[t] = 0; irq_raise(6 + t); return; }
                val = (val & 0xFF00u) | c;
            }
        }
        tim_since[t] = -1; R16(off) = (uint16_t)val; return; }
    case 0x2D04: if (val & 1u) irq_update(); return;          /* M: RP (end of interrupt) -> next level */
    case 0x2C00:                                              /* ARMRST */
        if ((R16(0x2C00) & 1u) && !(val & 1u)) { arm7_reset(&arm); arm_run_ok = 1; idle_pc_ok = -1; arm_idle = 0; arm_dirty = 1; }
        if (val & 1u) arm_run_ok = 0;
        R16(0x2C00) = (uint16_t)val; return;
    }
    R16(off) = (uint16_t)val;
}
/* ---- ARM memory ---- */
uint32_t arm7_rd32(uint32_t a) { if (a < 0x800000u) { uint32_t r; memcpy(&r, g_aram + (a & 0x1FFFFCu), 4); return r; } if (a < 0x811000u) return reg_read(a - 0x800000u, 4); return 0; }
uint16_t arm7_rd16(uint32_t a) { if (a < 0x800000u) { uint16_t r; memcpy(&r, g_aram + (a & 0x1FFFFEu), 2); return r; } if (a < 0x811000u) return (uint16_t)reg_read(a - 0x800000u, 2); return 0; }
uint8_t arm7_rd8(uint32_t a) { if (a < 0x800000u) return g_aram[a & 0x1FFFFFu]; if (a < 0x811000u) return (uint8_t)reg_read(a - 0x800000u, 1); return 0; }
static uint32_t wlog[16]; static unsigned wlog_n;
#define STK_(a) (((a) >= 0xA000u && (a) < 0xB000u) || ((a) & ~3u) == 0xADCu)   /* (0xADC: the main loop's pass counter) */
/* writes: sound RAM writes that change nothing, stack pushes and the channel-monitor selector do not count as work for the idle skip */
#define DIRTY_RAM_(a, n) do { if (!STK_(a) && memcmp(g_aram + ((a) & 0x1FFFFFu & ~((uint32_t)(n) - 1u)), &x, (n))) { arm_dirty = 1; wlog[wlog_n++ & 15] = (a); } } while (0)
#define DIRTY_REG_(a) do { uint32_t o_ = (a) - 0x800000u; if ((o_ & ~1u) != 0x280Cu) { arm_dirty = 1; wlog[wlog_n++ & 15] = (a); } } while (0)
void arm7_wr32(uint32_t a, uint32_t x) { if (a < 0x800000u) { DIRTY_RAM_(a, 4); memcpy(g_aram + (a & 0x1FFFFCu), &x, 4); return; } if (a < 0x811000u) { DIRTY_REG_(a); reg_write(a - 0x800000u, x, 4, 1); } }
void arm7_wr16(uint32_t a, uint16_t x) { if (a < 0x800000u) { DIRTY_RAM_(a, 2); memcpy(g_aram + (a & 0x1FFFFEu), &x, 2); return; } if (a < 0x811000u) { DIRTY_REG_(a); reg_write(a - 0x800000u, x, 2, 1); } }
void arm7_wr8(uint32_t a, uint8_t x) { if (a < 0x800000u) { DIRTY_RAM_(a, 1); g_aram[a & 0x1FFFFFu] = x; return; } if (a < 0x811000u) { DIRTY_REG_(a); reg_write(a - 0x800000u, x, 1, 1); } }
/* ---- SH-4 side ---- */
uint32_t aica_sh4_read(uint32_t off, int size) { return reg_read(off, size); }
void aica_sh4_write(uint32_t off, uint32_t val, int size) {
    unsigned h = wq_head; if (h - wq_tail >= WQ) return;   /* (full: dropped) */
    wq_off[h % WQ] = off; wq_val[h % WQ] = val; wq_size[h % WQ] = (uint8_t)size; __sync_synchronize(); wq_head = h + 1;
}
static void wq_apply(void) { while (wq_tail != wq_head) { unsigned t = wq_tail % WQ; reg_write(wq_off[t], wq_val[t], wq_size[t], 0); __sync_synchronize(); wq_tail++; } }
/* build 164: idle skip. The manatee driver's main loop (0x194) polls flags set by its timer interrupt; a pass through it that
   wrote nothing but stack is idle, and the ARM then sleeps until an interrupt is pending or the SH-4 writes a register.
   Only with the known driver at the known address; AICA_IDLE_OFF / g_aica_idle = 0 turns it off. */
int g_aica_idle = 1; unsigned long g_aica_idle_skips;
static void arm_slice(int budget) {
    if (idle_pc_ok < 0 || (idle_pc_ok == 0 && (g_aica_arm_instr & 0xFFFFF) < 1000)) {
        uint32_t a, b; memcpy(&a, g_aram + 0x220, 4); memcpy(&b, g_aram + 0x1D4, 4); idle_pc_ok = (a == 0xEAFFFFDBu && b == 0xEAFFFFEEu) && g_aica_idle; }
    if (arm_idle) { if (arm.fiq_line || arm.irq_line || wq_head != wq_tail) arm_idle = 0; else { g_aica_idle_skips++; return; } }
    arm.stop_pc = idle_pc_ok > 0 ? 0x194u : 0u;
    while (budget > 0) {
        int n = arm7_run(&arm, budget); budget -= n; g_aica_arm_instr += (unsigned long)n;
        if (arm.stop_pc && arm.r[15] == arm.stop_pc && !arm.fiq_line) {   /* at the top of the main loop */
            { static unsigned long lf; extern unsigned long g_arm_fiqs; dbg_pass++; if (arm_dirty) { if (g_arm_fiqs != lf) dbg_pass_fiq++; else dbg_pass_dirty++; } lf = g_arm_fiqs; }
            if (!arm_dirty) { arm_idle = 1; break; }
            arm_dirty = 0;
            if (n == 0) { n = arm7_run(&arm, 1); budget -= n; g_aica_arm_instr += (unsigned long)n; }   /* step past the loop head */
        }
        if (n == 0) break;
    }
}
/* build 205: timing. The clock read costs as much as an idle block, so: the ARM is timed only on blocks where it runs, the mixer per
   run of blocks, and the measured cost of one clock read is taken off each interval. */
static double tm_cal = -1.0, tm_arm, tm_mix;
static inline unsigned long tnow(void) { return aica_now_us ? aica_now_us() : 0ul; }
static void tm_calibrate(void) { if (!aica_now_us) { tm_cal = 0; return; } unsigned long t0 = aica_now_us(); for (int k = 0; k < 256; k++) (void)aica_now_us(); tm_cal = (double)(aica_now_us() - t0) / 257.0; }
int g_aica_batch = 1;   /* build 205: mix voice by voice over runs of blocks while the ARM sleeps (AICA_BATCH_OFF / ux0:data/wpd/aica_batch_off.txt) */
unsigned long g_aica_batches, g_aica_batch_blocks;
#define MAXB 32
void aica_render(int16_t *out, int frames) {
    unsigned long active = 0; uint64_t amask = 0;
    if (tm_cal < 0) { tm_calibrate(); if (getenv("AICA_BATCH_OFF")) g_aica_batch = 0; if (getenv("AICA_VSET_OFF")) g_aica_vset = 0; if (getenv("AICA_RUN_OFF") || getenv("AICA_FAST_PERSAMPLE")) g_aica_run = 0; }
    if (g_aica_block) {
        static int32_t BL[8 * MAXB], BR[8 * MAXB]; unsigned bcnt[MAXB];
        { static int fi_; if (!fi_) { fi_ = 1; if (getenv("AICA_FAST_OFF")) g_aica_fast = 0; if (getenv("AICA_ADC_OFF")) g_aica_adc = 0; } }
        for (int i0 = 0; i0 < frames; ) {
            int nb = frames - i0 < 8 ? frames - i0 : 8;
            wq_apply();
            if (arm_run_ok) { int busy = !arm_idle || arm.fiq_line || arm.irq_line; unsigned long t0_ = busy ? tnow() : 0;
                arm_slice(g_aica_arm_per_sample * 8);
                if (busy && aica_now_us) { tm_arm += (double)(tnow() - t0_) - tm_cal; if (tm_arm > 0) g_aica_arm_us = (unsigned long)tm_arm; } }
            if (g_aica_tim_batch) timers_tick_n((unsigned)nb); else for (int k = 0; k < nb; k++) timers_tick();   /* the ARM only looks at them at the next block start */
            g_aica_samples += (unsigned long)nb;
            int nbk = 1;
            if (g_aica_batch && nb == 8)   /* the next blocks change nothing the voices read while the ARM sleeps and nothing is queued */
                while (nbk < MAXB && frames - (i0 + 8 * nbk) >= 8 && wq_head == wq_tail && (!arm_run_ok || (arm_idle && !arm.fiq_line && !arm.irq_line))) {
                    if (arm_run_ok) g_aica_idle_skips++;
                    if (g_aica_tim_batch) timers_tick_n(8u); else for (int k = 0; k < 8; k++) timers_tick();
                    g_aica_samples += 8u; nbk++; }
            if (nbk > 1) { g_aica_batches++; g_aica_batch_blocks += (unsigned long)nbk; }
            amask = act_mask();
            memset(BL, 0, sizeof(int32_t) * 8u * (unsigned)nbk); memset(BR, 0, sizeof(int32_t) * 8u * (unsigned)nbk); memset(bcnt, 0, sizeof bcnt);
            { unsigned long t0_ = tnow();
            for (uint64_t m_ = amask; m_; m_ &= m_ - 1u) { int c = __builtin_ctzll(m_);
                for (int j = 0; j < nbk; j++) {
                    if (j && !v[c].on) break;              /* ended in an earlier block of the run (the next block's mask would not have it) */
                    if (nb == 8 && g_aica_fast && g_aica_run) { int d_ = voice_run_adc(c, BL + 8 * j, BR + 8 * j, nbk - j); for (int q_ = 0; q_ < d_; q_++) bcnt[j + q_]++; j += d_; if (j >= nbk) break; }
                    bcnt[j]++;
                    if (nb == 8 && g_aica_fast && voice_block_fast(c, BL + 8 * j, BR + 8 * j)) g_aica_fast_blocks++; else { g_aica_slow_blocks++; voice_block(c, BL + 8 * j, BR + 8 * j, nb); } } }
            if (aica_now_us) { tm_mix += (double)(tnow() - t0_) - tm_cal; if (tm_mix > 0) g_aica_mix_us = (unsigned long)tm_mix; } }
            if (g_aica_mask_check && nbk > 1) (void)act_mask();
            int mv = R16(0x2800) & 15; int32_t g = (mv && mv < 15) ? gain_tab[(15 - mv) * 32] : 0;
            for (int j = 0; j < nbk; j++) { int n_ = j == nbk - 1 ? nb : 8; if (bcnt[j] > active) active = bcnt[j];
                for (int k = 0; k < n_; k++) { int32_t l = BL[8 * j + k], r = BR[8 * j + k];
                    if (!mv) { l = r = 0; } else if (mv < 15) { l = (l * g) >> 15; r = (r * g) >> 15; }
                    out[2 * (i0 + 8 * j + k)] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
                    out[2 * (i0 + 8 * j + k) + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r); } }
            i0 += 8 * (nbk - 1) + nb;
        }
        if (active > g_aica_active_max) g_aica_active_max = active;
        return;
    }
    for (int i = 0; i < frames; i++) {
        if ((i & 7) == 0) { wq_apply(); if (arm_run_ok) { static unsigned tk_; int tm_ = aica_now_us && !(++tk_ & 31u); unsigned long t0_ = tm_ ? aica_now_us() : 0; arm_slice(g_aica_arm_per_sample * 8); if (tm_) g_aica_arm_us += 32u * (aica_now_us() - t0_); }   /* build 176: timed 1 block in 32 (scaled): the clock reads cost more than an idle block */ }
        timers_tick(); g_aica_samples++;
        int32_t l = 0, r = 0; unsigned long n = 0;
        if ((i & 7) == 0) amask = act_mask();
        for (uint64_t m_ = amask; m_; m_ &= m_ - 1u) { int c = __builtin_ctzll(m_); if (v[c].on) { voice_sample(c, &l, &r); n++; } }
        if (n > active) active = n;
        int mv = R16(0x2800) & 15; if (!mv) { l = r = 0; } else if (mv < 15) { int32_t g = gain_tab[(15 - mv) * 32]; l = (l * g) >> 15; r = (r * g) >> 15; }
        out[2 * i] = (int16_t)(l > 32767 ? 32767 : l < -32768 ? -32768 : l);
        out[2 * i + 1] = (int16_t)(r > 32767 ? 32767 : r < -32768 ? -32768 : r);
    }
    if (active > g_aica_active_max) g_aica_active_max = active;
}
extern unsigned long g_arm_fiqs;
void aica_debug(char *b, int n) {
    int k = snprintf(b, n, "ADPCM cache: %lu blocks from it, key-ons %lu hit %lu new %lu stale, %lu restarts | ARM native %lu of %lu instructions (code mismatches %lu; hand-written %lu, %s) | voice blocks fast %lu, exact %lu | timers (overflows / ARM writes / caught up, last write): A %lu/%lu/%lu %04X B %lu/%lu/%lu %04X C %lu/%lu/%lu %04X%s | ",
        g_aica_adc_used, g_aica_adc_hits, g_aica_adc_new, g_aica_adc_stale, g_aica_adc_resets, &g_arm_nat_instr ? g_arm_nat_instr : 0ul, g_aica_arm_instr, &g_arm_nat_bad ? g_arm_nat_bad : 0ul, ({ extern unsigned long g_arm_hand_instr __attribute__((weak)); &g_arm_hand_instr ? g_arm_hand_instr : 0ul; }), ({ extern int g_arm_hand_ok __attribute__((weak)), g_arm_hand_on __attribute__((weak)); !&g_arm_hand_ok ? "absent" : !g_arm_hand_on ? "off" : g_arm_hand_ok ? "valid" : "code differs"; }), g_aica_fast_blocks, g_aica_slow_blocks, g_aica_tim_ovf[0], g_aica_tim_wr[0], g_aica_tim_fixed[0], g_aica_tim_lastw[0], g_aica_tim_ovf[1], g_aica_tim_wr[1], g_aica_tim_fixed[1], g_aica_tim_lastw[1],
        g_aica_tim_ovf[2], g_aica_tim_wr[2], g_aica_tim_fixed[2], g_aica_tim_lastw[2], g_aica_timfix ? "" : " (catch-up off)");
    if (k < 0 || k >= n) return; b += k; n -= k;
    { int k2 = snprintf(b, n, "time: ARM %.0f ms, mixer %.0f ms (clock read %.3f us) | runs of blocks %lu (%lu blocks), voice settings refills %lu, run-kernel blocks %lu | ", tm_arm / 1000.0, tm_mix / 1000.0, tm_cal, g_aica_batches, g_aica_batch_blocks, g_aica_vset_fills, g_aica_run_blocks); if (k2 < 0 || k2 >= n) return; b += k2; n -= k2; }
    snprintf(b, n, "voice writes %lu, KYONEX %lu, other ARM writes %lu, SH4 writes %lu, fiq entries %lu, idle skips %lu (loop known %d), passes %lu (with interrupt %lu, other writes %lu) | writes %X %X %X %X %X %X %X %X | ARM pc %06X cpsr %08X | SCIEB %04X SCIPD %04X L %u | TIMA %04X TIMB %04X TIMC %04X | MVOL %u | ARMRST %u",
             dbg_vw, dbg_kx, dbg_cw, dbg_sh, g_arm_fiqs, g_aica_idle_skips, idle_pc_ok, dbg_pass, dbg_pass_fiq, dbg_pass_dirty, wlog[0], wlog[1], wlog[2], wlog[3], wlog[4], wlog[5], wlog[6], wlog[7], arm.r[15], arm.cpsr, R16(0x289C), R16(0x28A0), R16(0x2D00), R16(0x2890), R16(0x2894), R16(0x2898), R16(0x2800) & 15u, R16(0x2C00) & 1u);
}
