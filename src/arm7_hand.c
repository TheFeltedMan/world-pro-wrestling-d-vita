/* arm7_hand.c - build 202: hand-written C for the hot parts of the AICA sound program (Sega's manatee driver), written from
   the disassembly of the copy in crowd/arm/cov1.ram. Everything else stays with the translated code (arm7_nat.c) and the
   interpreter.

   What it covers: the main loop pass at 0x194 and the functions it calls every pass (AC0, 2100, 1CEC, D60, 93C), and the
   sequencer tick (6960, 5DC0, B6C, 89E4, 850, 7B8, 8714, AE0) - about 90% of the instructions the program runs.

   Exactness (same as the translated code): every instruction is counted, so the instruction count, and with it every block
   boundary and interrupt-check point, is the interpreter's. The code only stops at an instruction boundary: before a stretch
   that may not fit the remaining budget (NEED), on a path it does not cover (cold paths, rare cases), and after a store that
   may reach a chip register when an interrupt became pending. At every stop it writes back all registers, the flags and the
   PC exactly as the ARM would have them, and the translated code or the interpreter carries on from there.
   Memory traffic: the same loads and stores in the same order, through the same helpers (register reads and writes included).
   Flags: computed for every flag-setting instruction that runs.

   Entry: arm7_run calls arm7_hand_run at any pc in hand_ent (function entries, loop heads, the main loop's call returns);
   the translated code returns to arm7_run when it jumps to one of them. Returns the instructions run (0 = nothing ran).
   Turned off when any code or literal word it was written against differs (arm7_hand_tab.h; checked after every ARM reset). */
#include "arm7.h"
#include <string.h>
#include "arm7_hand_tab.h"
#define N_ 0x80000000u
#define Z_ 0x40000000u
#define C_ 0x20000000u
#define V_ 0x10000000u
#define I_ 0x80u
#define F_ 0x40u
extern int g_arm_dirty;
int g_arm_hand_on = 1;                 /* switch (ux0:data/wpd/arm_hand_off.txt / ARM_HAND_OFF=1) */
int g_arm_hand_ok;                     /* the code matches (hand_validate) */
unsigned long g_arm_hand_instr, g_arm_hand_calls, g_arm_hand_bad;
static inline uint32_t RD32A(uint32_t a) { a &= ~3u; if (a < 0x800000u) { uint32_t v; memcpy(&v, arm7_ram + (a & 0x1FFFFCu), 4); return v; } return arm7_rd32(a); }
static inline uint32_t RD32(uint32_t a) { uint32_t v = RD32A(a); uint32_t r = (a & 3u) * 8u; return r ? (v >> r) | (v << (32 - r)) : v; }
static inline uint32_t RD8(uint32_t a) { return a < 0x800000u ? arm7_ram[a & 0x1FFFFFu] : arm7_rd8(a); }
#define STK_(a) (((a) >= 0xA000u && (a) < 0xB000u) || ((a) & ~3u) == 0xADCu)
static inline void WR32(uint32_t a, uint32_t x) { if (a < 0x800000u) { uint8_t *p = arm7_ram + (a & 0x1FFFFCu); if (!STK_(a) && memcmp(p, &x, 4)) g_arm_dirty = 1; memcpy(p, &x, 4); } else arm7_wr32(a, x); }
static inline void WR8(uint32_t a, uint8_t x) { if (a < 0x800000u) { uint8_t *p = arm7_ram + (a & 0x1FFFFFu); if (!STK_(a) && *p != x) g_arm_dirty = 1; *p = x; } else arm7_wr8(a, x); }
/* flags */
#define SUBF(a_, b_) do { uint32_t x_ = (a_), y_ = (b_), z_ = x_ - y_; f = (f & 0x0FFFFFFFu) | (z_ & N_) | (z_ ? 0 : Z_) | (x_ >= y_ ? C_ : 0) | ((((x_ ^ y_) & (x_ ^ z_)) >> 31) ? V_ : 0); } while (0)
#define LOGF(v_) do { uint32_t z_ = (v_); f = (f & ~(N_ | Z_)) | (z_ & N_) | (z_ ? 0 : Z_); } while (0)              /* C, V unchanged */
#define LOGF0(v_) do { uint32_t z_ = (v_); f = (f & ~(N_ | Z_ | C_)) | (z_ & N_) | (z_ ? 0 : Z_); } while (0)       /* rotated immediate with bit 31 clear: C = 0 */
#define FZ (f & Z_)
#define FN (f & N_)
#define FHI ((f & C_) && !(f & Z_))
#define FLE ((f & Z_) || (!!(f & N_) != !!(f & V_)))
/* stops */
#define EXIT(pc_) do { s->r[0] = r0; s->r[1] = r1; s->r[2] = r2; s->r[3] = r3; s->r[4] = r4; s->r[5] = r5; s->r[6] = r6; s->r[7] = r7; \
    s->r[8] = r8; s->r[9] = r9; s->r[10] = sl; s->r[11] = fp; s->r[12] = ip; s->r[13] = sp; s->r[14] = lr; s->r[15] = (pc_); s->cpsr = f; return done; } while (0)
#define NEED(k_, pc_) do { if (done + (k_) > budget) EXIT(pc_); } while (0)
/* after a store that may have reached a register: arm7_run's checks before the next instruction */
#define REGCHK(a_, pc_) do { if ((a_) >= 0x800000u && ((s->fiq_line && !(s->cpsr & F_)) || (s->irq_line && !(s->cpsr & I_)))) EXIT(pc_); } while (0)
#define RET do { goto ret_; } while (0)

int arm7_hand_ent(uint32_t pc);
void arm7_exc_return(ARM7 *s);   /* arm7.c: CPSR = SPSR (an LDM ^ with R15) */
uint32_t g_arm_hand_bm[0x9000 / 128];   /* entry points as a bitmap (one bit per word below 0x9000), for the translated code's jumps */
int g_arm_hand_live;                   /* on and valid: the translated code returns to arm7_run at entry points */
static unsigned long hand_reset_seen = ~0ul;
int arm7_hand_valid(unsigned long reset_n) {
    if (reset_n == hand_reset_seen) return g_arm_hand_ok;
    hand_reset_seen = reset_n; g_arm_hand_ok = 1;
    for (unsigned k = 0; k < sizeof hand_words / sizeof hand_words[0]; k++) { uint32_t v; memcpy(&v, arm7_ram + hand_words[k][0], 4); if (v != hand_words[k][1]) { g_arm_hand_ok = 0; g_arm_hand_bad++; break; } }
    if (!g_arm_hand_bm[0x194 >> 7]) for (uint32_t a = 0; a < 0x9000u; a += 4) if (arm7_hand_ent(a)) g_arm_hand_bm[a >> 7] |= 1u << ((a >> 2) & 31);
    g_arm_hand_live = g_arm_hand_on && g_arm_hand_ok;
    return g_arm_hand_ok;
}
/* entry points */
int arm7_hand_ent(uint32_t pc) {
    switch (pc) {
    case 0x194: case 0x198: case 0x19C: case 0x1A0: case 0x1A4: case 0x1A8: case 0x1AC: case 0x1B0: case 0x1B4: case 0x1B8: case 0x1BC: case 0x1C0:
    case 0x200: case 0x204: case 0x208: case 0x20C: case 0x210: case 0x214: case 0x218: case 0x21C: case 0x220:
    case 0xAC0: case 0x2100: case 0x1CEC: case 0xD60: case 0x93C:
    case 0x6960: case 0x6984: case 0x69D4: case 0x6A3C: case 0x6AA8: case 0x6B74:
    case 0x5DC0: case 0x5DDC: case 0x5E38: case 0xB6C: case 0xB84: case 0xBFC: case 0x89E4: case 0x850: case 0x7B8: case 0x8714:
    case 0xAE0: case 0xB0C: case 0xB28:
    case 0x1C:
        return 1;
    }
    return 0;
}

int arm7_hand_run(ARM7 *s, int budget, uint32_t pc) {
    uint32_t r0 = s->r[0], r1 = s->r[1], r2 = s->r[2], r3 = s->r[3], r4 = s->r[4], r5 = s->r[5], r6 = s->r[6], r7 = s->r[7];
    uint32_t r8 = s->r[8], r9 = s->r[9], sl = s->r[10], fp = s->r[11], ip = s->r[12], sp = s->r[13], lr = s->r[14], f = s->cpsr;
    int done = 0;
    g_arm_hand_calls++;
    switch (pc) {
    case 0x194: goto P_194; case 0x198: goto P_198; case 0x19C: goto P_19C; case 0x1A0: goto P_1A0; case 0x1A4: goto P_1A4;
    case 0x1A8: goto P_1A8; case 0x1AC: goto P_1AC; case 0x1B0: goto P_1B0; case 0x1B4: goto P_1B4; case 0x1B8: goto P_1B8;
    case 0x1BC: goto P_1BC; case 0x1C0: goto P_1C0;
    case 0x200: goto P_200; case 0x204: goto P_204; case 0x208: goto P_208; case 0x20C: goto P_20C; case 0x210: goto P_210;
    case 0x214: goto P_214; case 0x218: goto P_218; case 0x21C: goto P_21C; case 0x220: goto P_220;
    case 0xAC0: goto F_AC0; case 0x2100: goto F_2100; case 0x1CEC: goto F_1CEC; case 0xD60: goto F_D60; case 0x93C: goto F_93C;
    case 0x6960: goto F_6960; case 0x6984: goto L_6984; case 0x69D4: goto L_69D4; case 0x6A3C: goto E_6A3C; case 0x6AA8: goto L_6AA8;
    case 0x6B74: goto E_6B74;
    case 0x5DC0: goto F_5DC0; case 0x5DDC: goto L_5DDC; case 0x5E38: goto E_5E38;
    case 0xB6C: goto F_B6C; case 0xB84: goto L_B84; case 0xBFC: goto E_BFC;
    case 0x89E4: goto F_89E4; case 0x850: goto F_850; case 0x7B8: goto F_7B8; case 0x8714: goto F_8714;
    case 0xAE0: goto F_AE0; case 0xB0C: goto L_B0C; case 0xB28: goto E_B28;
    case 0x1C: goto F_1C;
    default: return 0;
    }
ret_:   /* mov pc, lr */
    switch (lr) {
    case 0x198: goto P_198; case 0x19C: goto P_19C; case 0x1A0: goto P_1A0; case 0x1A4: goto P_1A4; case 0x1A8: goto P_1A8;
    case 0x1AC: goto P_1AC; case 0x1B0: goto P_1B0; case 0x1B4: goto P_1B4; case 0x1B8: goto P_1B8; case 0x1BC: goto P_1BC;
    case 0x1C0: goto P_1C0;
    case 0x204: goto P_204; case 0x208: goto P_208; case 0x20C: goto P_20C; case 0x210: goto P_210; case 0x214: goto P_214;
    case 0x218: goto P_218; case 0x21C: goto P_21C; case 0x220: goto P_220;
    default: EXIT(lr);
    }

    /* ---- the main loop (0x194-0x220) ---- */
P_194: NEED(1, 0x194); done += 1; lr = 0x198; goto F_AC0;        /* bl 0xAC0 */
P_198: NEED(1, 0x198); done += 1; lr = 0x19C; goto F_2100;       /* bl 0x2100 */
P_19C: NEED(1, 0x19C); done += 1; lr = 0x1A0; goto F_1CEC;
P_1A0: NEED(1, 0x1A0); done += 1; lr = 0x1A4; goto F_D60;
P_1A4: NEED(1, 0x1A4); done += 1; lr = 0x1A8; goto F_1CEC;
P_1A8: NEED(1, 0x1A8); done += 1; lr = 0x1AC; goto F_D60;
P_1AC: NEED(1, 0x1AC); done += 1; lr = 0x1B0; goto F_1CEC;
P_1B0: NEED(1, 0x1B0); done += 1; lr = 0x1B4; goto F_D60;
P_1B4: NEED(1, 0x1B4); done += 1; lr = 0x1B8; goto F_1CEC;
P_1B8: NEED(1, 0x1B8); done += 1; lr = 0x1BC; goto F_D60;
P_1BC: NEED(1, 0x1BC); done += 1; lr = 0x1C0; goto F_93C;
P_1C0:  /* ldrb r9,[0x22A]; tst r9,#255; beq 0x1D8; movne r9,#0; strb r9,[0x22A]; b 0x194 */
    NEED(3, 0x1C0);
    r9 = RD8(0x22Au); LOGF(r9 & 0xFFu); done += 3;
    if (r9 & 0xFFu) { NEED(3, 0x1CC); r9 = 0; WR8(0x22Au, 0); done += 3; EXIT(0x194); }
    /* 1D8: ldrb r9,[0x228]; tst; beq 0x194 */
    NEED(3, 0x1D8); r9 = RD8(0x228u); LOGF(r9 & 0xFFu); done += 3;
    if (!(r9 & 0xFFu)) EXIT(0x194);
    /* 1E4: movne r9,#0; strb r9,[0x228]; mov r0,#0x12400; ldrb r1,[r0]; mov r0,#255; tst r1,r0; blne 0x7280 */
    NEED(7, 0x1E4); r9 = 0; WR8(0x228u, 0); r0 = 0x12400u; r1 = RD8(r0); r0 = 0xFFu; LOGF(r1 & r0); done += 7;
    if (r1 & r0) { lr = 0x200; EXIT(0x7280); }                     /* (rare: not covered) */
P_200: NEED(1, 0x200); done += 1; lr = 0x204; goto F_6960;
P_204: NEED(1, 0x204); done += 1; lr = 0x208; goto F_5DC0;
P_208: NEED(1, 0x208); done += 1; lr = 0x20C; goto F_B6C;
P_20C: NEED(1, 0x20C); done += 1; lr = 0x210; goto F_89E4;
P_210: NEED(1, 0x210); done += 1; lr = 0x214; goto F_850;
P_214: NEED(1, 0x214); done += 1; lr = 0x218; goto F_7B8;
P_218: NEED(1, 0x218); done += 1; lr = 0x21C; goto F_8714;
P_21C: NEED(1, 0x21C); done += 1; lr = 0x220; goto F_AE0;
P_220: NEED(1, 0x220); done += 1; EXIT(0x194);                    /* b 0x194: the next pass starts in arm7_run (idle stop) */

    /* ---- build 206: the FIQ handler (timer A, every 44 samples): reload the timer, clear the interrupt, set the pass flag at
       0x22A, every 0x1B9th time... (counter at 0x30C), every 4th time the sequencer flag at 0x228; end of interrupt; return ---- */
F_1C:
    NEED(12, 0x1C);
    done += 1;                                                        /* b 0x244 */
    lr -= 4; sp = 0x3ACu; sp -= 4; WR32(sp, lr); fp = 0; r8 = 0x802D00u; sl = RD32(r8); sl &= 7; sl <<= 2; r8 = 0x270u; r8 += sl; done += 11;
    if (sl != 8u) EXIT(r8);                                           /* mov pc, r8: only level 2 (timer A) is covered */
    NEED(4, 0x278);
    r8 = 0x802890u; sl = RD32(0x308u); done += 4; WR32(r8, sl); REGCHK(r8, 0x2A0);     /* 278: b 0x294; timer A reload */
    NEED(3, 0x2A0); r9 = 64; r8 = 0x8028A4u; done += 3; WR32(r8, r9); REGCHK(r8, 0x2AC);   /* SCIRE: clear timer A */
    NEED(7, 0x2AC); r9 = 0xFFu; WR8(0x22Au, 0xFF); r9 = RD32(0x30Cu); SUBF(r9, 1u); r9 -= 1; if (!r9) r9 = RD32(0x310u); WR32(0x30Cu, r9); done += 7;
    if (FZ) goto L_338;
    NEED(6, 0x2C8); r8 = 0x229u; r9 = RD8(r8); r9 += 1; r9 &= 3; LOGF(r9); WR8(r8, (uint8_t)r9); done += 6;
    if (r9) goto L_338;
    NEED(9, 0x2E0); r8 = 0x12418u; r9 = RD32(r8); r9 += 1; WR32(r8, r9); r9 = 0xFFu; WR8(0x228u, 0xFF); r9 = 0; WR8(0x22Au, 0); done += 9;
L_338:
    NEED(4, 0x338); r8 = 0x802D04u; r9 = 1; done += 3; WR32(r8, r9); REGCHK(r8, 0x344);   /* RP: end of interrupt */
    done += 1;                                                        /* 344: ldm sp!, {pc}^ */
    { uint32_t a_ = sp; s->r[0] = r0; s->r[1] = r1; s->r[2] = r2; s->r[3] = r3; s->r[4] = r4; s->r[5] = r5; s->r[6] = r6; s->r[7] = r7;
      s->r[8] = r8; s->r[9] = r9; s->r[10] = sl; s->r[11] = fp; s->r[12] = ip; s->r[14] = lr; s->cpsr = f;
      s->r[13] = a_ + 4u; s->r[15] = RD32A(a_) & ~3u; arm7_exc_return(s); return done; }

    /* ---- AC0: the pass counter at 0xADC, also written to the monitor selector (register 0x80280D) ---- */
F_AC0:
    NEED(7, 0xAC0);
    r1 = RD8(0xADCu); r1 += 1; r1 &= 63; r8 = 0x80280Du; done += 5; WR8(r8, (uint8_t)r1); REGCHK(r8, 0xAD4);
    WR8(0xADCu, (uint8_t)r1); done += 2; RET;

    /* ---- 2100: SH-4 command queue (0x12428 vs 0x1242C) ---- */
F_2100:
    NEED(8, 0x2100);
    r0 = 0x15000u; r1 = RD32(0x1242Cu); r3 = 0x12428u; r2 = RD32(r3); SUBF(r1, r2); done += 7;
    if (r1 != r2) EXIT(0x211C);
    done += 1; RET;                                                   /* 214C: mov pc, lr */

    /* ---- 1CEC: next word of the ring at 0xB000 (0x12000 = write index, 0x12004 = read index) ---- */
F_1CEC:
    NEED(9, 0x1CEC);
    r0 = 0xB000u; r3 = 0x12000u; r1 = RD32(r3); r3 = 0x12004u; r2 = RD32(r3); SUBF(r1, r2); done += 8;
    if (r1 == r2) { r1 = 0; done += 1; RET; }
    NEED(7, 0x1D0C); r0 += r2; r1 = RD32(r0); r2 += 4; r4 = 0xFFFu; r2 &= r4; WR32(r3, r2); done += 7; RET;

    /* ---- D60: run a command (r1 != 0: not covered here) ---- */
F_D60:
    NEED(2, 0xD60);
    LOGF(r1); done += 2;
    if (!r1) RET;
    EXIT(0xD68);

    /* ---- 93C: one channel's monitor per pass (channel = the pass counter) ---- */
F_93C:
    NEED(9, 0x93C);
    r5 = 0x10000u; r0 = RD8(0xADCu); r1 = RD8(0x12060u); r2 = RD8(0x12061u); r3 = r2 + r1; SUBF(r0, r3); done += 9;
    if (!FN) EXIT(0xA48);                                             /* bpl 0xA48 (rare) */
    NEED(2, 0x960); SUBF(r0, r1); done += 2;
    if (!FN) goto L_9D0;                                              /* bpl 0x9D0 */
    NEED(7, 0x968); r1 = 64; r2 = 0x10000u; r5 = r0 * r1 + r2; r8 = 0x802810u; r0 = RD32(r8); r4 = r0 & 0x8000u; LOGF0(r4); done += 7;
    if (r4) { NEED(3, 0x984); r4 = RD32(r5 + 53u); LOGF(r4 & 0xFFu); done += 3; if (r4 & 0xFFu) { WR8(r5 + 43u, (uint8_t)r4); REGCHK(r5 + 43u, 0x990); } }
    NEED(9, 0x990); r3 = r0 >> 13; LOGF0(r0 & 0x1F00u); if (r0 & 0x1F00u) r0 = 0xFFu; r0 &= 0xFFu; r0 ^= 0xFFu; r3 &= 3; r3 ^= 3; LOGF(r3);
    if (r3) r0 = 0xFFu;
    done += 9; WR8(r5 + 3u, (uint8_t)r0); REGCHK(r5 + 3u, 0x9B4);
    NEED(3, 0x9B4); r0 = RD32(r5); LOGF(r0); done += 3;
    if (r0) RET;                                                      /* movne pc, lr */
    NEED(4, 0x9C0); r1 = RD8(0xADCu); r5 = 0x12020u; done += 3; WR8(r5 + r1, (uint8_t)r0); REGCHK(r5 + r1, 0x9CC);
    done += 1; RET;
L_9D0:
    NEED(8, 0x9D0); r0 = r0 - r1; r2 = 0x12800u; r1 = 64; r5 = r0 * r1 + r2; r8 = 0x802810u; r0 = RD32(r8); r2 = RD32(r5 + 24u);
    r0 &= 0x8000u; LOGF0(r0); done += 8;
    NEED(2, 0x9F0); if (r0) { r2 += 1; done += 2; WR32(r5 + 24u, r2); REGCHK(r5 + 24u, 0x9F8); } else done += 2;
    NEED(5, 0x9F8); r8 = 0x802814u; r0 = RD32(r8); r1 = RD8(r5); LOGF(r1 & 1u); done += 5;
    if (!(r1 & 1u)) RET;
    EXIT(0xA0C);

    /* ---- 6960: the sequencer tick ---- */
F_6960:
    NEED(4, 0x6960);
    r9 = 0x11280u; r0 = RD8(r9 + 1u); SUBF(r0, 1u); done += 4;
    if (r0 == 1u) RET;                                                /* moveq pc, lr */
    NEED(5, 0x6970); sp -= 4; WR32(sp, lr); fp = 0x11000u; r0 = 8; r1 = RD32(0x12418u); done += 5;   /* stmfd sp!, {lr} ... */
L_6984:   /* 8 tracks: tempo step */
    NEED(12, 0x6984);
    r3 = RD32(fp + 64u); r3 += 1; WR32(fp + 64u, r1); r2 = r1 - r3; r3 = RD32(fp + 68u); r2 = r3 * r2; r3 = RD32(fp + 68u); r3 += r2;
    WR32(fp + 60u, r3); fp += 80; SUBF(r0, 1u); r0 -= 1; done += 12;
    if (r0) goto L_6984;
    NEED(8, 0x69B4); r0 = 0x11380u; r1 = 64; r8 = 0x12000u; r4 = 0x12004u; r7 = 0xB000u; r6 = RD32(r8); r4 = RD32(r4); r4 -= 4; done += 8;
L_69D4:   /* 64 note slots of 12 bytes */
    NEED(3, 0x69D4);
    r5 = RD32(r0); SUBF(r5, 0u); done += 3;
    if (!r5) goto L_6A3C;
    NEED(8, 0x69E0); r2 = r5 & 0xF00000u; r2 >>= 20; fp = 0x11000u; r3 = 80; fp = r2 * r3 + fp; r2 = RD8(fp + 1u); LOGF(r2 & 2u); done += 8;
    if (r2 & 2u) goto L_6A3C;
    NEED(4, 0x6A00); r3 = RD32(fp + 60u); r2 = RD32(r0 + 8u); SUBF(r2, r3); r2 -= r3; done += 4;
    if (FLE) EXIT(0x6A4C);                                            /* the slot's time is up (not covered) */
    NEED(2, 0x6A10); LOGF0(r5 & 0x1000000u); done += 2;
    if (r5 & 0x1000000u) EXIT(0x6A18);                                /* never seen */
    NEED(4, 0x6A2C); WR32(r0 + 8u, r2); r2 = RD32(r0 + 4u); r2 += 1; WR32(r0 + 4u, r2); done += 4;
E_6A3C:
L_6A3C:
    NEED(3, 0x6A3C); r0 += 12; SUBF(r1, 1u); r1 -= 1; done += 3;
    if (r1) goto L_69D4;
    NEED(3, 0x6A48); fp = RD32(r9 + 4u); sl = RD8(r9 + 2u); done += 3;                 /* b 0x6AA0; ldr fp; ldrb sl */
L_6AA8:   /* the 8 tracks again: event timers, output state */
    NEED(3, 0x6AA8);
    r0 = RD8(fp + 1u); SUBF(r0, 1u); done += 3;
    if (r0 != 1u) goto L_6B74;
    NEED(5, 0x6AB4); ip = RD32(fp + 16u); r1 = RD32(fp + 60u); r0 = RD32(fp + 76u); SUBF(r0, r1 >> 12); r0 -= r1 >> 12; done += 5;
    if (!FHI) EXIT(0x6AC8);                                           /* (rare) */
    NEED(5, 0x6B0C); WR32(fp + 76u, r0); r0 = RD32(fp + 40u); SUBF(r0, r1); r0 -= r1; WR32(fp + 40u, r0); done += 5;
    if (!FHI) EXIT(0x6B20);                                           /* an event is due: the event code is not covered */
    goto L_6B74;
E_6B74:
L_6B74:
    NEED(3, 0x6B74); r1 = RD32(fp + 72u); r2 = RD32(fp + 16u); done += 3; WR32(r1 + 28u, r2); REGCHK(r1 + 28u, 0x6B80);
    NEED(2, 0x6B80); r2 = RD32(fp + 28u); done += 2; WR32(r1 + 24u, r2); REGCHK(r1 + 24u, 0x6B88);
    NEED(2, 0x6B88); r2 = RD32(fp + 52u); done += 2; WR32(r1 + 32u, r2); REGCHK(r1 + 32u, 0x6B90);
    NEED(2, 0x6B90); SUBF(sl, 7u); done += 2;
    if (sl != 7u) { NEED(3, 0x6B98); sl += 1; fp += 80; done += 3; goto L_6AA8; }
    NEED(6, 0x6BA4); r0 = 0; WR8(r9 + 2u, 0); fp = 0x11000u; WR32(r9 + 4u, fp); lr = RD32(sp); sp += 4; done += 6; RET;   /* ldmfd sp!, {lr}; mov pc, lr */

    /* ---- 5DC0: 64-byte records at 0x12800 ---- */
F_5DC0:
    NEED(5, 0x5DC0);
    r5 = 0x12800u; r4 = RD8(0x12061u); LOGF(r4 & 0xFFu); done += 5;
    if (!(r4 & 0xFFu)) RET;
    NEED(2, 0x5DD4); r8 = RD32(0x12064u); done += 2;
L_5DDC:
    NEED(3, 0x5DDC);
    r0 = RD8(r5 + 15u); LOGF(r0 & 1u); done += 3;
    if (r0 & 1u) EXIT(0x5E00);
    NEED(3, 0x5DE8); r0 = RD32(r5 + 24u); LOGF(r0); done += 3;
    if (r0) EXIT(0x5DF4);
E_5E38:
L_5E38:
    NEED(4, 0x5E38); r5 += 64; r8 += 128; SUBF(r4, 1u); r4 -= 1; done += 4;
    if (r4) goto L_5DDC;
    NEED(1, 0x5E48); done += 1; RET;

    /* ---- B6C: voices (64-byte records at 0x10000, registers at 0x800000) ---- */
F_B6C:
    NEED(5, 0xB6C);
    r5 = 0x10000u; r2 = 0x12060u; sl = RD8(r2); LOGF(sl & 0xFFu); done += 5;
    if (!(sl & 0xFFu)) RET;
    NEED(1, 0xB80); r8 = 0x800000u; done += 1;
L_B84:
    NEED(3, 0xB84);
    r2 = RD8(r5); LOGF(r2 & 0xFFu); done += 3;
    if (!(r2 & 0xFFu)) goto L_BFC;
    NEED(3, 0xB90); r0 = RD8(r5); LOGF(r0 & 0xC0u); done += 3;
    if (r0 & 0xC0u) { NEED(3, 0xB9C); r0 = RD32(r5 + 60u); r0 += 1; WR32(r5 + 60u, r0); done += 3; }
    NEED(3, 0xBA8); r1 = RD32(r5 + 56u); LOGF(r1); done += 3;
    if (r1) EXIT(0xBB4);
    NEED(3, 0xBC8); r1 = RD8(r5); LOGF(r1 & 32u); done += 3;
    if (!(r1 & 32u)) goto L_BFC;
    NEED(3, 0xBD4); r1 = RD8(r5 + 43u); LOGF(r1 & 0xFFu); done += 3;
    if (r1 & 0xFFu) EXIT(0xBE0);                                      /* key-off (register store): not covered */
E_BFC:
L_BFC:
    NEED(4, 0xBFC); r5 += 64; r8 += 128; SUBF(sl, 1u); sl -= 1; done += 4;
    if (sl) goto L_B84;
    NEED(1, 0xC0C); done += 1; RET;

    /* ---- 89E4: tick counter ---- */
F_89E4:
    NEED(5, 0x89E4);
    r0 = 0x12410u; r1 = RD32(r0); r1 += 1; WR32(r0, r1); done += 5; RET;

    /* ---- 850 ---- */
F_850:
    NEED(4, 0x850);
    r1 = 0x13F01u; r2 = RD8(r1); LOGF(r2 & 0xFFu); done += 4;
    if (r2 & 0xFFu) RET;
    NEED(5, 0x860); r1 = 0x14288u; r2 = RD32(r1); r3 = 0x18000u; SUBF(r2, r3); done += 5;
    if (FN) RET;                                                      /* movmi pc, lr */
    NEED(8, 0x874); r2 >>= 11; r3 = 0xFFFu; r2 &= r3; r1 = 0x13F10u; r4 = RD32(r1); r4 &= r3; SUBF(r4, r2); done += 8;
    if (r4 != r2) EXIT(0x894);
    NEED(6, 0x8A8); r3 = 0x1428Cu; r2 = RD32(r3); r2 >>= 14; LOGF(r2 & 0xF8u); done += 4;
    if (r2 & 0xF8u) { r3 = 0x6000u; done += 2; goto L_8D8; }
    done += 2; NEED(3, 0x8C0); LOGF(r2 & 4u); done += 1;
    if (r2 & 4u) { r3 = 0x4000u; done += 2; goto L_8D8; }
    done += 2; NEED(3, 0x8CC); LOGF(r2 & 2u); r3 = (r2 & 2u) ? 0x2000u : 0u; done += 3;
L_8D8:
    NEED(4, 0x8D8); r4 = RD32(r1); r2 = r4 & 0x6000u; SUBF(r2, r3); done += 4;
    if (r2 != r3) EXIT(0x8E8);
    NEED(3, 0x8FC); r1 = RD32(0x938u); LOGF(r1 & 0xFFu); done += 3;
    if (!(r1 & 0xFFu)) RET;
    EXIT(0x908);

    /* ---- 7B8: three request flags ---- */
F_7B8:
    NEED(4, 0x7B8);
    r0 = 0x13F00u; r1 = RD8(r0); LOGF(r1 & 0xFFu); done += 4;
    if (r1 & 0xFFu) EXIT(0x7C8);
    NEED(3, 0x7E8); r0 = 0x13F01u; done += 3; WR8(r0, (uint8_t)r1);  /* movne not taken: r1 is 0 */
    NEED(4, 0x7F4); r0 = 0x13F80u; r1 = RD8(r0); LOGF(r1 & 0xFFu); done += 4;
    if (r1 & 0xFFu) EXIT(0x804);
    NEED(3, 0x814); r0 = 0x13F81u; done += 3; WR8(r0, (uint8_t)r1);
    NEED(4, 0x820); r0 = 0x13F94u; r1 = RD8(r0); LOGF(r1 & 0xFFu); done += 4;
    if (r1 & 0xFFu) EXIT(0x830);
    NEED(3, 0x840); r0 = 0x13F95u; done += 3; WR8(r0, (uint8_t)r1);
    NEED(1, 0x84C); done += 1; RET;

    /* ---- 8714 ---- */
F_8714:
    NEED(4, 0x8714);
    r0 = 0x13F01u; r1 = RD8(r0); LOGF(r1 & 0xFFu); done += 4;
    if (r1 & 0xFFu) RET;
    NEED(4, 0x8724); r0 = 0x12014u; r1 = RD8(r0); LOGF(r1); done += 4;
    if (!r1) RET;
    EXIT(0x8734);

    /* ---- AE0: counts the voices per group (bytes at 0x12020) into 0xB5C-0xB6B, then copies them to 0x12430 ---- */
F_AE0:
    NEED(11, 0xAE0);
    r0 = 0; WR32(0xB5Cu, 0); WR32(0xB60u, 0); WR32(0xB64u, 0); WR32(0xB68u, 0);
    r0 = 0x12020u; r1 = 0xB5Cu; r2 = RD8(0x12060u); LOGF(r2 & 0xFFu); done += 11;
    if (!(r2 & 0xFFu)) RET;
L_B0C:
    NEED(3, 0xB0C);
    r3 = RD8(r0); LOGF(r3 & 0xFFu); done += 3;
    if (r3 & 0xFFu) { NEED(4, 0xB18);
        if ((r3 & ~0x80u) >= 16u) EXIT(0xB18);                       /* would count outside the 16 counters: leave it to the translated code */
        r3 &= ~0x80u; r4 = RD8(r1 + r3); r4 += 1; WR8(r1 + r3, (uint8_t)r4); done += 4; }
E_B28:
L_B28:
    NEED(3, 0xB28); r0 += 1; SUBF(r2, 1u); r2 -= 1; done += 3;
    if (r2) goto L_B0C;
    NEED(10, 0xB34);
    r0 = 0x12430u; r1 = RD32(0xB5Cu); WR32(r0, r1); r0 += 4; r1 = RD32(0xB60u); WR32(r0, r1); r0 += 4;
    r1 = RD32(0xB64u); WR32(r0, r1); r0 += 4; r1 = RD32(0xB68u); WR32(r0, r1); done += 10; RET;
}
