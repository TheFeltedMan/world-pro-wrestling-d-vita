/* arm7.h - ARM7 (ARMv4, ARM state only) interpreter for the Dreamcast sound chip's processor (build 164+).
   The sound program (Sega's manatee driver) runs from sound RAM; memory and the chip's registers are reached through the
   four callbacks. Modes and banked registers, CPSR/SPSR, FIQ/IRQ entry; no Thumb (the ARM7DI in the AICA has none). */
#ifndef ARM7_H
#define ARM7_H
#include <stdint.h>
typedef struct {
    uint32_t r[16];
    uint32_t cpsr, spsr;              /* spsr of the current mode */
    uint32_t bank_r13[6], bank_r14[6], bank_spsr[6];   /* user/sys, fiq, irq, svc, abt, und */
    uint32_t fiq_r8_12[5], usr_r8_12[5];
    int fiq_line, irq_line;           /* level-sensitive inputs */
    uint64_t cycles;                  /* executed (approximate: 1 per instruction + extras) */
    uint32_t stop_pc;                 /* build 164: arm7_run returns when about to execute this address (0 = never) */
} ARM7;
/* memory: the platform supplies these (aica.c) */
uint32_t arm7_rd32(uint32_t a); uint8_t arm7_rd8(uint32_t a); uint16_t arm7_rd16(uint32_t a);
void arm7_wr32(uint32_t a, uint32_t v); void arm7_wr8(uint32_t a, uint8_t v); void arm7_wr16(uint32_t a, uint16_t v);
extern uint8_t *arm7_ram;            /* sound RAM (2 MB) for direct access below 0x800000 */
void arm7_reset(ARM7 *s);
int arm7_run(ARM7 *s, int n);         /* runs about n instructions; returns how many ran */
#endif
