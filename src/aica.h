/* aica.h - the Dreamcast sound chip (AICA) with its ARM7 running the game's sound program (build 164+).
   Owned by one "audio" context: aica_render() advances the ARM and the 64 voices and mixes stereo 44.1 kHz samples.
   The SH-4 side reaches the registers through aica_sh4_read/aica_sh4_write (writes are queued and applied by the renderer)
   and sound RAM directly (g_aram). */
#ifndef AICA_H
#define AICA_H
#include <stdint.h>
extern uint8_t *g_aram;
extern int g_aica_on;                               /* 1: emulate the chip (the old stand-ins are off) */
extern int g_aica_arm_per_sample;                   /* ARM instructions run per output sample */
void aica_init(void);
uint32_t aica_sh4_read(uint32_t off, int size);     /* off: 0..0x10FFF (0x00700000 + off) */
void aica_sh4_write(uint32_t off, uint32_t v, int size);
void aica_render(int16_t *out, int frames);         /* interleaved stereo */
extern unsigned long g_aica_arm_us;
extern unsigned long g_aica_keyons, g_aica_arm_instr, g_aica_active_max;
void aica_debug(char *b, int n);
#endif
