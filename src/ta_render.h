/* ta_render.h - polygon-port (TA) decoder and software renderer used by the PC test harness. */
#ifndef TA_RENDER_H
#define TA_RENDER_H
#include <stdint.h>
void ta_init(uint8_t *vram, const uint8_t *sysreg);   /* texture memory (64-bit-area view) and the Holly register block base (0x005F6000) */
void ta_reset(void);                                   /* TA_LIST_INIT */
void ta_feed(const uint32_t *words, unsigned n);       /* command words in the order the game sends them */
void ta_render_frame(void);                            /* STARTRENDER: draw what was collected, write a PNG for selected frames */
extern unsigned long ta_stat_params, ta_stat_polys, ta_stat_verts, ta_stat_sprites, ta_stat_eol;
extern void (*ta_eol_cb)(int list);                    /* called for each end-of-list marker with the list type (0 opaque, 1 opaque mod, 2 translucent, 3 translucent mod, 4 punch-through) */
void ta_submit(const uint32_t *words, unsigned n);     /* hardware-model entry points: like ta_feed / ta_reset / ta_render_frame, but with */
void ta_submit8(const uint32_t *words);              /* the same for one 32-byte block (the store-queue case) */
void ta_list_init(void);                               /* TA_THREAD=1 (default on the Vita) the stream is decoded on a second core */
void ta_frame_end(void);
void ta_thread_stats(unsigned *queued, unsigned *done);   /* decoder ring: blocks queued / decoded so far */
unsigned ta_frame_count(void);                         /* number of renders (STARTRENDER) so far */
void ta_dump_pending(void);                            /* at a vblank: write the PNG of the display framebuffer for a selected frame */
#endif
