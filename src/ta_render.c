/* ta_render.c - decode the Dreamcast graphics chip's command stream (the "TA" polygon port) and draw it
   with a simple software rasterizer, for checking what the recompiled game draws. PC test tool only. */
#include "ta_render.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>
#include <malloc.h>

#define W 640
#define H 480
#ifdef __vita__
#define MAXTRI 60000
#else
#define MAXTRI 400000
#endif

typedef struct { float x, y, z, u, v; uint32_t col, off; } Vtx;
typedef struct { Vtx v[3]; uint32_t isp, tsp, tcw; uint8_t list, flags; } Tri;   /* flags: 1 textured, 2 gouraud, 4 offset, 8 uv16 */

static uint8_t *vram; static const uint8_t *sys;
static const uint8_t *tvram, *tsys;   /* what texture reads use: the live memory, or (GPU build, drawing thread) the snapshot taken when that frame was started */
static Tri *tris; static unsigned ntri;
static uint32_t pk[16]; static unsigned pkn, pkneed;           /* parameter being assembled (words) */
static uint32_t cur_isp, cur_tsp, cur_tcw, cur_pcw; static int cur_list, cur_vsize = 8, in_strip;
static Vtx strip[3]; static int sn;
static unsigned frames_dumped, render_count;
unsigned long ta_stat_params, ta_stat_polys, ta_stat_verts, ta_stat_sprites, ta_stat_eol;
void (*ta_eol_cb)(int list);
void ta_print_recent(void);
unsigned ta_frame_count(void) { return render_count; }

void ta_init(uint8_t *vram_, const uint8_t *sysreg_) {
    vram = vram_; sys = sysreg_; tvram = vram_; tsys = sysreg_;
    if (!tris) tris = (Tri *)malloc(sizeof(Tri) * MAXTRI);
}
#ifdef WPD_GPU
static void gpu_frame(const uint32_t *snap);   /* gpu_vita.inc: draw the collected triangles with the Vita GPU (decoder thread) */
#endif
#include <time.h>
static uint64_t ta_now_us(void) { struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts); return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u; }
uint64_t ta_w_cap, ta_w_ring, ta_w_draw;   /* time spent waiting (us): game at the 2-frame limit, game on a full ring, decoder for the drawing thread */
static unsigned ta_frames_queued, ta_frames_done;   /* end-of-frame markers sent / handed to the drawing thread (latency limit) */
static int ta_threaded;    /* 1: a worker thread decodes the stream (ta_submit queues it); end-of-list callbacks then come from the scanner */
static int list_open;      /* the list type is taken from the first header after an end-of-list; later headers cannot change it */
static void clip_reset(void);
void ta_reset(void) { pkn = 0; pkneed = 0; in_strip = 0; sn = 0; list_open = 0; clip_reset(); }

static float f32(uint32_t w) { float f; memcpy(&f, &w, 4); return f; }

/* build 228: PVR user tile clip. A type-1 parameter sets a rectangle in 32-pixel tiles; a polygon header's PCW bits 17-16 choose
   2 = draw only inside it, 3 = draw only outside it (0/1 = off). Was ignored: the match settings screen draws the referee below its
   clip window (y 433+ against a window ending at y 416) and the hardware hides him. Inside mode clips each triangle to the window;
   outside mode drops triangles that lie entirely inside it (partial overlaps are kept whole). */
static float clip_x0 = 0.f, clip_y0 = 0.f, clip_x1 = 1e9f, clip_y1 = 1e9f;
static void clip_reset(void) { clip_x0 = 0.f; clip_y0 = 0.f; clip_x1 = 1e9f; clip_y1 = 1e9f; }
static void add_tri_raw(const Vtx *a, const Vtx *b, const Vtx *c);
static Vtx vlerp(const Vtx *a, const Vtx *b, float t) {         /* perspective-correct (z holds 1/w), as the hardware interpolates */
    Vtx r; r.x = a->x + (b->x - a->x) * t; r.y = a->y + (b->y - a->y) * t; r.z = a->z + (b->z - a->z) * t;
    float wa = a->z * (1.f - t), wb = b->z * t, iz = r.z != 0.f ? 1.f / r.z : 0.f;
    if (r.z == 0.f) { wa = 1.f - t; wb = t; iz = 1.f; }
    r.u = (a->u * wa + b->u * wb) * iz; r.v = (a->v * wa + b->v * wb) * iz;
    r.col = 0; r.off = 0;
    for (int s = 0; s < 32; s += 8) {
        float ca = (float)((a->col >> s) & 255), cb = (float)((b->col >> s) & 255), oa = (float)((a->off >> s) & 255), ob = (float)((b->off >> s) & 255);
        unsigned c = (unsigned)((ca * wa + cb * wb) * iz + 0.5f), o = (unsigned)((oa * wa + ob * wb) * iz + 0.5f);
        r.col |= (c > 255 ? 255u : c) << s; r.off |= (o > 255 ? 255u : o) << s;
    }
    return r;
}
static int clip_edge(const Vtx *in, int n, Vtx *out, int axis, float lim, int keep_ge) {   /* one Sutherland-Hodgman pass */
    int m = 0;
    for (int i = 0; i < n; i++) {
        const Vtx *p = &in[i], *q = &in[(i + 1) % n];
        float pv = axis ? p->y : p->x, qv = axis ? q->y : q->x;
        int pin = keep_ge ? pv >= lim : pv <= lim, qin = keep_ge ? qv >= lim : qv <= lim;
        if (pin) out[m++] = *p;
        if (pin != qin) out[m++] = vlerp(p, q, (lim - pv) / (qv - pv));
    }
    return m;
}
static void add_tri(const Vtx *a, const Vtx *b, const Vtx *c) {
    int mode = (int)((cur_pcw >> 16) & 3);
    if (mode < 2) { add_tri_raw(a, b, c); return; }
    float xmn = fminf(a->x, fminf(b->x, c->x)), xmx = fmaxf(a->x, fmaxf(b->x, c->x));
    float ymn = fminf(a->y, fminf(b->y, c->y)), ymx = fmaxf(a->y, fmaxf(b->y, c->y));
    int inside = xmn >= clip_x0 && xmx <= clip_x1 && ymn >= clip_y0 && ymx <= clip_y1;
    int outside = xmx <= clip_x0 || xmn >= clip_x1 || ymx <= clip_y0 || ymn >= clip_y1;
    if (mode == 3) { if (!inside) add_tri_raw(a, b, c); return; }
    if (inside) { add_tri_raw(a, b, c); return; }
    if (outside) return;
    Vtx p0[9], p1[9]; int n = 3; p0[0] = *a; p0[1] = *b; p0[2] = *c;
    n = clip_edge(p0, n, p1, 0, clip_x0, 1); n = clip_edge(p1, n, p0, 0, clip_x1, 0);
    n = clip_edge(p0, n, p1, 1, clip_y0, 1); n = clip_edge(p1, n, p0, 1, clip_y1, 0);
    for (int i = 1; i + 1 < n; i++) add_tri_raw(&p0[0], &p0[i], &p0[i + 1]);
}
static void add_tri_raw(const Vtx *a, const Vtx *b, const Vtx *c) {
    if (ntri >= MAXTRI) return;
    Tri *t = &tris[ntri++];
    t->v[0] = *a; t->v[1] = *b; t->v[2] = *c;
    t->isp = cur_isp; t->tsp = cur_tsp; t->tcw = cur_tcw; t->list = (uint8_t)cur_list;
    t->flags = (uint8_t)(((cur_pcw >> 3) & 1) | (((cur_pcw >> 1) & 1) << 1) | (((cur_pcw >> 2) & 1) << 2) | ((cur_pcw & 1) << 3));
}

static uint32_t unpack_uv16(uint32_t w, float *u, float *v) {
    uint32_t hu = w & 0xFFFF0000u, hv = w << 16;
    *u = f32(hu); *v = f32(hv); return 0;
}

static float face_col[4] = { 1, 1, 1, 1 }, face_off[4];      /* intensity modes: face colors from the last polygon header that carried them (a,r,g,b) */
static uint32_t pack_argb(float a, float r, float g, float b) {
    return ((uint32_t)(fminf(fmaxf(a, 0), 1) * 255) << 24) | ((uint32_t)(fminf(fmaxf(r, 0), 1) * 255) << 16) | ((uint32_t)(fminf(fmaxf(g, 0), 1) * 255) << 8) | (uint32_t)(fminf(fmaxf(b, 0), 1) * 255);
}
static inline uint32_t sat8(float x) { return x <= 0.f ? 0u : x >= 1.f ? 255u : (uint32_t)(x * 255.f); }
static uint32_t intensity_col(const float *fc, float i) {   /* build 220: as on the chip, the face colour and the vertex intensity are
       saturated to 8 bits first and then multiplied (was face x intensity, then clamped: with intensities of 5-13 a dim face colour
       turned white - the wrestler select background's white wedges instead of dim green/red/yellow ones) */
    uint32_t s = sat8(i);
    return (sat8(fc[0]) << 24) | ((sat8(fc[1]) * s / 255u) << 16) | ((sat8(fc[2]) * s / 255u) << 8) | (sat8(fc[3]) * s / 255u);
}
static void on_vertex(void) {
    Vtx v; memset(&v, 0, sizeof v);
    v.x = f32(pk[1]); v.y = f32(pk[2]); v.z = f32(pk[3]);
    int tex = (cur_pcw >> 3) & 1, uv16 = cur_pcw & 1, coltype = (cur_pcw >> 4) & 3;
    if (tex) {
        if (uv16) unpack_uv16(pk[4], &v.u, &v.v); else { v.u = f32(pk[4]); v.v = f32(pk[5]); }
        if (coltype == 1) {   /* floating color (64-byte vertex): base color in words 8..11 as a,r,g,b */
            float a = f32(pk[8]), r = f32(pk[9]), g = f32(pk[10]), b = f32(pk[11]);
            v.col = ((uint32_t)(fminf(fmaxf(a, 0), 1) * 255) << 24) | ((uint32_t)(fminf(fmaxf(r, 0), 1) * 255) << 16) |
                    ((uint32_t)(fminf(fmaxf(g, 0), 1) * 255) << 8) | (uint32_t)(fminf(fmaxf(b, 0), 1) * 255);
        } else if (coltype >= 2) { v.col = intensity_col(face_col, f32(pk[6])); v.off = intensity_col(face_off, f32(pk[7])); }   /* intensity: face color x vertex intensity */
        else { v.col = pk[6]; v.off = pk[7]; }
    } else {
        if (coltype == 1) {   /* untextured floating color: a,r,g,b in words 4..7 */
            float a = f32(pk[4]), r = f32(pk[5]), g = f32(pk[6]), b = f32(pk[7]);
            v.col = ((uint32_t)(fminf(fmaxf(a, 0), 1) * 255) << 24) | ((uint32_t)(fminf(fmaxf(r, 0), 1) * 255) << 16) |
                    ((uint32_t)(fminf(fmaxf(g, 0), 1) * 255) << 8) | (uint32_t)(fminf(fmaxf(b, 0), 1) * 255);
        } else if (coltype >= 2) v.col = intensity_col(face_col, f32(pk[6]));
        else v.col = pk[6];
    }
    ta_stat_verts++;
    if (!in_strip) { sn = 0; in_strip = 1; }
    strip[sn % 3] = v; sn++;
    if (sn >= 3) {
        const Vtx *a = &strip[(sn - 3) % 3], *b = &strip[(sn - 2) % 3], *c = &strip[(sn - 1) % 3];
        if (sn & 1) add_tri(a, b, c); else add_tri(b, a, c);
    }
    if (pk[0] & (1u << 28)) { in_strip = 0; sn = 0; }                          /* end of strip */
}

static void on_sprite_vertex(void) {
    /* sprite: corners A, B, C and D (x,y only) of a quad; z shared from C */
    Vtx a, b, c, d; memset(&a, 0, sizeof a); b = c = d = a;
    a.x = f32(pk[1]); a.y = f32(pk[2]); a.z = f32(pk[3]);
    b.x = f32(pk[4]); b.y = f32(pk[5]); b.z = f32(pk[6]);
    c.x = f32(pk[7]); c.y = f32(pk[8]); c.z = f32(pk[9]);
    d.x = f32(pk[10]); d.y = f32(pk[11]); d.z = c.z;
    a.col = b.col = c.col = d.col = cur_pcw;      /* base color for sprites is carried in the header; filled by on_header */
    if (cur_pcw & 8u) {
        float u, v;
        unpack_uv16(pk[13], &u, &v); a.u = u; a.v = v;  unpack_uv16(pk[14], &u, &v); b.u = u; b.v = v;  unpack_uv16(pk[15], &u, &v); c.u = u; c.v = v;
        d.u = a.u + (c.u - b.u); d.v = a.v + (c.v - b.v);
        /* the hardware derives D's uv from A, B, C (parallelogram) */
        d.u = a.u + c.u - b.u; d.v = a.v + c.v - b.v;
    }
    uint32_t base = cur_tsp;                        /* (unused) */ (void)base;
    ta_stat_sprites++;
    add_tri(&a, &b, &c); add_tri(&a, &c, &d);
}

static uint32_t sprite_base_color, sprite_off_color;
static int is_modvol(int l) { return l == 1 || l == 3; }
static void on_header(void) {
    cur_pcw = pk[0]; cur_isp = pk[1]; cur_tsp = pk[2]; cur_tcw = pk[3];
    { static int done, init; static const char *w, *wf; if (!init) { init = 1; w = getenv("TA_WATCH_TCW"); wf = getenv("TA_WATCH_FROM"); }   /* looked up once: getenv is a linear search */
      if (w && !done && (!wf || render_count + 1 >= (unsigned)atoi(wf)) && (!strcmp(w, "any") || pk[3] == (uint32_t)strtoul(w, NULL, 16))) { done = 1; printf("  TA header with texture %08X arrived at render %u; recent game functions follow\n", pk[3], render_count + 1); ta_print_recent(); } }
    if (!list_open) { cur_list = (pk[0] >> 24) & 7; list_open = 1; }
    int para = (pk[0] >> 29) & 7, coltype = (pk[0] >> 4) & 3, tex = (pk[0] >> 3) & 1, vol = (pk[0] >> 6) & 1;
    if (para == 5) {                                 /* sprite header: base color in word 4, offset color in word 5 */
        sprite_base_color = pk[4]; sprite_off_color = pk[5]; cur_vsize = 16;
    } else {
        cur_vsize = ((tex && coltype == 1) || vol) ? 16 : 8;
    }
    if (is_modvol(cur_list)) cur_vsize = 16;
    else if (para == 4 && coltype == 2) {           /* intensity mode 1: the header carries the face color (and face offset color in a 64-byte header) */
        /* build 222: with an offset colour the header is 64 bytes and the face colour is in words 8-11, the face offset colour in
           12-15 (words 4-7 unused); without, the face colour is in words 4-7. Was: always 4-7 and 8-11 - the wrestler select
           background's red/green text tunnel got the unused words (black, alpha 0) and blacked out the screen behind it. */
        if ((pk[0] >> 2) & 1) { for (int k = 0; k < 4; k++) { face_col[k] = f32(pk[8 + k]); face_off[k] = f32(pk[12 + k]); } }
        else { for (int k = 0; k < 4; k++) face_col[k] = f32(pk[4 + k]); memset(face_off, 0, sizeof face_off); }
    }      /* modifier-volume lists: 32-byte headers, 64-byte triangle parameters */
    ta_stat_polys++; in_strip = 0; sn = 0;
}

static unsigned param_words(uint32_t pcw) {
    int para = (pcw >> 29) & 7;
    switch (para) {
    case 0: case 1: case 2: return 8;
    case 4: { if (is_modvol(list_open ? cur_list : (int)((pcw >> 24) & 7))) return 8;
              int coltype = (pcw >> 4) & 3, off = (pcw >> 2) & 1, vol = (pcw >> 6) & 1;
              return (vol || (coltype == 2 && off)) ? 16 : 8; }
    case 5: return 8;
    case 7: return (unsigned)cur_vsize;
    default: return 8;
    }
}

static int hist_on(unsigned r) {                      /* TA_HIST_FRAME=N, TA_HIST_COUNT=K: histogram of the commands sent for renders N .. N+K-1 */
    static int init; static unsigned lo, n;
    if (!init) { init = 1; lo = getenv("TA_HIST_FRAME") ? (unsigned)atoi(getenv("TA_HIST_FRAME")) : 0; n = getenv("TA_HIST_COUNT") ? (unsigned)atoi(getenv("TA_HIST_COUNT")) : 1; }
    return lo && r >= lo && r < lo + n;
}
static void process_param(void) {
    ta_stat_params++;
    { static unsigned hist_frame = 0xFFFFFFFFu; (void)hist_frame; }
    if (hist_on(render_count + 1)) {
        extern unsigned ta_hist[8][8]; int pr = (pk[0] >> 29) & 7; int ls = (pr == 4 || pr == 5) ? (int)((pk[0] >> 24) & 7) : (pr == 7 ? (cur_list & 7) : 0);
        ta_hist[pr][ls]++;
        if ((pr == 4 || pr == 5) && ta_hist[pr][ls] <= 3) printf("  TA header (para %d, list %d): pcw=%08X isp=%08X tsp=%08X tcw=%08X\n", pr, ls, pk[0], pk[1], pk[2], pk[3]);
    }
    { static int dump_frame = -1, shown; if (dump_frame < 0) dump_frame = getenv("TA_DUMP_FRAME") ? atoi(getenv("TA_DUMP_FRAME")) : 0;
      static int maxn = -1; if (maxn < 0) maxn = getenv("TA_DUMP_MAX") ? atoi(getenv("TA_DUMP_MAX")) : 120;
      if (dump_frame && render_count + 1 == (unsigned)dump_frame && shown < maxn && !(getenv("TA_DUMP_HDR") && ((pk[0] >> 29) & 7) == 7)) { shown++; printf("  TA param:"); for (unsigned i = 0; i < (pkn < 16 ? pkn : 16); i++) printf(" %08X", pk[i]); printf("\n"); } }
    int para = (pk[0] >> 29) & 7;
    switch (para) {
    case 0: ta_stat_eol++; in_strip = 0; sn = 0; list_open = 0; if (ta_eol_cb && !ta_threaded) ta_eol_cb(cur_list); break;           /* end of list: it closes whichever list the last header opened */
    case 1: clip_x0 = (float)((pk[4] & 63) * 32u); clip_y0 = (float)((pk[5] & 15) * 32u);                    /* user tile clip (build 228) */
            clip_x1 = (float)(((pk[6] & 63) + 1u) * 32u); clip_y1 = (float)(((pk[7] & 15) + 1u) * 32u); break;
    case 2: break;                                                  /* object list set */
    case 4: on_header(); break;                                     /* polygon / modifier-volume header */
    case 5: on_header(); break;                                     /* sprite header */
    case 7:
        if (is_modvol(cur_list)) break;          /* shadow / modifier volumes are not drawn by this test renderer */
        if (cur_vsize == 16 && ((cur_pcw >> 29) & 7) == 5) {
            unsigned n0 = ntri;
            on_sprite_vertex();
            /* sprite colors come from the header (build 228: every triangle the sprite produced - clipping can make more than 2) */
            for (unsigned k = n0; k < ntri; k++) for (int j = 0; j < 3; j++) { tris[k].v[j].col = sprite_base_color; tris[k].v[j].off = sprite_off_color; }
        } else on_vertex();
        break;
    default: break;
    }
}

void ta_feed(const uint32_t *w, unsigned n) {
    for (unsigned i = 0; i < n; i++) {
        if (pkn == 0) pkneed = 0;
        pk[pkn++] = w[i];
        if (pkn == 1) pkneed = 0;
        if (pkn == 8 && pkneed == 0) pkneed = param_words(pk[0]);
        if (pkn >= 8 && pkn >= pkneed) { process_param(); pkn = 0; pkneed = 0; }
    }
}

/* ---------------------------------------------------- decoding on a second core
   ta_submit/ta_list_init/ta_frame_end are what the hardware model calls. With TA_THREAD=1 (default on the Vita) the words go into a
   ring buffer and a worker thread on another core decodes them; the caller only runs a light scanner that finds parameter boundaries
   and end-of-list markers, so the end-of-list interrupts still happen at exactly the same point of the game's execution.
   At STARTRENDER the caller waits until the worker has decoded everything, then draws (or skips drawing) as before. */
#include <pthread.h>          /* pthread on the Vita too: it sets up the C library's per-thread state, which raw kernel threads lack */
#ifdef __vita__
#include <psp2/kernel/threadmgr.h>
#else
#include <sched.h>
#endif
#ifdef WPD_GPU
#define RB_SLOTS 32768u                /* 1 MB: room for the game to run ahead while the GPU thread waits for the display */
#else
#define RB_SLOTS 8192u                 /* 8192 x 32 bytes = 256 KB: stays in the L2 cache */
#endif
typedef struct { uint32_t w[8]; } __attribute__((aligned(32))) RbSlot;   /* one 32-byte cache line per block */
static uint8_t rb_k[RB_SLOTS];        /* per slot: word count (1..8), 0 = TA_LIST_INIT, 9 = end of frame (STARTRENDER, with a register snapshot) */
static RbSlot *rb;
/* the two positions live on separate cache lines and each side keeps a private copy of the other's, published every 32 blocks:
   touching a shared line for every 32-byte block made it bounce between the cores [bandwidth-bound] */
static struct { unsigned v; char pad[60]; } rb_headp __attribute__((aligned(64))), rb_tailp __attribute__((aligned(64)));
#define RB_BATCH 32u
static unsigned rb_head, rb_tail_seen;                  /* game thread: next slot to fill / last tail it read */
static int rb_pf = 1;                                   /* build 120: write prefetch on the ring (ux0:data/wpd/ringpf_off.txt turns it off) */
static void rb_pause(void) {
#ifdef __vita__
    sceKernelDelayThread(20);
#else
    sched_yield();
#endif
}
static void rb_publish(void) { __atomic_store_n(&rb_headp.v, rb_head, __ATOMIC_RELEASE); }
static inline void rb_put(unsigned kind, const uint32_t *w, unsigned n) {
    unsigned h = rb_head;
    if (h - rb_tail_seen >= RB_SLOTS) {                  /* looks full: read the real tail, wait if it really is */
        rb_publish();
        { uint64_t w0 = ta_now_us(); while (h - (rb_tail_seen = __atomic_load_n(&rb_tailp.v, __ATOMIC_ACQUIRE)) >= RB_SLOTS) rb_pause(); ta_w_ring += ta_now_us() - w0; }
    }
    RbSlot *sl = &rb[h & (RB_SLOTS - 1)]; rb_k[h & (RB_SLOTS - 1)] = kind == 0 ? (uint8_t)n : kind == 2 ? 9 : 0;
    if (n == 8) memcpy(sl->w, w, 32); else if (n) memcpy(sl->w, w, n * 4);      /* fixed size: an inline copy */
    rb_head = h + 1;
    if (!(rb_head & (RB_BATCH - 1))) rb_publish();
}
static void ta_worker_loop(void) {
    unsigned t = 0, head = 0;
    for (;;) {
        if (t == head) {
            head = __atomic_load_n(&rb_headp.v, __ATOMIC_ACQUIRE);
            if (t == head) { __atomic_store_n(&rb_tailp.v, t, __ATOMIC_RELEASE); rb_pause(); continue; }   /* caught up: say so, then wait */
        }
        RbSlot *sl = &rb[t & (RB_SLOTS - 1)];
        unsigned k = rb_k[t & (RB_SLOTS - 1)];
        if (k == 0) ta_reset();
#ifdef WPD_GPU
        else if (k == 9) { gpu_frame(sl->w); ntri = 0; in_strip = 0; sn = 0; clip_reset(); __atomic_add_fetch(&ta_frames_done, 1, __ATOMIC_RELEASE); }
#endif
        else ta_feed(sl->w, k);
        t++;
        if (!(t & (RB_BATCH - 1))) __atomic_store_n(&rb_tailp.v, t, __ATOMIC_RELEASE);
    }
}
static void *ta_worker(void *p) {
    (void)p;
#ifdef __vita__
    sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_2);   /* core 2 (the game runs on core 0) */
#endif
    ta_worker_loop(); return NULL;
}
static void ta_drain(void) { rb_publish(); while ((rb_tail_seen = __atomic_load_n(&rb_tailp.v, __ATOMIC_ACQUIRE)) != rb_head) rb_pause(); }
void ta_thread_stats(unsigned *queued, unsigned *done) { *queued = rb_head; *done = __atomic_load_n(&rb_tailp.v, __ATOMIC_ACQUIRE); }

/* scanner: parameter sizes and end-of-list markers only (mirrors param_words / on_header / process_param case 0) */
static int sc_list, sc_open, sc_vsize = 8; static unsigned sc_pkn, sc_need; static uint32_t sc_pcw;
static inline unsigned sc_param_words(uint32_t pcw) {
    switch ((pcw >> 29) & 7) {
    case 4: { if (is_modvol(sc_open ? sc_list : (int)((pcw >> 24) & 7))) return 8;
              int coltype = (pcw >> 4) & 3, off = (pcw >> 2) & 1, vol = (pcw >> 6) & 1;
              return (vol || (coltype == 2 && off)) ? 16 : 8; }
    case 7: return (unsigned)sc_vsize;
    default: return 8;
    }
}
static inline void sc_done(uint32_t pcw) {
    int para = (pcw >> 29) & 7;
    if (para == 0) { sc_open = 0; if (ta_eol_cb) ta_eol_cb(sc_list); return; }
    if (para == 4 || para == 5) {
        if (!sc_open) { sc_list = (pcw >> 24) & 7; sc_open = 1; }
        int coltype = (pcw >> 4) & 3, tex = (pcw >> 3) & 1, vol = (pcw >> 6) & 1;
        sc_vsize = (para == 5) ? 16 : (((tex && coltype == 1) || vol) ? 16 : 8);
        if (is_modvol(sc_list)) sc_vsize = 16;
    }
}
static void sc_scan(const uint32_t *w, unsigned n) {
    unsigned i = 0;
    if (n == 8 && sc_pkn == 0) {                       /* the usual case: one 32-byte store-queue block starting a parameter */
        unsigned need = sc_param_words(w[0]);
        if (need == 8) { if (((w[0] >> 29) & 7) != 7) sc_done(w[0]); return; }
        sc_pcw = w[0]; sc_pkn = 8; sc_need = need; return;
    }
    for (; i < n; i++) {
        if (sc_pkn == 0) { sc_pcw = w[i]; sc_need = 0; }
        sc_pkn++;
        if (sc_pkn == 8 && sc_need == 0) sc_need = sc_param_words(sc_pcw);
        if (sc_pkn >= 8 && sc_pkn >= sc_need) { sc_done(sc_pcw); sc_pkn = 0; sc_need = 0; }
    }
}
static void ta_thread_start(void) {
    static int tried; if (tried) return; tried = 1;
#ifdef __vita__
    const char *e = getenv("TA_THREAD"); int want = !e || atoi(e) != 0;
#else
    const char *e = getenv("TA_THREAD"); int want = e && atoi(e) != 0;
#endif
    if (!want) return;
    rb = (RbSlot *)memalign(32, sizeof(RbSlot) * RB_SLOTS); if (!rb) return;
#ifdef __vita__
    { FILE *f = fopen("ux0:data/wpd/ringpf_off.txt", "r"); if (f) { rb_pf = 0; fclose(f); } }
#endif
    printf("  ring write prefetch %s\n", rb_pf ? "on" : "off");
    pthread_t th; pthread_attr_t at; pthread_attr_init(&at); pthread_attr_setstacksize(&at, 256 * 1024);
    if (pthread_create(&th, &at, ta_worker, NULL)) { printf("  polygon decoder thread not started\n"); return; }
    ta_threaded = 1; printf("  polygon stream decoded on a second core (TA_THREAD)\n");
}
uint32_t ta_hash = 2166136261u;     /* FNV-1a over every polygon-stream word: printed in the render log, to check that native code changes nothing */
static inline void ta_put8_(const uint32_t *w);
void ta_submit(const uint32_t *w, unsigned n) {
#ifndef __vita__
    for (unsigned i = 0; i < n; i++) ta_hash = (ta_hash ^ w[i]) * 16777619u;
#endif
    ta_thread_start();
    if (!ta_threaded) { ta_feed(w, n); return; }
    /* whole 32-byte blocks (a list DMA: tens of KB) take the store-queue fast path (scanner shortcut, fixed-size copy) as long as no
       parameter is split across blocks; the rest goes the general way */
    /* build 144: a list DMA (the translucent list: ~140 KB in an eight-man match, ~1.4 ms block by block) in chunks: the scanner
       runs over the chunk's blocks exactly as ta_put8_ would, then the blocks go into the ring with one copy. Same ring contents,
       same order, same scanner callbacks (they only set interrupt status bits). ux0:data/wpd/tabulk_off.txt turns it off. */
    { static int bulk = -1; if (bulk < 0) { bulk = 1;
#ifdef __vita__
        { FILE *f = fopen("ux0:data/wpd/tabulk_off.txt", "r"); if (f) { bulk = 0; fclose(f); } }
#endif
        if (getenv("TA_BULK_OFF")) bulk = 0; }
      while (bulk && n >= 64u) {
          unsigned h = rb_head, nb = n / 8u, room = RB_SLOTS - (h & (RB_SLOTS - 1u)), k = nb < room ? nb : room;
          if (k > 256u) k = 256u;
          for (unsigned j = 0; j < k; j++) { const uint32_t *b = w + 8u * j; __builtin_prefetch(b + 128);   /* build 214: the list is read twice (scan, copy): fetch ahead */
              if (sc_pkn == 0) { unsigned need = sc_param_words(b[0]);
                  if (need == 8) { if (((b[0] >> 29) & 7) != 7) sc_done(b[0]); }
                  else { sc_pcw = b[0]; sc_pkn = 8; sc_need = need; } }
              else sc_scan(b, 8); }
          if (h + k - rb_tail_seen > RB_SLOTS) {
              rb_publish();
              { uint64_t w0 = ta_now_us(); while (h + k - (rb_tail_seen = __atomic_load_n(&rb_tailp.v, __ATOMIC_ACQUIRE)) > RB_SLOTS) rb_pause(); ta_w_ring += ta_now_us() - w0; }
          }
          memcpy(rb[h & (RB_SLOTS - 1u)].w, w, 32u * k); memset(&rb_k[h & (RB_SLOTS - 1u)], 8, k);
          rb_head = h + k;
          if ((h & ~(RB_BATCH - 1u)) != (rb_head & ~(RB_BATCH - 1u))) rb_publish();
          w += 8u * k; n -= 8u * k;
      } }
    while (n >= 8) { ta_put8_(w); w += 8; n -= 8; }
    while (n) { unsigned k = n < 8 ? n : 8; sc_scan(w, k); rb_put(0, w, k); w += k; n -= k; }
}
/* the common case, one 32-byte store-queue block for the polygon port: everything inlined, fixed-size copy */
void ta_submit8(const uint32_t *w) {
#ifndef __vita__
    for (unsigned i = 0; i < 8; i++) ta_hash = (ta_hash ^ w[i]) * 16777619u;
#endif
    if (__builtin_expect(!ta_threaded, 0)) { ta_thread_start(); if (!ta_threaded) { ta_feed(w, 8); return; } }
    ta_put8_(w);
}
static inline void ta_put8_(const uint32_t *w) {
    if (sc_pkn == 0) {                                   /* scanner fast path (see sc_scan) */
        unsigned need = sc_param_words(w[0]);
        if (need == 8) { if (((w[0] >> 29) & 7) != 7) sc_done(w[0]); }
        else { sc_pcw = w[0]; sc_pkn = 8; sc_need = need; }
    } else sc_scan(w, 8);
    unsigned h = rb_head;
    if (__builtin_expect(h - rb_tail_seen >= RB_SLOTS, 0)) {
        rb_publish();
        { uint64_t w0 = ta_now_us(); while (h - (rb_tail_seen = __atomic_load_n(&rb_tailp.v, __ATOMIC_ACQUIRE)) >= RB_SLOTS) rb_pause(); ta_w_ring += ta_now_us() - w0; }
    }
    if (rb_pf) {   /* build 120: fetch the ring line 6 blocks ahead for writing (pldw: the line comes in exclusive, no read-for-ownership later) */
#ifdef __vita__
        __asm__ volatile(".arch_extension mp\n\tpldw [%0]" :: "r"(&rb[(h + 6) & (RB_SLOTS - 1)]));
#else
        __builtin_prefetch(&rb[(h + 6) & (RB_SLOTS - 1)], 1, 3);
#endif
    }
    uint64_t *d = (uint64_t *)rb[h & (RB_SLOTS - 1)].w; const uint64_t *src = (const uint64_t *)w;
    d[0] = src[0]; d[1] = src[1]; d[2] = src[2]; d[3] = src[3];
    rb_k[h & (RB_SLOTS - 1)] = 8;
    rb_head = h + 1;
    if (!(rb_head & (RB_BATCH - 1))) rb_publish();
}
void ta_list_init(void) {
    ta_thread_start();
    if (!ta_threaded) { ta_reset(); return; }
    sc_pkn = 0; sc_need = 0; sc_open = 0; rb_put(1, NULL, 0);
}
static uint32_t reg32(uint32_t a);
void host_frame_hook(unsigned n) __attribute__((weak));
#ifdef WPD_GPU
/* Texture memory as it was when the game started this frame. The drawing thread runs up to 2 frames behind the game, and the
   game rewrites texture memory for its next frames (wrestler body-part images are streamed in every frame): reading the live
   memory gave body parts the wrong images or none (popping). So at each frame start the 4 KB pages written since a snapshot
   slot was last filled are copied into it (page generations from the hardware model), with the palette; the frame carries
   its slot number and the drawing thread reads textures from that slot. 4 slots: at most 3 frames are in flight. */
#define VSNAP 4
extern uint32_t g_vram_page_gen[2048];
static uint8_t *vs_vram[VSNAP], *vs_sys[VSNAP]; static uint32_t *vs_gen[VSNAP]; static unsigned vs_next; unsigned long ta_vs_pages;
unsigned long long ta_vs_us;   /* time spent in vram_snapshot (bench line) */
static uint32_t vram_snapshot_(void);
static uint32_t vram_snapshot(void) { uint64_t t0 = ta_now_us(); uint32_t s = vram_snapshot_(); ta_vs_us += ta_now_us() - t0; return s; }
/* Copy-on-write (2026-12-08): the game thread only marks the changed pages (cow_st[s][p] = 1) and a copier thread on core 2 copies
   them; a game write into a marked page copies that page first (vram_cow, called by the hardware model BEFORE every texture-memory
   write). Page states: 0 done, 1 waiting, 2 being copied. The drawing thread waits for its slot's copies before using it. */
extern volatile uint8_t g_vram_cow_any[2048];
static volatile uint8_t cow_st[VSNAP][2048];
static volatile int cow_left[VSNAP];                    /* pages of each slot still to copy */
static uint16_t cow_list[VSNAP][2048]; static int cow_n[VSNAP];
static volatile unsigned cow_req, cow_took;             /* slot requests, game -> copier (ring of 64) */
static unsigned cow_q[64];
static inline void cow_copy_one(unsigned s, unsigned p) {   /* the caller won the 1 -> 2 transition */
    memcpy(vs_vram[s] + p * 4096u, vram + p * 4096u, 4096);
    __atomic_store_n(&cow_st[s][p], 0, __ATOMIC_RELEASE);
    __atomic_sub_fetch(&g_vram_cow_any[p], 1, __ATOMIC_ACQ_REL);
    __atomic_sub_fetch(&cow_left[s], 1, __ATOMIC_ACQ_REL);
}
static inline int cow_claim(unsigned s, unsigned p) { uint8_t one = 1; return __atomic_compare_exchange_n(&cow_st[s][p], &one, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE); }
unsigned long ta_cow_game_pages;                        /* pages the game thread had to copy itself (bench line) */
void vram_cow(uint32_t p) {                             /* game thread, before writing page p */
    extern volatile uint32_t g_cur_fn; uint32_t sv_ = g_cur_fn; g_cur_fn = 0xF0000005u;   /* profiler: snapshot copies made by the game thread */
    for (unsigned s = 0; s < VSNAP; s++) {
        if (cow_claim(s, p)) { cow_copy_one(s, p); ta_cow_game_pages++; }
        else while (__atomic_load_n(&cow_st[s][p], __ATOMIC_ACQUIRE) == 2) { }   /* the copier is on it: wait the few microseconds */
    }
    g_cur_fn = sv_;
}
/* asynchronous texture DMA (build 81, Vita): the copy of a channel-2 DMA into texture memory runs on the copier's core while the game
   goes on; sh4rt.c marks the pages first (copy-on-write happens before), holds the DMA-end interrupt until the copy is done, and waits
   for it before any other access to texture memory and before a frame's snapshot */
static volatile int tdj_state, cow_running;                  /* 0 idle, 1 queued, 2 done */
static uint8_t *tdj_dst; static const uint8_t *tdj_src; static uint32_t tdj_len;
int tex_dma_async(uint8_t *dst, const uint8_t *src, uint32_t len) {
#ifdef __vita__
    if (!cow_running || __atomic_load_n(&tdj_state, __ATOMIC_ACQUIRE) != 0) return 0;
    { static int on = -1; if (on < 0) { FILE *f = fopen("ux0:data/wpd/texdma_async.txt", "r"); on = f != NULL; if (f) fclose(f); } if (!on) return 0; }   /* off by default since build 82: the game waits for each DMA end (8C193178), so the copy stays on its critical path and the hand-over latency made frames ~2 ms longer */
    tdj_dst = dst; tdj_src = src; tdj_len = len; __atomic_store_n(&tdj_state, 1, __ATOMIC_RELEASE); return 1;
#else
    (void)dst; (void)src; (void)len; return 0;                /* PC: synchronous (deterministic runs) */
#endif
}
int tex_dma_done(void) { if (__atomic_load_n(&tdj_state, __ATOMIC_ACQUIRE) == 2) { __atomic_store_n(&tdj_state, 0, __ATOMIC_RELEASE); return 1; } return 0; }
void tex_dma_wait(void) { while (__atomic_load_n(&tdj_state, __ATOMIC_ACQUIRE) == 1) rb_pause(); tex_dma_done(); }
static void *cow_thread(void *arg) {
    (void)arg;
#ifdef __vita__
    sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_2);
#endif
    cow_running = 1;
    for (;;) {
        if (__atomic_load_n(&tdj_state, __ATOMIC_ACQUIRE) == 1) { memcpy(tdj_dst, tdj_src, tdj_len); __atomic_store_n(&tdj_state, 2, __ATOMIC_RELEASE); }
        if (cow_took == __atomic_load_n(&cow_req, __ATOMIC_ACQUIRE)) { rb_pause(); continue; }
        unsigned s = cow_q[cow_took & 63];
        for (int i = 0; i < cow_n[s]; i++) { unsigned p = cow_list[s][i]; if (cow_claim(s, p)) cow_copy_one(s, p); }
        __atomic_add_fetch(&cow_took, 1, __ATOMIC_RELEASE);
    }
    return NULL;
}
static void cow_wait_slot(unsigned s) { while (__atomic_load_n(&cow_left[s], __ATOMIC_ACQUIRE) > 0) rb_pause(); }   /* drawing thread */
static uint32_t vram_snapshot_(void) {
    static int cow_on = -1; if (cow_on < 0) { cow_on = getenv("NO_COW") == NULL;
        if (cow_on) { pthread_t th; pthread_attr_t at; pthread_attr_init(&at); pthread_attr_setstacksize(&at, 64 * 1024); if (pthread_create(&th, &at, cow_thread, NULL)) cow_on = 0; } }
    unsigned s = vs_next++ % VSNAP;
    if (!vs_vram[s]) { vs_vram[s] = malloc(8u << 20); vs_sys[s] = calloc(1, 0x4000); vs_gen[s] = malloc(2048 * 4); memset(vs_gen[s], 0xFF, 2048 * 4); }
    cow_wait_slot(s);                                   /* (already true: the frame that last used this slot has been drawn) */
    uint32_t *g = vs_gen[s]; int n = 0;
    for (unsigned p = 0; p < 2048; p++) { uint32_t cur = g_vram_page_gen[p];
        if (g[p] != cur) { g[p] = cur; ta_vs_pages++;
            if (!cow_on) { memcpy(vs_vram[s] + p * 4096u, vram + p * 4096u, 4096); continue; }
            cow_list[s][n++] = (uint16_t)p; __atomic_store_n(&cow_st[s][p], 1, __ATOMIC_RELAXED); __atomic_add_fetch(&g_vram_cow_any[p], 1, __ATOMIC_RELAXED); } }
    if (n) { cow_n[s] = n; __atomic_store_n(&cow_left[s], n, __ATOMIC_RELEASE); cow_q[cow_req & 63] = s; __atomic_add_fetch(&cow_req, 1, __ATOMIC_RELEASE); }
    memcpy(vs_sys[s] + 0x2000, sys + 0x2000, 0x2000);       /* 5F8000..5F9FFF: rendering registers and the palette (8 KB, kept synchronous) */
    return s;
}
#endif
void ta_frame_end(void) {
#ifdef WPD_GPU
    if (ta_threaded) {                                   /* the decoder thread draws: only the bookkeeping happens here */
        render_count++;
        if (host_frame_hook) host_frame_hook(render_count);
        uint32_t snap[8] = { reg32(0x5F8098u), reg32(0x5F811Cu), reg32(0x5F808Cu), reg32(0x5F8088u), reg32(0x5F8020u), vram_snapshot(), 0, 0 };
        rb_put(2, snap, 8); rb_publish(); ta_frames_queued++;
        /* latency limit: at most 2 frames between the game and the drawing thread (a deep queue showed the menus 1-2 s late) */
        { uint64_t w0 = ta_now_us(); while (ta_frames_queued - __atomic_load_n(&ta_frames_done, __ATOMIC_ACQUIRE) > 2) rb_pause(); ta_w_cap += ta_now_us() - w0; }
        return;
    }
#endif
    if (ta_threaded) ta_drain(); ta_render_frame();
}

/* ---------------------------------------------------------------- textures */
static unsigned twid(unsigned x, unsigned y) {
    unsigned r = 0; for (int b = 0; b < 10; b++) { r |= ((y >> b) & 1u) << (2 * b); r |= ((x >> b) & 1u) << (2 * b + 1); } return r;
}
static uint32_t conv16(uint16_t p, int fmt) {
    unsigned a, r, g, b;
    /* 5/6-bit channels widen by repeating their top bits (what the graphics chip does) */
    if (fmt == 0) { a = (p & 0x8000) ? 255 : 0; r = (p >> 10) & 31; g = (p >> 5) & 31; b = p & 31; r = (r << 3) | (r >> 2); g = (g << 3) | (g >> 2); b = (b << 3) | (b >> 2); }
    else if (fmt == 1) { a = 255; r = (p >> 11) & 31; g = (p >> 5) & 63; b = p & 31; r = (r << 3) | (r >> 2); g = (g << 2) | (g >> 4); b = (b << 3) | (b >> 2); }
    else { a = ((p >> 12) & 15) * 17; r = ((p >> 8) & 15) * 17; g = ((p >> 4) & 15) * 17; b = (p & 15) * 17; }
    return (a << 24) | (r << 16) | (g << 8) | b;
}
static uint32_t pal_color(unsigned idx) {
    uint32_t v; memcpy(&v, tsys + (0x5F9000u - 0x5F6000u) + 4 * (idx & 1023), 4);
    uint32_t ctl; memcpy(&ctl, tsys + (0x5F8108u - 0x5F6000u), 4); int f = ctl & 3;
    if (f == 3) return v;
    return conv16((uint16_t)v, f);
}
static uint32_t yuv_color(unsigned x, unsigned y, uint32_t base, unsigned w) {
    unsigned pairx = x & ~1u; uint32_t o = base + 2u * (y * w + pairx);
    int u = tvram[(o + 0) & 0x7FFFFF], y0 = tvram[(o + 1) & 0x7FFFFF], v = tvram[(o + 2) & 0x7FFFFF], y1 = tvram[(o + 3) & 0x7FFFFF];
    int yy = (x & 1) ? y1 : y0;
    int r = (int)(yy + 1.370705f * (v - 128)), g = (int)(yy - 0.698001f * (v - 128) - 0.337633f * (u - 128)), b = (int)(yy + 1.732446f * (u - 128));
    if (r < 0) r = 0; if (r > 255) r = 255; if (g < 0) g = 0; if (g > 255) g = 255; if (b < 0) b = 0; if (b > 255) b = 255;
    return 0xFF000000u | (r << 16) | (g << 8) | b;
}
static uint32_t texel(uint32_t tcw, uint32_t tsp, int x, int y) {
    unsigned wsz = 8u << ((tsp >> 3) & 7), hsz = 8u << (tsp & 7);
    int fmt = (tcw >> 27) & 7, vq = (tcw >> 30) & 1, mip = (tcw >> 31) & 1, nontw = (tcw >> 26) & 1;
    uint32_t base = (tcw & 0x1FFFFFu) * 8u;
    x &= (int)wsz - 1; y &= (int)hsz - 1;
    if (fmt == 5 || fmt == 6) {                   /* palette textures are always twiddled */
        unsigned sel = (tcw >> 21) & 63;
        if (mip) {                                /* mip chain: offset of the top level in texels (same table as 16-bit textures, in texel units) */
            static const uint32_t mt[] = { 0x3, 0x4, 0x8, 0x18, 0x58, 0x158, 0x558, 0x1558, 0x5558, 0x15558, 0x55558 };
            unsigned lg = 0; while ((8u << lg) < wsz) lg++; uint32_t o = mt[lg + 3 < 11 ? lg + 3 : 10];
            base += (fmt == 6) ? o : o / 2;
        }
        if (fmt == 5) { unsigned t = twid(x, y); uint8_t b = tvram[(base + t / 2) & 0x7FFFFF]; unsigned idx = (t & 1) ? (b >> 4) : (b & 15); return pal_color(sel * 16 + idx); }
        unsigned t = twid(x, y); return pal_color((sel & 0x30) * 16 + tvram[(base + t) & 0x7FFFFF]);
    }
    if (fmt == 3) return yuv_color((unsigned)x, (unsigned)y, base, wsz);
    if (vq) {                                      /* codebook (256 x 4 texels) then 1 byte per 2x2 block, twiddled */
        uint32_t book = base, idxbase = base + 2048;
        if (mip) { unsigned s = wsz; unsigned off = 0; for (unsigned n = 1; n < s; n <<= 1) off += (n < 2 ? 1 : (n / 2) * (n / 2)); idxbase += off + 0; }
        unsigned bx = (unsigned)x >> 1, by = (unsigned)y >> 1;
        unsigned t = twid(bx, by); uint8_t code = tvram[(idxbase + t) & 0x7FFFFF];
        unsigned sub = ((unsigned)x & 1) * 2 + ((unsigned)y & 1);          /* order: (0,0) (0,1) (1,0) (1,1) */
        uint16_t p; memcpy(&p, tvram + ((book + code * 8u + sub * 2u) & 0x7FFFFF), 2);
        return conv16(p, fmt);
    }
    if (mip) {                                     /* offset of the largest level in a 16-bit twiddled mip chain */
        static const uint32_t moff[] = { 0x6, 0x8, 0x10, 0x30, 0xB0, 0x2B0, 0xAB0, 0x2AB0, 0xAAB0, 0x2AAB0, 0xAAAB0 };
        unsigned lg = 0; while ((8u << lg) < wsz) lg++;
        base += moff[lg + 3 < 11 ? lg + 3 : 10];      /* lg 0 = 8x8: the 1x1, 2x2 and 4x4 levels (21 texels) plus 6 bytes come first */
    }
    uint16_t p;
    if (nontw) memcpy(&p, tvram + ((base + 2u * ((unsigned)y * wsz + (unsigned)x)) & 0x7FFFFF), 2);
    else memcpy(&p, tvram + ((base + 2u * twid((unsigned)x, (unsigned)y)) & 0x7FFFFF), 2);
    return conv16(p, fmt);
}

/* ---------------------------------------------------------------- rasterizer */
static uint32_t color_buf[W * H]; static float depth_buf[W * H];
static unsigned long px_drawn, px_tex;

static uint32_t blend(uint32_t src, uint32_t dst, unsigned sa_mode, unsigned da_mode) {
    float sa = ((src >> 24) & 255) / 255.f, da = ((dst >> 24) & 255) / 255.f;
    float s[3] = { ((src >> 16) & 255) / 255.f, ((src >> 8) & 255) / 255.f, (src & 255) / 255.f };
    float d[3] = { ((dst >> 16) & 255) / 255.f, ((dst >> 8) & 255) / 255.f, (dst & 255) / 255.f };
    float sf[3], df[3];
    for (int k = 0; k < 3; k++) {
        switch (sa_mode) { case 0: sf[k] = 0; break; case 1: sf[k] = 1; break; case 2: sf[k] = d[k]; break; case 3: sf[k] = 1 - d[k]; break;
                           case 4: sf[k] = sa; break; case 5: sf[k] = 1 - sa; break; case 6: sf[k] = da; break; default: sf[k] = 1 - da; }
        switch (da_mode) { case 0: df[k] = 0; break; case 1: df[k] = 1; break; case 2: df[k] = s[k]; break; case 3: df[k] = 1 - s[k]; break;
                           case 4: df[k] = sa; break; case 5: df[k] = 1 - sa; break; case 6: df[k] = da; break; default: df[k] = 1 - da; }
    }
    uint32_t out = 0xFF000000u;
    for (int k = 0; k < 3; k++) { float c = s[k] * sf[k] + d[k] * df[k]; if (c > 1) c = 1; if (c < 0) c = 0; out |= (uint32_t)(c * 255.f + 0.5f) << (16 - 8 * k); }
    return out;
}
static void argb_split(uint32_t c, float *a, float *r, float *g, float *b) { *a = ((c >> 24) & 255) / 255.f; *r = ((c >> 16) & 255) / 255.f; *g = ((c >> 8) & 255) / 255.f; *b = (c & 255) / 255.f; }

static void raster(const Tri *t) {
    const Vtx *a = &t->v[0], *b = &t->v[1], *c = &t->v[2];
    float area = (b->x - a->x) * (c->y - a->y) - (c->x - a->x) * (b->y - a->y);
    if (fabsf(area) < 1e-6f) return;
    int minx = (int)floorf(fminf(a->x, fminf(b->x, c->x))), maxx = (int)ceilf(fmaxf(a->x, fmaxf(b->x, c->x)));
    int miny = (int)floorf(fminf(a->y, fminf(b->y, c->y))), maxy = (int)ceilf(fmaxf(a->y, fmaxf(b->y, c->y)));
    if (minx < 0) minx = 0; if (miny < 0) miny = 0; if (maxx > W - 1) maxx = W - 1; if (maxy > H - 1) maxy = H - 1;
    int textured = t->flags & 1, gouraud = (t->flags >> 1) & 1, useoff = (t->flags >> 2) & 1;
    unsigned shade = (t->tsp >> 6) & 3, srcmode = (t->tsp >> 29) & 7, dstmode = (t->tsp >> 26) & 7;
    int ignore_ta = (t->tsp >> 19) & 1, filt = (t->tsp >> 13) & 3;
    unsigned dmode = (t->isp >> 29) & 7; int zwrite = !((t->isp >> 26) & 1);
    unsigned wsz = 8u << ((t->tsp >> 3) & 7), hsz = 8u << (t->tsp & 7);
    int flipu = (t->tsp >> 18) & 1, flipv = (t->tsp >> 17) & 1, clampu = (t->tsp >> 16) & 1, clampv = (t->tsp >> 15) & 1;
    (void)flipu; (void)flipv;
    int translucent = (t->list == 2 || t->list == 3);
    float flat_a, flat_r, flat_g, flat_b; argb_split(c->col, &flat_a, &flat_r, &flat_g, &flat_b);
    for (int y = miny; y <= maxy; y++) for (int x = minx; x <= maxx; x++) {
        float px = x + 0.5f, py = y + 0.5f;
        float w0 = ((b->x - px) * (c->y - py) - (c->x - px) * (b->y - py)) / area;
        float w1 = ((c->x - px) * (a->y - py) - (a->x - px) * (c->y - py)) / area;
        float w2 = 1.f - w0 - w1;
        if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
        float z = w0 * a->z + w1 * b->z + w2 * c->z;
        int di = y * W + x; int pass;
        float zb = depth_buf[di];
        switch (dmode) { case 0: pass = 0; break; case 1: pass = z < zb; break; case 2: pass = z == zb; break; case 3: pass = z <= zb; break;
                         case 4: pass = z > zb; break; case 5: pass = z != zb; break; case 6: pass = z >= zb; break; default: pass = 1; }
        if (!pass) continue;
        float ca, cr, cg, cb;
        if (gouraud) {
            float a0, r0, g0, b0, a1, r1, g1, b1, a2, r2, g2, b2;
            argb_split(a->col, &a0, &r0, &g0, &b0); argb_split(b->col, &a1, &r1, &g1, &b1); argb_split(c->col, &a2, &r2, &g2, &b2);
            ca = w0 * a0 + w1 * a1 + w2 * a2; cr = w0 * r0 + w1 * r1 + w2 * r2; cg = w0 * g0 + w1 * g1 + w2 * g2; cb = w0 * b0 + w1 * b1 + w2 * b2;
        } else { ca = flat_a; cr = flat_r; cg = flat_g; cb = flat_b; }
        float ra = ca, rr = cr, rg = cg, rb = cb;
        if (textured) {
            float zz = z > 1e-12f ? z : 1e-12f, u, v;
            float zu = w0 * a->u * a->z + w1 * b->u * b->z + w2 * c->u * c->z, zv = w0 * a->v * a->z + w1 * b->v * b->z + w2 * c->v * c->z;
            float iz = w0 * a->z + w1 * b->z + w2 * c->z; (void)zz;
            u = iz > 1e-12f ? zu / iz : 0; v = iz > 1e-12f ? zv / iz : 0;
            if (a->z == b->z && b->z == c->z) { u = w0 * a->u + w1 * b->u + w2 * c->u; v = w0 * a->v + w1 * b->v + w2 * c->v; }
            float fx = u * wsz, fy = v * hsz;
            if (clampu) { if (fx < 0) fx = 0; if (fx > wsz - 1) fx = (float)wsz - 1; }
            if (clampv) { if (fy < 0) fy = 0; if (fy > hsz - 1) fy = (float)hsz - 1; }
            uint32_t tx;
            if (filt == 0) tx = texel(t->tcw, t->tsp, (int)floorf(fx), (int)floorf(fy));
            else {
                float gx = fx - 0.5f, gy = fy - 0.5f; int x0 = (int)floorf(gx), y0 = (int)floorf(gy); float fx1 = gx - x0, fy1 = gy - y0;
                uint32_t p00 = texel(t->tcw, t->tsp, x0, y0), p10 = texel(t->tcw, t->tsp, x0 + 1, y0), p01 = texel(t->tcw, t->tsp, x0, y0 + 1), p11 = texel(t->tcw, t->tsp, x0 + 1, y0 + 1);
                uint32_t o = 0;
                for (int s = 24; s >= 0; s -= 8) {
                    float q = (((p00 >> s) & 255) * (1 - fx1) + ((p10 >> s) & 255) * fx1) * (1 - fy1) + (((p01 >> s) & 255) * (1 - fx1) + ((p11 >> s) & 255) * fx1) * fy1;
                    o |= (uint32_t)(q + 0.5f) << s;
                }
                tx = o;
            }
            px_tex++;
            float ta, tr, tg, tb; argb_split(tx, &ta, &tr, &tg, &tb);
            switch (shade) {
            case 0: rr = tr; rg = tg; rb = tb; ra = ta; break;                                       /* decal */
            case 1: rr = tr * cr; rg = tg * cg; rb = tb * cb; ra = ta; break;                        /* modulate */
            case 2: rr = tr * ta + cr * (1 - ta); rg = tg * ta + cg * (1 - ta); rb = tb * ta + cb * (1 - ta); ra = ca; break;   /* decal alpha */
            default: rr = tr * cr; rg = tg * cg; rb = tb * cb; ra = ta * ca; break;                  /* modulate alpha */
            }
            if (useoff) {                     /* offset (specular) color is added to the shaded texel */
                float oa, orr, og, ob;
                if (gouraud) { float a0, r0, g0, b0, a1, r1, g1, b1, a2, r2, g2, b2;
                    argb_split(a->off, &a0, &r0, &g0, &b0); argb_split(b->off, &a1, &r1, &g1, &b1); argb_split(c->off, &a2, &r2, &g2, &b2);
                    orr = w0 * r0 + w1 * r1 + w2 * r2; og = w0 * g0 + w1 * g1 + w2 * g2; ob = w0 * b0 + w1 * b1 + w2 * b2; }
                else argb_split(c->off, &oa, &orr, &og, &ob);
                rr += orr; rg += og; rb += ob;
            }
        }
        if (ignore_ta) ra = 1.f;
        if (t->list == 4) { uint32_t ref; memcpy(&ref, sys + (0x5F811Cu - 0x5F6000u), 4); if ((unsigned)(ra * 255.f + 0.5f) < (ref & 255)) continue; ra = 1.f; }
        uint32_t src = ((uint32_t)(fminf(ra, 1) * 255.f + 0.5f) << 24) | ((uint32_t)(fminf(rr, 1) * 255.f + 0.5f) << 16) | ((uint32_t)(fminf(rg, 1) * 255.f + 0.5f) << 8) | (uint32_t)(fminf(rb, 1) * 255.f + 0.5f);
        if (translucent) color_buf[di] = blend(src, color_buf[di], srcmode, dstmode);
        else color_buf[di] = src | 0xFF000000u;
        if (zwrite && !translucent) depth_buf[di] = z;
        px_drawn++;
    }
}

/* ---------------------------------------------------------------- PNG output (stored blocks, no compression) */
static uint32_t crc_table[256]; static int crc_ready;
static uint32_t crc32_update(uint32_t crc, const uint8_t *d, size_t n) {
    if (!crc_ready) { for (uint32_t i = 0; i < 256; i++) { uint32_t c = i; for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1; crc_table[i] = c; } crc_ready = 1; }
    for (size_t i = 0; i < n; i++) crc = crc_table[(crc ^ d[i]) & 255] ^ (crc >> 8);
    return crc;
}
static void put32(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
static void chunk(FILE *f, const char *type, const uint8_t *data, uint32_t len) {
    uint8_t h[8]; put32(h, len); memcpy(h + 4, type, 4); fwrite(h, 1, 8, f); if (len) fwrite(data, 1, len, f);
    uint32_t crc = crc32_update(0xFFFFFFFFu, (const uint8_t *)type, 4); if (len) crc = crc32_update(crc, data, len);
    uint8_t c[4]; put32(c, ~crc); fwrite(c, 1, 4, f);
}
static int write_png_rgba(const char *path, const uint32_t *argb, int PW, int PH);
static int write_png(const char *path, const uint32_t *argb) {
    FILE *f = fopen(path, "wb"); if (!f) return 0;
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', 13, 10, 26, 10 }; fwrite(sig, 1, 8, f);
    uint8_t ihdr[13]; put32(ihdr, W); put32(ihdr + 4, H); ihdr[8] = 8; ihdr[9] = 2; ihdr[10] = ihdr[11] = ihdr[12] = 0; chunk(f, "IHDR", ihdr, 13);
    size_t rawlen = (size_t)H * (1 + W * 3); uint8_t *raw = (uint8_t *)malloc(rawlen); size_t o = 0;
    for (int y = 0; y < H; y++) { raw[o++] = 0; for (int x = 0; x < W; x++) { uint32_t c = argb[y * W + x]; raw[o++] = c >> 16; raw[o++] = c >> 8; raw[o++] = c; } }
    size_t zlen = 2 + rawlen + 5 * (rawlen / 65535 + 1) + 4; uint8_t *z = (uint8_t *)malloc(zlen); size_t zo = 0;
    z[zo++] = 0x78; z[zo++] = 0x01;
    uint32_t a1 = 1, a2 = 0;
    for (size_t i = 0; i < rawlen; i++) { a1 = (a1 + raw[i]) % 65521u; a2 = (a2 + a1) % 65521u; }
    for (size_t i = 0; i < rawlen; i += 65535) {
        size_t n = rawlen - i < 65535 ? rawlen - i : 65535;
        z[zo++] = (i + n >= rawlen) ? 1 : 0; z[zo++] = n & 255; z[zo++] = n >> 8; z[zo++] = (~n) & 255; z[zo++] = ((~n) >> 8) & 255;
        memcpy(z + zo, raw + i, n); zo += n;
    }
    put32(z + zo, (a2 << 16) | a1); zo += 4;
    chunk(f, "IDAT", z, (uint32_t)zo); chunk(f, "IEND", NULL, 0);
    fclose(f); free(raw); free(z); return 1;
}
static int write_png_rgba(const char *path, const uint32_t *argb, int PW, int PH) {   /* PC: any size, with alpha (artwork extraction) */
    FILE *f = fopen(path, "wb"); if (!f) return 0;
    static const uint8_t sig[8] = { 0x89, 'P', 'N', 'G', 13, 10, 26, 10 }; fwrite(sig, 1, 8, f);
    uint8_t ihdr[13]; put32(ihdr, PW); put32(ihdr + 4, PH); ihdr[8] = 8; ihdr[9] = 6; ihdr[10] = ihdr[11] = ihdr[12] = 0; chunk(f, "IHDR", ihdr, 13);
    size_t rawlen = (size_t)PH * (1 + PW * 4); uint8_t *raw = (uint8_t *)malloc(rawlen); size_t o = 0;
    for (int y = 0; y < PH; y++) { raw[o++] = 0; for (int x = 0; x < PW; x++) { uint32_t c = argb[y * PW + x]; raw[o++] = c >> 16; raw[o++] = c >> 8; raw[o++] = c; raw[o++] = c >> 24; } }
    size_t zlen = 2 + rawlen + 5 * (rawlen / 65535 + 1) + 4; uint8_t *z = (uint8_t *)malloc(zlen); size_t zo = 0;
    z[zo++] = 0x78; z[zo++] = 0x01;
    uint32_t a1 = 1, a2 = 0;
    for (size_t i = 0; i < rawlen; i++) { a1 = (a1 + raw[i]) % 65521u; a2 = (a2 + a1) % 65521u; }
    for (size_t i = 0; i < rawlen; i += 65535) {
        size_t n = rawlen - i < 65535 ? rawlen - i : 65535;
        z[zo++] = (i + n >= rawlen) ? 1 : 0; z[zo++] = n & 255; z[zo++] = n >> 8; z[zo++] = (~n) & 255; z[zo++] = ((~n) >> 8) & 255;
        memcpy(z + zo, raw + i, n); zo += n;
    }
    put32(z + zo, (a2 << 16) | a1); zo += 4;
    chunk(f, "IDAT", z, (uint32_t)zo); chunk(f, "IEND", NULL, 0);
    fclose(f); free(raw); free(z); return 1;
}

/* build 194: widescreen extras (16:9 only). ws_sig: a texture's identity from its contents (64 words sampled over its first 64 KB of
   texture memory), because the game loads different backgrounds at the same address. ws_full: a 2D triangle (all three vertices
   at the same depth) reaching across the whole 640-wide picture - a full-screen background, overlay or fade - which in 16:9 is
   widened to the screen's full width (flames, clouds, fades, the logo intros' white), unless its texture is one a custom
   backdrop replaces (the embossed lion). */
uint32_t ws_sig(uint32_t tcw) {
    uint32_t base = (tcw & 0x1FFFFFu) * 8u, h = 2166136261u;
    for (unsigned i = 0; i < 64; i++) { uint32_t w; uint32_t a = (base + i * 1024u) & 0x7FFFFCu; memcpy(&w, tvram + a, 4); h = (h ^ w) * 16777619u; }
    return h;
}
static inline int ws_full(const Tri *t) {
    float z = t->v[0].z; if (t->v[1].z != z || t->v[2].z != z || !(z > 0.0f && z < 1e30f)) return 0;
    for (int k = 0; k < 3; k++) if (!(t->v[k].y > -1e5f && t->v[k].y < 1e5f)) return 0;
    float a = t->v[0].x, b = t->v[1].x, c = t->v[2].x;
    float mn = a < b ? (a < c ? a : c) : (b < c ? b : c), mx = a > b ? (a > c ? a : c) : (b > c ? b : c);
    return mn <= 1.0f && mx >= 639.0f;
}
/* framebuffer addresses (FB_W_SOF, FB_R_SOF) are in the 32-bit view of video memory; vram[] is stored in the 64-bit (texture) layout */
static inline uint32_t v32(uint32_t a) { a &= 0x7FFFFFu; return (a & 3u) | ((a & 0x3FFFFCu) << 1) | ((a & 0x400000u) ? 4u : 0u); }
typedef struct { float k; unsigned i; } SortKey;
static int sort_cmp(const void *a, const void *b) { const SortKey *x = a, *y = b; if (x->k != y->k) return x->k < y->k ? -1 : 1; return x->i < y->i ? -1 : (x->i > y->i); }
static uint32_t reg32(uint32_t a) { uint32_t v; memcpy(&v, sys + (a - 0x5F6000u), 4); return v; }

/* the graphics chip writes the finished picture into video memory (32-bit view) at FB_W_SOF1 */
static void write_framebuffer(void) {
    uint32_t sof = reg32(0x5F8060u) & 0x7FFFFFu, ctl = reg32(0x5F8048u), fmt = ctl & 7, stride = (reg32(0x5F804Cu) & 0x3FFu) * 8u;
    unsigned bpp = (fmt == 3) ? 4 : (fmt == 2 ? 3 : 2);
    if (stride == 0) stride = W * bpp;
    for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
        uint32_t c = color_buf[y * W + x], o = (sof + (uint32_t)y * stride + (uint32_t)x * bpp) & 0x7FFFFFu;
        unsigned r = (c >> 16) & 255, g = (c >> 8) & 255, b = c & 255;
        if (fmt == 0) { uint16_t p = (uint16_t)(((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3)); memcpy(vram + v32(o), &p, 2); }
        else if (fmt == 1) { uint16_t p = (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)); memcpy(vram + v32(o), &p, 2); }
        else if (fmt == 2) { vram[v32(o)] = (uint8_t)b; vram[v32(o + 1)] = (uint8_t)g; vram[v32(o + 2)] = (uint8_t)r; }
        else { uint32_t p = (r << 16) | (g << 8) | b; memcpy(vram + v32(o), &p, 4); }
    }
}

/* what the display would show: read the video-output framebuffer (FB_R_SOF1, FB_R_CTRL, FB_R_SIZE) back out of video memory */
static int read_display(uint32_t *out, int *wpx, int *hpx) {
    uint32_t ctl = reg32(0x5F8044u), sof = reg32(0x5F8050u) & 0x7FFFFFu, size = reg32(0x5F805Cu);
    if (!(ctl & 1u)) return 0;
    unsigned fmt = (ctl >> 2) & 3, xs = size & 0x3FFu, ys = (size >> 10) & 0x3FFu, mod = (size >> 20) & 0x3FFu;
    unsigned bpp = (fmt == 3) ? 4 : (fmt == 2 ? 3 : 2);
    int w = (int)((xs + 1) * 4 / bpp), h = (int)ys + 1;
    uint32_t stride = (xs + 1 + (mod ? mod - 1 : 0)) * 4;
    if (w > W || h > H || w < 8 || h < 8) { w = W; h = H; stride = W * bpp; }
    for (int i = 0; i < W * H; i++) out[i] = 0xFF000000u;
    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
        uint32_t o = (sof + (uint32_t)y * stride + (uint32_t)x * bpp) & 0x7FFFFFu; unsigned r, g, b;
        if (fmt == 0 || fmt == 1) { uint16_t p; memcpy(&p, vram + v32(o), 2);
            if (fmt == 0) { r = ((p >> 10) & 31) * 255 / 31; g = ((p >> 5) & 31) * 255 / 31; b = (p & 31) * 255 / 31; }
            else { r = ((p >> 11) & 31) * 255 / 31; g = ((p >> 5) & 63) * 255 / 63; b = (p & 31) * 255 / 31; } }
        else if (fmt == 2) { b = vram[v32(o)]; g = vram[v32(o + 1)]; r = vram[v32(o + 2)]; }
        else { uint32_t p; memcpy(&p, vram + v32(o), 4); r = (p >> 16) & 255; g = (p >> 8) & 255; b = p & 255; }
        out[y * W + x] = 0xFF000000u | (r << 16) | (g << 8) | b;
    }
    *wpx = w; *hpx = h; return 1;
}

static char dump_path[700]; static int dump_pending; static unsigned dump_tris, dump_for; static unsigned long dump_px, dump_tex;
unsigned ta_hist[8][8];
void ta_hist_report(void) {
    if (!hist_on(render_count)) return;
    printf("  TA command histogram for render %u (rows: para type 0 end-of-list, 1 clip, 2 object list, 4 polygon header, 5 sprite header, 7 vertex; columns: list type 0-7):\n", render_count);
    for (int p = 0; p < 8; p++) { int any = 0; for (int l = 0; l < 8; l++) any |= ta_hist[p][l] != 0; if (!any) continue;
        printf("    para %d:", p); for (int l = 0; l < 8; l++) printf(" %6u", ta_hist[p][l]); printf("\n"); }
    memset(ta_hist, 0, sizeof ta_hist);
}
void host_frame_hook(unsigned n) __attribute__((weak));      /* optional per-render callback of the host program (the Vita benchmark uses it for timing) */
void ta_render_frame(void) {
    render_count++;
    if (host_frame_hook) host_frame_hook(render_count);
    if (getenv("RAM_DUMP_RENDER") && render_count == (unsigned)atoi(getenv("RAM_DUMP_RENDER"))) {   /* debugging: dump main RAM, VRAM and sound RAM for comparison with an emulator save state */
        const char *dd = getenv("RAM_DUMP_DIR"); if (!dd) dd = "ramdump"; char pth[700]; FILE *f;
        snprintf(pth, sizeof pth, "%s/mine_ram.bin", dd); if ((f = fopen(pth, "wb"))) { { extern uint8_t *g_ram; fwrite(g_ram, 1, 16u << 20, f); fclose(f); } }
        snprintf(pth, sizeof pth, "%s/mine_vram.bin", dd); if ((f = fopen(pth, "wb"))) { fwrite(vram, 1, 8u << 20, f); fclose(f); }
        snprintf(pth, sizeof pth, "%s/mine_sys.bin", dd); if ((f = fopen(pth, "wb"))) { fwrite(tsys, 1, 0x4000, f); fclose(f); }   /* registers 0x5F6000.., palette at +0x3000 */
        printf("  RAM/VRAM dumped at render %u -> %s\n", render_count, dd);
    }
    { extern unsigned g_vb_polls, g_vb_delivered; static unsigned lp, ld; static unsigned hash_from = 1u; if (hash_from == 1u) hash_from = getenv("HASH_FROM") ? (unsigned)atoi(getenv("HASH_FROM")) : 0xFFFFFFFFu;
      if (render_count <= 12 || render_count % 300 == 0 || render_count >= hash_from) { extern uint32_t ta_hash; printf("  render %u: virtual vblank polls since the previous render = %u (interrupts delivered %u) stream hash %08X\n", render_count, g_vb_polls - lp, g_vb_delivered - ld, ta_hash); } lp = g_vb_polls; ld = g_vb_delivered; }
    ta_hist_report();
    { static uint32_t last[8]; uint32_t now[8] = { reg32(0x5F8060u), reg32(0x5F8048u), reg32(0x5F804Cu), reg32(0x5F8068u), reg32(0x5F806Cu), reg32(0x5F8050u), reg32(0x5F8044u), reg32(0x5F80F4u) };
      static unsigned shown; int chg = 0; for (int k = 1; k < 8; k++) if (k != 5 && last[k] != now[k]) chg = 1; if (chg && shown < 200) { shown++; memcpy(last, now, sizeof now);
        printf("  render %u targets: FB_W_SOF1=%08X FB_W_CTRL=%08X LINESTRIDE=%08X X_CLIP=%08X Y_CLIP=%08X | display FB_R_SOF1=%08X FB_R_CTRL=%08X SCALER_CTL=%08X\n", render_count, now[0], now[1], now[2], now[3], now[4], now[5], now[6], now[7]); } }
    const char *dir = getenv("FRAME_DIR"); if (!dir) dir = "frames";
    int every = getenv("FRAME_EVERY") ? atoi(getenv("FRAME_EVERY")) : 30, maxf = getenv("FRAME_MAX") ? atoi(getenv("FRAME_MAX")) : 40;
    static unsigned frame_from = 1u; if (frame_from == 1u) frame_from = getenv("FRAME_FROM") ? (unsigned)atoi(getenv("FRAME_FROM")) : 0u;   /* FRAME_FROM=N: save PNGs only from render N on */
    int dump = (int)(frames_dumped + dump_pending) < maxf && render_count >= frame_from && ((render_count <= 3 && !frame_from) || (every > 0 && render_count % (unsigned)every == 0));
    { static int fast = -1; if (fast < 0) fast = getenv("FAST_SKIP_RASTER") != NULL;      /* debugging speed-up: draw only the renders that are saved as PNGs */
      static int extra; if (dump) extra = 6;            /* keep drawing a few renders after a saved one: the display shows the PNG a few vblanks later, from either buffer */
      if (fast && !dump && extra <= 0) { ntri = 0; in_strip = 0; sn = 0; clip_reset(); return; }
      extra--; }
    for (int i = 0; i < W * H; i++) { color_buf[i] = 0xFF000000u; depth_buf[i] = 0.f; }
    {   /* background plane (ISP_BACKGND_T): an object in the parameter buffer, drawn behind everything; data is in the 32-bit view */
        uint32_t bt = reg32(0x5F808Cu), pbase = reg32(0x5F8020u) & 0xF00000u, ptr = pbase + ((bt >> 3) & 0x1FFFFFu) * 4u, skip = (bt >> 24) & 7u;
        float bz = f32(reg32(0x5F8088u));
        uint32_t w[3 + 3 * 16]; for (unsigned i = 0; i < 3 + 3 * (3 + skip) && i < 3 + 3 * 16; i++) { uint32_t o = v32(ptr + 4u * i); memcpy(&w[i], vram + o, 4); }
        uint32_t isp = w[0], tsp = w[1], tcw = w[2]; int tex = (isp >> 25) & 1, off = (isp >> 24) & 1, gour = (isp >> 23) & 1, uv16 = (isp >> 22) & 1;
        Vtx bv[4]; memset(bv, 0, sizeof bv);
        for (int k = 0; k < 3; k++) {
            const uint32_t *q = w + 3 + k * (3 + skip); int j = 3;
            bv[k].x = f32(q[0]); bv[k].y = f32(q[1]); bv[k].z = bz;
            if (tex) { if (uv16) { unpack_uv16(q[j], &bv[k].u, &bv[k].v); j += 1; } else { bv[k].u = f32(q[j]); bv[k].v = f32(q[j + 1]); j += 2; } }
            bv[k].col = q[j]; if (off) bv[k].off = q[j + 1];
        }
        bv[3] = bv[2]; bv[3].x = bv[1].x + bv[2].x - bv[0].x; bv[3].y = bv[1].y + bv[2].y - bv[0].y;
        bv[3].u = bv[1].u + bv[2].u - bv[0].u; bv[3].v = bv[1].v + bv[2].v - bv[0].v;
        Tri bg[2]; memset(bg, 0, sizeof bg);
        for (int k = 0; k < 2; k++) { bg[k].isp = (isp & ~(7u << 29)) | (7u << 29); bg[k].tsp = tsp; bg[k].tcw = tcw; bg[k].list = 0;
            bg[k].flags = (uint8_t)(tex | (gour << 1) | (off << 2)); }
        bg[0].v[0] = bv[0]; bg[0].v[1] = bv[1]; bg[0].v[2] = bv[2]; bg[1].v[0] = bv[1]; bg[1].v[1] = bv[3]; bg[1].v[2] = bv[2];
        static int shown; if (shown++ < 3 || render_count % 1000 == 0) printf("  background plane (depth %g): ISP_BACKGND_T=%08X at %06X isp=%08X tsp=%08X tcw=%08X v0=(%.0f,%.0f) col=%08X\n", bz, bt, ptr, isp, tsp, tcw, bv[0].x, bv[0].y, bv[0].col);
        if (bv[0].x == bv[0].x && fabsf(bv[0].x) < 1e5f) { raster(&bg[0]); raster(&bg[1]); }
        for (int i = 0; i < W * H; i++) depth_buf[i] = bz;
    }
    if (!(reg32(0x5F8098u) & 1u)) {   /* ISP_FEED_CFG auto-sort: the chip sorts translucent polygons by depth; approximate it per triangle, far (small 1/w) first */
        static SortKey *ks; static Tri *tmp; if (!ks) { ks = malloc(sizeof(SortKey) * MAXTRI); tmp = malloc(sizeof(Tri) * MAXTRI); }
        unsigned n = 0; for (unsigned i = 0; i < ntri; i++) if (tris[i].list == 2) { ks[n].i = i; ks[n].k = (tris[i].v[0].z + tris[i].v[1].z + tris[i].v[2].z) / 3.f; n++; }
        qsort(ks, n, sizeof(SortKey), sort_cmp);
        for (unsigned i = 0; i < n; i++) tmp[i] = tris[ks[i].i];
        unsigned m = 0; for (unsigned i = 0; i < ntri; i++) if (tris[i].list == 2) tris[i] = tmp[m++];
    }
    /* opaque (0), then punch-through (4), then translucent (2): the order the hardware draws them */
    if (getenv("TRI_STATS") && render_count == (unsigned)atoi(getenv("TRI_STATS"))) {   /* debugging: per state group (in submission order): list, ISP/TSP/TCW, triangle count, 1/w range, screen y range */
        unsigned i = 0;
        while (i < ntri) { unsigned j = i; float zmin = 1e30f, zmax = -1e30f, ymin = 1e30f, ymax = -1e30f;
            while (j < ntri && tris[j].list == tris[i].list && tris[j].isp == tris[i].isp && tris[j].tsp == tris[i].tsp && tris[j].tcw == tris[i].tcw) {
                for (int k = 0; k < 3; k++) { float z = tris[j].v[k].z, y = tris[j].v[k].y; if (z < zmin) zmin = z; if (z > zmax) zmax = z; if (y < ymin) ymin = y; if (y > ymax) ymax = y; } j++; }
            printf("  TRIS list %u isp %08X tsp %08X tcw %08X n %4u  1/w %.6g..%.6g  y %.0f..%.0f", tris[i].list, tris[i].isp, tris[i].tsp, tris[i].tcw, j - i, zmin, zmax, ymin, ymax);
            { int fm = (tris[i].tcw >> 27) & 7; if ((tris[i].flags & 1) && (fm == 5 || fm == 6)) { unsigned sel = (tris[i].tcw >> 21) & 63, first = fm == 5 ? sel * 16 : (sel & 0x30) * 16; uint32_t raw0, ctl;
                memcpy(&raw0, tsys + (0x5F9000u - 0x5F6000u) + 4 * first, 4); memcpy(&ctl, tsys + (0x5F8108u - 0x5F6000u), 4);
                printf("  pal ctl %u first %u raw[0] %08X argb[0] %08X", ctl & 3, first, raw0, pal_color(first)); } }
            printf("\n");
            i = j; } }
    static const int order[] = { 0, 4, 2 };
    px_drawn = px_tex = 0;
    { static int lm = -1; if (lm < 0) { const char *e_ = getenv("RENDER_LISTS"); lm = e_ ? atoi(e_) : 7; }   /* PC: RENDER_LISTS bit 0 opaque, 1 punch-through, 2 translucent (artwork extraction) */
    static float far_ = -2.f; if (far_ < -1.f) { const char *e_ = getenv("RENDER_FAR"); far_ = e_ ? (float)atof(e_) : -1.f; }   /* PC: only the far background plane (1/w below this) */
    static int tdump = -1; if (tdump < 0) tdump = getenv("BG_TEX_DUMP") != NULL;
    for (int pass = 0; pass < 3; pass++) if (lm >> pass & 1) for (unsigned i = 0; i < ntri; i++) if (tris[i].list == order[pass]) {
        if (far_ > 0.f && !(tris[i].v[0].z < far_ && tris[i].v[1].z < far_ && tris[i].v[2].z < far_)) continue;
        raster(&tris[i]);
        if (tdump && dump && far_ > 0.f && (tris[i].flags & 1)) {   /* each background texture once per dumped frame, whole, as stored */
            static uint32_t seen[64]; static unsigned nseen, seen_for; if (seen_for != render_count) { nseen = 0; seen_for = render_count; }
            int dup = 0; for (unsigned k = 0; k < nseen; k++) if (seen[k] == tris[i].tcw) dup = 1;
            if (!dup && nseen < 64) { seen[nseen++] = tris[i].tcw;
                unsigned ws = 8u << ((tris[i].tsp >> 3) & 7), hs = 8u << (tris[i].tsp & 7); static uint32_t timg[1024 * 1024];
                for (unsigned y = 0; y < hs; y++) for (unsigned x = 0; x < ws; x++) timg[y * ws + x] = texel(tris[i].tcw, tris[i].tsp, (int)x, (int)y);
                char tp[700]; snprintf(tp, sizeof tp, "%s/tex_%04u_%08X_%ux%u.png", dir, render_count, tris[i].tcw, ws, hs); mkdir(dir, 0777); write_png_rgba(tp, timg, (int)ws, (int)hs); } }
    } }
    if (getenv("TEX_DUMP_FRAME") && render_count == (unsigned)atoi(getenv("TEX_DUMP_FRAME"))) {   /* debugging: write the first textured triangle's whole texture (top-left 640x480) as a PNG */
        const char *wt = getenv("TEX_DUMP_TCW"); uint32_t want = wt ? (uint32_t)strtoul(wt, 0, 16) : 0;
        for (unsigned i = 0; i < ntri; i++) if ((tris[i].flags & 1) && (!wt || tris[i].tcw == want)) {
            static uint32_t timg[W * H]; unsigned ws = 8u << ((tris[i].tsp >> 3) & 7), hs = 8u << (tris[i].tsp & 7);
            for (int k = 0; k < W * H; k++) timg[k] = 0xFF800080u;
            for (unsigned y = 0; y < hs && y < H; y++) for (unsigned x = 0; x < ws && x < W; x++) timg[y * W + x] = texel(tris[i].tcw, tris[i].tsp, (int)x, (int)y) | 0xFF000000u;
            char tp[700]; snprintf(tp, sizeof tp, "%s/tex_%04u.png", dir, render_count); mkdir(dir, 0777);
            { unsigned nz = 0; for (unsigned k = 0; k < 1024; k++) if (pal_color(k) & 0xFFFFFFu) nz++; printf("  palette: %u of 1024 entries non-black; PAL_RAM_CTRL=%08X; bank1[0..3]=%08X %08X %08X %08X\n", nz, reg32(0x5F8108u), pal_color(256), pal_color(257), pal_color(258), pal_color(259)); }
            printf("  texture dump of triangle %u: tcw=%08X tsp=%08X (%ux%u) -> %s\n", i, tris[i].tcw, tris[i].tsp, ws, hs, tp); write_png(tp, timg); break;
        }
    }
    if (dump && getenv("WIDE_SCAN")) {   /* PC: the triangles 16:9 would widen, per state group, with their texture identity */
        unsigned i = 0;
        while (i < ntri) { unsigned j = i, q = 0; float ymn = 1e9f, ymx = -1e9f;
            while (j < ntri && tris[j].list == tris[i].list && tris[j].tsp == tris[i].tsp && tris[j].tcw == tris[i].tcw && tris[j].isp == tris[i].isp) { if (ws_full(&tris[j])) { q++; for (int k = 0; k < 3; k++) { if (tris[j].v[k].y < ymn) ymn = tris[j].v[k].y; if (tris[j].v[k].y > ymx) ymx = tris[j].v[k].y; } } j++; }
            if ((q || tris[i].v[0].z < 0.001f) && (tris[i].flags & 1)) {   /* each texture once per identity, whole */
                static uint32_t sseen[256]; static unsigned nss; uint32_t sg = ws_sig(tris[i].tcw); int dup = 0; for (unsigned k = 0; k < nss; k++) if (sseen[k] == sg) dup = 1;
                if (!dup && nss < 256) { sseen[nss++] = sg; unsigned ws = 8u << ((tris[i].tsp >> 3) & 7), hs = 8u << (tris[i].tsp & 7); static uint32_t timg[1024 * 1024];
                    for (unsigned y = 0; y < hs; y++) for (unsigned x = 0; x < ws; x++) timg[y * ws + x] = texel(tris[i].tcw, tris[i].tsp, (int)x, (int)y) | 0xFF000000u;
                    char tp[700]; snprintf(tp, sizeof tp, "%s/sig_%08X_r%u_%ux%u.png", dir, sg, render_count, ws, hs); mkdir(dir, 0777); write_png_rgba(tp, timg, (int)ws, (int)hs); } }
            if (!q && (tris[i].flags & 1) && tris[i].v[0].z < 0.001f) printf("  FAR r%u list %u tcw %08X sig %08X: %u triangles\n", render_count, tris[i].list, tris[i].tcw, ws_sig(tris[i].tcw), j - i);
            if (q) printf("  WIDE r%u list %u isp %08X tsp %08X tcw %08X sig %08X: %u of %u triangles full-width, 1/w %.6g, y %.0f..%.0f\n", render_count, tris[i].list, tris[i].isp, tris[i].tsp, tris[i].tcw, (tris[i].flags & 1) ? ws_sig(tris[i].tcw) : 0u, q, j - i, tris[i].v[0].z, ymn, ymx);
            i = j; }
        { uint32_t bt = reg32(0x5F808Cu); printf("  WIDE r%u background plane ISP_BACKGND_T %08X\n", render_count, bt); } }
    write_framebuffer();
    if (dump && getenv("DUMP_RENDER_BUF")) {      /* debugging: what the chip drew for this render, before any display read-back */
        char rp[700]; snprintf(rp, sizeof rp, "%s/render_%04u.png", dir, render_count); mkdir(dir, 0777); write_png(rp, color_buf); }
    if (dump && !dump_pending) {
        mkdir(dir, 0777);
        snprintf(dump_path, sizeof dump_path, "%s/frame_%04u.png", dir, render_count);
        dump_pending = 1; dump_tris = ntri; dump_px = px_drawn; dump_tex = px_tex; dump_for = render_count;
    }
    ntri = 0; in_strip = 0; sn = 0; clip_reset();
}


/* called at the next virtual vblank: by then the game has also painted whatever it draws with the CPU into the framebuffer */
void ta_dump_pending(void) {
    static uint32_t img[W * H]; static int delay;
    if (!dump_pending) { delay = 0; return; }
    if (++delay < 4) return;                              /* give the CPU a few vblanks to paint its part of the picture */
    delay = 0;
    dump_pending = 0; int w = 0, h = 0;
    if (!read_display(img, &w, &h)) return;
    if (write_png(dump_path, img)) { frames_dumped++; printf("  frame %u (%dx%d display): %u triangles from the chip, %lu pixels (%lu textured) -> %s\n", dump_for, w, h, dump_tris, dump_px, dump_tex, dump_path); }
}

#ifdef WPD_GPU
#include "gpu_vita.inc"
#endif
