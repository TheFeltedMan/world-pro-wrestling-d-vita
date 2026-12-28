/* gpu_vita.inc - draws the decoded polygon stream with the Vita GPU (vitaGL). Included by ta_render.c when WPD_GPU is defined.
   Runs on the polygon-decoder thread (all vitaGL calls stay on that one thread): at each end-of-frame marker the triangles
   collected for that render are sorted into the hardware's pass order (opaque, punch-through, translucent), grouped by state
   and drawn into a 4:3 area (725x544) centred on the 960x544 screen with black bars.
   Depth: the chip compares 1/w (bigger = nearer) with the per-polygon compare mode; the vertex shader writes a depth that grows
   with 1/w and passes w so texture coordinates are interpolated with perspective. Textures are converted on first use
   (texel() knows every format) and cached; an entry is converted again when the game writes into its texture memory
   (page generations kept by the hardware model) or changes its palette. */
#include <vitaGL.h>
#include <psp2/io/fcntl.h>
#include <stddef.h>
#include <psp2/kernel/processmgr.h>

#define GPU_SCREEN_W 960
#define GPU_SCREEN_H 544
/* 4:3 at full height (544 * 4 / 3 = 725.3) with black bars; optional widescreen (g_widescreen, ux0:data/wpd/widescreen.txt = 1): the game's
   own 16:9 code (8C1A39C0 = 0.75, the Flycast chart's 021A39C0 3F400000) narrows the 3D projection and the 640-wide picture fills 960 */
extern int g_widescreen;
#define GPU_VIEW_W (g_widescreen ? GPU_SCREEN_W : 725)
#define GPU_VIEW_X ((GPU_SCREEN_W - GPU_VIEW_W) / 2)

extern uint32_t g_vram_page_gen[2048];                   /* sh4rt.c: per 4 KB page of texture memory, the write generation */
static const uint32_t *tgen = g_vram_page_gen;          /* page generations of the snapshot being drawn */

static const char gpu_vs[] =
    "void main(float3 aPos, float2 aUV, float4 aCol, float4 aOff,\n"
    "  float4 out gl_Position : POSITION, float2 out vUV : TEXCOORD0, float4 out vCol : TEXCOORD1, float4 out vOff : TEXCOORD2) {\n"
    "  float invw = max(aPos.z, 0.0000001);\n"
    "  float w = 1.0 / invw;\n"
    "  float d = clamp(aPos.z * (1.0 / 65536.0), 0.0, 1.0);\n"   /* depth = 1/w x 2^-16: linear in 1/w, so it is interpolated across a polygon exactly like the chip's 1/w
       (a curved mapping such as log2 gives wrong depths inside polygons: overlapping body parts and the cage flickered in front of / behind
       each other); the power-of-two scale keeps every compare identical to the chip's in the 32-bit float depth buffer */
    "  gl_Position = float4((aPos.x * (1.0 / 320.0) - 1.0) * XSCALE * w, (1.0 - aPos.y * (1.0 / 240.0)) * w, d * w, w);\n"   /* 4:3 centred: XSCALE = 725/960 (also in widescreen since build 192), filled in by gpu_init */
    "  vUV = aUV; vCol = aCol.zyxw; vOff = aOff.zyxw;\n"
    "}\n";
/* uMode: x = texture/shading instruction (-1 untextured, 0 decal, 1 modulate, 2 decal alpha, 3 modulate alpha),
   y = use vertex alpha, z = ignore texture alpha, w = punch-through alpha reference (-1: no alpha test); uOff: offset colour on */
/* One fragment program per texture instruction (and a second set with the punch-through alpha test), with no branches: in the old
   single program the texture read sat inside "if", which the Vita's GPU cannot fetch ahead of the shader, so every textured pixel
   waited on its read. That cost showed up when many large see-through layers were stacked (the cage explosion smoke). */
static const char gpu_fs_head[] =
    "uniform float4 uMode;\n"
    "uniform float uOff;\n"
    "uniform sampler2D tex;\n"
    "float4 main(float2 vUV : TEXCOORD0, float4 vCol : TEXCOORD1, float4 vOff : TEXCOORD2) {\n"
    "  float4 base = float4(vCol.rgb, lerp(1.0, vCol.a, uMode.y));\n";
static const char gpu_fs_tex[] = "  float4 t = tex2D(tex, vUV);\n  t.a = max(t.a, uMode.z);\n";
static const char *const gpu_fs_body[5] = {
    "  float4 c = base;\n",                                                     /* untextured */
    "  float4 c = t;\n",                                                        /* decal */
    "  float4 c = float4(t.rgb * base.rgb, t.a);\n",                            /* modulate */
    "  float4 c = float4(lerp(base.rgb, t.rgb, t.a), base.a);\n",               /* decal alpha */
    "  float4 c = t * base;\n" };                                               /* modulate alpha */
#define GPU_FS_TAIL "  c.rgb += vOff.rgb * uOff;\n  return c;\n}\n"
static const char gpu_fs_tail[] = GPU_FS_TAIL;
static const char gpu_fs_pt_tail[] = "  c.rgb += vOff.rgb * uOff;\n  if (c.a < uMode.w) discard;\n  return c;\n}\n";

static int gpu_conv_slow;   /* build 131: 1 = the per-texel palette loop (comparison) */
extern int g_log_verbose;   /* build 224: the periodic statistics only with ux0:data/wpd/debug_log.txt */
#define VLOG(...) do { if (g_log_verbose) fprintf(stderr, __VA_ARGS__); } while (0)
static int gpu_ready, gpu_dbg;   /* gpu_dbg (ux0:data/wpd/gpu_debug.txt): 1 no depth test, 2 solid red, 4 no textures, 8 no blending, 16 blue clear, 32 swizzled textures, 64 old palette conversion, 128 build 134 draw grouping (off by default since build 135), 256 qsort, 512 three-pass ordering, 1024 no split 16-bit tables */
static uint64_t gpu_t_build, gpu_t_swap, gpu_t_tex, gpu_t_draws; static unsigned gpu_t_n;
typedef struct { uint32_t isp, tsp, tcw; uint8_t list, flags; } GpuSt;   /* build 136: what the draw loop reads of a triangle */
static uint64_t gpu_t_sort, gpu_t_copy, gpu_t_vbo, gpu_t_ntr, gpu_t_ntl;   /* build 135: drawing-thread split (us) and triangles (all / translucent) */   /* timing of the drawing thread (us) */
static GLuint gpu_progs[10], gpu_prog; static GLint gpu_u_modes[10], gpu_u_offs[10], gpu_u_mode, gpu_u_off;   /* index: punch-through * 5 + texture instruction + 1 */
static void gpu_use(int k) { gpu_prog = gpu_progs[k]; gpu_u_mode = gpu_u_modes[k]; gpu_u_off = gpu_u_offs[k]; glUseProgram(gpu_prog); }
static unsigned gpu_frames;

static GLuint gpu_shader(GLenum type, const char *src) {
    GLuint s = glCreateShader(type); GLint len = (GLint)strlen(src);
    glShaderSource(s, 1, &src, &len); glCompileShader(s);
    GLint ok = 0; glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) { char log[1024] = {0}; glGetShaderInfoLog(s, sizeof log, NULL, log); printf("  GPU: shader compile failed: %s\n", log); fprintf(stderr, "GPU shader compile failed: %s\n", log); }
    return s;
}
static void gpu_init(void) {
    vglInitExtended(0, GPU_SCREEN_W, GPU_SCREEN_H, 0x800000, SCE_GXM_MULTISAMPLE_NONE);
    vglWaitVblankStart(GL_FALSE);   /* the game paces itself at 60 Hz; flips still happen at the next refresh (no tearing), the drawing thread just does not wait for it */
    static char vsrc[2048]; { const char *k = strstr(gpu_vs, "XSCALE"); size_t pre = (size_t)(k - gpu_vs);
        snprintf(vsrc, sizeof vsrc, "%.*s%.6f%s", (int)pre, gpu_vs, 725.0 / GPU_SCREEN_W, k + 6); }   /* build 192: the same 4:3 scale in widescreen too: 2D keeps its shape; the game's 16:9 code widens the 3D, and what it draws past the 640-wide picture shows in the side areas (as Flycast with the widescreen cheat) */
    GLuint vs = gpu_shader(GL_CG_VERTEX_SHADER_EXT, vsrc);   /* CG source (plain GL_*_SHADER means GLSL in vitaGL) */
    for (int k = 0; k < 10; k++) {
        static char src[4096]; snprintf(src, sizeof src, "%s%s%s%s", gpu_fs_head, k % 5 ? gpu_fs_tex : "", gpu_fs_body[k % 5], k >= 5 ? gpu_fs_pt_tail : gpu_fs_tail);
        GLuint fs = gpu_shader(GL_CG_FRAGMENT_SHADER_EXT, src);
        GLuint pr = glCreateProgram(); glAttachShader(pr, vs); glAttachShader(pr, fs);
        glBindAttribLocation(pr, 0, "aPos"); glBindAttribLocation(pr, 1, "aUV");
        glBindAttribLocation(pr, 2, "aCol"); glBindAttribLocation(pr, 3, "aOff");
        glLinkProgram(pr);
        { GLint ok = 0; glGetProgramiv(pr, GL_LINK_STATUS, &ok); if (!ok) { char log[1024] = {0}; glGetProgramInfoLog(pr, sizeof log, NULL, log); fprintf(stderr, "GPU: program link failed: %s\n", log); } }
        gpu_progs[k] = pr; gpu_use(k);
        gpu_u_modes[k] = glGetUniformLocation(pr, "uMode"); gpu_u_offs[k] = glGetUniformLocation(pr, "uOff"); gpu_u_mode = gpu_u_modes[k]; gpu_u_off = gpu_u_offs[k];
        glUniform1i(glGetUniformLocation(pr, "tex"), 0);
    }
    gpu_use(0);
    glEnableVertexAttribArray(0); glEnableVertexAttribArray(1); glEnableVertexAttribArray(2); glEnableVertexAttribArray(3);
    glDisable(GL_CULL_FACE);
    glClearColor(0, 0, 0, 1); glClearDepthf(0.0f);
    { FILE *f = fopen("ux0:data/wpd/gpu_debug.txt", "r"); if (f) { if (fscanf(f, "%d", &gpu_dbg) != 1) gpu_dbg = 0; fclose(f); } }
    if (gpu_dbg & 16) glClearColor(0.0f, 0.0f, 0.3f, 1.0f);
    gpu_conv_slow = (gpu_dbg & 64) != 0;   /* build 131: 64 = per-texel palette conversion (for comparison) */
    fprintf(stderr, "GPU: debug flags %d\n", gpu_dbg);
    gpu_ready = 1;
    fprintf(stderr, "GPU: vitaGL ready, game picture 725x%d centred, %s\n", GPU_SCREEN_H, g_widescreen ? "widescreen: drawing allowed across the full 960 width" : "4:3 with black bars");
}

/* ---- texture cache ---- */
typedef struct { uint32_t tcw, tsz, pal, gen, data; uint32_t page0, page1; GLuint id; unsigned used, checked; uint32_t par; SceGxmTexture *gx; int ps; } GpuTex;   /* build 229: gx/ps = GPU palette texture (ps: palette slot, -1 none) */   /* checked: frame of the last validation; par: filter/clamp/flip bits applied */   /* data: hash of the source bytes */
#define GPU_TEX_SLOTS 4096
static GpuTex gpu_tex[GPU_TEX_SLOTS];
static unsigned gpu_tex_count; static unsigned long gpu_tex_converted, gpu_tex_checked;
static uint32_t *gpu_tex_buf;                             /* conversion buffer, up to 1024 x 1024 */
static uint32_t gpu_pal_memo[68], gpu_pal_memo_fr[68]; static const uint8_t *gpu_pal_memo_sys[68];   /* build 132: per frame (one palette snapshot per frame), hash of each 16-entry bank / 256-entry group */
static uint32_t gpu_pal_hash(uint32_t tcw) {             /* palette formats: hash of the 16 / 256 entries in use */
    int fmt = (tcw >> 27) & 7; if (fmt != 5 && fmt != 6) return 0;
    unsigned sel = (tcw >> 21) & 63, first = fmt == 5 ? sel * 16 : (sel & 0x30) * 16, n = fmt == 5 ? 16 : 256;
    unsigned mk = fmt == 5 ? sel : 64u + (sel >> 4);
    if (!gpu_conv_slow && gpu_pal_memo_fr[mk] == gpu_frames + 1u && gpu_pal_memo_sys[mk] == (const uint8_t *)tsys) return gpu_pal_memo[mk];
    uint32_t h = 2166136261u; for (unsigned i = 0; i < n; i++) h = (h ^ pal_color(first + i)) * 16777619u;
    gpu_pal_memo[mk] = h; gpu_pal_memo_fr[mk] = gpu_frames + 1u; gpu_pal_memo_sys[mk] = (const uint8_t *)tsys; return h;
}
static uint32_t gpu_tex_pages_gen(uint32_t p0, uint32_t p1) {
    uint32_t g = 0; for (uint32_t p = p0; p <= p1 && p < 2048; p++) if (tgen[p] > g) g = tgen[p]; return g;
}

/* fast conversion for the common formats (16-bit ARGB1555 / RGB565 / ARGB4444, twiddled or not, and 4/8-bit palette textures):
   twiddle tables instead of per-bit address building; anything else (VQ, YUV) goes through texel(). Output: R,G,B,A bytes. */
static uint32_t gpu_tw_x[1024], gpu_tw_y[1024];
static inline uint32_t gpu_rgba(uint32_t argb) { return (argb & 0xFF00FF00u) | ((argb >> 16) & 0xFFu) | ((argb & 0xFFu) << 16); }
static inline uint32_t gpu_c16(uint16_t p, int fmt) {
    uint32_t a, r, g, b;
    if (fmt == 0) { a = (p & 0x8000) ? 255 : 0; r = (p >> 10) & 31; g = (p >> 5) & 31; b = p & 31; r = (r << 3) | (r >> 2); g = (g << 3) | (g >> 2); b = (b << 3) | (b >> 2); }
    else if (fmt == 1) { a = 255; r = (p >> 11) & 31; g = (p >> 5) & 63; b = p & 31; r = (r << 3) | (r >> 2); g = (g << 2) | (g >> 4); b = (b << 3) | (b >> 2); }
    else { a = ((p >> 12) & 15) * 17; r = ((p >> 8) & 15) * 17; g = ((p >> 4) & 15) * 17; b = (p & 15) * 17; }
    return (a << 24) | (b << 16) | (g << 8) | r;
}
static uint64_t gpu_t_hash, gpu_t_conv, gpu_t_up; static unsigned long gpu_cv_n[8], gpu_cv_tx[8];
static unsigned long gpu_rm_n[3]; static uint64_t gpu_rm_us[3]; static unsigned gpu_rm_slow;   /* build 167: texture remakes by reason (0 new, 1 palette only, 2 pixels) */   /* texture work split (us), conversions and texels by format */
static int gpu_convert_fast(uint32_t tcw, uint32_t tsp, unsigned w, unsigned h, uint32_t *out) {
    int fmt = (tcw >> 27) & 7, vq = (tcw >> 30) & 1, mip = (tcw >> 31) & 1, nontw = (tcw >> 26) & 1;
    if (fmt == 3 || w > 1024 || h > 1024) return 0;   /* YUV only through texel(); VQ and the reserved format 7 (read like 4444, as texel() does) are handled here */
    if (!gpu_tw_x[1]) for (unsigned i = 0; i < 1024; i++) { uint32_t a = 0, b = 0;
        for (int k = 0; k < 10; k++) { a |= ((i >> k) & 1u) << (2 * k + 1); b |= ((i >> k) & 1u) << (2 * k); }
        gpu_tw_x[i] = a; gpu_tw_y[i] = b; }
    uint32_t base = (tcw & 0x1FFFFFu) * 8u;
    unsigned lg = 0; while ((8u << lg) < w) lg++;
    if (fmt == 5 || fmt == 6) {                                  /* palette: always twiddled */
        static const uint32_t mt[] = { 0x3, 0x4, 0x8, 0x18, 0x58, 0x158, 0x558, 0x1558, 0x5558, 0x15558, 0x55558 };
        if (mip) { uint32_t o = mt[lg + 3 < 11 ? lg + 3 : 10]; base += (fmt == 6) ? o : o / 2; }
        unsigned sel = (tcw >> 21) & 63, first = fmt == 5 ? sel * 16 : (sel & 0x30) * 16, n = fmt == 5 ? 16 : 256;
        uint32_t pal[256]; for (unsigned i = 0; i < n; i++) pal[i] = gpu_rgba(pal_color(first + i));
        if (!gpu_conv_slow) {   /* build 131: 4x4 blocks (16 consecutive twiddled texels) - same texels from the same bytes as the loop below */
            /* build 132: output offsets of the 16 texels of a block computed once; a block that does not wrap at the end of
               texture memory is read through a plain pointer (the masked index gives the same bytes) */
            unsigned off[16]; for (unsigned i = 0; i < 16; i++) off[i] = ((i & 1u) | (((i >> 2) & 1u) << 1)) * w + (((i >> 1) & 1u) | (((i >> 3) & 1u) << 1));
            if (fmt == 5) {
                uint32_t p2[256][2]; for (unsigned b = 0; b < 256; b++) { p2[b][0] = pal[b & 15]; p2[b][1] = pal[b >> 4]; }
                for (unsigned by = 0; by < h; by += 4) { uint32_t ty = gpu_tw_y[by]; uint32_t *orow = out + by * w;
                    for (unsigned bx = 0; bx < w; bx += 4) {
                        uint32_t s = (base + (gpu_tw_x[bx] | ty) / 2u) & 0x7FFFFFu; uint32_t *o = orow + bx; uint8_t sb[8];
                        if (s <= 0x800000u - 8u) memcpy(sb, tvram + s, 8); else for (unsigned j = 0; j < 8; j++) sb[j] = tvram[(s + j) & 0x7FFFFF];
                        const uint32_t *pp;
                        pp = p2[sb[0]]; o[off[0]] = pp[0]; o[off[1]] = pp[1];   pp = p2[sb[1]]; o[off[2]] = pp[0]; o[off[3]] = pp[1];
                        pp = p2[sb[2]]; o[off[4]] = pp[0]; o[off[5]] = pp[1];   pp = p2[sb[3]]; o[off[6]] = pp[0]; o[off[7]] = pp[1];
                        pp = p2[sb[4]]; o[off[8]] = pp[0]; o[off[9]] = pp[1];   pp = p2[sb[5]]; o[off[10]] = pp[0]; o[off[11]] = pp[1];
                        pp = p2[sb[6]]; o[off[12]] = pp[0]; o[off[13]] = pp[1]; pp = p2[sb[7]]; o[off[14]] = pp[0]; o[off[15]] = pp[1];
                    } }
            } else {
                for (unsigned by = 0; by < h; by += 4) { uint32_t ty = gpu_tw_y[by]; uint32_t *orow = out + by * w;
                    for (unsigned bx = 0; bx < w; bx += 4) {
                        uint32_t s = (base + (gpu_tw_x[bx] | ty)) & 0x7FFFFFu; uint32_t *o = orow + bx; uint8_t sb[16];
                        if (s <= 0x800000u - 16u) memcpy(sb, tvram + s, 16); else for (unsigned j = 0; j < 16; j++) sb[j] = tvram[(s + j) & 0x7FFFFF];
                        o[off[0]] = pal[sb[0]];   o[off[1]] = pal[sb[1]];   o[off[2]] = pal[sb[2]];   o[off[3]] = pal[sb[3]];
                        o[off[4]] = pal[sb[4]];   o[off[5]] = pal[sb[5]];   o[off[6]] = pal[sb[6]];   o[off[7]] = pal[sb[7]];
                        o[off[8]] = pal[sb[8]];   o[off[9]] = pal[sb[9]];   o[off[10]] = pal[sb[10]]; o[off[11]] = pal[sb[11]];
                        o[off[12]] = pal[sb[12]]; o[off[13]] = pal[sb[13]]; o[off[14]] = pal[sb[14]]; o[off[15]] = pal[sb[15]];
                    } }
            }
            return 1;
        }
        for (unsigned y = 0; y < h; y++) for (unsigned x = 0; x < w; x++) {
            uint32_t t = gpu_tw_x[x] | gpu_tw_y[y];
            if (fmt == 5) { uint8_t b = tvram[(base + t / 2) & 0x7FFFFF]; out[y * w + x] = pal[(t & 1) ? (b >> 4) : (b & 15)]; }
            else out[y * w + x] = pal[tvram[(base + t) & 0x7FFFFF]];
        }
        return 1;
    }
    if (vq) {   /* VQ: 256-entry codebook of 2x2 texel blocks (8 bytes each), then one twiddled index byte per block - exactly texel()'s VQ path.
                   Was converted texel by texel: the wrestler/arena textures of a match start took the drawing thread 1-2 s (the "freezes"). */
        uint32_t book = base, idxbase = base + 2048u;
        if (mip) { uint32_t off = 0; for (unsigned m = 1; m < w; m <<= 1) off += (m < 2 ? 1u : (m / 2u) * (m / 2u)); idxbase += off; }
        for (unsigned by = 0; by < h / 2u; by++) for (unsigned bx = 0; bx < w / 2u; bx++) {
            uint8_t code = tvram[(idxbase + (gpu_tw_x[bx] | gpu_tw_y[by])) & 0x7FFFFF];
            const uint8_t *cb = tvram + ((book + code * 8u) & 0x7FFFF8u);
            uint16_t p[4]; memcpy(p, cb, 8);                                   /* order: (0,0) (0,1) (1,0) (1,1) */
            uint32_t *o = out + (2u * by) * w + 2u * bx;
            o[0] = gpu_c16(p[0], fmt); o[w] = gpu_c16(p[1], fmt); o[1] = gpu_c16(p[2], fmt); o[w + 1] = gpu_c16(p[3], fmt);
        }
        return 1;
    }
    if (mip) { static const uint32_t moff[] = { 0x6, 0x8, 0x10, 0x30, 0xB0, 0x2B0, 0xAB0, 0x2AB0, 0xAAB0, 0x2AAB0, 0xAAAB0 }; base += moff[lg + 3 < 11 ? lg + 3 : 10]; }
    if (!gpu_conv_slow) {   /* build 136: 16-bit texels through a 65536-entry table per colour format (the table holds gpu_c16 of every
                               value) and, twiddled, in 4x4 blocks of 16 consecutive texels (32 bytes); same texels from the same bytes */
        static uint32_t *lut[3]; int li = fmt == 0 ? 0 : fmt == 1 ? 1 : 2;
        /* build 137: two 256-entry tables (low byte, high byte) whose OR is gpu_c16 - each colour channel's bits come from one byte
           or from disjoint bits of both; checked against gpu_c16 for all 65536 values when built (the 256 KB table missed the cache) */
        static uint32_t tl[3][256], th[3][256]; static int8_t tok[3];
        if (!tok[li]) { for (unsigned v = 0; v < 256; v++) { tl[li][v] = gpu_c16((uint16_t)v, fmt); th[li][v] = gpu_c16((uint16_t)(v << 8), fmt); }
            tok[li] = 1; for (uint32_t v = 0; v < 65536u; v++) if ((tl[li][v & 255u] | th[li][v >> 8]) != gpu_c16((uint16_t)v, fmt)) { tok[li] = -1; break; } }
        if (tok[li] > 0 && !(gpu_dbg & 1024)) {
            const uint32_t *TL = tl[li], *TH = th[li];
            if (nontw) {
                for (unsigned y = 0; y < h; y++) { uint32_t r = (base + 2u * (y * w)) & 0x7FFFFEu; uint32_t *o = out + y * w;
                    if (r + 2u * w <= 0x800000u) { const uint8_t *q = tvram + r; for (unsigned x = 0; x < w; x++) o[x] = TL[q[2u * x]] | TH[q[2u * x + 1u]]; }
                    else for (unsigned x = 0; x < w; x++) { const uint8_t *q = tvram + ((base + 2u * (y * w + x)) & 0x7FFFFE); o[x] = TL[q[0]] | TH[q[1]]; } }
            } else {
                unsigned off[16]; for (unsigned i = 0; i < 16; i++) off[i] = ((i & 1u) | (((i >> 2) & 1u) << 1)) * w + (((i >> 1) & 1u) | (((i >> 3) & 1u) << 1));
                for (unsigned by = 0; by < h; by += 4) { uint32_t ty = gpu_tw_y[by]; uint32_t *orow = out + by * w;
                    for (unsigned bx = 0; bx < w; bx += 4) {
                        uint32_t sa = (base + 2u * (gpu_tw_x[bx] | ty)) & 0x7FFFFEu; uint32_t *o = orow + bx; uint8_t sb[32];
                        if (sa <= 0x800000u - 32u) memcpy(sb, tvram + sa, 32); else for (unsigned j = 0; j < 16; j++) memcpy(&sb[2 * j], tvram + ((sa + 2u * j) & 0x7FFFFE), 2);
                        for (unsigned i = 0; i < 16; i++) o[off[i]] = TL[sb[2 * i]] | TH[sb[2 * i + 1]];
                    } }
            }
            return 1;
        }
        if (!lut[li]) { lut[li] = (uint32_t *)malloc(65536u * 4u); if (lut[li]) for (uint32_t v = 0; v < 65536u; v++) lut[li][v] = gpu_c16((uint16_t)v, fmt); }
        const uint32_t *L = lut[li];
        if (L) {
            if (nontw) {
                for (unsigned y = 0; y < h; y++) { uint32_t r = (base + 2u * (y * w)) & 0x7FFFFEu; uint32_t *o = out + y * w;
                    if (r + 2u * w <= 0x800000u) { const uint8_t *q = tvram + r; for (unsigned x = 0; x < w; x++) { uint16_t p; memcpy(&p, q + 2u * x, 2); o[x] = L[p]; } }
                    else for (unsigned x = 0; x < w; x++) { uint16_t p; memcpy(&p, tvram + ((base + 2u * (y * w + x)) & 0x7FFFFE), 2); o[x] = L[p]; } }
            } else {
                unsigned off[16]; for (unsigned i = 0; i < 16; i++) off[i] = ((i & 1u) | (((i >> 2) & 1u) << 1)) * w + (((i >> 1) & 1u) | (((i >> 3) & 1u) << 1));
                for (unsigned by = 0; by < h; by += 4) { uint32_t ty = gpu_tw_y[by]; uint32_t *orow = out + by * w;
                    for (unsigned bx = 0; bx < w; bx += 4) {
                        uint32_t sa = (base + 2u * (gpu_tw_x[bx] | ty)) & 0x7FFFFEu; uint32_t *o = orow + bx; uint16_t sb[16];
                        if (sa <= 0x800000u - 32u) memcpy(sb, tvram + sa, 32); else for (unsigned j = 0; j < 16; j++) memcpy(&sb[j], tvram + ((sa + 2u * j) & 0x7FFFFE), 2);
                        for (unsigned i = 0; i < 16; i++) o[off[i]] = L[sb[i]];
                    } }
            }
            return 1;
        }
    }
    for (unsigned y = 0; y < h; y++) for (unsigned x = 0; x < w; x++) {
        uint32_t o = nontw ? base + 2u * (y * w + x) : base + 2u * (gpu_tw_x[x] | gpu_tw_y[y]);
        uint16_t p; memcpy(&p, tvram + (o & 0x7FFFFE), 2);
        out[y * w + x] = gpu_c16(p, fmt);
    }
    return 1;
}
static GpuTex *gpu_texture_(uint32_t tcw, uint32_t tsp);
static unsigned long gpu_tex_swizzled; static uint32_t *gpu_tex_swz;
static inline uint32_t gpu_part1by1(uint32_t x) { x &= 0xFFFFu; x = (x ^ (x << 8)) & 0x00FF00FFu; x = (x ^ (x << 4)) & 0x0F0F0F0Fu;
    x = (x ^ (x << 2)) & 0x33333333u; x = (x ^ (x << 1)) & 0x55555555u; return x; }
/* build 229: palette textures (formats 5 and 6) on the GPU's own palette hardware. The texture holds the 8-bit colour numbers
   (P8, 1 byte per texel; 4-bit textures are widened to 8) and points at a 256-entry palette in GPU memory, so the GPU looks the
   colours up itself. Was: every texel expanded to 32-bit colour on the drawing thread and uploaded at 4 bytes per texel - the
   Spike Dome streams ~5 wrestler textures per frame through the same slots (8.9 ms per frame). A palette-only change now just
   points the texture at another palette. gpu_debug.txt bit 2048 = the old path. Palettes live in a fixed pool of slots keyed by
   (bank, contents); a slot is reused only when no texture has drawn with it for GPU_PAL_AGE frames. */
#define GPU_PAL_SLOTS 256
#define GPU_PAL_AGE 6u
typedef struct { uint32_t key; unsigned used; uint32_t *mem; } GpuPal;
static GpuPal gpu_pal[GPU_PAL_SLOTS];
static unsigned gpu_pal_made, gpu_pal_tex, gpu_pal_relink, gpu_pal_full;
static uint8_t *gpu_idx_buf;
static uint32_t gpu_pal_key(uint32_t tcw, uint32_t pal) {
    int fmt = (tcw >> 27) & 7; unsigned sel = (tcw >> 21) & 63; unsigned mk = fmt == 5 ? sel : 64u + (sel >> 4);
    return (pal ^ (mk * 0x9E3779B1u)) | 1u;   /* never 0 (0 = free slot) */
}
static int gpu_pal_get(uint32_t tcw, uint32_t key) {    /* slot holding this palette, made if needed; -1 when the pool is busy */
    unsigned h = key % GPU_PAL_SLOTS; int victim = -1; unsigned vage = 0;
    for (unsigned k = 0; k < GPU_PAL_SLOTS; k++) {
        GpuPal *p = &gpu_pal[(h + k) % GPU_PAL_SLOTS];
        if (p->key == key && p->mem) { p->used = gpu_frames; return (int)((h + k) % GPU_PAL_SLOTS); }
        unsigned age = p->key ? gpu_frames - p->used : 0xFFFFFFFFu;
        if ((!p->key || age >= GPU_PAL_AGE) && age > vage) { vage = age; victim = (int)((h + k) % GPU_PAL_SLOTS); }
    }
    if (victim < 0) { gpu_pal_full++; return -1; }
    GpuPal *p = &gpu_pal[victim];
    if (!p->mem) { p->mem = (uint32_t *)vglMemalign(SCE_GXM_PALETTE_ALIGNMENT, 256 * 4); if (!p->mem) { gpu_pal_full++; return -1; } }
    int fmt = (tcw >> 27) & 7; unsigned sel = (tcw >> 21) & 63, first = fmt == 5 ? sel * 16 : (sel & 0x30) * 16, n = fmt == 5 ? 16 : 256;
    uint32_t tmp[256]; for (unsigned i = 0; i < 256; i++) tmp[i] = i < n ? gpu_rgba(pal_color(first + i)) : 0;
    memcpy(p->mem, tmp, sizeof tmp);   /* one linear write into GPU memory */
    p->key = key; p->used = gpu_frames; gpu_pal_made++;
    return victim;
}
static void gpu_convert_idx(uint32_t tcw, unsigned w, unsigned h, uint8_t *out) {   /* same texels from the same bytes as gpu_convert_fast's palette loops */
    if (!gpu_tw_x[1]) for (unsigned i = 0; i < 1024; i++) { uint32_t a = 0, b = 0;
        for (int k = 0; k < 10; k++) { a |= ((i >> k) & 1u) << (2 * k + 1); b |= ((i >> k) & 1u) << (2 * k); }
        gpu_tw_x[i] = a; gpu_tw_y[i] = b; }
    int fmt = (tcw >> 27) & 7, mip = (tcw >> 31) & 1;
    uint32_t base = (tcw & 0x1FFFFFu) * 8u;
    unsigned lg = 0; while ((8u << lg) < w) lg++;
    static const uint32_t mt[] = { 0x3, 0x4, 0x8, 0x18, 0x58, 0x158, 0x558, 0x1558, 0x5558, 0x15558, 0x55558 };
    if (mip) { uint32_t o = mt[lg + 3 < 11 ? lg + 3 : 10]; base += (fmt == 6) ? o : o / 2; }
    unsigned off[16]; for (unsigned i = 0; i < 16; i++) off[i] = ((i & 1u) | (((i >> 2) & 1u) << 1)) * w + (((i >> 1) & 1u) | (((i >> 3) & 1u) << 1));
    for (unsigned by = 0; by < h; by += 4) { uint32_t ty = gpu_tw_y[by]; uint8_t *orow = out + by * w;
        for (unsigned bx = 0; bx < w; bx += 4) { uint8_t *o = orow + bx;
            if (fmt == 6) {
                uint32_t s = (base + (gpu_tw_x[bx] | ty)) & 0x7FFFFFu; uint8_t sb[16];
                if (s <= 0x800000u - 16u) memcpy(sb, tvram + s, 16); else for (unsigned j = 0; j < 16; j++) sb[j] = tvram[(s + j) & 0x7FFFFF];
                for (unsigned j = 0; j < 16; j++) o[off[j]] = sb[j];
            } else {
                uint32_t s = (base + (gpu_tw_x[bx] | ty) / 2u) & 0x7FFFFFu; uint8_t sb[8];
                if (s <= 0x800000u - 8u) memcpy(sb, tvram + s, 8); else for (unsigned j = 0; j < 8; j++) sb[j] = tvram[(s + j) & 0x7FFFFF];
                for (unsigned j = 0; j < 8; j++) { o[off[2 * j]] = sb[j] & 15; o[off[2 * j + 1]] = sb[j] >> 4; }
            }
        } }
}
static GpuTex *gpu_texture_entry(uint32_t tcw, uint32_t tsp) { uint64_t t = sceKernelGetProcessTimeWide(); GpuTex *e = gpu_texture_(tcw, tsp); gpu_t_tex += sceKernelGetProcessTimeWide() - t; return e; }
static GLuint gpu_texture(uint32_t tcw, uint32_t tsp) { GpuTex *e = gpu_texture_entry(tcw, tsp); return e ? e->id : 0; }
static GpuTex *gpu_texture_(uint32_t tcw, uint32_t tsp) {
    { extern volatile uint32_t g_gpu_sub, g_gpu_prog; g_gpu_sub = 1; g_gpu_prog++; }
    uint32_t tsz = tsp & 0x3F;
    unsigned w = 8u << ((tsp >> 3) & 7), h = 8u << (tsp & 7);
    uint32_t base = (tcw & 0x1FFFFFu) * 8u, bytes = w * h * 2u;
    int fmt = (tcw >> 27) & 7, mip = (tcw >> 31) & 1, vq = (tcw >> 30) & 1;
    if (vq) bytes = 2048u + w * h / 4u; else if (fmt == 5) bytes = w * h / 2u; else if (fmt == 6) bytes = w * h;
    if (mip) bytes = bytes * 4u / 3u + 64u;
    uint32_t page0 = base >> 12, page1 = (base + bytes - 1u) >> 12;
    uint32_t hsh = (tcw * 2654435761u) ^ (tsz * 40503u);
    GpuTex *e = NULL;
    for (unsigned k = 0; k < GPU_TEX_SLOTS; k++) {
        GpuTex *s = &gpu_tex[(hsh + k) & (GPU_TEX_SLOTS - 1)];
        if (s->id && s->tcw == tcw && s->tsz == tsz) { e = s; break; }
        if (!s->id) { e = s; break; }
    }
    if (!e) return 0;                                    /* cache full: draw untextured (flushed every frame when too full) */
    if (e->id && e->checked == gpu_frames) return e;     /* already validated this frame */
    uint32_t pal = gpu_pal_hash(tcw);
    uint32_t gen = gpu_tex_pages_gen(page0, page1);
    if (e->id && e->ps >= 0 && e->pal != pal) {          /* build 229: GPU palette texture, palette changed: the pixels may still be the same */
        int ps = gpu_pal_get(tcw, gpu_pal_key(tcw, pal));
        if (ps >= 0) { sceGxmTextureSetPalette(e->gx, gpu_pal[ps].mem); e->ps = ps; e->pal = pal; gpu_pal_relink++; }
        else { glDeleteTextures(1, &e->id); e->id = 0; gpu_tex_count--; }   /* pool busy: remake below the old way */
    }
    if (e->id && e->pal == pal && e->gen >= gen) {
        if (e->ps >= 0) { GpuPal *pp = &gpu_pal[e->ps]; if (pp->key == gpu_pal_key(tcw, pal)) pp->used = gpu_frames; else { e->pal = ~pal; return gpu_texture_(tcw, tsp); } }
        e->used = e->checked = gpu_frames; return e; }
    /* pages written since: often a neighbour changed, not this texture - compare the bytes before converting again */
    uint64_t th0_ = sceKernelGetProcessTimeWide();
    uint32_t data = 2166136261u; { const uint32_t *q = (const uint32_t *)(tvram + (base & 0x7FFFFCu)); uint32_t nw = bytes / 4u;
        if ((base & 0x7FFFFCu) + nw * 4u > 0x800000u) nw = (0x800000u - (base & 0x7FFFFCu)) / 4u;
        /* build 131: four independent lanes (was one serial chain: one multiply latency per word) */
        uint32_t d1 = 0x01000193u ^ nw, d2 = 0x85EBCA6Bu, d3 = 0xC2B2AE35u, i = 0;
        for (; i + 4u <= nw; i += 4u) { data = (data ^ q[i]) * 16777619u; d1 = (d1 ^ q[i + 1]) * 0x9E3779B1u; d2 = (d2 ^ q[i + 2]) * 0x85EBCA77u; d3 = (d3 ^ q[i + 3]) * 0x27D4EB2Fu; }
        for (; i < nw; i++) data = (data ^ q[i]) * 16777619u;
        data ^= (d1 ^ (d1 >> 15)) * 0x2545F491u; data = (data ^ (data >> 13)) * 16777619u; data ^= (d2 ^ (d2 >> 16)) * 0x6C8E9CF5u;
        data = (data ^ (data >> 15)) * 0x85EBCA6Bu; data ^= (d3 ^ (d3 >> 13)) * 0x9E3779B1u; }
    gpu_t_hash += sceKernelGetProcessTimeWide() - th0_;
    gpu_tex_checked++;
    if (e->id && e->pal == pal && e->data == data) {
        if (e->ps >= 0) { GpuPal *pp = &gpu_pal[e->ps]; if (pp->key == gpu_pal_key(tcw, pal)) pp->used = gpu_frames; else { glDeleteTextures(1, &e->id); e->id = 0; gpu_tex_count--; goto remake; } }
        e->gen = gen; e->used = e->checked = gpu_frames; return e; }
remake:;
    int why_ = !e->id ? 0 : (e->data == data ? 1 : 2);   /* build 167 */
    if (!gpu_tex_buf) gpu_tex_buf = (uint32_t *)malloc(1024 * 1024 * 4);
    { extern volatile uint32_t g_gpu_sub, g_gpu_where_tcw; g_gpu_sub = 2; g_gpu_where_tcw = tcw; }   /* converting */
    uint64_t tc0_ = sceKernelGetProcessTimeWide();
    int ps_ = -1;
    if ((fmt == 5 || fmt == 6) && !(gpu_dbg & 2048) && !gpu_conv_slow && w <= 1024 && h <= 1024) ps_ = gpu_pal_get(tcw, gpu_pal_key(tcw, pal));
    if (ps_ >= 0) {
        if (!gpu_idx_buf) gpu_idx_buf = (uint8_t *)malloc(1024 * 1024);
        gpu_convert_idx(tcw, w, h, gpu_idx_buf);
        uint64_t tc1_ = sceKernelGetProcessTimeWide(); gpu_t_conv += tc1_ - tc0_; gpu_cv_n[fmt]++; gpu_cv_tx[fmt] += w * h;
        if (!e->id) { glGenTextures(1, &e->id); gpu_tex_count++; }
        glBindTexture(GL_TEXTURE_2D, e->id);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_LUMINANCE, (GLsizei)w, (GLsizei)h, 0, GL_LUMINANCE, GL_UNSIGNED_BYTE, gpu_idx_buf);
        SceGxmTexture *gx = vglGetGxmTexture(GL_TEXTURE_2D);
        sceGxmTextureSetFormat(gx, SCE_GXM_TEXTURE_FORMAT_P8_ABGR);
        sceGxmTextureSetPalette(gx, gpu_pal[ps_].mem);
        uint64_t tu_ = sceKernelGetProcessTimeWide(); gpu_t_up += tu_ - tc1_; gpu_rm_n[why_]++; gpu_rm_us[why_] += tu_ - th0_;
        e->tcw = tcw; e->tsz = tsz; e->pal = pal; e->gen = gen; e->data = data; e->page0 = page0; e->page1 = page1; e->used = e->checked = gpu_frames; e->par = 0xFFFFFFFFu;
        e->gx = gx; e->ps = ps_; gpu_pal_tex++; gpu_tex_converted++;
        return e;
    }
    e->ps = -1; e->gx = NULL;
    if (!gpu_convert_fast(tcw, tsp, w, h, gpu_tex_buf))
        for (unsigned y = 0; y < h; y++) for (unsigned x = 0; x < w; x++) gpu_tex_buf[y * w + x] = gpu_rgba(texel(tcw, tsp, (int)x, (int)y));
    uint64_t tc1_ = sceKernelGetProcessTimeWide(); gpu_t_conv += tc1_ - tc0_; gpu_cv_n[fmt]++; gpu_cv_tx[fmt] += w * h;
    if (tc1_ - tc0_ > 2000) { static unsigned nbig; if (nbig++ < 40) fprintf(stderr, "  big texture conversion frame %u: tcw %08X %ux%u fmt %d vq %d mip %d, %.1f ms\n", gpu_frames, tcw, w, h, fmt, (int)((tcw >> 30) & 1), (int)((tcw >> 31) & 1), (tc1_ - tc0_) / 1000.0); }
    if (!e->id) { glGenTextures(1, &e->id); gpu_tex_count++; }
    glBindTexture(GL_TEXTURE_2D, e->id);
    int swz = w == h && w >= 8u && (gpu_dbg & 32);   /* off by default since build 77: it cost 10-30 ms per large texture and the explosion GPU cost was gone with the branch-free shaders (build 76 log) */
    if (swz) {   /* reorder in ordinary (cached) memory first: scattered writes straight into GPU memory cost ~15 ms per big texture */
        if (!gpu_tex_swz) gpu_tex_swz = (uint32_t *)malloc(1024 * 1024 * 4);
        for (unsigned y = 0; y < h; y++) { uint32_t yb = gpu_part1by1(y); const uint32_t *row = gpu_tex_buf + y * w;
            for (unsigned x = 0; x < w; x++) gpu_tex_swz[yb | (gpu_part1by1(x) << 1)] = row[x]; }
    }
    { extern volatile uint32_t g_gpu_where, g_gpu_where_tcw; g_gpu_where = 3; g_gpu_where_tcw = tcw; }
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, (GLsizei)w, (GLsizei)h, 0, GL_RGBA, GL_UNSIGNED_BYTE, swz ? gpu_tex_swz : gpu_tex_buf);
    { extern volatile uint32_t g_gpu_where; g_gpu_where = 4; }
    /* vitaGL keeps glTexImage2D textures in linear layout; the GPU samples swizzled (Morton-order) textures much faster when they
       are scaled, which made the cage explosion's stacked smoke layers take 70-110 ms per frame. Square textures are rewritten in
       the swizzled order and re-described to the GPU (only with gpu_debug 32). */
    if (swz) {
        uint32_t *dst = (uint32_t *)vglGetTexDataPointer(GL_TEXTURE_2D); SceGxmTexture *gt = vglGetGxmTexture(GL_TEXTURE_2D);
        if (dst && gt) {
            sceGxmTextureInitSwizzled(gt, dst, sceGxmTextureGetFormat(gt), w, h, sceGxmTextureGetMipmapCount(gt));
            gpu_tex_swizzled++;
        }
    }
    { uint64_t tu_ = sceKernelGetProcessTimeWide(); gpu_t_up += tu_ - tc1_; gpu_rm_n[why_]++; gpu_rm_us[why_] += tu_ - th0_;
      if (tu_ - th0_ > 6000 && gpu_rm_slow++ < 12) { static const char *wn[3] = { "new", "palette changed", "pixels changed" };
        fprintf(stderr, "  slow texture frame %u: tcw %08X %ux%u fmt %d (%s): check %.1f, convert %.1f, upload %.1f ms\n", gpu_frames, tcw, w, h, fmt, wn[why_], (tc0_ - th0_) / 1000.0, (tc1_ - tc0_) / 1000.0, (tu_ - tc1_) / 1000.0); } }
    e->tcw = tcw; e->tsz = tsz; e->pal = pal; e->gen = gen; e->data = data; e->page0 = page0; e->page1 = page1; e->used = e->checked = gpu_frames; e->par = 0xFFFFFFFFu;
    gpu_tex_converted++;
    return e;
}
static void gpu_tex_trim(void) {                          /* keep the cache well below VMEM limits: drop textures unused for 2 s */
    if (gpu_tex_count < GPU_TEX_SLOTS / 2) return;
    for (unsigned i = 0; i < GPU_TEX_SLOTS; i++) if (gpu_tex[i].id && gpu_frames - gpu_tex[i].used > 120) { glDeleteTextures(1, &gpu_tex[i].id); gpu_tex[i].id = 0; gpu_tex_count--; }
    /* open addressing: rebuild so lookups do not stop at the holes */
    static GpuTex tmp[GPU_TEX_SLOTS]; memcpy(tmp, gpu_tex, sizeof tmp); memset(gpu_tex, 0, sizeof gpu_tex);
    for (unsigned i = 0; i < GPU_TEX_SLOTS; i++) if (tmp[i].id) {
        uint32_t hsh = (tmp[i].tcw * 2654435761u) ^ (tmp[i].tsz * 40503u);
        for (unsigned k = 0; k < GPU_TEX_SLOTS; k++) { GpuTex *s = &gpu_tex[(hsh + k) & (GPU_TEX_SLOTS - 1)]; if (!s->id) { *s = tmp[i]; break; } }
    }
}

/* ---- one frame ---- */
static Vtx *gpu_vtx; static unsigned *gpu_order;
static const GLenum gpu_depth_fn[8] = { GL_NEVER, GL_LESS, GL_EQUAL, GL_LEQUAL, GL_GREATER, GL_NOTEQUAL, GL_GEQUAL, GL_ALWAYS };
static GLenum gpu_blend(unsigned m, int src) {
    switch (m & 7) { case 0: return GL_ZERO; case 1: return GL_ONE; case 2: return src ? GL_DST_COLOR : GL_SRC_COLOR;
                     case 3: return src ? GL_ONE_MINUS_DST_COLOR : GL_ONE_MINUS_SRC_COLOR; case 4: return GL_SRC_ALPHA;
                     case 5: return GL_ONE_MINUS_SRC_ALPHA; case 6: return GL_DST_ALPHA; default: return GL_ONE_MINUS_DST_ALPHA; }
}

/* background plane (ISP_BACKGND_T / ISP_BACKGND_D): a quad behind everything, at its own depth; drawn first with depth writes on,
   so the rest of the frame is compared against its depth like on the chip. Its vertex data is in the parameter buffer (32-bit view). */

/* ---- build 194: 16:9 extras. Custom backdrops (960x544 raw RGB, ux0:data/wpd/borders/<name>.rgb) shown behind the game on the screens whose
   background texture they belong to (recognised by content, ws_sig), and full-width 2D layers widened to the whole screen
   (ws_full: flames, clouds, fades, the logo intros' white) - except the layer a backdrop replaces. Only in 16:9. ---- */
typedef struct { const char *file; uint32_t id_sig[4]; uint32_t keep_sig[4]; uint32_t tint; uint32_t ref; GLuint tex; int tried; } WsBack;   /* tint: ARGB the backdrop is multiplied by; ref (build 201): the game layer's
   normal vertex colour - while the game fades that layer in or out (its colour below ref) the backdrop fades with it; 0 = no fading */
static WsBack ws_back[] = {
    { "main_menu",    { 0x8B5EB36Cu, 0x889DBCC8u }, { 0 }, 0xFFFFFFFFu },   /* the FP banner, its flames */
    { "submenu_lion", { 0x0CFB5668u },              { 0 }, 0xFF999999u },   /* the embossed lion; build 195: sides at 60% brightness (user) */
    { "vs_screen",      { 0x9BEEE1C6u, 0xF24F3953u }, { 0 }, 0xFFFFFFFFu, 0xFFE0E0E0u },   /* build 200: VS screen (two loads of the same art) */
    { "results_screen", { 0xCA4082BFu },              { 0 }, 0xFFFFFFFFu, 0xFF9F9F9Fu },   /* build 200: DRAW and WINNER/LOSER */
    /* build 195: no options backdrop - its gradient is the game's untextured background plane, which 16:9 now widens: no seam */
};
#define WS_NBACK (int)(sizeof ws_back / sizeof ws_back[0])
/* full-width 2D layers in 16:9, by texture identity (found on the PC with WIDE_SCAN, Dec 20): stretched across the screen, or
   continued as a repeating pattern (the u coordinate extended, no distortion); any other texture keeps its 4:3 shape - the title
   logo, the intro's text cards and fire pictures, the Spike logos - and untextured ones (fades, solid colours) are stretched */
static const uint32_t ws_stretch_sig[] = { 0x889DBCC8u /* main menu flames */, 0x13667065u /* flame overlay */, 0x08BB25F6u /* intro yellow/black bars (build 195) */,
    0x6EF2D2BDu, 0x582A308Du, 0x7E059A93u /* white (Spike / VAiLL logo screens) */ };
static const uint32_t ws_edge_sig[] = { 0xC0AE6685u, 0xCA63C1B9u /* Spike logos on grey/white: the picture's edge colour continues (build 195) */ };
static const uint32_t ws_tile_sig[] = { 0x9F8B20B3u /* clouds over the lion */, 0x87901AC5u /* intro diamond pattern */ };
static int ws_in(const uint32_t *l, int n, uint32_t v) { for (int i = 0; i < n; i++) if (l[i] == v) return 1; return 0; }
static int ws_repeats(const Vtx *o) {                       /* the texture repeats more than once across the 640-wide picture */
    int a = 0, b = 1; float best = 0.f;
    for (int i = 0; i < 3; i++) for (int j = i + 1; j < 3; j++) { float d = fabsf(o[i].x - o[j].x); if (d > best) { best = d; a = i; b = j; } }
    if (best <= 0.f) return 0;
    return fabsf((o[b].u - o[a].u) / (o[b].x - o[a].x)) * 640.0f > 1.05f;
}
static void ws_tile(Vtx *o) {                               /* widen and extend u along x (the texture repeats) */
    int a = 0, b = 1; float best = 0.f;
    for (int i = 0; i < 3; i++) for (int j = i + 1; j < 3; j++) { float d = fabsf(o[i].x - o[j].x); if (d > best) { best = d; a = i; b = j; } }
    float du = best > 0.f ? (o[b].u - o[a].u) / (o[b].x - o[a].x) : 0.f;
    for (int k = 0; k < 3; k++) { float nx = 320.0f + (o[k].x - 320.0f) * (960.0f / 725.0f); o[k].u += du * (nx - o[k].x); o[k].x = nx; }
}
int g_ws_backdrops = 1;                                     /* ux0:data/wpd/backdrops_off.txt: no custom backdrops */
unsigned long g_ws_widened, g_ws_frames_back[8], g_ws_offpic;
static GLuint ws_back_tex(WsBack *b) {
    if (b->tried) return b->tex;
    b->tried = 1; char p[96]; snprintf(p, sizeof p, "ux0:data/wpd/borders/%s.rgb", b->file);
    uint64_t t0_ = sceKernelGetProcessTimeWide();
    SceUID fd = sceIoOpen(p, SCE_O_RDONLY, 0); if (fd < 0) { fprintf(stderr, "  backdrop %s: not found\n", p); return 0; }
    uint8_t *px = (uint8_t *)malloc(960 * 544 * 4); int got = px ? sceIoRead(fd, px, 960 * 544 * 3) : 0; sceIoClose(fd);   /* build 199: one read (fread took ~0.5 s) */
    if (got != 960 * 544 * 3) { free(px); fprintf(stderr, "  backdrop %s: short file\n", p); return 0; }
    uint64_t t1_ = sceKernelGetProcessTimeWide();
    for (int i = 960 * 544 - 1; i >= 0; i--) { uint8_t r = px[3 * i], g = px[3 * i + 1], bl = px[3 * i + 2]; px[4 * i] = r; px[4 * i + 1] = g; px[4 * i + 2] = bl; px[4 * i + 3] = 255; }   /* build 198: RGBA (vitaGL's own RGB conversion took ~0.5 s) */
    glGenTextures(1, &b->tex); glBindTexture(GL_TEXTURE_2D, b->tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 960, 544, 0, GL_RGBA, GL_UNSIGNED_BYTE, px); free(px);
    fprintf(stderr, "  backdrop %s: read %.0f ms, convert + upload %.0f ms\n", p, (t1_ - t0_) / 1000.0, (sceKernelGetProcessTimeWide() - t1_) / 1000.0);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    fprintf(stderr, "  backdrop %s: loaded\n", p); return b->tex;
}
#define WS_XW (320.0f * 960.0f / 725.0f)                     /* half the full screen width in game units (the 4:3 scale is kept) */
static inline void ws_widen(Vtx *o) { for (int k = 0; k < 3; k++) o[k].x = 320.0f + (o[k].x - 320.0f) * (960.0f / 725.0f); }
static void ws_draw_backdrop(GLuint tex, uint32_t tint) {
    static Vtx bv[6]; Vtx q[4]; memset(q, 0, sizeof q);
    float x0 = 320.0f - WS_XW, x1 = 320.0f + WS_XW;
    q[0].x = x0; q[0].y = 0;   q[0].u = 0; q[0].v = 0;  q[1].x = x1; q[1].y = 0;   q[1].u = 1; q[1].v = 0;
    q[2].x = x0; q[2].y = 480; q[2].u = 0; q[2].v = 1;  q[3].x = x1; q[3].y = 480; q[3].u = 1; q[3].v = 1;
    for (int k = 0; k < 4; k++) { q[k].z = 1e-6f; q[k].col = tint; }
    bv[0] = q[0]; bv[1] = q[1]; bv[2] = q[2]; bv[3] = q[1]; bv[4] = q[3]; bv[5] = q[2];
    glDepthFunc(GL_ALWAYS); glDepthMask(GL_FALSE); glDisable(GL_BLEND);
    glBindTexture(GL_TEXTURE_2D, tex);
    float mode[4] = { 1.0f, 0.0f, 1.0f, -1.0f };            /* modulate: texture x tint, alpha ignored */
    gpu_use(2); glUniform4fv(gpu_u_mode, 1, mode); glUniform1f(gpu_u_off, 0.0f);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vtx), &bv[0].x);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vtx), &bv[0].u);
    glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &bv[0].col);
    glVertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &bv[0].off);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glDepthMask(GL_TRUE);
}
static uint32_t ws_fade_tint(const WsBack *b, uint32_t col) {   /* build 201: the backdrop follows the game layer's fade */
    if (!b->ref) return b->tint;
    uint32_t out = b->tint & 0xFF000000u;
    for (int sh = 0; sh < 24; sh += 8) { unsigned c = (col >> sh) & 0xFFu, r = (b->ref >> sh) & 0xFFu, t = (b->tint >> sh) & 0xFFu;
        unsigned v = (r && c < r) ? t * c / r : t; out |= v << sh; }
    return out;
}
static int ws_plane_keep;   /* 1 while a backdrop is shown: the background plane stays 4:3 so the backdrop's sides show */
static void ws_preload(void) { for (int b = 0; b < WS_NBACK; b++) ws_back_tex(&ws_back[b]); }   /* build 198: at start-up, not when a menu first opens */
static void gpu_background(const uint32_t *snap) {
    uint32_t bt = snap[2], pbase = snap[4] & 0xF00000u, ptr = pbase + ((bt >> 3) & 0x1FFFFFu) * 4u, skip = (bt >> 24) & 7u;
    float bz = f32(snap[3]);
    uint32_t w[3 + 3 * 16]; for (unsigned i = 0; i < 3 + 3 * (3 + skip) && i < 3 + 3 * 16; i++) { uint32_t o = v32(ptr + 4u * i); memcpy(&w[i], tvram + o, 4); }
    uint32_t isp = w[0], tsp = w[1], tcw = w[2]; int tex = (isp >> 25) & 1, off = (isp >> 24) & 1, uv16 = (isp >> 22) & 1;
    static Vtx bv[6]; Vtx q[4]; memset(q, 0, sizeof q);
    for (int k = 0; k < 3; k++) {
        const uint32_t *v = w + 3 + k * (3 + skip); int j = 3;
        q[k].x = f32(v[0]); q[k].y = f32(v[1]); q[k].z = bz;
        if (tex) { if (uv16) { unpack_uv16(v[j], &q[k].u, &q[k].v); j += 1; } else { q[k].u = f32(v[j]); q[k].v = f32(v[j + 1]); j += 2; } }
        q[k].col = v[j]; if (off) q[k].off = v[j + 1];
    }
    if (!(q[0].x == q[0].x) || fabsf(q[0].x) > 1e5f || !(bz > 0.0f)) return;          /* not set up (NaN / garbage): nothing to draw */
    q[3] = q[2]; q[3].x = q[1].x + q[2].x - q[0].x;   /* (the plane is a parallelogram: the fourth corner from the other three) */ q[3].y = q[1].y + q[2].y - q[0].y; q[3].u = q[1].u + q[2].u - q[0].u; q[3].v = q[1].v + q[2].v - q[0].v;
    if (g_widescreen && !ws_plane_keep && !tex) { float mn = q[0].x, mx = q[0].x; for (int k = 1; k < 4; k++) { if (q[k].x < mn) mn = q[k].x; if (q[k].x > mx) mx = q[k].x; }   /* build 194: a full-width plane fills 16:9 */
        if (mn <= 1.0f && mx >= 639.0f) for (int k = 0; k < 4; k++) q[k].x = 320.0f + (q[k].x - 320.0f) * (960.0f / 725.0f); }
    bv[0] = q[0]; bv[1] = q[1]; bv[2] = q[2]; bv[3] = q[1]; bv[4] = q[3]; bv[5] = q[2];
    glDepthFunc(GL_ALWAYS); glDepthMask(GL_TRUE); glDisable(GL_BLEND);
    float mode[4] = { -1.0f, 0.0f, (float)((tsp >> 19) & 1), -1.0f };
    if (tex) { GLuint id = gpu_texture(tcw, tsp); if (id) { glBindTexture(GL_TEXTURE_2D, id); mode[0] = (float)((tsp >> 6) & 3); } }
    gpu_use((int)mode[0] + 1); glUniform4fv(gpu_u_mode, 1, mode); glUniform1f(gpu_u_off, off ? 1.0f : 0.0f);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vtx), &bv[0].x);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vtx), &bv[0].u);
    glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &bv[0].col);
    glVertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &bv[0].off);
    glDrawArrays(GL_TRIANGLES, 0, 6);
}
/* ---- capture (SELECT on the Vita): the next drawn frame is saved as ux0:data/wpd/shot_NNN.tga (960x544, as shown) together with
   shot_NNN.txt, one line per draw run: list, ISP/TSP/TCW words, flags, triangle count, texture size/format, whether a texture was
   bound, and the screen y range. For the Vita-only drawing problems (grey Tournament screen, intro sprites, referee sprite). ---- */
volatile int g_gpu_shot;                                 /* set by main_vita.c when SELECT is pressed */
static FILE *gpu_shot_txt; static unsigned gpu_shot_no;
static void gpu_shot_save(void) {
    static uint8_t *px; if (!px) px = (uint8_t *)malloc(GPU_SCREEN_W * GPU_SCREEN_H * 4); if (!px) return;
    glReadPixels(0, 0, GPU_SCREEN_W, GPU_SCREEN_H, GL_RGBA, GL_UNSIGNED_BYTE, px);
    char p[64]; snprintf(p, sizeof p, "ux0:data/wpd/shot_%03u.tga", gpu_shot_no);
    FILE *f = fopen(p, "wb"); if (!f) return;
    uint8_t h[18] = {0}; h[2] = 2; h[12] = GPU_SCREEN_W & 255; h[13] = GPU_SCREEN_W >> 8; h[14] = GPU_SCREEN_H & 255; h[15] = GPU_SCREEN_H >> 8; h[16] = 32; h[17] = 8;   /* bottom-up, like GL */
    fwrite(h, 1, 18, f);
    for (int i = 0; i < GPU_SCREEN_W * GPU_SCREEN_H; i++) { uint8_t *q = px + 4 * i, t = q[0]; q[0] = q[2]; q[2] = t; }   /* RGBA -> BGRA */
    fwrite(px, 4, GPU_SCREEN_W * GPU_SCREEN_H, f); fclose(f);
    fprintf(stderr, "capture %u saved (%s)\n", gpu_shot_no, p);
}
/* ---- build 212: the port's options menu (L+R+START; main_vita.c runs it and fills g_menu_lines) - drawn over the frame ---- */
#include "menu_font.h"
volatile int g_menu_open, g_menu_sel, g_menu_n; volatile unsigned g_menu_redraw;
char g_menu_lines[8][2][40];   /* per item: label, value */
char g_menu_title[48] = "FIRE PRO WRESTLING D - PORT OPTIONS", g_menu_hint[96] = "";
static void menu_quad(Vtx *o, float x0, float y0, float x1, float y1, float u0, float v0, float u1, float v1, uint32_t col) {
    Vtx q[4]; memset(q, 0, sizeof q);
    q[0].x = x0; q[0].y = y0; q[0].u = u0; q[0].v = v0;  q[1].x = x1; q[1].y = y0; q[1].u = u1; q[1].v = v0;
    q[2].x = x0; q[2].y = y1; q[2].u = u0; q[2].v = v1;  q[3].x = x1; q[3].y = y1; q[3].u = u1; q[3].v = v1;
    for (int k = 0; k < 4; k++) { q[k].z = 1.0f; q[k].col = col; }
    o[0] = q[0]; o[1] = q[1]; o[2] = q[2]; o[3] = q[1]; o[4] = q[3]; o[5] = q[2];
}
static unsigned menu_text(Vtx *o, float x, float y, float cw, float ch, const char *s, uint32_t col) {
    unsigned n = 0;
    for (; *s; s++, x += cw) { int c = (unsigned char)*s; if (c < 33 || c > 126) continue; int i = c - 32;
        float u0 = (float)((i % 16) * 16) / 256.0f, v0 = (float)((i / 16) * 32) / 256.0f;
        menu_quad(o + 6 * n, x, y, x + cw, y + ch, u0, v0, u0 + 16.0f / 256.0f, v0 + 32.0f / 256.0f, col); n++; }
    return n;
}
static void menu_draw(void) {
    static GLuint mtex; static Vtx mv[6 * 400];
    if (!mtex) { uint32_t *px = (uint32_t *)calloc(256 * 256, 4);
        for (int i = 0; i < MENU_FONT_W * MENU_FONT_H; i++) px[i] = 0x00FFFFFFu | ((uint32_t)menu_font[i] << 24);
        glGenTextures(1, &mtex); glBindTexture(GL_TEXTURE_2D, mtex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 256, 256, 0, GL_RGBA, GL_UNSIGNED_BYTE, px); free(px);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE); }
    glDisable(GL_SCISSOR_TEST); glDisable(GL_DEPTH_TEST); glDepthMask(GL_FALSE);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    int n = g_menu_n; float y0 = 140.0f, rowh = 30.0f, y1 = y0 + 60.0f + rowh * (float)n + 40.0f;
    /* panel */
    menu_quad(mv, 40.0f, y0, 600.0f, y1, 0, 0, 0, 0, 0xD0000000u);
    menu_quad(mv + 6, 40.0f, y0 + 62.0f + rowh * (float)g_menu_sel - 3.0f, 600.0f, y0 + 62.0f + rowh * (float)(g_menu_sel + 1) - 3.0f, 0, 0, 0, 0, 0x60D08020u);
    float mode0[4] = { -1.0f, 1.0f, 0.0f, -1.0f };
    gpu_use(0); glUniform4fv(gpu_u_mode, 1, mode0); glUniform1f(gpu_u_off, 0.0f);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vtx), &mv[0].x); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vtx), &mv[0].u);
    glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &mv[0].col); glVertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &mv[0].off);
    glDrawArrays(GL_TRIANGLES, 0, 12);
    /* text */
    unsigned q = 0;
    q += menu_text(mv + 6 * q, 60.0f, y0 + 16.0f, 12.0f, 24.0f, g_menu_title, 0xFFFFD040u);
    for (int i = 0; i < n && q < 360; i++) { uint32_t col = i == g_menu_sel ? 0xFFFFFF60u : 0xFFE0E0E0u; float y = y0 + 62.0f + rowh * (float)i;
        q += menu_text(mv + 6 * q, 70.0f, y, 12.0f, 24.0f, g_menu_lines[i][0], col);
        q += menu_text(mv + 6 * q, 330.0f, y, 12.0f, 24.0f, g_menu_lines[i][1], col); }
    if (q < 380) q += menu_text(mv + 6 * q, 60.0f, y1 - 32.0f, 9.0f, 18.0f, g_menu_hint, 0xFFA0A0A0u);
    float mode4[4] = { 3.0f, 1.0f, 0.0f, -1.0f };
    glBindTexture(GL_TEXTURE_2D, mtex);
    gpu_use(4); glUniform4fv(gpu_u_mode, 1, mode4); glUniform1f(gpu_u_off, 0.0f);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vtx), &mv[0].x); glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vtx), &mv[0].u);
    glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &mv[0].col); glVertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), &mv[0].off);
    if (q) glDrawArrays(GL_TRIANGLES, 0, (GLsizei)(6 * q));
    glDepthMask(GL_TRUE); glEnable(GL_DEPTH_TEST);
}
volatile uint32_t g_gpu_where, g_gpu_where_tcw, g_gpu_draws_done, g_gpu_sub, g_gpu_prog;   /* build 208: + texture step, progress counter */
unsigned gpu_mem_free_kb(int ram) { return (unsigned)(vglMemFree(ram ? VGL_MEM_RAM : VGL_MEM_VRAM) >> 10); }   /* build 204: where the drawing thread is (hang report) */
/* build 249: 16:9 - the scrolling "Fire Prowrestling D" banners of the team / army select screens (opaque list, texture identity
   A54864E5, flat 2D) only cover the game's 640-wide picture and a little more, so in 16:9 they stopped short of the screen edges.
   Each banner is a row of pieces that repeats: the period is the x distance between two pieces with the same texture coordinates
   in the same row. Copies of the row's pieces, shifted by whole periods, are added right after the originals (same draw order)
   wherever the 16:9 sides would otherwise have none. Rows with no repeat found get nothing added. */
static const uint32_t ws_loop_sig[] = { 0xA54864E5u };
unsigned long g_ws_loop_added;
static int ws_loop_seen;   /* build 250: this frame has the banners (team / army select screens) */
static const Tri *ws_loop(const Tri *tris, unsigned *pn) {
    ws_loop_seen = 0;
    static Tri *out; static unsigned *cand; static float *per; static uint32_t lt_tcw[8], lt_sig[8]; unsigned nlt = 0;
    if (!out) { out = (Tri *)malloc(sizeof(Tri) * MAXTRI); cand = (unsigned *)malloc(sizeof(unsigned) * 256); per = (float *)malloc(sizeof(float) * 256); }
    unsigned n = *pn, nc = 0;
    for (unsigned i = 0; i < n && nc < 256; i++) { const Tri *t = &tris[i];
        if (t->list != 0 || !(t->flags & 1)) continue;
        float z = t->v[0].z; if (t->v[1].z != z || t->v[2].z != z || !(z >= 1.0f && z < 1e30f)) continue;
        uint32_t sg = 0; int f = 0; for (unsigned q = 0; q < nlt; q++) if (lt_tcw[q] == t->tcw) { sg = lt_sig[q]; f = 1; }
        if (!f) { sg = ws_sig(t->tcw); if (nlt < 8) { lt_tcw[nlt] = t->tcw; lt_sig[nlt] = sg; nlt++; } }
        if (ws_in(ws_loop_sig, (int)(sizeof ws_loop_sig / 4), sg)) cand[nc++] = i; }
    if (nc < 2) return tris;
    ws_loop_seen = 1;
    /* period of each candidate: the smallest x shift to another candidate with the same y and the same texture coordinates */
    for (unsigned a = 0; a < nc; a++) { const Tri *t = &tris[cand[a]]; float best = 0.0f;
        for (unsigned b = 0; b < nc; b++) { if (b == a) continue; const Tri *o = &tris[cand[b]]; if (o->tcw != t->tcw) continue;
            float dx = o->v[0].x - t->v[0].x; int same = fabsf(dx) > 1.0f;
            for (int k = 0; k < 3 && same; k++) same = fabsf(o->v[k].u - t->v[k].u) < 1e-4f && fabsf(o->v[k].v - t->v[k].v) < 1e-4f && fabsf(o->v[k].y - t->v[k].y) < 0.5f && fabsf((o->v[k].x - t->v[k].x) - dx) < 0.5f;
            if (same && (best == 0.0f || fabsf(dx) < best)) best = fabsf(dx); }
        per[a] = best; }
    for (unsigned a = 0; a < nc; a++) if (per[a] == 0.0f) {   /* a piece with no twin on screen: the period of its row */
        const Tri *t = &tris[cand[a]]; float y0 = fminf(t->v[0].y, fminf(t->v[1].y, t->v[2].y)), y1 = fmaxf(t->v[0].y, fmaxf(t->v[1].y, t->v[2].y));
        for (unsigned b = 0; b < nc; b++) { if (per[b] == 0.0f) continue; const Tri *o = &tris[cand[b]]; if (o->tcw != t->tcw) continue;
            float o0 = fminf(o->v[0].y, fminf(o->v[1].y, o->v[2].y)), o1 = fmaxf(o->v[0].y, fmaxf(o->v[1].y, o->v[2].y));
            if (fabsf(o0 - y0) < 0.5f && fabsf(o1 - y1) < 0.5f) { per[a] = per[b]; break; } } }
    unsigned m = 0, c = 0;
    for (unsigned i = 0; i < n && m < MAXTRI; i++) {
        out[m] = tris[i];
        if (c < nc && cand[c] == i) {
            float P = per[c]; out[m].flags |= 0x80; m++;   /* (0x80: kept in 16:9, never dropped as off-picture) */
            if (P >= 32.0f) for (int k = -4; k <= 4; k++) { if (!k) continue;
                float dx = P * (float)k; const Tri *t = &tris[i];
                float mn = fminf(t->v[0].x, fminf(t->v[1].x, t->v[2].x)) + dx, mx = fmaxf(t->v[0].x, fmaxf(t->v[1].x, t->v[2].x)) + dx;
                if (mx <= -110.0f || mn >= 750.0f) continue;                       /* not in the 16:9 picture */
                int have = 0;                                                        /* a piece already there */
                for (unsigned b = 0; b < nc && !have; b++) { const Tri *o = &tris[cand[b]]; if (o->tcw != t->tcw) continue;
                    have = fabsf(o->v[0].x - (t->v[0].x + dx)) < 1.0f && fabsf(o->v[0].y - t->v[0].y) < 0.5f && fabsf(o->v[0].u - t->v[0].u) < 1e-4f && fabsf(o->v[0].v - t->v[0].v) < 1e-4f; }
                if (have || m >= MAXTRI) continue;
                out[m] = *t; out[m].flags |= 0x80; for (int q = 0; q < 3; q++) out[m].v[q].x += dx; m++; g_ws_loop_added++; }
            c++;
        } else m++;
    }
    *pn = m; return out;
}
static void gpu_draw(const Tri *tris, unsigned ntri, const uint32_t *snap) {   /* drawing thread; snap: ISP_FEED_CFG, PT_ALPHA_REF, background regs */
    g_gpu_where = 1; g_gpu_sub = 0;
    if (!gpu_ready) { gpu_init(); if (g_ws_backdrops) ws_preload(); }   /* build 198: backdrops loaded during start-up */
    int shot = 0;
    if (g_gpu_shot) { g_gpu_shot = 0; shot = 1; gpu_shot_no++;
        char p[64]; snprintf(p, sizeof p, "ux0:data/wpd/shot_%03u.txt", gpu_shot_no); gpu_shot_txt = fopen(p, "w");
        if (gpu_shot_txt) fprintf(gpu_shot_txt, "frame %u, %u triangles; background ISP_BACKGND_T %08X depth %08X; columns: list isp tsp tcw flags n | tex WxH fmt vq mip nontw bound | y range\n", gpu_frames + 1, ntri, snap[2], snap[3]); }
    gpu_use(0);
    { unsigned sl = snap[5] % VSNAP; cow_wait_slot(sl); tvram = vs_vram[sl]; tsys = vs_sys[sl]; tgen = vs_gen[sl]; }   /* this frame's texture-memory snapshot */
    uint64_t t0 = sceKernelGetProcessTimeWide();
    gpu_frames++;
    if (!gpu_vtx) { gpu_vtx = (Vtx *)malloc(sizeof(Vtx) * 3 * MAXTRI); gpu_order = (unsigned *)malloc(sizeof(unsigned) * MAXTRI); }
    ws_loop_seen = 0; if (g_widescreen && !(gpu_dbg & 4096)) tris = ws_loop(tris, &ntri);   /* build 249 (gpu_debug bit 4096: off) */
    /* build 250/251: on those screens the wrestler sprites (translucent list, palette textures) that scroll in and out at the sides are
       cut at the game's 640-wide picture, as on a Dreamcast; the background (incl. its translucent swirl layers) and the banners still fill 16:9 */
    int ws_clip_l2 = g_widescreen && ws_loop_seen;
    /* pass order: opaque (0), punch-through (4), translucent (2); translucent sorted far to near when auto-sort is on */
    unsigned n = 0;
    unsigned tr0;
    if (gpu_dbg & 512) {
    for (unsigned i = 0; i < ntri; i++) if (tris[i].list == 0) gpu_order[n++] = i;
    for (unsigned i = 0; i < ntri; i++) if (tris[i].list == 4) gpu_order[n++] = i;
    tr0 = n;
    for (unsigned i = 0; i < ntri; i++) if (tris[i].list == 2) gpu_order[n++] = i;
    } else {   /* build 136: one pass over the triangles instead of three (each pass touched every 100-byte triangle); same order */
        static unsigned *o4, *o2; if (!o4) { o4 = (unsigned *)malloc(sizeof(unsigned) * MAXTRI); o2 = (unsigned *)malloc(sizeof(unsigned) * MAXTRI); }
        unsigned n4 = 0, n2 = 0;
        for (unsigned i = 0; i < ntri; i++) { uint8_t l = tris[i].list; if (l == 0) gpu_order[n++] = i; else if (l == 4) o4[n4++] = i; else if (l == 2) o2[n2++] = i; }
        memcpy(gpu_order + n, o4, sizeof(unsigned) * n4); n += n4; tr0 = n;
        memcpy(gpu_order + n, o2, sizeof(unsigned) * n2); n += n2;
    }
    if (!(snap[0] & 1u) && n > tr0) {
        static SortKey *ks; if (!ks) ks = (SortKey *)malloc(sizeof(SortKey) * MAXTRI);
        unsigned m = n - tr0; for (unsigned k = 0; k < m; k++) { const Tri *t = &tris[gpu_order[tr0 + k]]; ks[k].i = gpu_order[tr0 + k]; ks[k].k = (t->v[0].z + t->v[1].z + t->v[2].z) / 3.f; }
        if (gpu_dbg & 256) qsort(ks, m, sizeof(SortKey), sort_cmp);
        else {   /* build 135: stable radix sort on the float key - the same order as qsort with sort_cmp (key ascending, then index
                    ascending: the keys are built in index order and the sort is stable; -0 counts as +0, as with ==) */
            static uint32_t *ku, *kt; static unsigned *ix, *it; if (!ku) { ku = malloc(4 * MAXTRI); kt = malloc(4 * MAXTRI); ix = malloc(4 * MAXTRI); it = malloc(4 * MAXTRI); }
            for (unsigned k = 0; k < m; k++) { float f = ks[k].k; if (f == 0.0f) f = 0.0f; uint32_t u; memcpy(&u, &f, 4); ku[k] = (u & 0x80000000u) ? ~u : (u ^ 0x80000000u); ix[k] = ks[k].i; }
            for (int sh = 0; sh < 32; sh += 8) {
                unsigned cnt[257] = {0}; for (unsigned k = 0; k < m; k++) cnt[((ku[k] >> sh) & 255u) + 1u]++;
                for (unsigned b = 0; b < 256; b++) cnt[b + 1] += cnt[b];
                for (unsigned k = 0; k < m; k++) { unsigned d = cnt[(ku[k] >> sh) & 255u]++; kt[d] = ku[k]; it[d] = ix[k]; }
                uint32_t *t1 = ku; ku = kt; kt = t1; unsigned *t2 = ix; ix = it; it = t2;
            }
            for (unsigned k = 0; k < m; k++) ks[k].i = ix[k];
        }
        for (unsigned k = 0; k < m; k++) gpu_order[tr0 + k] = ks[k].i;
    }
    g_gpu_where = 10; uint64_t ta_ = sceKernelGetProcessTimeWide(); gpu_t_sort += ta_ - t0; gpu_t_ntr += n; gpu_t_ntl += n - tr0;
    static GpuSt *gpu_st; if (!gpu_st) gpu_st = (GpuSt *)malloc(sizeof(GpuSt) * MAXTRI);
    static unsigned *ws_mark; if (!ws_mark) ws_mark = (unsigned *)malloc(sizeof(unsigned) * MAXTRI); unsigned ws_nmark = 0; uint32_t ws_tcw[16], ws_sigv[16], ws_colv[16]; int ws_nsig = 0;
    for (unsigned k = 0; k < n; k++) {
        if (k + 6u < n) { const char *pf = (const char *)&tris[gpu_order[k + 6u]]; __builtin_prefetch(pf); __builtin_prefetch(pf + 32); __builtin_prefetch(pf + 64); __builtin_prefetch(pf + sizeof(Tri) - 1); }
        const Tri *t = &tris[gpu_order[k]]; Vtx *o = &gpu_vtx[3 * k];
        gpu_st[k].isp = t->isp; gpu_st[k].tsp = t->tsp; gpu_st[k].tcw = t->tcw; gpu_st[k].list = t->list; gpu_st[k].flags = t->flags;   /* build 136: the draw loop's state, packed */
        o[0] = t->v[0]; o[1] = t->v[1]; o[2] = t->v[2];
        if (!(t->flags & 2)) { o[0].col = o[1].col = o[2].col; o[0].off = o[1].off = o[2].off; }   /* flat shading: the last vertex's colours */
        if (g_widescreen && ws_full(t) && t->v[0].z == t->v[0].z && t->v[0].z < 1e30f) ws_mark[ws_nmark++] = k;   /* widened below, once the backdrop is known */
        if (g_widescreen && (t->flags & 1) && t->v[0].z < 0.001f && ws_nsig < 16) {   /* far-plane textures: what backdrop this screen has */
            int seen = 0; for (int q = 0; q < ws_nsig; q++) if (ws_tcw[q] == t->tcw) seen = 1;
            if (!seen) { ws_tcw[ws_nsig] = t->tcw; ws_sigv[ws_nsig] = ws_sig(t->tcw); ws_colv[ws_nsig] = t->v[2].col; ws_nsig++; } }
    }
    int ws_b = -1; int ws_clip_rest = 0; uint32_t ws_bcol = 0;   /* build 197: frames of the intro's bar sequence */
    if (g_widescreen) {
        if (g_ws_backdrops) for (int b = 0; b < WS_NBACK && ws_b < 0; b++) for (int q = 0; q < ws_nsig; q++) for (int j = 0; j < 4; j++) if (ws_back[b].id_sig[j] && ws_back[b].id_sig[j] == ws_sigv[q]) { ws_b = b; ws_bcol = ws_colv[q]; }
        uint32_t lt = 0, lsg = 0;
        for (unsigned m = 0; m < ws_nmark; m++) { unsigned kk = ws_mark[m]; const GpuSt *st = &gpu_st[kk];
            if (!(st->flags & 1)) { if (ws_b < 0 || st->list == 2) {   /* build 201: a translucent full-screen fade covers the backdrop too */ ws_widen(&gpu_vtx[3 * kk]); gpu_st[kk].flags |= 0x80; g_ws_widened++; } continue; }   /* (with a backdrop, untextured layers stay 4:3 so it shows) */
            uint32_t sg; if (st->tcw == lt && lt) sg = lsg; else { sg = 0; for (int q = 0; q < ws_nsig; q++) if (ws_tcw[q] == st->tcw) sg = ws_sigv[q]; if (!sg) sg = ws_sig(st->tcw); lt = st->tcw; lsg = sg; }
            if (sg == 0x08BB25F6u) ws_clip_rest = 1;
            if (ws_in(ws_stretch_sig, (int)(sizeof ws_stretch_sig / 4), sg)) { ws_widen(&gpu_vtx[3 * kk]); gpu_st[kk].flags |= 0x80; g_ws_widened++; }
            else if (ws_in(ws_tile_sig, (int)(sizeof ws_tile_sig / 4), sg) && !((st->tsp >> 16) & 1)) { ws_tile(&gpu_vtx[3 * kk]); gpu_st[kk].flags |= 0x80; g_ws_widened++; }
            else if (ws_in(ws_edge_sig, (int)(sizeof ws_edge_sig / 4), sg)) { ws_tile(&gpu_vtx[3 * kk]); gpu_st[kk].tsp |= 3u << 15; gpu_st[kk].flags |= 0x80; g_ws_widened++; }
            else if (!((st->tsp >> 16) & 1) && ws_repeats(&gpu_vtx[3 * kk])) { ws_tile(&gpu_vtx[3 * kk]); gpu_st[kk].flags |= 0x80; g_ws_widened++; } }   /* build 196: a pattern the picture already repeats across its width (the FPD tiles of the belt editor) continues */   /* u extended, clamped: the edge texels fill the sides */
        if (ws_b >= 0) g_ws_frames_back[ws_b]++;
    }
    if (g_widescreen) for (unsigned k = 0; k < n; k++) {   /* build 248: 2D pieces the game parks just off its 640-wide picture (the
            next name plate on the team select) were never visible on a Dreamcast; 16:9 would show them, so they are dropped.
            Only flat 2D (all three depths equal, in the game's overlay range 1/w >= 1) lying wholly left of 0 or right of 640, and
            never a layer widened above; 3D (the side views in matches) is untouched. */
        if (gpu_st[k].flags & 0x80) continue;
        Vtx *o = &gpu_vtx[3 * k]; float z = o[0].z;
        if (o[1].z != z || o[2].z != z || !(z >= 1.0f && z < 1e30f)) continue;
        float mn = fminf(o[0].x, fminf(o[1].x, o[2].x)), mx = fmaxf(o[0].x, fmaxf(o[1].x, o[2].x));
        if (mx <= 0.0f || mn >= 640.0f) { o[1] = o[0]; o[2] = o[0]; g_ws_offpic++; }   /* degenerate: nothing is drawn */
    }
    ws_plane_keep = ws_b >= 0; g_gpu_where = 11;
    glViewport(0, 0, GPU_SCREEN_W, GPU_SCREEN_H);
    glDepthRangef(-1.0f, 1.0f);   /* window depth = our depth exactly: vitaGL's default range maps it to 0.5 + d/2, and near 0.5 a float only has
                                     ~6e-8 resolution - every 1/w x 2^-16 depth (about 1e-9) would collapse to the same value */
    glDisable(GL_SCISSOR_TEST);
    glDepthMask(GL_TRUE);
    g_gpu_where = 12; glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT); g_gpu_where = 13;
    glEnable(GL_SCISSOR_TEST); glScissor(GPU_VIEW_X, 0, GPU_VIEW_W, GPU_SCREEN_H);   /* nothing outside the 4:3 area (the viewport stays full screen: vitaGL resets it around clears) */
    glEnable(GL_DEPTH_TEST);
    if (ws_b >= 0) { GLuint bt_ = ws_back_tex(&ws_back[ws_b]); if (bt_) ws_draw_backdrop(bt_, ws_fade_tint(&ws_back[ws_b], ws_bcol)); else ws_plane_keep = 0; }   /* build 194 */
    gpu_background(snap);
    /* the whole frame's vertices go to the GPU once (a buffer object), so the draw calls do not copy their vertices one by one */
    static GLuint vbo; if (!vbo) glGenBuffers(1, &vbo);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    uint64_t tb_ = sceKernelGetProcessTimeWide(); gpu_t_copy += tb_ - ta_;
    g_gpu_where = 14; glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(Vtx) * 3 * (n ? n : 1)), gpu_vtx, GL_STREAM_DRAW); g_gpu_where = 15;
    gpu_t_vbo += sceKernelGetProcessTimeWide() - tb_;
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vtx), (void *)offsetof(Vtx, x));
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vtx), (void *)offsetof(Vtx, u));
    glVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), (void *)offsetof(Vtx, col));
    glVertexAttribPointer(3, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), (void *)offsetof(Vtx, off));
    int st_sc = -1;
    int st_dtest = -1, st_dfn = -1, st_dmask = -1, st_blend = -1; GLuint st_tex = 0; float st_mode[4] = { -9, -9, -9, -9 }, st_off = -9.0f; int st_prog = -1;
    float pt_ref = (float)(snap[1] & 0xFFu) / 255.0f;
    unsigned k = 0, draws = 0;
    while (k < n) {
        const GpuSt *t = &gpu_st[k];
        unsigned e = k + 1;
        while (e < n) { const GpuSt *u = &gpu_st[e];
            if (u->list != t->list) break;
            if (!(gpu_dbg & 128)) { if (u->isp != t->isp || u->tsp != t->tsp || u->tcw != t->tcw || u->flags != t->flags) break; }
            else {   /* build 134: compare only the bits this loop turns into GL state (the rest - culling, colour format, gouraud and uv16, already
                        applied to the vertices - does not change what is drawn): depth function and depth-write bits of ISP; of TSP the blend
                        factors (translucent list), the alpha bits, filter/clamp/flip, shading instruction and, when textured, the size bits;
                        the texture word when textured; the textured and offset flags */
                if (((u->flags ^ t->flags) & 5u) || ((u->isp ^ t->isp) & 0xE4000000u)) break;
                uint32_t tm = 0x001FE0C0u | (t->list == 2 ? 0xFC000000u : 0u) | ((t->flags & 1u) ? 0x3Fu : 0u);
                if ((u->tsp ^ t->tsp) & tm) break;
                if ((t->flags & 1u) && u->tcw != t->tcw) break;
            }
            e++; }
        /* state for this run of triangles - only what changed since the previous run (each GL call costs CPU time in vitaGL) */
        int dt = (gpu_dbg & 1) ? 0 : 1;
        if (dt != st_dtest) { if (dt) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST); st_dtest = dt; }
        int df = (t->isp >> 29) & 7; if (df != st_dfn) { glDepthFunc(gpu_depth_fn[df]); st_dfn = df; }
        /* translucent polygons never write depth (as in the exact PC renderer): their see-through margins would otherwise hide
           whatever is sorted after them - body parts cut off in chunks, the crowd drawn over the cage */
        int dm = ((t->isp >> 26) & 1) || t->list == 2 ? 0 : 1; if (dm != st_dmask) { glDepthMask(dm ? GL_TRUE : GL_FALSE); st_dmask = dm; }
        int bl = (t->list == 2 && !(gpu_dbg & 8)) ? (int)(0x100 | ((t->tsp >> 26) & 0x3F)) : 0;
        if (bl != st_blend) {
            if (!bl) glDisable(GL_BLEND);
            else { if (st_blend <= 0) glEnable(GL_BLEND);   /* also on the frame's first run (st_blend -1): frames with only translucent polygons
                                                                  (intro logos, 2D screens) were drawn with blending off - see-through texels showed as solid colour */
                   glBlendFunc(gpu_blend(t->tsp >> 29, 1), gpu_blend(t->tsp >> 26, 0)); }
            st_blend = bl;
        }
        float mode[4] = { -1.0f, (float)((t->tsp >> 20) & 1), (float)((t->tsp >> 19) & 1), t->list == 4 ? pt_ref : -1.0f };
        if (t->list == 0) mode[1] = 0.0f;                                     /* opaque: alpha not used */
        int bound = 0;
        if ((t->flags & 1) && !(gpu_dbg & 4)) {
            GpuTex *te = gpu_texture_entry(t->tcw, t->tsp);
            if (te) { bound = 1;
                if (te->id != st_tex) { glBindTexture(GL_TEXTURE_2D, te->id); st_tex = te->id; }
                uint32_t par = (t->tsp >> 13) & 0x3F;                         /* filter, clamp and flip bits */
                if (par != te->par) {
                    GLint filt = (par & 3) ? GL_LINEAR : GL_NEAREST;
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filt); glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filt);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, (t->tsp >> 16) & 1 ? GL_CLAMP_TO_EDGE : (t->tsp >> 18) & 1 ? GL_MIRRORED_REPEAT : GL_REPEAT);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, (t->tsp >> 15) & 1 ? GL_CLAMP_TO_EDGE : (t->tsp >> 17) & 1 ? GL_MIRRORED_REPEAT : GL_REPEAT);
                    te->par = par;
                }
                mode[0] = (float)((t->tsp >> 6) & 3);
            }
        }
        { int pg = (t->list == 4) * 5 + (int)mode[0] + 1; if (pg != st_prog) { gpu_use(pg); st_prog = pg; st_mode[0] = -9.0f; st_off = -9.0f; } }   /* alpha-test program only for punch-through */
        if (memcmp(mode, st_mode, sizeof mode)) { glUniform4fv(gpu_u_mode, 1, mode); memcpy(st_mode, mode, sizeof mode); }
        float off = (gpu_dbg & 2) ? 2.0f : (t->flags & 4) ? 1.0f : 0.0f;
        if (off != st_off) { glUniform1f(gpu_u_off, off); st_off = off; }
        if (ws_clip_rest || ws_clip_l2) { int sc = ws_clip_rest ? !(t->flags & 0x80) : (t->list == 2 && !(t->flags & 0x80) && (((t->tcw >> 27) & 7u) == 5u || ((t->tcw >> 27) & 7u) == 6u));   /* build 251: only the palette sprites (wrestlers, names), not the translucent swirl layers */ if (sc != st_sc) { if (sc) glScissor((GPU_SCREEN_W - 725) / 2, 0, 725, GPU_SCREEN_H); else glScissor(0, 0, GPU_SCREEN_W, GPU_SCREEN_H); st_sc = sc; } }   /* build 197: only the widened layers reach past 4:3 */
        g_gpu_where = 16; g_gpu_prog++; glDrawArrays(GL_TRIANGLES, (GLint)(3 * k), (GLsizei)(3 * (e - k))); g_gpu_where = 17; g_gpu_sub = 0;
        if (shot && gpu_shot_txt) {
            float y0 = 1e9f, y1 = -1e9f; for (unsigned q = 3 * k; q < 3 * e; q++) { if (gpu_vtx[q].y < y0) y0 = gpu_vtx[q].y; if (gpu_vtx[q].y > y1) y1 = gpu_vtx[q].y; }
            fprintf(gpu_shot_txt, "%u %08X %08X %08X %d %4u | %ux%u fmt %u vq %u mip %u nontw %u bound %d | y %.0f..%.0f\n", t->list, t->isp, t->tsp, t->tcw, t->flags, e - k,
                8u << ((t->tsp >> 3) & 7), 8u << (t->tsp & 7), (t->tcw >> 27) & 7, (t->tcw >> 30) & 1, (t->tcw >> 31) & 1, (t->tcw >> 26) & 1, bound, y0, y1);
        }
        draws++;
        k = e;
    }
    uint64_t t1 = sceKernelGetProcessTimeWide();
    if (shot && g_widescreen) {   /* build 199: with a capture, every full-width layer's texture (whole, as stored) and its identity, for 16:9 artwork */
        uint32_t done_[16]; int nd_ = 0; static uint32_t *tb_; if (!tb_) tb_ = (uint32_t *)malloc(1024 * 1024 * 4);
        for (unsigned m = 0; m < ws_nmark && tb_; m++) { const GpuSt *st = &gpu_st[ws_mark[m]]; if (!(st->flags & 1)) continue;
            int dup = 0; for (int q = 0; q < nd_; q++) if (done_[q] == st->tcw) dup = 1; if (dup || nd_ >= 16) continue; done_[nd_++] = st->tcw;
            unsigned w = 8u << ((st->tsp >> 3) & 7), h = 8u << (st->tsp & 7); uint32_t sg = ws_sig(st->tcw);
            if (!gpu_convert_fast(st->tcw, st->tsp, w, h, tb_)) continue;
            char p[96]; snprintf(p, sizeof p, "ux0:data/wpd/shot_%03u_tex_%08X.tga", gpu_shot_no, sg);
            FILE *f = fopen(p, "wb"); if (!f) continue;
            uint8_t hd[18] = {0}; hd[2] = 2; hd[12] = w & 255; hd[13] = w >> 8; hd[14] = h & 255; hd[15] = h >> 8; hd[16] = 32; hd[17] = 8 | 0x20;   /* top-down */
            fwrite(hd, 1, 18, f);
            for (unsigned i = 0; i < w * h; i++) { uint8_t *q = (uint8_t *)&tb_[i], t = q[0]; q[0] = q[2]; q[2] = t; }
            fwrite(tb_, 4, w * h, f); fclose(f);
            if (gpu_shot_txt) fprintf(gpu_shot_txt, "full-width layer texture %08X (%ux%u) identity %08X -> %s\n", st->tcw, w, h, sg, p); } }
    if (shot) { if (gpu_shot_txt) { fclose(gpu_shot_txt); gpu_shot_txt = NULL; } gpu_shot_save(); }
    if (g_menu_open) menu_draw();   /* build 212 */
    g_gpu_where = 6; vglSwapBuffers(GL_FALSE); g_gpu_where = 7; g_gpu_draws_done++;
    uint64_t t2 = sceKernelGetProcessTimeWide();
    {   /* slow frames (> 40 ms on this thread): what took the time */
        static uint64_t tex_prev; static unsigned long conv_prev; uint64_t tex_now = gpu_t_tex;
        if (t2 - t0 > 40000) fprintf(stderr, "  SLOW DRAW frame %u: %.1f ms (build %.1f, of it textures %.1f ms, %lu converted; swap %.1f), %u tris, %u draws\n",
            gpu_frames, (t2 - t0) / 1000.0, (t1 - t0) / 1000.0, (tex_now >= tex_prev ? tex_now - tex_prev : tex_now) / 1000.0, gpu_tex_converted - conv_prev, (t2 - t1) / 1000.0, n, draws);
        tex_prev = tex_now; conv_prev = gpu_tex_converted; }
    { uint64_t a = sceKernelGetProcessTimeWide(); gpu_tex_trim(); uint64_t b = sceKernelGetProcessTimeWide(); if (b - a > 20000) fprintf(stderr, "  SLOW texture-cache trim: %.1f ms\n", (b - a) / 1000.0); }
    if (0)
    gpu_tex_trim();
    gpu_t_build += t1 - t0; gpu_t_swap += t2 - t1; gpu_t_draws += draws; gpu_t_n++;
    if (gpu_t_n == 300) { VLOG( "GPU timing over 300 frames: build/submit %.2f ms (%.0f draw calls), swap %.2f ms, texture work %.2f ms per frame [%s]\n",
        gpu_t_build / 300000.0, gpu_t_draws / 300.0, gpu_t_swap / 300000.0, gpu_t_tex / 300000.0,
        gpu_t_build > gpu_t_swap ? "CPU-bound: draw-call building on the drawing thread" : "GPU-bound or display wait: time spent in the swap");
        VLOG( "  waits per frame: game at the 2-frame limit %.2f ms, game on a full ring %.2f ms, decoder for the drawing thread %.2f ms\n",
            ta_w_cap / 300000.0, ta_w_ring / 300000.0, ta_w_draw / 300000.0); ta_w_cap = ta_w_ring = ta_w_draw = 0;
        VLOG( "  drawing split per frame: order+sort %.2f ms, vertex copy %.2f ms, vertex upload %.2f ms, rest of the draw loop %.2f ms (textures excluded); %.0f triangles, %.0f translucent%s\n",
            gpu_t_sort / 300000.0, gpu_t_copy / 300000.0, gpu_t_vbo / 300000.0, ((double)gpu_t_build - gpu_t_sort - gpu_t_copy - gpu_t_vbo - gpu_t_tex) / 300000.0, gpu_t_ntr / 300.0, gpu_t_ntl / 300.0, (gpu_dbg & 256) ? " [qsort]" : "");
        gpu_t_sort = gpu_t_copy = gpu_t_vbo = gpu_t_ntr = gpu_t_ntl = 0;
        VLOG( "  texture work split per frame: content checks %.2f ms, conversion %.2f ms, upload %.2f ms; converted per frame:", gpu_t_hash / 300000.0, gpu_t_conv / 300000.0, gpu_t_up / 300000.0);
        for (int f = 0; f < 8; f++) if (gpu_cv_n[f]) VLOG( " fmt %d %.2f (%.0f texels each)", f, gpu_cv_n[f] / 300.0, (double)gpu_cv_tx[f] / gpu_cv_n[f]);
        VLOG( "%s\n", gpu_conv_slow ? " [per-texel palette loop]" : "");
        VLOG( "  texture remakes over 300 frames: new %lu (%.1f ms), palette changed only %lu (%.1f ms), pixels changed %lu (%.1f ms)\n", gpu_rm_n[0], gpu_rm_us[0] / 1000.0, gpu_rm_n[1], gpu_rm_us[1] / 1000.0, gpu_rm_n[2], gpu_rm_us[2] / 1000.0);
        if (g_widescreen) { VLOG( "  16:9: %lu off-picture 2D triangles dropped, %lu banner pieces added over 300 frames\n", g_ws_offpic, g_ws_loop_added); g_ws_offpic = 0; g_ws_loop_added = 0; }   /* build 248 */
        VLOG( "  GPU palette textures over 300 frames: %u made, %u palettes made, %u palette-only relinks, %u pool-busy fallbacks%s\n", gpu_pal_tex, gpu_pal_made, gpu_pal_relink, gpu_pal_full, (gpu_dbg & 2048) ? " [off: gpu_debug 2048]" : "");
        gpu_pal_tex = gpu_pal_made = gpu_pal_relink = gpu_pal_full = 0;
        memset(gpu_rm_n, 0, sizeof gpu_rm_n); memset(gpu_rm_us, 0, sizeof gpu_rm_us); gpu_rm_slow = 0; gpu_t_hash = gpu_t_conv = gpu_t_up = 0; memset(gpu_cv_n, 0, sizeof gpu_cv_n); memset(gpu_cv_tx, 0, sizeof gpu_cv_tx);
        gpu_t_build = gpu_t_swap = gpu_t_tex = gpu_t_draws = 0; gpu_t_n = 0; }
    if (gpu_frames <= 3 || gpu_frames % 600 == 0)
    {   VLOG( "GPU frame %u: %u triangles in %u draws; textures cached %u, converted so far %lu (content checks %lu); free GPU memory %u KB, RAM pool %u KB\n", gpu_frames, n, draws, gpu_tex_count, gpu_tex_converted, gpu_tex_checked, gpu_mem_free_kb(0), gpu_mem_free_kb(1));
        if (n) { const Tri *t = &tris[gpu_order[n / 2]]; VLOG( "  sample: list %d isp %08X tsp %08X tcw %08X flags %d v0 (%.1f, %.1f, 1/w %g) col %08X\n",
            t->list, t->isp, t->tsp, t->tcw, t->flags, t->v[0].x, t->v[0].y, t->v[0].z, t->v[0].col); } }
}

/* ---- drawing thread (core 1): the decoder hands over a finished frame and keeps decoding into the other triangle buffer ---- */
static Tri *gpu_hand_tris; static unsigned gpu_hand_n; static uint32_t gpu_hand_snap[8];
static volatile int gpu_hand_full;                       /* 1: a frame is waiting for / being drawn by the drawing thread */
static Tri *gpu_spare;                                   /* the buffer the decoder gets back */
static void *gpu_thread(void *p) {
    (void)p;
    sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_1);
    for (;;) {
        if (!__atomic_load_n(&gpu_hand_full, __ATOMIC_ACQUIRE)) {
            static unsigned seen_;   /* build 212: while the options menu is open (the game waits), draw the last frame again with the menu over it */
            if (g_menu_open && gpu_hand_tris && g_menu_redraw != seen_ && __sync_bool_compare_and_swap(&gpu_hand_full, 0, 2)) {   /* 2: held while redrawing, so the decoder cannot hand over (and reuse) this buffer meanwhile */
                seen_ = g_menu_redraw; gpu_draw(gpu_hand_tris, gpu_hand_n, gpu_hand_snap); __atomic_store_n(&gpu_hand_full, 0, __ATOMIC_RELEASE); }
            sceKernelDelayThread(100); continue; }
        gpu_draw(gpu_hand_tris, gpu_hand_n, gpu_hand_snap);
        __atomic_store_n(&gpu_hand_full, 0, __ATOMIC_RELEASE);
    }
    return NULL;
}
static void gpu_frame(const uint32_t *snap) {            /* decoder thread, at an end-of-frame marker */
    static int started;
    if (!started) {
        started = 1; gpu_spare = (Tri *)malloc(sizeof(Tri) * MAXTRI);
        pthread_t th; pthread_attr_t at; pthread_attr_init(&at); pthread_attr_setstacksize(&at, 512 * 1024);
        if (!gpu_spare || pthread_create(&th, &at, gpu_thread, NULL)) { fprintf(stderr, "GPU: drawing thread not started\n"); started = 2; }
    }
    if (started == 2) { gpu_draw(tris, ntri, snap); return; }          /* fallback: draw on this thread */
    { uint64_t w0 = ta_now_us(); while (__atomic_load_n(&gpu_hand_full, __ATOMIC_ACQUIRE)) sceKernelDelayThread(100); ta_w_draw += ta_now_us() - w0; }   /* previous frame still drawing */
    Tri *done = tris; tris = gpu_spare; gpu_spare = done;               /* swap buffers: keep decoding into the free one */
    gpu_hand_tris = done; gpu_hand_n = ntri; memcpy(gpu_hand_snap, snap, sizeof gpu_hand_snap);
    __atomic_store_n(&gpu_hand_full, 1, __ATOMIC_RELEASE);
}
