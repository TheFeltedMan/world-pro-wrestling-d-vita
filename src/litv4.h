/* build 153: four-lane float vectors for the lighting batch of 8C1798B4 - NEON on the Vita, plain loops elsewhere (the PC check
   runs the same batch logic). Only operations whose results equal the scalar IEEE ones lane by lane are used: multiply, multiply-
   accumulate as separate multiply then add (NEON VMLA is not fused), negate, compare, select. NEON flushes denormals and uses the
   default NaN, so callers check exponent ranges (LV_RNG) so that neither can arise. */
#ifndef LITV4_H
#define LITV4_H
#include <stdint.h>
#include <string.h>
#if defined(__ARM_NEON__) || defined(__ARM_NEON)
#include <arm_neon.h>
typedef float32x4_t lv4f; typedef uint32x4_t lv4u;
#define LV_LD(p) vld1q_f32(p)
#define LV_ST(p, v) vst1q_f32((p), (v))
#define LV_DUP(x) vdupq_n_f32(x)
#define LV_MUL(a, b) vmulq_f32((a), (b))
#define LV_MLA(acc, a, b) vmlaq_f32((acc), (a), (b))          /* acc + a*b, product rounded first */
#define LV_NEG(a) vnegq_f32(a)
#define LV_LT0(a) vcltq_f32((a), vdupq_n_f32(0.0f))
#define LV_SEL(msk, a, b) vbslq_f32((msk), (a), (b))
#define LV_AND(a, b) vandq_u32((a), (b))
#define LV_OR(a, b) vorrq_u32((a), (b))
#define LV_NOT(a) vmvnq_u32(a)
#define LV_ONES() vdupq_n_u32(0xFFFFFFFFu)
static inline lv4u LV_RNG(lv4f v, int lo, int hi) {
    uint32x4_t a = vandq_u32(vreinterpretq_u32_f32(v), vdupq_n_u32(0x7FFFFFFFu)), e = vshrq_n_u32(a, 23);
    return vorrq_u32(vceqq_u32(a, vdupq_n_u32(0)), vandq_u32(vcgeq_u32(e, vdupq_n_u32((uint32_t)lo)), vcleq_u32(e, vdupq_n_u32((uint32_t)hi))));
}
static inline int LV_ALL(lv4u m) { uint32x2_t h = vand_u32(vget_low_u32(m), vget_high_u32(m)); return (vget_lane_u32(h, 0) & vget_lane_u32(h, 1)) == 0xFFFFFFFFu; }
#else
typedef struct { float v[4]; } lv4f; typedef struct { uint32_t v[4]; } lv4u;
static inline lv4f LV_LD(const float *p) { lv4f r; memcpy(r.v, p, 16); return r; }
#define LV_ST(p, x) memcpy((p), (x).v, 16)
static inline lv4f LV_DUP(float x) { lv4f r; for (int i = 0; i < 4; i++) r.v[i] = x; return r; }
static inline lv4f LV_MUL(lv4f a, lv4f b) { lv4f r; for (int i = 0; i < 4; i++) r.v[i] = a.v[i] * b.v[i]; return r; }
static inline lv4f LV_MLA(lv4f c, lv4f a, lv4f b) { lv4f r; for (int i = 0; i < 4; i++) { volatile float p = a.v[i] * b.v[i]; r.v[i] = c.v[i] + p; } return r; }
static inline lv4f LV_NEG(lv4f a) { lv4f r; for (int i = 0; i < 4; i++) r.v[i] = -a.v[i]; return r; }
static inline lv4u LV_LT0(lv4f a) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = a.v[i] < 0.0f ? 0xFFFFFFFFu : 0u; return r; }
static inline lv4f LV_SEL(lv4u m, lv4f a, lv4f b) { lv4f r; for (int i = 0; i < 4; i++) r.v[i] = m.v[i] ? a.v[i] : b.v[i]; return r; }
static inline lv4u LV_AND(lv4u a, lv4u b) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = a.v[i] & b.v[i]; return r; }
static inline lv4u LV_OR(lv4u a, lv4u b) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = a.v[i] | b.v[i]; return r; }
static inline lv4u LV_NOT(lv4u a) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = ~a.v[i]; return r; }
static inline lv4u LV_ONES(void) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = 0xFFFFFFFFu; return r; }
static inline lv4u LV_RNG(lv4f v, int lo, int hi) { lv4u r; for (int i = 0; i < 4; i++) { uint32_t u; memcpy(&u, &v.v[i], 4); u &= 0x7FFFFFFFu; uint32_t e = u >> 23;
    r.v[i] = (u == 0u || ((int)e >= lo && (int)e <= hi)) ? 0xFFFFFFFFu : 0u; } return r; }
static inline int LV_ALL(lv4u m) { return (m.v[0] & m.v[1] & m.v[2] & m.v[3]) == 0xFFFFFFFFu; }
#endif
/* build 156: more four-lane operations for the 4-vertex lighting kernel */
#if defined(__ARM_NEON__) || defined(__ARM_NEON)
#define LV_LDLANE(p, v, l) vld1q_lane_f32((const float *)(p), (v), (l))
#define LV_ULDLANE(p, v, l) vld1q_lane_u32((const uint32_t *)(p), (v), (l))
#define LV_GET(v, l) vgetq_lane_f32((v), (l))
#define LV_SET(x, v, l) vsetq_lane_f32((x), (v), (l))
#define LV_EXT3(a, b) vextq_f32((a), (b), 3)
#define LV_CVTU(u) vcvtq_f32_u32(u)
#define LV_UDUP(x) vdupq_n_u32(x)
#define LV_UAND(a, b) vandq_u32((a), (b))
#define LV_USHR(a, n) vshrq_n_u32((a), (n))
#define LV_GT(a, b) vcgtq_f32((a), (b))
#define LV_USUB(a, b) vsubq_u32((a), (b))
#define LV_UGET(v, l) vgetq_lane_u32((v), (l))
#define LV_STP(p, v) vst1q_f32((float *)(p), (v))
static inline void LV_T4(lv4f a, lv4f b, lv4f c, lv4f d, lv4f *o) {   /* rows a..d -> o[j] = (a_j, b_j, c_j, d_j) */
    float32x4x2_t t0 = vtrnq_f32(a, b), t1 = vtrnq_f32(c, d);
    o[0] = vcombine_f32(vget_low_f32(t0.val[0]), vget_low_f32(t1.val[0])); o[1] = vcombine_f32(vget_low_f32(t0.val[1]), vget_low_f32(t1.val[1]));
    o[2] = vcombine_f32(vget_high_f32(t0.val[0]), vget_high_f32(t1.val[0])); o[3] = vcombine_f32(vget_high_f32(t0.val[1]), vget_high_f32(t1.val[1]));
}
#else
#define LV_LDLANE(p, w_, l) ({ lv4f r_ = (w_); memcpy(&r_.v[l], (p), 4); r_; })
#define LV_ULDLANE(p, w_, l) ({ lv4u r_ = (w_); memcpy(&r_.v[l], (p), 4); r_; })
#define LV_GET(x, l) ((x).v[l])
#define LV_SET(x, w, l) ({ lv4f r_ = (w); r_.v[l] = (x); r_; })
static inline lv4f LV_EXT3(lv4f a, lv4f b) { lv4f r; r.v[0] = a.v[3]; r.v[1] = b.v[0]; r.v[2] = b.v[1]; r.v[3] = b.v[2]; return r; }
static inline lv4f LV_CVTU(lv4u u) { lv4f r; for (int i = 0; i < 4; i++) r.v[i] = (float)(int32_t)u.v[i]; return r; }
static inline lv4u LV_UDUP(uint32_t x) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = x; return r; }
static inline lv4u LV_UAND(lv4u a, lv4u b) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = a.v[i] & b.v[i]; return r; }
#define LV_USHR(a, n) ({ lv4u r_ = (a); for (int i_ = 0; i_ < 4; i_++) r_.v[i_] >>= (n); r_; })
static inline lv4u LV_GT(lv4f a, lv4f b) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = a.v[i] > b.v[i] ? 0xFFFFFFFFu : 0u; return r; }
static inline lv4u LV_USUB(lv4u a, lv4u b) { lv4u r; for (int i = 0; i < 4; i++) r.v[i] = a.v[i] - b.v[i]; return r; }
#define LV_UGET(x, l) ((x).v[l])
#define LV_STP(p, x) memcpy((p), (x).v, 16)
static inline void LV_T4(lv4f a, lv4f b, lv4f c, lv4f d, lv4f *o) { for (int j = 0; j < 4; j++) { o[j].v[0] = a.v[j]; o[j].v[1] = b.v[j]; o[j].v[2] = c.v[j]; o[j].v[3] = d.v[j]; } }
#endif
/* build 157: lane forms - multiply by lane l of a packed constant vector (keeps constants in few registers) */
#if defined(__ARM_NEON__) || defined(__ARM_NEON)
#define LV_HALF_(q, l) ((l) < 2 ? vget_low_f32(q) : vget_high_f32(q))
#define LV_MULL(v, q, l) vmulq_lane_f32((v), LV_HALF_((q), (l)), (l) & 1)          /* v * q[l] */
#define LV_MLAL(acc, v, q, l) vmlaq_lane_f32((acc), (v), LV_HALF_((q), (l)), (l) & 1)   /* acc + v * q[l] */
#define LV_DUPL(q, l) vdupq_lane_f32(LV_HALF_((q), (l)), (l) & 1)
#else
#define LV_MULL(x, q, l) LV_MUL((x), LV_DUP((q).v[l]))
#define LV_MLAL(acc, x, q, l) LV_MLA((acc), (x), LV_DUP((q).v[l]))
#define LV_DUPL(q, l) LV_DUP((q).v[l])
#endif
static inline int lv_finite(float f) { uint32_t u; memcpy(&u, &f, 4); return ((u >> 23) & 0xFFu) != 0xFFu; }
/* exponent range of a float into lo/hi (zeros ignored); bad = denormal, infinity or NaN */
#define LV_EXR(v, lo, hi, bad) do { uint32_t u_; float v_ = (v); memcpy(&u_, &v_, 4); uint32_t e_ = (u_ >> 23) & 0xFFu; \
        if (u_ & 0x7FFFFFFFu) { if (e_ == 0u || e_ == 255u) bad = 1; else { if ((int)e_ < lo) lo = (int)e_; if ((int)e_ > hi) hi = (int)e_; } } } while (0)
/* allowed exponents for the other factor of products with factors of exponents lo..hi: every nonzero product within 2^-100..2^121
   (then sums of up to 10 such products stay normal and finite); none (lo > hi) if the factor set is empty is not an issue */
static inline void lv_bounds(int lo, int hi, int *blo, int *bhi) {
    if (lo == 999) { *blo = 1; *bhi = 254; return; }
    *blo = 154 - lo; *bhi = 370 - hi; if (*blo < 1) *blo = 1; if (*bhi > 254) *bhi = 254;
}
#endif
