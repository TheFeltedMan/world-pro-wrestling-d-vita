#!/usr/bin/env python3
"""mkhelpers.py - native_helpers.inc: inline copies of the graphics-library helpers called by 8C163978's native (native.c),
made from their translation: the same statements on c->r directly, with the same entry step. (Replaces the one-off script of
build 95; regen.py checks that the result is the same file.)
Usage: mkhelpers.py GEN_DIR > native_helpers.inc"""
import glob, re, sys
HELPERS = ['8c171278', '8c171f44', '8c17214a', '8c17153c', '8c171490', '8c171efc', '8c1712d6']
def fn(d, a):
    for g in sorted(glob.glob(d + '/gen_*.c')):
        t = open(g).read()
        k = t.find(f'\nvoid f_{a}(SH4 *c) {{')
        if k >= 0:
            return t[k + 1:t.index('\n}\n', k) + 3]
    sys.exit('not found: ' + a)
out = ['/* inline copies of the graphics-library helpers called by 8C163978 (generated from the translation by a one-off script, build 95):',
       '   the same statements on c->r directly, with the same entry step (sh4_enter: interrupt check and profiler mark) */',
       '#pragma GCC diagnostic push', '#pragma GCC diagnostic ignored "-Wunused-label"']
out += [f'#define R{i} (r_[{i}])' for i in range(16)] + ['#define T_ (c->t)']
for a in HELPERS:
    L = fn(sys.argv[1], a).split('\n')
    body = []
    for l in L[1:]:
        if l.startswith('  sh4_enter(') or l.startswith('  uint32_t R0=') or l.startswith('  uint32_t sp0_') or l == '}' or l == '':
            continue
        l = re.sub(r'SO_ SH4_RETCHK\(c,sp0_,0x[0-9A-F]+u\); return;', 'goto h_end;', l)
        body.append(l)
    out.append(f'static inline void h_{a}(SH4 *c) {{')
    out.append(f'  sh4_enter(c,0x{a.upper()}u);'.replace('0X8C', '0x8C'))
    out.append('  uint8_t *const ram_ = g_ram; uint32_t *const r_ = c->r;')
    out += body
    out.append(' h_end: ;')
    out.append('}')
out += [f'#undef R{i}' for i in range(16)] + ['#undef T_', '#pragma GCC diagnostic pop']
print('\n'.join(out))
