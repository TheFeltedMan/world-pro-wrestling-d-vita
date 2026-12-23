#!/usr/bin/env python3
"""Build 182: patch generated code for real task switches (see ctxsw.c).
 - every call of the save routine 8C0B6A6C: the caller records a host continuation first (__builtin_setjmp in its own frame);
   when a guest longjmp later resumes that context, execution continues right after the call with every register reloaded;
 - the load routine 8C0B6898 ends in sh4_ctx_jump(c, <buffer it was given>).
Usage: ctxhook.py GEN_DIR"""
import os, re, sys

PROTO = 'void *sh4_ctx_slot(SH4 *c); void sh4_ctx_jump(SH4 *c, uint32_t buf);\n'
PRAGMA = '#pragma GCC diagnostic ignored "-Wunused-label"\n'

def main():
    d = sys.argv[1]; nsave = njump = 0
    for fn in sorted(os.listdir(d)):
        if not fn.startswith('gen_') or not fn.endswith('.c'): continue
        p = os.path.join(d, fn); s = open(p).read(); o = s
        k = s.count('SO_ f_8c0b6a6c(c); SIF_')
        if k:
            s = s.replace('SO_ f_8c0b6a6c(c); SIF_',
                          'SO_ { void **jb_ = (void **)sh4_ctx_slot(c); if (__builtin_setjmp(jb_)) { SIF_ FSI_ } else { f_8c0b6a6c(c); SIF_ } }')
            nsave += k
        if 'void f_8c0b6898(SH4 *c) {' in s:
            a = s.index('void f_8c0b6898(SH4 *c) {'); b = s.index('\n}\n', a)
            body = s[a:b]
            body = body.replace('uint32_t sp0_ = R15; (void)sp0_;', 'uint32_t sp0_ = R15; (void)sp0_; const uint32_t buf0_ = R4;', 1)
            r = body.count('SO_ SH4_RETCHK(c,sp0_,0x8C0B6898u); return;')
            body = body.replace('SO_ SH4_RETCHK(c,sp0_,0x8C0B6898u); return;', 'SO_ sh4_ctx_jump(c, buf0_); SH4_RETCHK(c,sp0_,0x8C0B6898u); return;')
            if r == 0 or 'buf0_ = R4' not in body: sys.exit('8C0B6898: pattern not found')
            s = s[:a] + body + s[b:]; njump += r
        if s != o:
            if PROTO not in s: s = s.replace(PRAGMA, PRAGMA + PROTO, 1)
            open(p, 'w').write(s); print(f'{fn}: patched')
    print(f'save sites: {nsave}, load returns: {njump}')
    if nsave == 0 or njump == 0: sys.exit('nothing patched')

main()
