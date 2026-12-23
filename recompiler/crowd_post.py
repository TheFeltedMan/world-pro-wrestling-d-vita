#!/usr/bin/env python3
"""crowd_post.py - the port's own additions to the generated crowd sprite native (8C046A74), applied after make_fast.py.

Takes the generated a74_native function (from make_fast.py's output) and adds, by rule (no game code in this file):
  1. a profiler mark at every label of the item code:  LF_8cXXXXXX[_n]:;  ->  ... SAMPLE_MARK(0x9CXXXXXXu);
  2. the closed-form division (build 141) around each inlined copy of the 32-step division 8C0B6220,
     falling back to the steps for the one input the closed form doesn't cover (0x80000000 / -1);
  3. the oval-shadow hook (build 124) in front of both calls that return to 8C046FF4 (the point transform of pass 0).
Usage: crowd_post.py make_fast_output.c out.inc
"""
import re
import sys

src = open(sys.argv[1]).read()
a = src.index('static int a74_native(SH4 *c) {')
b = src.index('\n}\n', a) + 2
L = src[a:b].split('\n')

DIV_START = '  Q_=(R1>>31)&1; M_=(R2>>31)&1; T_=Q_^M_;'
DIV_END = '  {uint32_t t1_=R1+R2; uint32_t t0_=R1; R1=t1_+T_; T_=(t0_>t1_); if(t1_>R1) T_=1;}'
DIV_OPEN = [
    '  if (!(R1 == 0x80000000u && R0 == 0xFFFFFFFFu) && !div_cf_off()) {   /* build 141: closed form of the 32-step division below (checked',
    '      against it on 2e8 inputs): truncated quotient; T, Q, M as the steps leave them; R2/R3 come back from the stack */',
    '    R2=0x00000000u; { int32_t A_ = (int32_t)R1, D_ = (int32_t)R0; uint32_t q_ = (uint32_t)(A_ / D_), tr_ = (uint32_t)((A_ < 0) ^ (D_ < 0)), b_ = q_ - tr_;',
    '      R1 = q_; T_ = tr_ && q_ == 0u; M_ = (uint32_t)(D_ < 0); Q_ = (b_ & 1u) ? M_ : !M_; }',
    '  } else {',
]
OVAL = '  if (a74_oval_on() && rd32b(ram_,R14+44u)==0u) a74_ext_add(R14, R5);   /* build 124: pass 0 extents for the oval shadow */'

out = []
marks = divs = ovals = 0
in_div = False
for i, l in enumerate(L):
    m = re.match(r'^LF_8c([0-9a-f]{6})(_\d+)?:;$', l)
    if m:
        out.append(f'{l} SAMPLE_MARK(0x9C{m.group(1).upper()}u);'); marks += 1; continue
    if l == '  R2=0x00000000u;' and i + 1 < len(L) and L[i + 1] == DIV_START:
        out += DIV_OPEN; in_div = True; divs += 1
    if l.startswith('  { c->pr=0x8C046FF4u;'):
        out.append(OVAL); ovals += 1
    out.append(l)
    if in_div and l == DIV_END:
        out.append('  }'); in_div = False

if (marks, divs, ovals) != (92, 2, 2) or in_div:
    sys.exit(f'crowd_post.py: unexpected input (marks {marks}, divisions {divs}, oval hooks {ovals})')
open(sys.argv[2], 'w').write('\n'.join(out))
