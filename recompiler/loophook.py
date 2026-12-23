#!/usr/bin/env python3
"""Build 170: put loop hooks into generated code (run after lift.py on the gen directory).
Hook: at the loop label L_<addr>, the current registers are written back (SO_, as the region does at every interrupt check),
then int ovl_<addr>(SH4 *c, uint32_t *r1) runs the loop; on success R1, R3, R4, R5 and T_ are read back and the code continues at
the loop's exit label. On 0 the translated loop runs as before.
Usage: loophook.py GEN_DIR"""
import os, re, sys

HOOKS = [  # (loop label, exit label)
    (0x8C04B464, 0x8C04B478),
]

def main():
    d = sys.argv[1]
    total = 0
    for fn in sorted(os.listdir(d)):
        if not fn.startswith('gen_') or not fn.endswith('.c'): continue
        p = os.path.join(d, fn); s = open(p).read(); orig = s
        for loop, ex in HOOKS:
            lab, exl = f'L_{loop:08x}:;', f'L_{ex:08x}:;'
            if lab not in s: continue
            # split into functions so every patched label has its exit label in the same function
            parts = re.split(r'(?m)^(?=(?:static )?void f_[0-9a-f]{8}(?:_tr|_z|_g)?\(SH4 \*c\) \{)', s)
            out = []
            for part in parts:
                if lab in part:
                    if exl not in part: sys.exit(f'{fn}: {lab} without {exl} in the same function')
                    if part.count(lab) != 1: sys.exit(f'{fn}: {lab} more than once in one function')
                    hook = (f'{lab} {{ uint32_t r1_ = R1; SO_ if (ovl_{loop:08x}(c, &r1_)) {{ R1 = r1_; R3 = c->r[3]; R4 = c->r[4]; '
                            f'R5 = c->r[5]; T_ = c->t; goto L_{ex:08x}; }} }}')
                    part = part.replace(lab, hook); total += 1
                out.append(part)
            s = ''.join(out)
            proto = f'int ovl_{loop:08x}(SH4 *c, uint32_t *r1);\n'
            if proto not in s: s = s.replace('#pragma GCC diagnostic ignored "-Wunused-label"\n', '#pragma GCC diagnostic ignored "-Wunused-label"\n' + proto, 1)
        if s != orig: open(p, 'w').write(s); print(f'{fn}: hooked')
    print(f'loop hooks placed: {total}')
    if total == 0: sys.exit('no hook placed')

main()
