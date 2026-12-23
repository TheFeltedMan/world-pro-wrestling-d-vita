#!/usr/bin/env python3
"""arm2c.py - static translation of the AICA sound program (ARM7, ARM state) into C, for arm7.c's native dispatch.
Usage: arm2c.py sound_ram.bin coverage.cov out.c
Only instructions seen executing (coverage bitmap) are translated. Regions are runs of consecutive covered, translatable
instructions; any instruction can be entered (switch labels). Semantics mirror arm7.c exactly; interrupts and the idle stop
are only checked by the caller between regions, so a region ends after every store that may reach a register (>= 0x800000),
before 0x194 (the idle stop), and after any write to R15. Not translated (left to the interpreter): MSR, SWP, mode changes
(S bit with R15, LDM/STM with ^), SWI, undefined and coprocessor instructions."""
import sys, struct
ram = open(sys.argv[1], 'rb').read(); cov = open(sys.argv[2], 'rb').read(); out = sys.argv[3]
hot = None
if len(sys.argv) > 4:   # build 191: per-instruction execution counts (uint32 per word) -> hot regions first in the code
    import array as _a; hot = _a.array('I'); hot.frombytes(open(sys.argv[4], 'rb').read())
STOP = 0x194
def covered(pc): w = pc >> 2; return (cov[w >> 3] >> (w & 7)) & 1
def op_at(pc): return struct.unpack_from('<I', ram, pc)[0]
COND = ['(f & Z_)', '!(f & Z_)', '(f & C_)', '!(f & C_)', '(f & N_)', '!(f & N_)', '(f & V_)', '!(f & V_)',
        '((f & C_) && !(f & Z_))', '(!(f & C_) || (f & Z_))', '(!!(f & N_) == !!(f & V_))', '(!!(f & N_) != !!(f & V_))',
        '(!(f & Z_) && (!!(f & N_) == !!(f & V_)))', '((f & Z_) || (!!(f & N_) != !!(f & V_)))', '1', '0']
def kind(op):
    t = (op >> 25) & 7
    if t in (0, 1):
        if (op & 0x0FC000F0) == 0x90: return 'mul' if ((op >> 16) & 15) != 15 else None
        if (op & 0x0F8000F0) == 0x00800090: return 'mull' if 15 not in (((op >> 16) & 15), ((op >> 12) & 15)) else None
        if (op & 0x0FB00FF0) == 0x01000090: return None
        if (op & 0x0E000090) == 0x90 and (op & 0x60): 
            rn = (op >> 16) & 15; P = (op >> 24) & 1; W = (op >> 21) & 1
            if rn == 15 and (not P or W): return None
            if ((op >> 12) & 15) == 15: return None
            return 'half'
        if (op & 0x0FBF0FFF) == 0x010F0000: return 'mrs' if ((op >> 12) & 15) != 15 else None
        if (op & 0x0DB0F000) == 0x0120F000: return None
        S = (op >> 20) & 1; rd = (op >> 12) & 15; opc = (op >> 21) & 15
        if S and rd == 15 and opc not in (8, 9, 10, 11): return None
        return 'dp'
    if t in (2, 3):
        if (op & (1 << 25)) and (op & 0x10): return None
        rn = (op >> 16) & 15; P = (op >> 24) & 1; W = (op >> 21) & 1
        if rn == 15 and (not P or W): return None
        return 'ldst'
    if t == 4:
        if (op >> 22) & 1: return None
        rn = (op >> 16) & 15
        if rn == 15: return None
        return 'ldm'
    if t == 5: return 'b'
    return None
def R(i, pc, plus=0): return '0x%08Xu' % ((pc + 8 + plus) & 0xFFFFFFFF) if i == 15 else 'r[%d]' % i
def rot_imm(op):
    rr = ((op >> 8) & 15) * 2; i = op & 0xFF
    return ((i >> rr) | (i << (32 - rr))) & 0xFFFFFFFF if rr else i, rr
def shift_imm_c(rmexpr, typ, amt, cvar, outv):
    # returns C statements computing outv (value) and sc (carry out) exactly as shift_imm()
    if typ == 0:
        if amt == 0: return '%s = %s; sc = %s;' % (outv, rmexpr, cvar)
        return 'sc = (%s >> %d) & 1u; %s = %s << %d;' % (rmexpr, 32 - amt, outv, rmexpr, amt)
    if typ == 1:
        if amt == 0: return 'sc = %s >> 31; %s = 0;' % (rmexpr, outv)
        return 'sc = (%s >> %d) & 1u; %s = %s >> %d;' % (rmexpr, amt - 1, outv, rmexpr, amt)
    if typ == 2:
        if amt == 0: return 'sc = %s >> 31; %s = (uint32_t)((int32_t)%s >> 31);' % (rmexpr, outv, rmexpr)
        return 'sc = (%s >> %d) & 1u; %s = (uint32_t)((int32_t)%s >> %d);' % (rmexpr, amt - 1, outv, rmexpr, amt)
    if amt == 0: return 'sc = %s & 1u; %s = (%s << 31) | (%s >> 1);' % (rmexpr, outv, cvar, rmexpr)
    return 'sc = (%s >> %d) & 1u; %s = (%s >> %d) | (%s << %d);' % (rmexpr, amt - 1, outv, rmexpr, amt, rmexpr, 32 - amt)
def body(pc, op, k, region_pcs):
    """C for one instruction (inside its condition). Returns (code, ends) where ends: 'none' | 'maybe' (code exits itself)."""
    L = []; nxt = pc + 4
    def exit_to(expr): return 'EXIT(%s);' % expr
    if k == 'b':
        off = ((op & 0xFFFFFF) ^ 0x800000) - 0x800000
        tgt = (pc + 8 + off * 4) & 0xFFFFFFFF
        if (op >> 24) & 1: L.append('r[14] = 0x%08Xu;' % nxt)
        L.append('JUMP(0x%08Xu);' % tgt)
        return ' '.join(L)
    if k == 'mul':
        rd = (op >> 16) & 15; rn = (op >> 12) & 15; rs = (op >> 8) & 15; rm = op & 15
        L.append('{ uint32_t v = %s * %s;' % (R(rm, pc), R(rs, pc)))
        if op & (1 << 21): L.append('v += %s;' % R(rn, pc))
        L.append('r[%d] = v;' % rd)
        if op & (1 << 20): L.append('f = (f & ~(N_ | Z_)) | (v & N_) | (v ? 0 : Z_);')
        L.append('}'); return ' '.join(L)
    if k == 'mull':
        hi = (op >> 16) & 15; lo = (op >> 12) & 15; rs = (op >> 8) & 15; rm = op & 15
        if op & (1 << 22): L.append('{ uint64_t v = (uint64_t)((int64_t)(int32_t)%s * (int64_t)(int32_t)%s);' % (R(rm, pc), R(rs, pc)))
        else: L.append('{ uint64_t v = (uint64_t)%s * %s;' % (R(rm, pc), R(rs, pc)))
        if op & (1 << 21): L.append('v += ((uint64_t)r[%d] << 32) | r[%d];' % (hi, lo))
        L.append('r[%d] = (uint32_t)v; r[%d] = (uint32_t)(v >> 32);' % (lo, hi))
        if op & (1 << 20): L.append('f = (f & ~(N_ | Z_)) | ((uint32_t)(v >> 32) & N_) | (v ? 0 : Z_);')
        L.append('}'); return ' '.join(L)
    if k == 'mrs':
        rd = (op >> 12) & 15
        return 'r[%d] = %s;' % (rd, 's->spsr' if op & (1 << 22) else 'f')
    if k == 'half':
        rn = (op >> 16) & 15; rd = (op >> 12) & 15; P = (op >> 24) & 1; U = (op >> 23) & 1; W = (op >> 21) & 1; Ld = (op >> 20) & 1
        off = ('0x%Xu' % (((op >> 4) & 0xF0) | (op & 15))) if op & (1 << 22) else R(op & 15, pc)
        sh = (op >> 5) & 3
        L.append('{ uint32_t base = %s, off = %s, a = %s;' % (R(rn, pc), off, ('base + off' if U else 'base - off') if P else 'base'))
        wb = ('a' if P else ('base + off' if U else 'base - off'))
        if Ld:
            rd_ = {1: 'RD16(a & ~1u)', 2: '(uint32_t)(int32_t)(int8_t)RD8(a)', 3: '(uint32_t)(int32_t)(int16_t)RD16(a & ~1u)'}[sh]
            L.append('uint32_t v = %s;' % rd_)
            if not P or W: L.append('r[%d] = %s;' % (rn, wb))
            L.append('r[%d] = v; }' % rd)
            return ' '.join(L)
        L.append('uint32_t v = %s;' % R(rd, pc, 4 if rd == 15 else 0))
        if sh == 1: L.append('WR16(a & ~1u, (uint16_t)v);')
        if not P or W: L.append('r[%d] = %s;' % (rn, wb))
        if sh == 1: L.append('if (a >= 0x800000u) ' + exit_to('0x%08Xu' % nxt))
        L.append('}'); return ' '.join(L)
    if k == 'ldst':
        rn = (op >> 16) & 15; rd = (op >> 12) & 15; P = (op >> 24) & 1; U = (op >> 23) & 1; B = (op >> 22) & 1; W = (op >> 21) & 1; Ld = (op >> 20) & 1
        L.append('{ uint32_t c = (f >> 29) & 1u, sc, off; (void)c; (void)sc;')
        if op & (1 << 25): L.append(shift_imm_c(R(op & 15, pc), (op >> 5) & 3, (op >> 7) & 31, 'c', 'off'))
        else: L.append('off = 0x%Xu;' % (op & 0xFFF))
        L.append('uint32_t base = %s, a = %s, wb = %s;' % (R(rn, pc), ('base + off' if U else 'base - off') if P else 'base', 'base + off' if U else 'base - off'))
        if Ld:
            L.append('uint32_t v = %s;' % ('RD8(a)' if B else 'RDROT(a)'))
            if not P or W: L.append('r[%d] = %s;' % (rn, 'a' if P else 'wb'))
            if rd == 15: L.append('JUMP(v & ~3u); }'); return ' '.join(L)
            L.append('r[%d] = v; }' % rd); return ' '.join(L)
        L.append('uint32_t v = %s;' % R(rd, pc, 4 if rd == 15 else 0))
        L.append('WR8(a, (uint8_t)v);' if B else 'WR32(a & ~3u, v);')
        if not P or W: L.append('r[%d] = %s;' % (rn, 'a' if P else 'wb'))
        L.append('if (a >= 0x800000u) ' + exit_to('0x%08Xu' % nxt) + ' }')
        return ' '.join(L)
    if k == 'ldm':
        rn = (op >> 16) & 15; P = (op >> 24) & 1; U = (op >> 23) & 1; W = (op >> 21) & 1; Ld = (op >> 20) & 1; lst = op & 0xFFFF
        cnt = bin(lst).count('1')
        L.append('{ uint32_t base = r[%d], nb = %s, a = %s;' % (rn, ('base + %du' if U else 'base - %du') % (4 * cnt),
                 ('base' if U else 'base - %du' % (4 * cnt)) + (' + 4u' if P == U else '')))
        if Ld:
            if W: L.append('r[%d] = nb;' % rn)
            for i in range(16):
                if lst >> i & 1: L.append('r[%d] = RD32A(a); a += 4u;' % i)
            if lst & 0x8000: L.append('(void)nb; JUMP(r[15] & ~3u); }'); return ' '.join(L)
            L.append('(void)nb; (void)a; }'); return ' '.join(L)
        first = True; L.append('uint32_t hi_ = 0;')
        for i in range(16):
            if lst >> i & 1:
                if i == rn and not first and W: v = 'nb'
                elif i == 15: v = '0x%08Xu' % (pc + 12)
                else: v = 'r[%d]' % i
                L.append('WR32(a & ~3u, %s); hi_ |= a; a += 4u;' % v); first = False
        if W: L.append('r[%d] = nb;' % rn)
        L.append('(void)nb; if (hi_ >= 0x800000u) ' + exit_to('0x%08Xu' % nxt) + ' }')
        return ' '.join(L)
    if k == 'dp':
        opc = (op >> 21) & 15; S = (op >> 20) & 1; rn = (op >> 16) & 15; rd = (op >> 12) & 15
        L.append('{ uint32_t c = (f >> 29) & 1u, b, sc; (void)c;')
        if op & (1 << 25):
            b, rr = rot_imm(op); L.append('b = 0x%08Xu; sc = %s;' % (b, ('%du' % (b >> 31)) if rr else 'c'))
            a_ = R(rn, pc)
        elif op & 0x10:
            rm = op & 15; rs = (op >> 8) & 15
            rmv = R(rm, pc, 4 if rm == 15 else 0); a_ = R(rn, pc, 4 if rn == 15 else 0)
            L.append('b = arm_shift_reg(%s, %d, %s, c, &sc);' % (rmv, (op >> 5) & 3, R(rs, pc)))
        else:
            a_ = R(rn, pc); L.append(shift_imm_c(R(op & 15, pc), (op >> 5) & 3, (op >> 7) & 31, 'c', 'b'))
        L.append('uint32_t a_ = %s, res, cf = c, vf = (f >> 28) & 1u; (void)cf; (void)vf;' % a_)
        arith = opc in (2, 3, 4, 5, 6, 7, 10, 11)
        e = {0: 'res = a_ & b;', 1: 'res = a_ ^ b;',
             2: 'res = a_ - b; cf = a_ >= b; vf = ((a_ ^ b) & (a_ ^ res)) >> 31;',
             3: 'res = b - a_; cf = b >= a_; vf = ((b ^ a_) & (b ^ res)) >> 31;',
             4: 'res = a_ + b; cf = res < a_; vf = (~(a_ ^ b) & (a_ ^ res)) >> 31;',
             5: '{ uint64_t t = (uint64_t)a_ + b + c; res = (uint32_t)t; cf = (uint32_t)(t >> 32); vf = (~(a_ ^ b) & (a_ ^ res)) >> 31; }',
             6: '{ uint64_t t = (uint64_t)a_ - b - (1u - c); res = (uint32_t)t; cf = (uint64_t)a_ >= (uint64_t)b + (1u - c); vf = ((a_ ^ b) & (a_ ^ res)) >> 31; }',
             7: '{ uint64_t t = (uint64_t)b - a_ - (1u - c); res = (uint32_t)t; cf = (uint64_t)b >= (uint64_t)a_ + (1u - c); vf = ((b ^ a_) & (b ^ res)) >> 31; }',
             8: 'res = a_ & b;', 9: 'res = a_ ^ b;',
             10: 'res = a_ - b; cf = a_ >= b; vf = ((a_ ^ b) & (a_ ^ res)) >> 31;',
             11: 'res = a_ + b; cf = res < a_; vf = (~(a_ ^ b) & (a_ ^ res)) >> 31;',
             12: 'res = a_ | b;', 13: 'res = b;', 14: 'res = a_ & ~b;', 15: 'res = ~b;'}[opc]
        L.append(e)
        wr = opc not in (8, 9, 10, 11)
        if S:
            if arith: L.append('f = (f & 0x0FFFFFFFu) | (res & N_) | (res ? 0 : Z_) | (cf ? C_ : 0) | (vf ? V_ : 0);')
            else: L.append('f = (f & 0x0FFFFFFFu) | (res & N_) | (res ? 0 : Z_) | (sc ? C_ : 0) | (f & V_);')
        if wr:
            if rd == 15: L.append('JUMP(res); }'); return ' '.join(L)
            L.append('r[%d] = res;' % rd)
        L.append('(void)sc; }'); return ' '.join(L)
    raise Exception(k)
# ---- regions
pcs = [pc for pc in range(0, min(len(ram), 0x40000), 4) if covered(pc)]
ok = {pc: kind(op_at(pc)) for pc in pcs}
regions = []; cur = []
for pc in pcs:
    k = ok[pc]
    brk = (not cur) or cur[-1] + 4 != pc or pc == STOP or k is None
    if brk and cur: regions.append(cur); cur = []
    if k is None: continue
    cur.append(pc)
    op = op_at(pc)
    if (op >> 28) == 14 and (k == 'b' and not (op >> 24) & 1): regions.append(cur); cur = []   # unconditional B: region ends
if cur: regions.append(cur)
o = []
o.append('/* arm7_nat.c - generated by crowd/arm/arm2c.py from a sound RAM snapshot + coverage: the AICA sound program as C. DO NOT EDIT. */')
o.append('#include "arm7.h"\n#include <string.h>')
o.append('#define N_ 0x80000000u\n#define Z_ 0x40000000u\n#define C_ 0x20000000u\n#define V_ 0x10000000u')
o.append('uint32_t arm_shift_reg(uint32_t rm, uint32_t type, uint32_t amt, uint32_t cin, uint32_t *cout);')
o.append('static inline uint32_t RD32A(uint32_t a) { a &= ~3u; if (a < 0x800000u) { uint32_t v; memcpy(&v, arm7_ram + (a & 0x1FFFFCu), 4); return v; } return arm7_rd32(a); }')
o.append('static inline uint32_t RDROT(uint32_t a) { uint32_t v = RD32A(a); uint32_t r = (a & 3u) * 8u; return r ? (v >> r) | (v << (32 - r)) : v; }')
o.append('static inline uint32_t RD8(uint32_t a) { return a < 0x800000u ? arm7_ram[a & 0x1FFFFFu] : arm7_rd8(a); }')
o.append('static inline uint32_t RD16(uint32_t a) { if (a < 0x800000u) { uint16_t v; memcpy(&v, arm7_ram + (a & 0x1FFFFEu), 2); return v; } return arm7_rd16(a); }')
o.append('/* build 189: sound RAM stores inline, with the idle-skip bookkeeping of aica.c (arm7_wr*: DIRTY_RAM_) */')
o.append('extern int g_arm_dirty;')
o.append('#define STK_(a) (((a) >= 0xA000u && (a) < 0xB000u) || ((a) & ~3u) == 0xADCu)')
o.append('static inline void WR32(uint32_t a, uint32_t x) { if (a < 0x800000u) { uint8_t *p = arm7_ram + (a & 0x1FFFFCu); if (!STK_(a) && memcmp(p, &x, 4)) g_arm_dirty = 1; memcpy(p, &x, 4); } else arm7_wr32(a, x); }')
o.append('static inline void WR16(uint32_t a, uint16_t x) { if (a < 0x800000u) { uint8_t *p = arm7_ram + (a & 0x1FFFFEu); if (!STK_(a) && memcmp(p, &x, 2)) g_arm_dirty = 1; memcpy(p, &x, 2); } else arm7_wr16(a, x); }')
o.append('static inline void WR8(uint32_t a, uint8_t x) { if (a < 0x800000u) { uint8_t *p = arm7_ram + (a & 0x1FFFFFu); if (!STK_(a) && *p != x) g_arm_dirty = 1; *p = x; } else arm7_wr8(a, x); }')
o.append('#define EXIT(x) do { r[15] = (x); s->cpsr = f; return done; } while (0)')
nreg = len(regions); tab = {}
for reg in regions:
    for pc in reg: tab[pc] = (None, (reg[-1] - pc) // 4 + 1, op_at(pc))
lim = (max(tab) + 4) if tab else 0
o.append('extern const uint16_t g_arm_nat_len[]; extern const uint32_t g_arm_nat_op[];')
o.append('extern int g_arm_hand_live; extern uint32_t g_arm_hand_bm[];')
o.append('/* build 188: one function; region exits that cannot change the interrupt lines (branches, returns, the end of a region)')
o.append('   go straight to the next region through a computed goto when it is translated, fits the budget, is not the idle stop')
o.append('   (0x194) and its code still matches; stores that may reach a register return to arm7_run for its checks. */')
o.append('#ifndef NAT_FN\n#define NAT_FN arm7_nat_run\n#endif')
o.append('int NAT_FN(ARM7 *s, int budget, uint32_t pc) {')
o.append('    static const void *const lab[0x%X] = {' % (lim // 4))
for pc in sorted(tab): o.append('        [0x%X] = &&L_0x%X,' % (pc // 4, pc))
o.append('    };')
o.append('    uint32_t *r = s->r, f = s->cpsr, t; int done = 0;')
o.append('#define JUMP(x) do { t = (x); goto dispatch_; } while (0)')
o.append('    goto *lab[pc >> 2];')
o.append('dispatch_:')
o.append('    if (g_arm_hand_live && t < 0x9000u && ((g_arm_hand_bm[t >> 7] >> ((t >> 2) & 31)) & 1u)) EXIT(t);   /* build 202: the hand-written code (arm7_hand.c) takes over there */')
o.append('    if (t < 0x%Xu && !(t & 3u) && t != 0x%Xu && lab[t >> 2] && done + (int)g_arm_nat_len[t >> 2] <= budget) {' % (lim, STOP))
o.append('        uint32_t w_; memcpy(&w_, arm7_ram + t, 4); if (w_ == g_arm_nat_op[t >> 2]) goto *lab[t >> 2]; }')
o.append('    EXIT(t);')
order = regions
if hot is not None:
    order = sorted(regions, key=lambda reg: -sum(hot[pc >> 2] for pc in reg))
    tot = sum(hot[pc >> 2] for pc in pcs) or 1; acc = 0
    for n_, reg in enumerate(order):
        acc += sum(hot[pc >> 2] for pc in reg)
        if acc >= 0.99 * tot: print('99%% of executions in the first %d regions (%d instructions)' % (n_ + 1, sum(len(r) for r in order[:n_ + 1]))); break
for reg in order:
    o.append('    /* region %X-%X */' % (reg[0], reg[-1]))
    for pc in reg:
        op = op_at(pc); k = ok[pc]
        o.append('L_0x%X: done++;  /* %08X */' % (pc, op))
        code = body(pc, op, k, set(reg))
        cond = op >> 28
        if cond == 14: o.append('        ' + code)
        elif cond == 15: o.append('        ;')
        else: o.append('        if (%s) { %s }' % (COND[cond], code))
    o.append('    JUMP(0x%08Xu);' % (reg[-1] + 4))
o.append('#undef JUMP')
o.append('}')
# GOTO labels use the hex spelled like the case labels
src = '\n'.join(o)
import re
src = re.sub(r'GOTO\(0x([0-9A-F]+)\)', lambda m: 'GOTO(0x%s)' % m.group(1), src)
o2 = ['#define NAT_LIMIT 0x%Xu' % lim, 'const uint32_t g_arm_nat_limit = NAT_LIMIT;']
o2.append('const uint16_t g_arm_nat_len[NAT_LIMIT / 4] = {')
for pc in range(0, lim, 4):
    if pc in tab: o2.append('    [0x%X] = %d,' % (pc // 4, tab[pc][1]))
o2.append('};')
o2.append('const uint32_t g_arm_nat_op[NAT_LIMIT / 4] = {')
for pc in range(0, lim, 4):
    if pc in tab: o2.append('    [0x%X] = 0x%08Xu,' % (pc // 4, tab[pc][2]))
o2.append('};')
open(out, 'w').write(src + '\n#ifndef NAT_NO_TABLES\n' + '\n'.join(o2) + '\n#endif\n')
print('instructions covered %d, translated %d, regions %d, limit %X' % (len(pcs), len(tab), nreg, lim))
from collections import Counter
print('not translated:', Counter('%08X' % (op_at(pc) & 0x0FF00000) for pc in pcs if ok[pc] is None).most_common(10))
