#!/usr/bin/env python3
"""
lift.py - static recompiler: Dreamcast SH-4 code (1ST_READ.BIN) -> C.

Finds functions in the image (loaded at 0x8C010000), and writes one C function per
guest function (f_8cXXXXXX) into OUT_DIR, plus a function table.  Pure Python 3.

Usage:  python3 lift.py IMAGE OUT_DIR [FUNCS_PER_FILE]
"""
import os, struct, sys

BASE = 0x8C010000
img = open(sys.argv[1], 'rb').read()
END = BASE + len(img)
OUT = sys.argv[2]
PER_FILE = int(sys.argv[3]) if len(sys.argv) > 3 else 150
os.makedirs(OUT, exist_ok=True)

def inimg(a): return BASE <= a < END - 1
def u16(a): return struct.unpack_from('<H', img, a - BASE)[0]
def s16(a): return struct.unpack_from('<h', img, a - BASE)[0]
def u32(a): return struct.unpack_from('<I', img, a - BASE)[0]
def sx8(v): return v - 256 if v & 0x80 else v
def sx12(v): return v - 4096 if v & 0x800 else v

# ---------------------------------------------------------------- control flow
def flow(a):
    """-> (kind, target-or-reg, has_delay_slot)"""
    op = u16(a); hi = op >> 12
    if hi == 0xA: return ('bra', a + 4 + sx12(op & 0xFFF) * 2, True)
    if hi == 0xB: return ('bsr', a + 4 + sx12(op & 0xFFF) * 2, True)
    if (op & 0xFF00) == 0x8900: return ('bt', a + 4 + sx8(op & 0xFF) * 2, False)
    if (op & 0xFF00) == 0x8B00: return ('bf', a + 4 + sx8(op & 0xFF) * 2, False)
    if (op & 0xFF00) == 0x8D00: return ('bts', a + 4 + sx8(op & 0xFF) * 2, True)
    if (op & 0xFF00) == 0x8F00: return ('bfs', a + 4 + sx8(op & 0xFF) * 2, True)
    if (op & 0xF0FF) == 0x402B: return ('jmp', (op >> 8) & 15, True)
    if (op & 0xF0FF) == 0x400B: return ('jsr', (op >> 8) & 15, True)
    if (op & 0xF0FF) == 0x0023: return ('braf', (op >> 8) & 15, True)
    if (op & 0xF0FF) == 0x0003: return ('bsrf', (op >> 8) & 15, True)
    if op == 0x000B: return ('rts', None, True)
    if op == 0x002B: return ('rte', None, True)
    if (op & 0xFF00) == 0xC300: return ('trap', op & 0xFF, False)
    return ('seq', None, False)

def writes_reg(op, n):
    """Conservative: might this instruction write register n?"""
    hi = op >> 12; nn = (op >> 8) & 15; mm = (op >> 4) & 15; lo = op & 15
    if hi == 0x6:
        return nn == n or (lo in (4, 5, 6) and mm == n)
    if hi in (0x7, 0xE, 0x9, 0xD, 0x5): return nn == n
    if hi == 0x3: return nn == n and lo not in (0, 2, 3, 6, 7, 5, 13)
    if hi == 0x2:
        return nn == n and lo in (4, 5, 6, 9, 10, 11, 13)
    if hi == 0x4:
        if (op & 0xFF) in (0x0B, 0x2B, 0x0E, 0x1E, 0x2E, 0x0A, 0x1A, 0x2A, 0x5A, 0x6A, 0x11, 0x15): return False
        return nn == n
    if hi == 0x0:
        if lo in (4, 5, 6, 7): return False
        if op in (0x0009, 0x000B, 0x0008, 0x0018, 0x0028, 0x0048, 0x0058, 0x0019, 0x002B): return False
        if lo == 3 and mm in (8, 9, 0xA, 0xB, 0xC): return False
        return nn == n
    if hi == 0x8: return n == 0 and nn in (4, 5)
    if hi == 0xC: return n == 0 and nn in (4, 5, 6, 7, 9, 10, 11)
    return False

def resolve_const(a, n, labels=None):
    """Constant in register n at address a, when it is loaded from a literal just before.
    With labels (the function's branch targets), the backward scan stops at a join point: another path can reach it with a different value."""
    for k in range(1, 12):
        if labels is not None and (a - 2 * (k - 1)) in labels: return None
        b = a - 2 * k
        if not inimg(b): return None
        op = u16(b)
        if flow(b)[0] in ('jsr', 'bsr', 'bsrf'): return None
        if (op >> 12) == 0xD and ((op >> 8) & 15) == n:
            return u32(((b + 4) & ~3) + (op & 0xFF) * 4)
        if (op >> 12) == 0x9 and ((op >> 8) & 15) == n:
            return s16(b + 4 + (op & 0xFF) * 2) & 0xFFFFFFFF
        if writes_reg(op, n): return None
    return None

def jmp_table(a, n):
    """Targets of  mov.l table,rK / mov.l @(r0,rK),rN / jmp @rN  (jump tables made of absolute addresses, e.g. the compiler's block-copy helpers)."""
    for i in range(1, 9):
        b = a - 2 * i
        op = u16(b)
        if (op & 0xF00F) == 0x000E and ((op >> 8) & 15) == n:          # mov.l @(r0,rK),rN
            k = (op >> 4) & 15
            T = resolve_const(b, k)
            if T is None or not inimg(T) or T % 4: return None
            out = []
            for j in range(64):
                if not inimg(T + 4 * j + 3): break
                v = u32(T + 4 * j)
                if inimg(v) and v % 2 == 0 and (abs(v - T) < 0x2000 or abs(v - a) < 0x8000): out.append(v)   # table next to the code, or a data table of targets near the jump
                else: break
            return out or None
        if flow(b)[0] != 'seq': return None
    return None

def braf_table(a):
    """Targets of  mova table,r0 / mov.w @(r0,rX),r0 / braf r0  jump tables."""
    mova = None; count = None
    for k in range(1, 14):
        op = u16(a - 2 * k)
        if (op & 0xFF00) == 0xC700 and mova is None:
            mova = ((a - 2 * k + 4) & ~3) + (op & 0xFF) * 4
        if (op >> 12) == 0xE and count is None: count = op & 0xFF
    if mova is None: return None
    n = count if (count is not None and 0 < count < 200) else 64
    out = []
    for i in range(n):
        t = a + 4 + s16(mova + 2 * i)
        if not inimg(t) or abs(t - a) > 0x6000: break
        out.append(t)
    return out or None

# ------------------------------------------------------------ function bodies
class Func: pass

def analyze(entry, entries):
    f = Func(); f.entry = entry
    f.body = set(); f.labels = {entry}; f.slots = set()
    f.calls = set(); f.tail = {}; f.tables = {}; f.unres_jmp = 0; f.unres_call = 0
    stack = [entry]
    def follow(t):
        if t in entries and t != entry: return          # tail call to another function
        f.labels.add(t); stack.append(t)
    while stack:
        a = stack.pop()
        while True:
            if a in f.body or not inimg(a): break
            f.body.add(a)
            k, t, ds = flow(a)
            if ds and inimg(a + 2): f.body.add(a + 2); f.slots.add(a + 2)
            if k == 'seq': a += 2; continue
            if k in ('rts', 'rte', 'trap'): break
            if k == 'bra': follow(t); break
            if k == 'bsr': f.calls.add(t); a += 4; continue
            if k in ('bt', 'bf'): follow(t); a += 2; continue
            if k in ('bts', 'bfs'): follow(t); f.labels.add(a + 4); a += 4; continue
            if k == 'jsr':
                c = resolve_const(a, t)
                if c is not None and inimg(c): f.calls.add(c)
                else: f.unres_call += 1
                a += 4; continue
            if k == 'bsrf': f.unres_call += 1; a += 4; continue
            if k == 'jmp':
                c = resolve_const(a, t)
                if c is not None and inimg(c): f.tail[a] = c; follow(c)
                else:
                    tb = jmp_table(a, t)
                    if tb: f.calls.update(tb)                     # every table target becomes a known function start
                    else: f.unres_jmp += 1
                break
            if k == 'braf':
                tb = braf_table(a)
                if tb:
                    f.tables[a] = tb
                    for x in tb: f.labels.add(x); stack.append(x)
                else: f.unres_jmp += 1
                break
            break
    return f

# ------------------------------------------------------------------ emission
def FR(n): return f'FR(c,{n})'
def R(n): return f'c->r[{n}]'

def sem(op, pc):
    """C statements for one non-branch instruction at pc."""
    global CUR_PC; CUR_PC = pc
    hi = op >> 12; n = (op >> 8) & 15; m = (op >> 4) & 15; lo = op & 15; d8 = op & 0xFF
    if op == 0x0009: return ''
    if hi == 0x6:
        if lo == 3: return f'{R(n)}={R(m)};'
        if lo == 0: return f'{R(n)}=(uint32_t)(int32_t)(int8_t)rd8({R(m)});'
        if lo == 1: return f'{R(n)}=(uint32_t)(int32_t)(int16_t)rd16({R(m)});'
        if lo == 2: return f'{R(n)}=rd32({R(m)});'
        if lo in (4, 5, 6):
            sz = {4: 1, 5: 2, 6: 4}[lo]
            rd = {4: '(uint32_t)(int32_t)(int8_t)rd8(a_)', 5: '(uint32_t)(int32_t)(int16_t)rd16(a_)', 6: 'rd32(a_)'}[lo]
            if m == n: return f'{{uint32_t a_={R(m)}; {R(n)}={rd};}}'
            return f'{{uint32_t a_={R(m)}; {R(n)}={rd}; {R(m)}=a_+{sz};}}'
        if lo == 7: return f'{R(n)}=~{R(m)};'
        if lo == 8: return f'{{uint32_t v_={R(m)}; {R(n)}=(v_&0xFFFF0000u)|((v_&0xFFu)<<8)|((v_>>8)&0xFFu);}}'
        if lo == 9: return f'{{uint32_t v_={R(m)}; {R(n)}=(v_>>16)|(v_<<16);}}'
        if lo == 0xA: return f'{{uint32_t tmp_=0u-{R(m)}; uint32_t r_=tmp_-c->t; c->t=(0u<tmp_)|(tmp_<r_); {R(n)}=r_;}}'
        if lo == 0xB: return f'{R(n)}=0u-{R(m)};'
        if lo == 0xC: return f'{R(n)}={R(m)}&0xFFu;'
        if lo == 0xD: return f'{R(n)}={R(m)}&0xFFFFu;'
        if lo == 0xE: return f'{R(n)}=(uint32_t)(int32_t)(int8_t){R(m)};'
        if lo == 0xF: return f'{R(n)}=(uint32_t)(int32_t)(int16_t){R(m)};'
    if hi == 0xE: return f'{R(n)}=0x{(sx8(d8)) & 0xFFFFFFFF:08X}u;'
    if hi == 0x9: return f'{R(n)}=0x{s16(pc + 4 + d8 * 2) & 0xFFFFFFFF:08X}u;'
    if hi == 0xD: return f'{R(n)}=0x{u32(((pc + 4) & ~3) + d8 * 4):08X}u;'
    if hi == 0x7: return f'{R(n)}+=0x{sx8(d8) & 0xFFFFFFFF:08X}u;'
    if hi == 0x2:
        if lo == 0: return f'wr8({R(n)},(uint8_t){R(m)});'
        if lo == 1: return f'wr16({R(n)},(uint16_t){R(m)});'
        if lo == 2: return f'wr32({R(n)},{R(m)});'
        if lo in (4, 5, 6):
            sz = {4: 1, 5: 2, 6: 4}[lo]; w = {4: 'wr8', 5: 'wr16', 6: 'wr32'}[lo]
            return f'{{uint32_t v_={R(m)}; {R(n)}-={sz}; {w}({R(n)},v_);}}'
        if lo == 7: return f'c->q=({R(n)}>>31)&1; c->m=({R(m)}>>31)&1; c->t=c->q^c->m;'
        if lo == 8: return f'c->t=(({R(n)}&{R(m)})==0);'
        if lo == 9: return f'{R(n)}&={R(m)};'
        if lo == 0xA: return f'{R(n)}^={R(m)};'
        if lo == 0xB: return f'{R(n)}|={R(m)};'
        if lo == 0xC: return f'{{uint32_t x_={R(n)}^{R(m)}; c->t=((x_&0xFFu)==0)||((x_&0xFF00u)==0)||((x_&0xFF0000u)==0)||((x_&0xFF000000u)==0);}}'
        if lo == 0xD: return f'{R(n)}=({R(m)}<<16)|({R(n)}>>16);'
        if lo == 0xE: return f'c->macl=(uint32_t)(uint16_t){R(n)}*(uint32_t)(uint16_t){R(m)};'
        if lo == 0xF: return f'c->macl=(uint32_t)((int32_t)(int16_t){R(n)}*(int32_t)(int16_t){R(m)});'
    if hi == 0x1: return f'wr32({R(n)}+{lo * 4},{R(m)});'
    if hi == 0x5: return f'{R(n)}=rd32({R(m)}+{lo * 4});'
    if hi == 0x3:
        if lo == 0: return f'c->t=({R(n)}=={R(m)});'
        if lo == 2: return f'c->t=({R(n)}>={R(m)});'
        if lo == 3: return f'c->t=((int32_t){R(n)}>=(int32_t){R(m)});'
        if lo == 6: return f'c->t=({R(n)}>{R(m)});'
        if lo == 7: return f'c->t=((int32_t){R(n)}>(int32_t){R(m)});'
        if lo == 4: return f'sh4_div1v(c,&{R(n)},{R(m)},&c->t);'
        if lo == 5: return f'{{uint64_t p_=(uint64_t){R(n)}*(uint64_t){R(m)}; c->mach=(uint32_t)(p_>>32); c->macl=(uint32_t)p_;}}'
        if lo == 0xD: return f'{{int64_t p_=(int64_t)(int32_t){R(n)}*(int64_t)(int32_t){R(m)}; c->mach=(uint32_t)((uint64_t)p_>>32); c->macl=(uint32_t)p_;}}'
        if lo == 8: return f'{R(n)}-={R(m)};'
        if lo == 0xA: return f'{{uint32_t t1_={R(n)}-{R(m)}; uint32_t t0_={R(n)}; {R(n)}=t1_-c->t; c->t=(t0_<t1_); if(t1_<{R(n)}) c->t=1;}}'
        if lo == 0xC: return f'{R(n)}+={R(m)};'
        if lo == 0xE: return f'{{uint32_t t1_={R(n)}+{R(m)}; uint32_t t0_={R(n)}; {R(n)}=t1_+c->t; c->t=(t0_>t1_); if(t1_>{R(n)}) c->t=1;}}'
        if lo == 0xB: return f'{{int64_t s_=(int64_t)(int32_t){R(n)}-(int64_t)(int32_t){R(m)}; {R(n)}=(uint32_t)s_; c->t=(s_>2147483647LL||s_<-2147483648LL);}}'
        if lo == 0xF: return f'{{int64_t s_=(int64_t)(int32_t){R(n)}+(int64_t)(int32_t){R(m)}; {R(n)}=(uint32_t)s_; c->t=(s_>2147483647LL||s_<-2147483648LL);}}'
    if hi == 0x8:
        sub = (op >> 8) & 15
        if sub == 0: return f'wr8({R(m)}+{lo},(uint8_t){R(0)});'
        if sub == 1: return f'wr16({R(m)}+{lo * 2},(uint16_t){R(0)});'
        if sub == 4: return f'{R(0)}=(uint32_t)(int32_t)(int8_t)rd8({R(m)}+{lo});'
        if sub == 5: return f'{R(0)}=(uint32_t)(int32_t)(int16_t)rd16({R(m)}+{lo * 2});'
        if sub == 8: return f'c->t=({R(0)}==0x{sx8(d8) & 0xFFFFFFFF:08X}u);'
    if hi == 0xC:
        sub = (op >> 8) & 15
        if sub == 0: return f'wr8(c->gbr+{d8},(uint8_t){R(0)});'
        if sub == 1: return f'wr16(c->gbr+{d8 * 2},(uint16_t){R(0)});'
        if sub == 2: return f'wr32(c->gbr+{d8 * 4},{R(0)});'
        if sub == 4: return f'{R(0)}=(uint32_t)(int32_t)(int8_t)rd8(c->gbr+{d8});'
        if sub == 5: return f'{R(0)}=(uint32_t)(int32_t)(int16_t)rd16(c->gbr+{d8 * 2});'
        if sub == 6: return f'{R(0)}=rd32(c->gbr+{d8 * 4});'
        if sub == 7: return f'{R(0)}=0x{((pc + 4) & ~3) + d8 * 4:08X}u;'
        if sub == 8: return f'c->t=(({R(0)}&0x{d8:02X}u)==0);'
        if sub == 9: return f'{R(0)}&=0x{d8:02X}u;'
        if sub == 0xA: return f'{R(0)}^=0x{d8:02X}u;'
        if sub == 0xB: return f'{R(0)}|=0x{d8:02X}u;'
        if sub == 0xC: return f'c->t=((rd8({R(0)}+c->gbr)&0x{d8:02X}u)==0);'
        if sub == 0xD: return f'{{uint32_t a_={R(0)}+c->gbr; wr8(a_,(uint8_t)(rd8(a_)&0x{d8:02X}u));}}'
        if sub == 0xE: return f'{{uint32_t a_={R(0)}+c->gbr; wr8(a_,(uint8_t)(rd8(a_)^0x{d8:02X}u));}}'
        if sub == 0xF: return f'{{uint32_t a_={R(0)}+c->gbr; wr8(a_,(uint8_t)(rd8(a_)|0x{d8:02X}u));}}'
    if hi == 0x0:
        if op == 0x0008: return 'c->t=0;'
        if op == 0x0018: return 'c->t=1;'
        if op == 0x0028: return 'c->mach=0; c->macl=0;'
        if op == 0x0048: return 'c->s=0;'
        if op == 0x0058: return 'c->s=1;'
        if op == 0x0019: return 'c->m=0; c->q=0; c->t=0;'
        if lo == 4: return f'wr8({R(0)}+{R(n)},(uint8_t){R(m)});'
        if lo == 5: return f'wr16({R(0)}+{R(n)},(uint16_t){R(m)});'
        if lo == 6: return f'wr32({R(0)}+{R(n)},{R(m)});'
        if lo == 0xC: return f'{R(n)}=(uint32_t)(int32_t)(int8_t)rd8({R(0)}+{R(m)});'
        if lo == 0xD: return f'{R(n)}=(uint32_t)(int32_t)(int16_t)rd16({R(0)}+{R(m)});'
        if lo == 0xE: return f'{R(n)}=rd32({R(0)}+{R(m)});'
        if lo == 7: return f'c->macl={R(n)}*{R(m)};'
        if lo == 0xF: return f'sh4_macl(c,{m},{n});'
        pat = op & 0xF0FF
        if pat == 0x0029: return f'{R(n)}=c->t;'
        if pat == 0x00C3: return f'wr32({R(n)},{R(0)});'           # movca.l
        if pat == 0x0083: return f'sh4_pref(c,{R(n)});'
        if pat in (0x0093, 0x00A3, 0x00B3): return ''              # ocbi/ocbp/ocbwb: cache not modeled
        if pat == 0x0002: return f'{R(n)}=sr_get(c);'
        if pat == 0x0032: return f'{R(n)}=c->ssr;'
        if pat == 0x003A: return f'{R(n)}=c->sgr;'
        if pat == 0x00FA: return f'{R(n)}=c->dbr;'
        if pat == 0x0042: return f'{R(n)}=c->spc;'
        if (op & 0xF08F) == 0x0082: return f'{R(n)}=c->rbank[{(op >> 4) & 7}];'          # stc Rm_BANK,Rn
        if pat == 0x0012: return f'{R(n)}=c->gbr;'
        if pat == 0x0022: return f'{R(n)}=c->vbr;'
        if pat == 0x000A: return f'{R(n)}=c->mach;'
        if pat == 0x001A: return f'{R(n)}=c->macl;'
        if pat == 0x002A: return f'{R(n)}=c->pr;'
        if pat == 0x005A: return f'{R(n)}=c->fpul;'
        if pat == 0x006A: return f'{R(n)}=c->fpscr;'
    if hi == 0x4:
        l8 = op & 0xFF
        sh = {0x00: f'c->t={R(n)}>>31; {R(n)}<<=1;', 0x20: f'c->t={R(n)}>>31; {R(n)}<<=1;',
              0x01: f'c->t={R(n)}&1; {R(n)}>>=1;', 0x21: f'c->t={R(n)}&1; {R(n)}=(uint32_t)((int32_t){R(n)}>>1);',
              0x04: f'{{uint32_t t_={R(n)}>>31; {R(n)}=({R(n)}<<1)|t_; c->t=t_;}}',
              0x05: f'{{uint32_t t_={R(n)}&1; {R(n)}=({R(n)}>>1)|(t_<<31); c->t=t_;}}',
              0x24: f'{{uint32_t t_={R(n)}>>31; {R(n)}=({R(n)}<<1)|c->t; c->t=t_;}}',
              0x25: f'{{uint32_t t_={R(n)}&1; {R(n)}=({R(n)}>>1)|(c->t<<31); c->t=t_;}}',
              0x08: f'{R(n)}<<=2;', 0x18: f'{R(n)}<<=8;', 0x28: f'{R(n)}<<=16;',
              0x09: f'{R(n)}>>=2;', 0x19: f'{R(n)}>>=8;', 0x29: f'{R(n)}>>=16;',
              0x10: f'{R(n)}--; c->t=({R(n)}==0);', 0x11: f'c->t=((int32_t){R(n)}>=0);',
              0x15: f'c->t=((int32_t){R(n)}>0);',
              0x1B: f'{{uint32_t a_={R(n)}; uint8_t v_=rd8(a_); c->t=(v_==0); wr8(a_,v_|0x80);}}'}
        if l8 in sh: return sh[l8]
        if lo == 0xC: return f'{{int32_t s_=(int32_t){R(m)}; if(s_>=0) {R(n)}<<=(s_&31); else {{int h_=(-s_)&31; {R(n)}=h_?(uint32_t)((int32_t){R(n)}>>h_):(uint32_t)((int32_t){R(n)}>>31);}}}}'
        if lo == 0xD: return f'{{int32_t s_=(int32_t){R(m)}; if(s_>=0) {R(n)}<<=(s_&31); else {{int h_=(-s_)&31; {R(n)}=h_?({R(n)}>>h_):0u;}}}}'
        if lo == 0xF: return f'sh4_macw(c,{m},{n});'
        if (op & 0xF08F) == 0x408E: return f'c->rbank[{(op >> 4) & 7}]={R(n)};'                                   # ldc Rn,Rm_BANK
        if (op & 0xF08F) == 0x4087: return f'{{uint32_t v_=rd32({R(n)}); {R(n)}+=4; c->rbank[{(op >> 4) & 7}]=v_;}}'   # ldc.l @Rn+,Rm_BANK
        if (op & 0xF08F) == 0x4083: return f'{{uint32_t v_=c->rbank[{(op >> 4) & 7}]; {R(n)}-=4; wr32({R(n)},v_);}}'   # stc.l Rm_BANK,@-Rn
        loads = {0x0E: 'sr_set(c,{v});', 0x1E: 'c->gbr={v};', 0x2E: 'c->vbr={v};', 0x3E: 'c->ssr={v};', 0x4E: 'c->spc={v};', 0xFA: 'c->dbr={v};', 0x0A: 'c->mach={v};', 0x1A: 'c->macl={v};',
                 0x2A: 'c->pr={v};', 0x5A: 'c->fpul={v};', 0x6A: 'fpscr_set(c,{v});'}
        if l8 in loads: return loads[l8].format(v=R(n))
        postinc = {0x07: 'sr_set(c,{v});', 0x17: 'c->gbr={v};', 0x27: 'c->vbr={v};', 0x37: 'c->ssr={v};', 0x47: 'c->spc={v};', 0xF6: 'c->dbr={v};', 0x06: 'c->mach={v};', 0x16: 'c->macl={v};',
                   0x26: 'c->pr={v};', 0x56: 'c->fpul={v};', 0x66: 'fpscr_set(c,{v});'}
        if l8 in postinc: return f'{{uint32_t v_=rd32({R(n)}); {R(n)}+=4; ' + postinc[l8].format(v='v_') + '}'
        predec = {0x03: 'sr_get(c)', 0x13: 'c->gbr', 0x23: 'c->vbr', 0x33: 'c->ssr', 0x43: 'c->spc', 0x32: 'c->sgr', 0xF2: 'c->dbr', 0x02: 'c->mach', 0x12: 'c->macl',
                  0x22: 'c->pr', 0x52: 'c->fpul', 0x62: 'c->fpscr'}
        if l8 in predec: return f'{{uint32_t v_={predec[l8]}; {R(n)}-=4; wr32({R(n)},v_);}}'
    if hi == 0xF: return fsem(op, n, m, lo)
    return f'SH4_UNIMPL(c,0x{op:04X},0x{pc:08X});'

def XF(n): return f'XF(c,{n})'
def fpair(n):
    """the two single registers behind a 64-bit move register number (SZ=1): even n -> DRn = FRn,FRn+1; odd n -> XDn-1 = XFn-1,XFn"""
    return (FR(n), FR(n + 1)) if n % 2 == 0 else (XF(n - 1), XF(n))
SZ = '(c->fpscr&FPSCR_SZ)'
SZ_ZERO = False     # generating the copy of a function for FPSCR.SZ = 0: single moves only, no run-time test
SZ_AT = None        # build 100: for a function that switches the move size itself, the size at each instruction (entered with SZ = 0)
CUR_PC = 0
def szk():
    """the move size known at the current instruction: 0, 1, or None (run-time test)"""
    if SZ_AT is not None: return SZ_AT.get(CUR_PC)
    return 0 if SZ_ZERO else None
def sz_flow(f):
    """build 100: follow the function from its entry with FPSCR.SZ = 0 (fschg flips it; callees are assumed to return it unchanged,
    as the SZ = 0 copies already assume). -> {pc: size} or None if the size at some instruction depends on the path or FPSCR is loaded"""
    st = {f.entry: 0}; work = [f.entry]; ncall1 = [0]
    def put(p, v):
        if p not in f.body: return True
        if p in st: return st[p] == v
        st[p] = v; work.append(p); return True
    def eff(op, v):
        if op == 0xF3FD: return 1 - v
        if (op & 0xF0FF) in (0x406A, 0x4066): raise ValueError
        return v
    try:
        while work:
            a = work.pop(); v = st[a]; op = u16(a); k, t, ds = flow(a)
            v1 = eff(op, v) if k == 'seq' else v
            if ds:
                if not put(a + 2, v1): return None
                v2 = eff(u16(a + 2), v1)
            else: v2 = v1
            ok = True
            if k == 'seq': ok = put(a + 2, v1)
            elif k == 'bra': ok = put(t, v2)
            elif k in ('bsr', 'jsr', 'bsrf'):
                if v2: ncall1[0] += 1
                ok = put(a + 4, v2)
            elif k in ('bt', 'bf'): ok = put(t, v1) and put(a + 2, v1)
            elif k in ('bts', 'bfs'): ok = put(t, v2) and put(a + 4, v2)
            elif k == 'jmp':
                cv = f.tail.get(a)
                if cv is not None: ok = put(cv, v2)
            elif k == 'braf':
                for x in f.tables.get(a, ()): ok = ok and put(x, v2)
            if not ok: return None
    except ValueError: return None
    if any(a not in st for a in f.body): return None
    st[None] = ncall1[0]
    return st
def fld(n, addr, upd=None):
    a, b = fpair(n); k = szk()
    if k == 1: return f'{{uint32_t a_={addr}; {a}=rdf(a_); {b}=rdf(a_+4);' + (f' {upd}=a_+8;' if upd else '') + ' }'
    if k == 0: return f'{{uint32_t a_={addr}; {FR(n)}=rdf(a_);' + (f' {upd}=a_+4;' if upd else '') + ' }'
    s = f'{{uint32_t a_={addr}; if (!{SZ}) {{ {FR(n)}=rdf(a_);' + (f' {upd}=a_+4;' if upd else '') + f' }} else {{ {a}=rdf(a_); {b}=rdf(a_+4);' + (f' {upd}=a_+8;' if upd else '') + ' }}'
    return s
def fst(m, addr):
    a, b = fpair(m); k = szk()
    if k == 1: return f'{{uint32_t a_={addr}; float x_={a}, y_={b}; wrf(a_,x_); wrf(a_+4,y_);}}'
    if k == 0: return f'{{uint32_t a_={addr}; wrf(a_,{FR(m)});}}'
    return f'{{uint32_t a_={addr}; if (!{SZ}) wrf(a_,{FR(m)}); else {{ float x_={a}, y_={b}; wrf(a_,x_); wrf(a_+4,y_); }}}}'
def fsem(op, n, m, lo):
    if lo == 0: return f'{FR(n)}+={FR(m)};'
    if lo == 1: return f'{FR(n)}-={FR(m)};'
    if lo == 2: return f'{FR(n)}*={FR(m)};'
    if lo == 3: return f'{FR(n)}/={FR(m)};'
    if lo == 4: return f'c->t=({FR(n)}=={FR(m)});'
    if lo == 5: return f'c->t=({FR(n)}>{FR(m)});'
    if lo == 6: return fld(n, f'{R(0)}+{R(m)}')
    if lo == 7: return fst(m, f'{R(0)}+{R(n)}')
    if lo == 8: return fld(n, R(m))
    if lo == 9: return fld(n, R(m), R(m))
    if lo == 0xA: return fst(m, R(n))
    if lo == 0xB:
        a, b = fpair(m); k = szk()
        if k == 1: return f'{{ float x_={a}, y_={b}; {R(n)}-=8; wrf({R(n)},x_); wrf({R(n)}+4,y_); }}'
        if k == 0: return f'{R(n)}-=4; wrf({R(n)},{FR(m)});'
        return f'if (!{SZ}) {{ {R(n)}-=4; wrf({R(n)},{FR(m)}); }} else {{ float x_={a}, y_={b}; {R(n)}-=8; wrf({R(n)},x_); wrf({R(n)}+4,y_); }}'
    if lo == 0xC:
        (sa, sb), (da, db) = fpair(m), fpair(n); k = szk()
        if k == 1: return f'{{ float x_={sa}, y_={sb}; {da}=x_; {db}=y_; }}'
        if k == 0: return f'{FR(n)}={FR(m)};'
        return f'if (!{SZ}) {FR(n)}={FR(m)}; else {{ float x_={sa}, y_={sb}; {da}=x_; {db}=y_; }}'
    if lo == 0xE: return f'{FR(n)}={FR(0)}*{FR(m)}+{FR(n)};'
    if lo == 0xD:
        pat = op & 0xF0FF
        if pat == 0xF00D: return f'{FR(n)}=sh4_bits_f(c->fpul);'
        if pat == 0xF01D: return f'c->fpul=sh4_f_bits({FR(n)});'
        if pat == 0xF02D: return f'{FR(n)}=(float)(int32_t)c->fpul;'
        if pat == 0xF03D: return f'c->fpul=sh4_ftrc({FR(n)});'
        if pat == 0xF04D: return f'{FR(n)}=-{FR(n)};'
        if pat == 0xF05D: return f'{FR(n)}=fabsf({FR(n)});'
        if pat == 0xF06D: return f'{FR(n)}=sqrtf({FR(n)});'
        if pat == 0xF07D: return f'{FR(n)}=1.0f/sqrtf({FR(n)});'
        if pat == 0xF08D: return f'{FR(n)}=0.0f;'
        if pat == 0xF09D: return f'{FR(n)}=1.0f;'
        if op == 0xF3FD: return 'c->fpscr^=FPSCR_SZ;'
        if op == 0xFBFD: return 'sh4_frchg(c);'
        if (op & 0xF1FF) == 0xF0FD: n &= 14; return f'{{const float *t_=g_fsca[c->fpul&0xFFFFu]; {FR(n)}=t_[0]; {FR(n+1)}=t_[1];}}'   # fsca: table of the same sinf/cosf values (sh4rt.c)
        if (op & 0xF3FF) == 0xF1FD:
            v = n & 0xC; x = XF
            return (f'{{float a_={FR(v)}, b_={FR(v+1)}, c_={FR(v+2)}, d_={FR(v+3)}; '
                    + ' '.join(f'{FR(v+i)}={x(i)}*a_+{x(4+i)}*b_+{x(8+i)}*c_+{x(12+i)}*d_;' for i in range(4)) + '}')
        if pat == 0xF0ED:
            a4, b4 = 4 * (n & 3), 4 * ((n >> 2) & 3)
            return f'{FR(b4+3)}=' + '+'.join(f'{FR(a4+i)}*{FR(b4+i)}' for i in range(4)) + ';'
    return f'SH4_UNIMPL(c,0x{op:04X},0);'

class _Out(list):
    """Output lines; every run-time-resolved dispatch is tagged with the guest address of the instruction that made it,
    and every return is preceded by a stack-balance check (debug builds)."""
    cur = 0
    entry = 0
    def append(self, s):
        s = s.replace('sh4_dispatch(c,', f'sh4_dispatch_at(c,0x{self.cur:08X}u,')
        if 'return;' in s and not s.startswith('void f_'):
            s = s.replace('return;', f'SH4_RETCHK(c,sp0_,0x{self.entry:08X}u); return;')
        super().append(s)

def gen_func(f, entries, dirty=frozenset(), seeds=frozenset()):
    L = _Out(); L.cur = f.entry; L.entry = f.entry
    L.append(f'void f_{f.entry:08x}(SH4 *c) {{')
    L.append(f'  sh4_enter(c,0x{f.entry:08X}u);')
    L.append('  uint32_t sp0_ = c->r[15]; (void)sp0_;')
    if f.entry in overrides:      # replaced by a hand-written stand-in instead of the translated body
        L.append('  ' + overrides[f.entry]); L.append('}')
        return '\n'.join(L) + '\n'
    if f.entry != min(f.body): L.append(f'  goto L_{f.entry:08x};')      # blocks below the entry point are emitted first
    labels = f.labels
    def lab(t): return f'L_{t:08x}'
    cur = [0]
    def go(t):
        pre = 'SH4_BACKEDGE(c); ' if t <= cur[0] else ''       # loops get an interrupt-delivery check on every backward jump
        if t in f.body and t in labels: return f'{{ {pre}goto {lab(t)}; }}'
        if t in entries: return f'{{ f_{t:08x}(c); return; }}'
        return f'{{ sh4_dispatch(c,0x{t:08X}u); return; }}'
    for a in sorted(f.body):
        cur[0] = a; L.cur = a
        if a in f.slots and a not in labels: continue       # emitted inline with its branch
        if a in labels:
            L.append(f'{lab(a)}:;')
            if f.entry in MARK_BLOCKS: L.append(f'  SAMPLE_MARK(0x{a:08X}u);')   # MARK_BLOCKS: block-level attribution for the Vita sampler
        op = u16(a); k, t, ds = flow(a)
        slot = sem(u16(a + 2), a + 2) if ds else ''
        after = f'goto {lab(a + 4)};' if ((a + 2) in labels and (a + 4) in f.body) else ''
        if k == 'seq':
            s = sem(op, a)
            if s: L.append('  ' + s)
        elif k == 'bra': L.append(f'  {slot} ' + go(t))
        elif k == 'bsr':
            call = f'f_{t:08x}(c);' if t in entries else f'sh4_dispatch(c,0x{t:08X}u);'
            if f.entry in REGION_PARENTS: call = f'{{ uint32_t rg_=g_region; g_region=0x{t:08X}u; {call} g_region=rg_; }}'
            L.append(f'  c->pr=0x{a + 4:08X}u; {slot} {call} {after}')
        elif k in ('bt', 'bf'): L.append(f'  if ({"c->t" if k == "bt" else "!c->t"}) ' + go(t))
        elif k in ('bts', 'bfs'):
            L.append(f'  {{ uint32_t c_=c->t; {slot} if ({"c_" if k == "bts" else "!c_"}) ' + go(t) + f' }} {after}')
        elif k == 'jsr':
            cv = resolve_const(a, t, labels)
            if cv is not None and cv in entries: call = f'f_{cv:08x}(c);'
            elif cv is not None: call = f'sh4_dispatch(c,0x{cv:08X}u);'
            else: call = 'sh4_dispatch(c,t_);'
            pre = '' if cv is not None else f'uint32_t t_={R(t)}; '
            if f.entry in REGION_PARENTS:
                tgt = f'0x{cv:08X}u' if cv is not None else 't_'
                call = f'uint32_t rg_=g_region; g_region={tgt}; {call} g_region=rg_;'
            L.append(f'  {{ {pre}c->pr=0x{a + 4:08X}u; {slot} {call} }} {after}')
        elif k == 'bsrf':
            L.append(f'  {{ uint32_t t_=0x{a + 4:08X}u+{R(t)}; c->pr=0x{a + 4:08X}u; {slot} sh4_dispatch(c,t_); }} {after}')
        elif k in ('rts', 'rte'): L.append(f'  {slot} return;')      # rte (return from an interrupt stub) is a plain return here
        elif k == 'jmp':
            cv = f.tail.get(a)
            if cv is not None and resolve_const(a, t, labels) is None: cv = None     # a join point before the jmp: the register can hold other values
            if cv is not None: L.append(f'  {slot} ' + go(cv))
            else: L.append(f'  {{ uint32_t t_={R(t)}; {slot} sh4_dispatch(c,t_); return; }}')
        elif k == 'braf':
            tb = f.tables.get(a)
            if tb:
                cases = ' '.join(f'case 0x{x:08X}u: goto {lab(x)};' for x in sorted(set(tb)))
                L.append(f'  {{ uint32_t t_=0x{a + 4:08X}u+{R(t)}; {slot} switch(t_) {{ {cases} default: sh4_dispatch(c,t_); return; }} }}')
            else:
                L.append(f'  {{ uint32_t t_=0x{a + 4:08X}u+{R(t)}; {slot} sh4_dispatch(c,t_); return; }}')
        else:   # rte, trapa
            L.append(f'  SH4_UNIMPL(c,0x{op:04X},0x{a:08X}); return;')
    L.append('  return;')
    L.append('}')
    if RAW_ONLY: return '\n'.join(L) + '\n'
    return localize('\n'.join(L) + '\n', f.entry in seeds, dirty)

import re
RAW_ONLY = False
CALLINFO = {}       # entry -> (ints, t, fr, xf, fpul, fpscr) the function and everything it calls may touch; None = unknown (sync all)
_CS = {}            # per-call-site sync code, substituted after localization (placeholders @CSn@)
MARK_BLOCKS = {int(x, 16) for x in os.environ.get('MARK_BLOCKS', '').split(',') if x}   # functions whose blocks mark the sampling profiler
REGION_PARENTS = {int(x, 16) for x in os.environ.get('REGION_PARENTS', '').split(',') if x}   # build 110: every call these make sets g_region = callee for its duration
def touch_info(code):
    ints = {int(x) for x in re.findall(r'c->r\[(\d+)\]', code)}
    t = bool(re.search(r'c->t\b', code)) or 'sr_get' in code or 'sr_set' in code or 'sh4_div1v' in code
    fr = {int(x) for x in re.findall(r'\bFR\(c,(\d+)\)', code)}
    xf = {int(x) for x in re.findall(r'\bXF\(c,(\d+)\)', code)}
    fpul = bool(re.search(r'c->fpul\b', code))
    fps = bool(re.search(r'fpscr_set\(|fpscr\s*\^=|fpscr\s*=[^=]|frchg|frb\s*\^?=[^=]', code))   # changes FPSCR / the bank (reading SZ needs no sync: c->fpscr is never kept in a local)
    return [ints, t, fr, xf, fpul, fps]
_TAIL = re.compile(r'((?:f_[0-9a-f]{8}|ovr_[0-9a-f]{8})\(c\);|sh4_dispatch_at\(c,[^;]*\);) (SH4_RETCHK\(c,sp0_,0x[0-9A-F]+u\);) return;')
_CALL = re.compile(r'((?:f_[0-9a-f]{8}\(c\)|sh4_dispatch_at\(c,[^;]*\)|SH4_UNIMPL\(c,[^;]*\)|sh4_mac[lw]\(c,\d+,\d+\));)(?!@@)')
_RET = re.compile(r'(?<!@@ )(SH4_RETCHK\(c,sp0_,0x[0-9A-F]+u\);) return;')
def localize(code, full=False, dirty=()):
    """Keep the guest registers in C locals inside each function (so the compiler can hold them in host registers):
    R0..R15 and T as R0..R15/T_, the float registers as F0..F15 (current bank, FRn) and X0..X15 (other bank, XFn), FPUL as FPUL_ and
    FPSCR.SZ as SZ_. They are written back to the SH4 structure (SO_) before any call, run-time dispatch or return, and read again
    (SI_) after a call. Interrupts delivered at loop back-edges restore the whole structure afterwards, but run on the guest stack,
    so the registers are written back first."""
    code = code.replace('sr_get(c)', 'sr_get_t(c,c->t)')
    code = re.sub(r'(sr_set\(c,[^;]*\);)', r'\1 @T@=c->t;', code)
    used = sorted({int(x) for x in re.findall(r'c->r\[(\d+)\]', code)})
    uset = bool(re.search(r'c->t\b', code))
    fu = {int(x) for x in re.findall(r'\bFR\(c,(\d+)\)', code)}
    xu = {int(x) for x in re.findall(r'\bXF\(c,(\d+)\)', code)}
    if 'sh4_frchg(c);' in code: fu = xu = fu | xu          # a bank switch swaps FRn and XFn: both must be locals
    fu, xu = sorted(fu), sorted(xu)
    usz = '(c->fpscr&FPSCR_SZ)' in code
    upul = bool(re.search(r'c->fpul\b', code))
    fp = bool(fu or xu or usz or upul)
    if not used and not uset and not fp: return code
    code = _TAIL.sub(lambda m: f'SO_ {m.group(1)}@@ {m.group(2)} return;', code)
    def callsync(m):
        t = m.group(1); d = re.match(r'f_([0-9a-f]{8})\(c\)', t)
        if full or 'sh4_mac' in t or 'SH4_UNIMPL' in t or (d and int(d.group(1), 16) in dirty): return f'SO_ {t} SIF_'
        ci = CALLINFO.get(int(d.group(1), 16)) if (d and not os.environ.get('NO_CALLSETS')) else None
        if ci is None: return f'SOC_ {t} SI_'
        ints, ct, cfr, cxf, cfpul, cfps = ci
        st = [f'c->r[{i}]=R{i};' for i in used if (i < 8 and i in ints) or i == 15] + (['c->t=T_;'] if uset and ct else [])
        ld = [f'R{i}=c->r[{i}];' for i in used if i < 8 and i in ints] + (['T_=c->t;'] if uset and ct else [])
        if fp:
            if cfps: st.append('@FSO@'); ld.append('@FSI@')
            else:
                fs = [f'fb_[{n}]=F{n};' for n in fu if n in cfr] + [f'xb_[{n}]=X{n};' for n in xu if n in cxf] + (['c->fpul=FPUL_;'] if upul and cfpul else [])
                fl = [f'F{n}=fb_[{n}];' for n in fu if n in cfr] + [f'X{n}=xb_[{n}];' for n in xu if n in cxf] + (['FPUL_=c->fpul;'] if upul and cfpul else [])
                bank = '{ float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_; '
                if fs: st.append(bank + ' '.join(fs) + ' }')
                if fl: ld.append(bank + ' '.join(fl) + ' }')
        k = len(_CS); _CS[f'@CS{k}a@'] = '{ ' + ' '.join(st) + ' }'; _CS[f'@CS{k}b@'] = '{ ' + ' '.join(ld) + ' @MARK@ @SW@ }'
        return f'@CS{k}a@ {t} @CS{k}b@'
    code = _CALL.sub(callsync, code)
    code = _RET.sub(lambda m: f'SO_ {m.group(1)} return;', code)
    code = code.replace('@@', '')
    code = code.replace('SH4_BACKEDGE(c);', 'if (SH4_POLL_DUE()) { SO_ sh4_irq_poll(c); SAMPLE_MARK_SELF; }')   # an interrupt handler uses the guest stack: R15 must be current
    if fp:
        code = re.sub(r'(fpscr_set\(c,[^;]*\);)', r'FSO_ \1 FSI_', code)                  # FPSCR load: bank and move size may change
        swap = ' '.join(f'{{float s_=FR(c,{n}); FR(c,{n})=XF(c,{n}); XF(c,{n})=s_;}}' for n in fu)
        code = code.replace('sh4_frchg(c);', f'c->fpscr^=FPSCR_FR; c->frb^=1; {swap}')
        if usz: code = code.replace('c->fpscr^=FPSCR_SZ;', 'c->fpscr^=FPSCR_SZ; @SZ@^=FPSCR_SZ;')   # (build 100: a copy with every move size fixed reads no SZ)
        code = re.sub(r'\bFR\(c,(\d+)\)', r'F\1', code)
        code = re.sub(r'\bXF\(c,(\d+)\)', r'X\1', code)
        code = code.replace('(c->fpscr&FPSCR_SZ)', 'SZ_').replace('@SZ@', 'SZ_')
        code = re.sub(r'c->fpul\b', 'FPUL_', code)
    code = re.sub(r'c->r\[(\d+)\]', r'R\1', code)
    code = re.sub(r'c->t\b', 'T_', code)
    umem = bool(re.search(r'\b(rd|wr)(8|16|32|f)\(', code))
    code = re.sub(r'\b(rd|wr)(8|16|32|f)\(', r'\1\2b(ram_,', code)
    # stack accesses (address = R15, or R15 plus a constant; pushes/pops through a_=R15) are always RAM: no hardware check (..s = stack)
    if not os.environ.get('NO_STACK_FAST'):
        code = re.sub(r'\b(rd|wr)(8|16|32|f)b\(ram_,R15(?=[,)]|\+(?:0x[0-9A-F]+u|\d+)[,)])', r'\1\2s(ram_,R15', code)
        code = re.sub(r'\b(rd|wr)(8|16|32|f)b\(ram_,R0\+R15(?=[,)])', r'\1\2s(ram_,R0+R15', code)   # mov @(r0,r15): stack locals indexed by r0
        code = re.sub(r'\{uint32_t a_=R15;[^{}]*\}', lambda m: re.sub(r'\b(rd|wr)(8|16|32|f)b\(ram_,a_', r'\1\2s(ram_,a_', m.group(0)), code)
    code = code.replace('@T@=T_;', 'T_=c->t;')
    # float state write-back / reload (the float registers are not assumed preserved by callees)
    fso = fsi = fdecl = ''
    if fp:
        bank = 'float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; (void)fb_; (void)xb_;'
        fso = ' '.join([bank] + [f'fb_[{n}]=F{n};' for n in fu] + [f'xb_[{n}]=X{n};' for n in xu] + (['c->fpul=FPUL_;'] if upul else []))
        fsi = ' '.join([bank] + [f'F{n}=fb_[{n}];' for n in fu] + [f'X{n}=xb_[{n}];' for n in xu] + (['FPUL_=c->fpul;'] if upul else []) + (['SZ_=c->fpscr&FPSCR_SZ;'] if usz else []))
        fdecl = ' '.join(['float *fb0_=c->fp[c->frb], *xb0_=c->fp[c->frb^1]; (void)fb0_; (void)xb0_;'] + [f'float F{n}=fb0_[{n}];' for n in fu] + [f'float X{n}=xb0_[{n}];' for n in xu]
                         + (['uint32_t FPUL_=c->fpul;'] if upul else []) + (['uint32_t SZ_=c->fpscr&FPSCR_SZ;'] if usz else []))
        fso, fsi = f'{{ {fso} }}', f'{{ {fsi} }}'
    # SH-4 calling convention (Hitachi/GCC): a callee preserves R8..R15, so around an ordinary call only R0..R7, R15 and T are
    # written back (SOC_) and only R0..R7 and T are read again (SI_). Returns, tail calls and interrupt delivery write back everything (SO_).
    # Build with -DSH4_ABICHK to verify the convention at run time.
    out_ = ' '.join([f'c->r[{i}]=R{i};' for i in used] + (['c->t=T_;'] if uset else []) + [fso])
    outc = ' '.join([f'c->r[{i}]=R{i};' for i in used if i < 8 or i == 15] + (['c->t=T_;'] if uset else []) + [fso])
    entry = re.search(r'void f_([0-9a-f]{8})', code).group(1)
    mark = f'SAMPLE_MARK(0x{entry}u);'      # profiler builds: time after a call belongs to this function again
    if SZ_ZERO and (SZ_AT is None or not SZ_AT.get(None)): mark += f' SZCHK_(0x{entry}u);'   # the SZ=0 copy assumes a callee returns with SZ as it found it (checked with -DSH4_SZCHK)
    in_ = ' '.join([f'R{i}=c->r[{i}];' for i in used if i < 8] + (['T_=c->t;'] if uset else []) + [fsi, mark])
    keep = [i for i in used if i >= 8 and i != 15]
    sp = 'R15' if 15 in used else 'sp0_'          # without a local R15 the function's stack pointer never moves: it is sp0_
    chk = ' || '.join(f'c->r[{i}]!=R{i}' for i in keep)
    inf = ' '.join([f'R{i}=c->r[{i}];' for i in used] + (['T_=c->t;'] if uset else []) + [fsi, mark])
    decl = ' '.join([f'uint32_t R{i}=c->r[{i}];' for i in used] + (['uint32_t T_=c->t;'] if uset else []) + [fdecl] + (['uint8_t *const ram_=g_ram;'] if umem else []))
    entry = re.search(r'void f_([0-9a-f]{8})', code).group(1)
    # a call that comes back on another stack went through a task switch: then every register is read again
    sw = f'if (c->r[15]!={sp}) SIF_' if any(i >= 8 for i in used) else ''
    if keep:
        si_chk = (f'#ifdef SH4_ABICHK\n#define SI_ {{ {in_} if (c->r[15]!={sp}) SIF_ else if ({chk}) sh4_abi_bad(c,0x{entry}u,__LINE__); }}\n'
                  f'#else\n#define SI_ {{ {in_} {sw} }}\n#endif\n')
    else: si_chk = f'#define SI_ {{ {in_} {sw} }}\n'
    head = (f'#define SIF_ {{ {inf} }}\n#define SO_ {{ {out_} }}\n#define FSO_ {fso}\n#define FSI_ {fsi}\n'
            f'#ifdef SH4_ABICHK\n#define SOC_ SO_\n#else\n#define SOC_ {{ {outc} }}\n#endif\n' + si_chk)
    code = code.replace('SAMPLE_MARK_SELF;', mark)
    if '@CS' in code:
        def subcs(m):
            v = _CS.pop(m.group(0))
            return v.replace('@FSO@', fso).replace('@FSI@', fsi).replace('@MARK@', mark).replace('@SW@', sw)
        code = re.sub(r'@CS\d+[ab]@', subcs, code)
    lines = code.rstrip('\n').split('\n')
    for k, ln in enumerate(lines):
        if ln.startswith('  sh4_enter('): lines.insert(k + 1, '  ' + decl); break
    return head + '\n'.join(lines) + '\n#undef SO_\n#undef SOC_\n#undef SI_\n#undef SIF_\n#undef FSO_\n#undef FSI_\n'

# ------------------------------------------------------------------- driver
natives = set()     # entries with a native implementation (mode 'native'): f_X tries int ovr_X(c) first, else runs f_X_tr (the translation)
overrides = {}      # entry -> C statement(s); loaded from an overrides file (argv[5]): "ADDR mode" per line
OVR_MODES = {'noop': 'return;', 'ret0': 'c->r[0]=0; return;', 'ret1': 'c->r[0]=1; return;', 'retm1': 'c->r[0]=0xFFFFFFFFu; return;'}

def load_overrides(path):
    for line in open(path):
        line = line.split('#')[0].split()
        if len(line) >= 2:
            a = int(line[0], 16)
            if line[1] == 'native': natives.add(a); continue          # native.c has int ovr_XXXXXXXX(c); the translation stays as the fallback
            overrides[a] = OVR_MODES.get(line[1], f'ovr_{a:08x}(c); return;')   # unknown mode: call a hand-written ovr_XXXXXXXX

def prologue(a):
    if not inimg(a): return False
    op = u16(a)
    if op == 0x4F22: return True
    if (op & 0xFF0F) == 0x2F06 and 8 <= ((op >> 4) & 15) <= 14: return True
    if (op >> 8) == 0x7F and (op & 0xFF) >= 0x80: return True
    return False

def main():
    entries = {BASE, 0x8C010080, 0x8C157EC0}
    if len(sys.argv) > 5 and os.path.exists(sys.argv[5]):
        load_overrides(sys.argv[5]); print(f'overrides: {len(overrides)}, native: {len(natives)}'); entries.update(overrides); entries.update(natives)
    if len(sys.argv) > 4 and os.path.exists(sys.argv[4]):       # function starts learned from running the code
        for line in open(sys.argv[4]):
            line = line.strip()
            if line:
                v = int(line, 16)
                if inimg(v) and v % 2 == 0: entries.add(v)
        print(f'extra entries from {sys.argv[4]}: {len(entries) - 3}')
    work = list(entries)
    funcs = {}
    def run():
        while work:
            e = work.pop()
            if e in funcs: continue
            f = analyze(e, entries)
            funcs[e] = f
            for c in f.calls:
                if inimg(c) and c not in entries: entries.add(c); work.append(c)
            for t in f.tail.values():
                if inimg(t) and prologue(t) and t not in entries: entries.add(t); work.append(t)
    run()
    for rnd in range(4):
        cand = set()
        for fo in range(0, len(img) - 3, 4):
            v = struct.unpack_from('<I', img, fo)[0]
            if BASE <= v < END and v % 2 == 0 and v not in entries and prologue(v): cand.add(v)
        if not cand: break
        for c in cand: entries.add(c); work.append(c)
        run()
        print(f'round {rnd + 1}: +{len(cand)} data-referenced entries -> {len(funcs)} functions', flush=True)
    final = {e: analyze(e, entries) for e in sorted(entries)}      # entry set is now final
    ncode = len(set().union(*[f.body for f in final.values()]))
    unres_j = sum(f.unres_jmp for f in final.values()); unres_c = sum(f.unres_call for f in final.values())
    tabs = sum(len(f.tables) for f in final.values())
    order = sorted(final)
    # Functions that save/restore a whole register set (the game's task switcher: setjmp/longjmp-like) break the calling convention.
    # 'seeds' = those plus functions that load their addresses as constants (every call made inside them is fully synced);
    # 'dirty' = seeds plus (transitively) every direct caller of a dirty function (calls to a dirty function are fully synced).
    CTX = {0x8C0B6898, 0x8C0B6A6C}
    dirty = set(e for e in CTX if e in final)
    for e, fo in final.items():
        for a in fo.body:
            op = u16(a)
            if (op >> 12) == 0xD and inimg(((a + 4) & ~3) + (op & 0xFF) * 4 + 3) and u32(((a + 4) & ~3) + (op & 0xFF) * 4) in CTX: dirty.add(e)
    seeds = set(dirty)
    while True:
        add = {e for e, fo in final.items() if e not in dirty and ((fo.calls | set(fo.tail.values())) & dirty)}
        if not add: break
        dirty |= add
    print('task switcher and functions holding its address (full register syncing at every call):', ' '.join(f'{e:08X}' for e in sorted(seeds)))
    print(f'functions that can reach it through direct calls (full syncing around those calls): {len(dirty)}')
    global RAW_ONLY
    if not os.environ.get('NO_CALLSETS'):
        RAW_ONLY = True
        info, calls = {}, {}
        for e in order:
            raw = gen_func(final[e], entries, dirty, seeds)
            # natives (build 92): ovr_X mirrors its translation's register traffic (same registers read and written, same calls), so the
            # translation's footprint holds for it too and callers keep their short call-site syncs (NATIVE_OPAQUE=1: the old behaviour)
            opaque = (e in natives and os.environ.get('NATIVE_OPAQUE')) or e in overrides or e in dirty or 'sh4_dispatch' in raw or 'SH4_UNIMPL' in raw or 'ovr_' in raw or 'sh4_mac' in raw
            info[e] = None if opaque else touch_info(raw)
            calls[e] = {int(x, 16) for x in re.findall(r'\bf_([0-9a-f]{8})\(c\)', raw)} - {e}
        RAW_ONLY = False
        changed = True
        while changed:                     # transitive closure over direct calls; unknown anywhere below -> unknown
            changed = False
            for e in order:
                ie = info[e]
                if ie is None: continue
                for c2 in calls[e]:
                    ic = info.get(c2, None) if c2 in info else None
                    if ic is None: info[e] = None; changed = True; break
                    n = [ie[0] | ic[0], ie[1] or ic[1], ie[2] | ic[2], ie[3] | ic[3], ie[4] or ic[4], ie[5] or ic[5]]
                    if n != ie: info[e] = ie = n; changed = True
        CALLINFO.update({e: (None if v is None else tuple(v)) for e, v in info.items()})
        print(f'call sets: {sum(1 for v in CALLINFO.values() if v is not None)} of {len(order)} functions with a known register footprint')
    nfiles = 0; nsz0 = [0]; nszt = [0]
    for i in range(0, len(order), PER_FILE):
        with open(os.path.join(OUT, f'gen_{nfiles:03d}.c'), 'w') as o:
            o.write('#include "sh4rt.h"\n#include "protos.h"\n#pragma GCC diagnostic ignored "-Wunused-label"\n\n')
            for e in order[i:i + PER_FILE]:
                code = gen_func(final[e], entries, dirty, seeds)
                global SZ_ZERO, SZ_AT
                szt = None
                if (e not in natives and e not in dirty and not os.environ.get('NO_SZ0') and not os.environ.get('NO_SZTRACK') and 'SZ_' in code
                        and 'FPSCR_SZ; SZ_^=' in code and 'fpscr_set(' not in code):
                    szt = sz_flow(final[e])
                    if szt is not None: nszt[0] += 1
                if (e not in natives and e not in dirty and not os.environ.get('NO_SZ0') and 'SZ_' in code
                        and ('FPSCR_SZ; SZ_^=' not in code or szt is not None) and 'fpscr_set(' not in code):
                    # two copies: one for FPSCR.SZ = 0 (the usual state: no run-time move-size tests, no XF locals for them) and the
                    # general one; the entry picks by the current SZ
                    code = code.replace(f'void f_{e:08x}(SH4 *c) {{', f'static void f_{e:08x}_g(SH4 *c) {{', 1)
                    SZ_ZERO = True; SZ_AT = szt
                    try: cz = gen_func(final[e], entries, dirty, seeds)
                    finally: SZ_ZERO = False; SZ_AT = None
                    cz = cz.replace(f'void f_{e:08x}(SH4 *c) {{', f'static void f_{e:08x}_z(SH4 *c) {{', 1)
                    code = (cz + '\n' + code + f'void f_{e:08x}(SH4 *c) {{ if (!(c->fpscr&FPSCR_SZ)) f_{e:08x}_z(c); else f_{e:08x}_g(c); }}\n')
                    nsz0[0] += 1
                if e in natives:                  # keep the translation as f_X_tr; f_X tries the native version first
                    code = code.replace(f'void f_{e:08x}(SH4 *c) {{', f'static void f_{e:08x}_tr(SH4 *c) {{', 1)
                    code = code.replace(f'  sh4_enter(c,0x{e:08X}u);\n', '', 1)     # the wrapper already did the entry step
                    code += (f'int ovr_{e:08x}(SH4 *c);   /* native.c: returns 0 when it cannot handle the call */\n'
                             f'void f_{e:08x}(SH4 *c) {{ sh4_enter(c,0x{e:08X}u); if (!ovr_{e:08x}(c)) f_{e:08x}_tr(c); }}\n')
                o.write(code + '\n')
        nfiles += 1
    with open(os.path.join(OUT, 'protos.h'), 'w') as o:
        o.write('#include "sh4rt.h"\n')
        for e in order: o.write(f'void f_{e:08x}(SH4 *c);\n')
    with open(os.path.join(OUT, 'functable.c'), 'w') as o:
        o.write('#include "sh4rt.h"\n#include "protos.h"\n')
        o.write('\nconst SH4FuncEntry sh4_func_table[] = {\n')
        for e in order: o.write(f'  {{0x{e:08X}u, f_{e:08x}}},\n')
        o.write(f'}};\nconst unsigned sh4_func_count = {len(order)};\n')
    print(f'functions: {len(order)}; instructions covered: {ncode:,}; C files: {nfiles}')
    print(f'functions with an FPSCR.SZ = 0 copy: {nsz0[0]} (of them {nszt[0]} switch the move size themselves; size tracked per instruction)')
    print(f'indirect jumps unresolved: {unres_j}; register calls (runtime dispatch): {unres_c}; jump tables resolved: {tabs}')

main()
