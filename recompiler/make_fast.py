# build 118: derive a fast copy of the item code of the generated ovr_8c046a74 (L_8c046b30 .. L_8c0472a6) and put it in front
# of the exact one. The fast copy runs only when no interrupt check can fire during the item or at the back-edge after it,
# so it can drop what only an interrupt (or a profiler) could observe: the CPU-state stores in front of and at the returns of
# inlined helpers (later stores overwrite them before anything reads the CPU state), the entry / back-edge polls (the
# counter still steps exactly), profiler marks and the phase bookkeeping. Every statement on guest registers and memory stays.
import re, sys
src = open(sys.argv[1]).read()
L = src.split('\n')
a = next(i for i, l in enumerate(L) if l.startswith('L_8c046b30:;'))
b = next(i for i, l in enumerate(L) if l.startswith('L_8c0472a6:;'))
item = L[a:b]
out = []; helper = None; keep_so = {'8C0428C4'}
for l in item:
    if l.startswith('#undef') or l.startswith('#define'):
        out.append(l); continue
    m = re.match(r'\s*c->r\[15\]=R15; sh4_enter\(c,0x([0-9A-F]{8})u\);', l)
    if m: helper = m.group(1); out.append('  if (!(++g_irq_div & g_irq_mask_enter)) { c->r[15]=R15; sh4_irq_poll(c); }   /* never due when the window check held */'); continue
    # inlined call sites: keep c->pr and the statements, drop the region bookkeeping and the pre-call CPU-state stores
    if 'uint32_t rg_=g_region;' in l and not re.search(r'f_8c[0-9a-f]{6}\(c\);', l) and 'sh4_dispatch' not in l:
        l = l.replace('uint32_t rg_=g_region; ', '')
        l = re.sub(r'g_region=0x[0-9A-F]+u; ', '', l)
        i = l.find('{ c->r[')
        if i >= 0: l = l[:i]
        out.append(l); continue
    if 'SOC_ g_dispatch_site=' in l:          # the register call 8C046CA4 (target is the constant just loaded into R2)
        l = l.replace('uint32_t rg_=g_region; g_region=t_; ', '').replace('SOC_ g_dispatch_site=', 'g_dispatch_site=')
        out.append(l); continue
    if '} else { sh4_dispatch(c,t_); SI_' in l:
        l = l.replace('} else { sh4_dispatch(c,t_); SI_', '} else { SOC_ sh4_dispatch(c,t_); SI_').replace(' g_region=rg_; }', ' }')
        out.append(l); continue
    if l.strip() == 'g_region=rg_; }': out.append('  }'); continue
    if re.search(r'f_8c[0-9a-f]{6}\(c\);', l):  # calls that stay: exactly as translated (they read the CPU state)
        if 'f_8c163978' in l:
            out.append('  c->fp[c->frb][7]=F7; c->fp[c->frb][8]=F8; c->fp[c->frb][9]=F9;   /* what the dropped 8C166A90 returns stored */')
        out.append(l); continue
    if helper and helper not in keep_so: l = re.sub(r'\bSO_ goto (RET_\d+);', r'goto \1;', l)
    l = re.sub(r'if \(SH4_POLL_DUE\(\)\) \{ SO_ sh4_irq_poll\(c\); SAMPLE_MARK\([^)]*\); SZCHK_\([^)]*\); \}', 'g_irq_div++;', l)
    l = re.sub(r'SAMPLE_MARK\([^)]*\);', '', l)
    if helper == '8C0B6220':   # division: Q and M in locals (the CPU state gets them at the helper's returns)
        l = l.replace('sh4_div1v(c,&R3,R0,&T_);', 'DIV1L_(R3,R0);').replace('c->q', 'Q_').replace('c->m', 'M_')
        l = re.sub(r'\bgoto (RET_\d+);', r'{ c->q=Q_; c->m=M_; goto \1; }', l)
    if re.match(r'\s*RET_\d+:;', l): helper = None
    out.append(l)
txt = '\n'.join(out)
txt = re.sub(r'\bL_(8c[0-9a-f]{6}(?:_\d+)?)\b', lambda m: m.group(0) if m.group(1) == '8c0472a6' else f'LF_{m.group(1)}', txt)
txt = re.sub(r'\bRET_(\d+)\b', r'RETF_\1', txt)
fast = ('L_8c046b30:;\n  if (a74_fast_ok()) {   /* build 118 fast item */\n  uint32_t Q_=c->q, M_=c->m;\n#ifndef __vita__\n  a74_d0 = g_irq_div;\n#endif\n' + txt + '\n#ifndef __vita__\n  if (g_irq_div - a74_d0 > a74_kmax) a74_kmax = g_irq_div - a74_d0; a74_nfast++;\n#endif\n  goto L_8c0472a6;\n  }\n  /* exact item (an interrupt check may fall inside it) */\nL_8c046b30_x:;')
L[a] = fast
pre = '''/* build 118: the fast item may run when no interrupt check can fall in the next A74_WIN counter steps (the item plus the
   back-edge after it take fewer; checked by the harness): (div & m) + A74_WIN <= m for the smaller of the two masks */
#define A74_WIN 160u
int g_a74_mode;   /* benchmark switch: 0 normal, 1 translation, 2 no fast items */
unsigned a74_d0, a74_kmax, a74_nfast;
/* div1 with Q, M, T in locals: the same steps as sh4_div1v */
#define DIV1L_(rn, rm) do { uint32_t oq_ = Q_, v_ = (rn), t0_, t1_; Q_ = v_ >> 31; v_ = (v_ << 1) | T_; \\
    if (oq_ == M_) { t0_ = v_; v_ -= (rm); t1_ = (v_ > t0_); } else { t0_ = v_; v_ += (rm); t1_ = (v_ < t0_); } \\
    Q_ = (Q_ ^ M_) ? (t1_ == 0) : t1_; (rn) = v_; T_ = (Q_ == M_); } while (0)   /* PC statistics: most counter steps of one fast item, fast items run */
static int a74_fast_off = -1;
static inline int a74_fast_ok(void) {
    if (a74_fast_off < 0) a74_fast_off = getenv("A74_FAST_OFF") != NULL;
    unsigned m = g_irq_mask_back < g_irq_mask_enter ? g_irq_mask_back : g_irq_mask_enter;
    return !a74_fast_off && g_a74_mode != 2 && (g_irq_div & m) + A74_WIN <= m;
}
'''
out_txt = '\n'.join(L)
i = out_txt.index('static int a74_native(SH4 *c) {')
open(sys.argv[2], 'w').write(out_txt[:i] + pre + out_txt[i:])
print('fast item lines:', len(out), file=sys.stderr)
