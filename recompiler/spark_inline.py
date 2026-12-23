# build 113: generate native.c's ovr_8c032792 (cage spark builder) by inlining the translated helper bodies into the translated
# builder (all from the SZ = 0 copies). Every guest register becomes one shared local; helper returns become jumps; helper and
# builder interrupt checks write back only R15 (the handler saves and restores everything else); generic calls sync everything.
import re, sys
GENDIR = sys.argv[1]   # the translation to take the function bodies from (regen.py; was fixed paths)
def body(path):
    L = open(path).read().split('\n')
    i = next(k for k, l in enumerate(L) if re.match(r'^L_8c[0-9a-f]{6}:;', l))
    j = max(k for k, l in enumerate(L) if l.startswith('}'))
    return L[i:j]
INL = {'8C161B78': 'f161b78.c', '8C161B38': 'f161b38.c', '8C1622E4': 'f1622e4.c', '8C161CF0': 'f161cf0.c', '8C166A90': 'f166a90.c'}
GEN = {'8C161B78': GENDIR, '8C161B38': GENDIR, '8C1622E4': GENDIR,
       '8C161CF0': GENDIR, '8C166A90': GENDIR, '8C032792': GENDIR}
import glob, os
def so_macro(addr):
    # the translation's SO_ for the SZ = 0 copy of addr (the last '#define SO_' before its definition): what it writes back at an
    # interrupt check, so the CPU state holds exactly the same values here
    d = GEN[addr]
    for g in sorted(glob.glob(d + '/gen_*.c')):
        txt = open(g).read()
        i = txt.find(f'static void f_{addr.lower()}_z(SH4 *c) {{')
        if i < 0: continue
        j = txt.rfind('#define SO_ ', 0, i)
        line = txt[j:txt.index('\n', j)]
        return line[len('#define SO_ '):]
    raise SystemExit('no SO_ for ' + addr)
cnt = [0]
def inline(addr):
    cnt[0] += 1; k = cnt[0]; lines = body(INL[addr])
    out = [f'  /* --- inlined {addr} ({INL[addr]}) --- */', f'  c->r[15]=R15; sh4_enter(c,0x{addr}u);']
    for l in lines:
        l = re.sub(r'\bL_(8c[0-9a-f]{6})\b', lambda m: f'L_{m.group(1)}_{k}', l)
        l = re.sub(r'SO_ SH4_RETCHK\(c,sp0_,0x[0-9A-F]+u\); return;', f'goto RET_{k};', l)
        l = l.replace('SO_ sh4_irq_poll(c);', so_macro(addr) + ' sh4_irq_poll(c);')
        l = re.sub(r'SZCHK_\([^)]*\);', '', l)
        out.append(l)
    out.append(f'  RET_{k}:; SAMPLE_MARK(0x8c032792u);')
    return '\n'.join(out)
# at the start and the end: everything. Around a generic call: as the translation's SOC_ / SI_ (R0-R7, R15, T, FPUL out; R0-R7, T,
# FPUL in; R8-R14 stay as the CPU state holds them, so a callee that pushes them pushes the same values), plus every float register
# both ways (in the translation the helpers' float results live in the CPU state; here in FF / XX).
SYNC_ALL_OUT = ('{ for (int i_=0;i_<16;i_++) c->r[i_]=RR[i_]; c->t=T_; c->fpul=FPUL_; float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; '
                'for (int i_=0;i_<16;i_++) { fb_[i_]=FF[i_]; xb_[i_]=XX[i_]; } }')
SYNC_ALL_IN = ('{ for (int i_=0;i_<16;i_++) RR[i_]=c->r[i_]; T_=c->t; FPUL_=c->fpul; float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; '
               'for (int i_=0;i_<16;i_++) { FF[i_]=fb_[i_]; XX[i_]=xb_[i_]; } }')
SYNC_OUT = ('{ for (int i_=0;i_<8;i_++) c->r[i_]=RR[i_]; c->r[15]=R15; c->t=T_; c->fpul=FPUL_; float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; '
            'for (int i_=0;i_<16;i_++) { fb_[i_]=FF[i_]; xb_[i_]=XX[i_]; } }')
SYNC_IN = ('{ for (int i_=0;i_<8;i_++) RR[i_]=c->r[i_]; T_=c->t; FPUL_=c->fpul; float *fb_=c->fp[c->frb], *xb_=c->fp[c->frb^1]; '
           'for (int i_=0;i_<16;i_++) { FF[i_]=fb_[i_]; XX[i_]=xb_[i_]; } SAMPLE_MARK(0x8c032792u); if (c->r[15]!=R15) for (int i_=8;i_<16;i_++) RR[i_]=c->r[i_]; }')
src = body('f032792.c')
out = []
for l in src:
    # dispatch calls through a register: inline the known target, generic call otherwise
    m = re.search(r'\{ uint32_t t_=(R\d+); (c->pr=0x[0-9A-F]+u;) (.*?)SOC_ sh4_dispatch_at\(c,(0x[0-9A-F]+u),t_\); SI_ \}', l)
    if m:
        reg, pr, mid, site = m.groups()
        tgt = '8C161B78' if '8C032906' in pr else '8C166A90'
        rep = (f'{{ uint32_t t_={reg}; {pr} {mid}g_dispatch_site={site};\n  if (t_==0x{tgt}u) {{\n{inline(tgt)}\n  }} else {{ {SYNC_OUT} sh4_dispatch(c,t_); {SYNC_IN} }} }}')
        out.append(l[:m.start()] + rep + l[m.end():]); continue
    m = re.search(r'f_(8c[0-9a-f]{6})\(c\);', l)
    if m and ('SOC_' in l or 'SO_' in l or '{ c->r[' in l):
        a = m.group(1).upper()
        # the text before the call: keep plain statements (c->pr=, register sets), drop the sync macros / inline sync blocks
        pre = l[:m.start()]
        pre = re.sub(r'\{ c->r\[\d+\]=R\d+;[^}]*?(\{[^}]*\})?[^}]*\}', '', pre)
        pre = pre.replace('SOC_', '').replace('SO_', '')
        while pre.count('{') - pre.count('}') < 1 and pre.rstrip().endswith('}'): pre = pre.rstrip()[:-1]
        close = '}' * (pre.count('{') - pre.count('}'))
        if a in INL:
            out.append(pre + '\n' + inline(a) + '\n  ' + close); continue
        out.append(pre + f' {SYNC_OUT} f_{a.lower()}(c); {SYNC_IN} ' + close); continue
    l = l.replace('SO_ sh4_irq_poll(c);', so_macro('8C032792') + ' sh4_irq_poll(c);')
    l = re.sub(r'SZCHK_\([^)]*\);', '', l)
    l = re.sub(r'SO_ SH4_RETCHK\(c,sp0_,0x8C032792u\); return;', 'goto DONE_;', l)
    out.append(l)
code = '\n'.join(out)
regs = '\n'.join([f'#define R{i} RR[{i}]' for i in range(16)] + [f'#define F{i} FF[{i}]' for i in range(16)] + [f'#define X{i} XX[{i}]' for i in range(16)])
undef = '\n'.join([f'#undef R{i}' for i in range(16)] + [f'#undef F{i}' for i in range(16)] + [f'#undef X{i}' for i in range(16)])
print(f'''/* ---- 8C032792: cage spark builder (electrified-cage contact effect). GENERATED by spark/inline.py from the translated SZ = 0
   copies of 8C032792 and of the helpers it calls on its spark path (8C161B78 matrix push, 8C1622E4 rotate, 8C161CF0 transform,
   8C166A90 projection, 8C161B38 matrix pop), inlined at their call sites: the same statements, memory traffic, interrupt checks
   (each helper's entry step with R15 current) and final registers; only the register copying around each call is gone. Other
   calls (8C163978, 8C010ACA, an unexpected register-call target) keep a full sync. SZ = 0 only. SPARK_OFF=1 turns it off. Build 113. */
int ovr_8c032792(SH4 *c) {{
    static int off = -1; if (off < 0) off = getenv("SPARK_OFF") != NULL;
    if (off || !native_enabled() || (c->fpscr & FPSCR_SZ)) return 0;
    uint8_t *const ram_ = g_ram;
    uint32_t RR[16]; float FF[16], XX[16]; uint32_t T_, FPUL_;
    {SYNC_ALL_IN}
{regs}
    uint32_t sp0_ = R15; (void)sp0_;
{code}
  DONE_:;
    {SYNC_ALL_OUT}
    return 1;
{undef}
}}
''')
print('// inlined', cnt[0], 'helper bodies', file=sys.stderr)
