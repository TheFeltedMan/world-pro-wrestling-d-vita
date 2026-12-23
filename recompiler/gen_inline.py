# build 116: generate native.c's ovr_<caller> by inlining the translated SZ=0 bodies of small leaf helpers into the translated
# SZ=0 body of the caller (8C046A74, crowd sprites). Exactness rules (see STATUS.md):
#  - caller and helper registers share C locals; helper-only registers get locals loaded from the CPU state at entry
#  - an inlined call keeps the translation's pre-call register stores (the callee's view of the CPU state, e.g. for an interrupt
#    at its entry step) and the helper's SO_ at its returns (what the translation's helper writes back); the post-call reloads are
#    no-ops and are dropped
#  - calls that are not inlined stay exactly as translated; afterwards the helper-only locals are reloaded from the CPU state
import re, sys, glob
GEN = sys.argv[1]; CALLER = sys.argv[2].upper(); INL = [a.upper() for a in sys.argv[3].split(',') if a and a.upper() != 'NONE']
DISP = dict(x.upper().split('=') for x in sys.argv[4].split(',')) if len(sys.argv) > 4 and sys.argv[4] else {}   # site=expected target
def find(addr):
    for g in sorted(glob.glob(GEN + '/gen_*.c')):
        txt = open(g).read()
        for pat in (f'static void f_{addr.lower()}_z(SH4 *c) {{\n', f'\nvoid f_{addr.lower()}(SH4 *c) {{\n', f'\nstatic void f_{addr.lower()}(SH4 *c) {{\n'):
            i = txt.find(pat)
            if i >= 0: return txt, i + (1 if pat[0] == '\n' else 0)
    raise SystemExit('not found ' + addr)
def macros(txt, i):
    # the #define block in front of the function (from the last '#undef FSI_' or file start)
    j = txt.rfind('#define SIF_ ', 0, i); return txt[j:i]
def so_of(txt, i):
    j = txt.rfind('#define SO_ ', 0, i); return txt[j + len('#define SO_ '):txt.index('\n', j)]
def parts(addr):
    txt, i = find(addr); end = txt.index('\n}\n', i)
    L = txt[i:end].split('\n')
    k = next(n for n, l in enumerate(L) if re.match(r'^L_8c[0-9a-f]{6}:;', l))
    return txt, i, L[1:k], L[k:]
ctxt, ci, chead, cbody = parts(CALLER)
chead = [l for l in chead if f'sh4_enter(c,0x{CALLER}u);' not in l]   # the override wrapper f_<caller> has already made the entry step
cmac = macros(ctxt, ci); cso = so_of(ctxt, ci)
NAME = re.compile(r'\b(R\d+|F\d+|X\d+|T_|FPUL_)\b')
declared = set()
for l in chead:
    for m in re.finditer(r'(?:uint32_t|float) (R\d+|F\d+|X\d+|T_|FPUL_)=', l): declared.add(m.group(1))
H = {}
for a in INL:
    t, i, hh, hb = parts(a); H[a] = (so_of(t, i), hb)
honly = sorted({n for a in INL for l in H[a][1] for n in NAME.findall(l)} - declared)
def ld(n):
    if n == 'T_': return 'c->t'
    if n == 'FPUL_': return 'c->fpul'
    k = int(n[1:]); return {'R': f'c->r[{k}]', 'F': f'fb0_[{k}]', 'X': f'xb0_[{k}]'}[n[0]]
def st(n):
    if n == 'T_': return 'c->t=T_;'
    if n == 'FPUL_': return 'c->fpul=FPUL_;'
    k = int(n[1:])
    return {'R': f'c->r[{k}]={n};', 'F': f'c->fp[c->frb][{k}]={n};', 'X': f'c->fp[c->frb^1][{k}]={n};'}[n[0]]
decl_h = ' '.join(f'{"uint32_t" if n[0] in "RT" or n=="FPUL_" else "float"} {n}={ld(n)};' for n in honly)
reload_h = ' '.join(f'{n}={ld(n).replace("fb0_","c->fp[c->frb]").replace("xb0_","c->fp[c->frb^1]")};' for n in honly)
cnt = [0]; stats = {}
def inline(a):
    cnt[0] += 1; k = cnt[0]; stats[a] = stats.get(a, 0) + 1; hso, hb = H[a]
    # R8-R14 of a helper are its own: the translation loads them from the CPU state (where the caller's values are stale) and
    # pushes / pops those values, so they must not be the caller's live locals
    hi = sorted({n for l in hb for n in re.findall(r'\bR(8|9|1[0-4])\b', l)}, key=int)
    ren = lambda t: re.sub(r'\bR(8|9|1[0-4])\b', lambda m: f'R{m.group(1)}_h', t) if hi else t
    hso = ren(hso)
    out = ['#undef SO_', f'#define SO_ {hso}', f'  c->r[15]=R15; sh4_enter(c,0x{a}u);', '  { ' + ' '.join(f'uint32_t R{n}_h=c->r[{n}];' for n in hi)]
    for l in hb:
        l = ren(l)
        l = re.sub(r'\bL_(8c[0-9a-f]{6})\b', lambda m: f'L_{m.group(1)}_{k}', l)
        l = re.sub(r'SO_ SH4_RETCHK\(c,sp0_,0x[0-9A-F]+u\); return;', f'SO_ goto RET_{k};', l)
        out.append(l)
    out += [f'  RET_{k}:; }}', '#undef SO_', f'#define SO_ {cso}', f'  SAMPLE_MARK(0x{CALLER.lower()}u);']
    return '\n'.join(out)
CALLRE = re.compile(r'f_(8c[0-9a-f]{6})\(c\);')
out = []
for l in cbody:
    l = re.sub(r'SO_ SH4_RETCHK\(c,sp0_,0x[0-9A-F]+u\); return;', 'SO_ goto DONE_;', l)
    m = re.search(r'\{ uint32_t t_=(R\d+); (c->pr=0x[0-9A-F]+u;) (.*?)SOC_ sh4_dispatch_at\(c,(0x[0-9A-F]+u),t_\); SI_ (.*?)\}\s*$', l)
    if m:
        reg, pr, mid, site, post = m.groups(); tgt = DISP.get(site[2:-1].upper()); tgt = tgt if tgt in INL else None
        if tgt:
            out.append(f'{{ uint32_t t_={reg}; {pr} {mid}SOC_ g_dispatch_site={site};\n  if (t_==0x{tgt}u) {{\n{inline(tgt)}\n  }} else {{ sh4_dispatch(c,t_); SI_ {reload_h} }} {post}}}')
            continue
        out.append(l + f' {{ {reload_h} }}'); continue
    m = CALLRE.search(l)
    if m and m.group(1).upper() in INL:
        a = m.group(1).upper(); pre = l[:m.start()]; post = l[m.end():]
        g = re.search(r'g_region=rg_;', post)
        tail = ('g_region=rg_; ' if g else '') + '}' * (pre.count('{') - pre.count('}'))
        pre = pre.replace('SOC_', 'SOC_')       # keep pre-call stores as translated
        out.append(pre + '\n' + inline(a) + '\n  ' + tail); continue
    if m:   # a call that stays: as translated, then the helper-only locals again from the CPU state
        out.append(l + (f' {{ {reload_h} }}' if reload_h else '')); continue
    out.append(l)
code = '\n'.join(out)
import os
if os.environ.get('MARKS'):   # profiling build: block-level attribution for the Vita sampler (every label marks its own address)
    code = re.sub(r'^(L_(8c[0-9a-f]{6})(_\d+)?:;)', lambda m: f'{m.group(1)} SAMPLE_MARK(0x{m.group(2).upper()}u);', code, flags=re.M)
fn = CALLER.lower()
protos = ' '.join(sorted({f'void f_{x}(SH4 *c);' for x in re.findall(r'f_(8c[0-9a-f]{6})\(c\);', code)}))
print(f'''/* ---- {CALLER}: GENERATED by crowd/gen_inline.py from the translated SZ = 0 copies ({GEN}) of {CALLER} and of the leaf helpers
   {", ".join(INL)}, inlined at their call sites with the same statements, memory traffic, interrupt checks and CPU-state stores;
   other calls stay as translated. SZ = 0 only. {CALLER}_OFF=1 turns it off. */
{protos}
{cmac}int ovr_{fn}(SH4 *c) {{
    static int off = -1; if (off < 0) off = getenv("{CALLER}_OFF") != NULL;
    if (off || !native_enabled() || (c->fpscr & FPSCR_SZ)) return 0;

{chr(10).join(chead)}
  {decl_h}
{code}
  DONE_:;
    return 1;
}}
#undef SO_
#undef SOC_
#undef SI_
#undef SIF_
#undef FSO_
#undef FSI_
''')
print('// inlined:', stats, 'helper-only registers:', honly, file=sys.stderr)
