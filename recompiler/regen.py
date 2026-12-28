#!/usr/bin/env python3
"""regen.py - recreates the port's generated source files from YOUR OWN game files.

These files are translated from the game's own code, so they are not in the repository:
  src/gen/                 the whole game program as C (lift.py, then the loop and task-switch hooks)
  src/natstrip.c           native culled strip senders (mknat.py)
  src/natstrip_uv.c        native textured culled strip senders (mknat_uv.py)
  src/native_helpers.inc   inline copies of graphics-library helpers (mkhelpers.py)
  src/native_gen_spark.inc native cage spark builder (spark_inline.py)
  src/native_gen_crowd.inc native crowd sprite items (gen_inline.py, make_fast.py, crowd_post.py)
  src/arm7_nat.c           the sound driver as C (arm2c.py)
  src/arm7_hand_tab.h      the driver words the hand-written driver code checks (gen_hand_tab.py)

Input: the folder written by extractor/wpd_extract.py (1ST_READ.BIN with the port's fix, track03-50.bin).
Every output is checked against the SHA-1 of the files the release was built from (regen_hashes.txt).
Needs Python 3.8+. Takes a few minutes.

Usage:  python3 recompiler/regen.py path/to/wpd [--src src]
"""
import argparse
import glob
import hashlib
import os
import shutil
import struct
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REGION_PARENTS = '8C0463D0,8C046A74,8C0472D8,8C04A978,8C165DC0'
# the functions the generated natives are made from: translated as plain code (not replaced) for steps 2-4
SOURCE_FUNCS = ('8C0B6220', '8C166A90', '8C161CF0', '8C032792', '8C046A74', '8C189E88', '8C189B34', '8C18DF24', '8C18E2E0')
SPARK_FUNCS = ('8c032792', '8c161b78', '8c161b38', '8c1622e4', '8c161cf0', '8c166a90')
GEN_HDR = {
    'native_gen_spark.inc': "/* native_gen_spark.inc - GENERATED (spark/inline.py) from the game's own translated code: not part of the public source.\n"
                            "   Recreate it from your own 1ST_READ.BIN with recompiler/regen.py. Included by native.c. */\n",
    'native_gen_crowd.inc': "/* native_gen_crowd.inc - GENERATED (crowd/gen_inline.py + make_fast.py) from the game's own translated code: not part of the\n"
                            "   public source. Recreate it from your own 1ST_READ.BIN with recompiler/regen.py. Included by native.c. */\n",
}


def run(args, out=None, cwd=None, env=None):
    e = dict(os.environ, **(env or {}))
    r = subprocess.run([sys.executable] + args, cwd=cwd, env=e, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if r.returncode:
        sys.exit(f'{os.path.basename(args[0])} failed:\n{r.stderr[-2000:]}')
    if out:
        open(out, 'w').write(r.stdout)


def tool(name):
    return os.path.join(HERE, name)


def sbl_entry0(wpd):
    """The sound driver: SBL.BIN entry 0 (SDRV), read from the disc's tracks; the driver image starts 32 bytes in."""
    sys.path.insert(0, os.path.join(HERE, '..', 'extractor'))
    import wpd_extract as X
    tracks = {n: os.path.join(wpd, f'track{n:02d}.bin') for n in range(3, 51)}
    disc = X.Disc(tracks)
    pvd = disc.read(X.HD_START_LBA + 16, 1)
    root_lba, root_size = struct.unpack('<I', pvd[158:162])[0], struct.unpack('<I', pvd[166:170])[0]
    data = disc.read(root_lba, (root_size + 2047) // 2048)[:root_size]
    pos = 0
    while pos < len(data):
        n = data[pos]
        if n == 0:
            pos = (pos // 2048 + 1) * 2048
            continue
        rec = data[pos:pos + n]
        pos += n
        if rec[33:33 + rec[32]].split(b';')[0] == b'SBL.BIN':
            lba = struct.unpack('<I', rec[2:6])[0]
            head = disc.read(lba, 1)
            off, size = struct.unpack('<II', head[0:8])
            first, count = off // 2048, (off % 2048 + size + 2047) // 2048
            blob = disc.read(lba + first, count)
            e = blob[off % 2048:off % 2048 + size]
            if e[:4] != b'SDRV':
                sys.exit('SBL.BIN entry 0 is not the sound driver')
            ram = bytearray(2 << 20)
            ram[:len(e) - 32] = e[32:]
            return bytes(ram)
    sys.exit('SBL.BIN not found on the disc')


def func_text(gendir, addr):
    for g in sorted(glob.glob(gendir + '/gen_*.c')):
        t = open(g).read()
        k = t.find(f'static void f_{addr}_z(SH4 *c) {{')
        if k >= 0:
            return t[k:t.index('\n}\n', k) + 3]
    sys.exit(f'f_{addr}_z not found')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('wpd', help='the folder written by wpd_extract.py')
    ap.add_argument('--src', default=os.path.join(HERE, '..', 'src'), help='the port\'s src folder (default: ../src)')
    args = ap.parse_args()
    prog = os.path.join(args.wpd, '1ST_READ.BIN')
    src = os.path.abspath(args.src)
    work = tempfile.mkdtemp(prefix='wpd_regen_')
    print('working in', work)

    print('1/5  translating the game program (src/gen)')
    gen = os.path.join(src, 'gen')
    shutil.rmtree(gen, ignore_errors=True)
    env = {'REGION_PARENTS': REGION_PARENTS}
    run([tool('lift.py'), prog, gen, '150', tool('known_targets.txt'), tool('overrides.txt')], env=env)
    run([tool('loophook.py'), gen])
    run([tool('ctxhook.py'), gen])

    print('2/5  translating the source functions of the generated natives')
    ovr = os.path.join(work, 'overrides_src.txt')
    with open(tool('overrides.txt')) as f, open(ovr, 'w') as o:
        for line in f:
            if not line.upper().startswith(SOURCE_FUNCS):
                o.write(line)
    run([tool('lift.py'), prog, os.path.join(work, 'gen'), '150', tool('known_targets.txt'), ovr], env=env)

    print('3/5  natstrip.c, natstrip_uv.c, native_helpers.inc and native_gen_spark.inc')
    run([tool('mkhelpers.py'), os.path.join(work, 'gen')], out=os.path.join(src, 'native_helpers.inc'))
    g19 = next(g for g in sorted(glob.glob(work + '/gen/gen_*.c')) if 'static void f_8c189e88_z(SH4' in open(g).read())
    run([tool('mknat.py'), g19, '8C189E88', '8C189B34'], out=os.path.join(src, 'natstrip.c'))
    guv = next(g for g in sorted(glob.glob(work + '/gen/gen_*.c')) if 'static void f_8c18df24_z(SH4' in open(g).read())
    run([tool('mknat_uv.py'), guv, '8C18DF24', '8C18E2E0'], out=os.path.join(src, 'natstrip_uv.c'))
    for a in SPARK_FUNCS:
        open(os.path.join(work, f'f{a[2:]}.c'), 'w').write(func_text(work + '/gen', a))
    sp = os.path.join(work, 'spark.inc')
    run([tool('spark_inline.py'), 'gen'], out=sp, cwd=work)
    t = open(sp).read().rstrip('\n') + '\n'
    open(os.path.join(src, 'native_gen_spark.inc'), 'w').write(GEN_HDR['native_gen_spark.inc'] + t)

    print('4/5  native_gen_crowd.inc')
    a74 = os.path.join(work, 'a74.c')
    run([tool('gen_inline.py'), 'gen', '8C046A74', '8C0428C4,8C0B6220,8C162828,8C16285C,8C162868,8C166A90', '8C046CA4=8C16285C'],
        out=a74, cwd=work)
    t = open(a74).read().replace('int ovr_8c046a74(SH4 *c) {', 'static int a74_native(SH4 *c) {', 1)
    open(a74, 'w').write(t)
    run([tool('make_fast.py'), a74, os.path.join(work, 'a74_fast.c')])
    run([tool('crowd_post.py'), os.path.join(work, 'a74_fast.c'), os.path.join(work, 'crowd.inc')])
    open(os.path.join(src, 'native_gen_crowd.inc'), 'w').write(GEN_HDR['native_gen_crowd.inc'] + open(os.path.join(work, 'crowd.inc')).read().rstrip('\n') + '\n')

    print('5/5  the sound driver (arm7_nat.c, arm7_hand_tab.h)')
    ram = os.path.join(work, 'sound_ram.bin')
    open(ram, 'wb').write(sbl_entry0(args.wpd))
    run([tool('arm2c.py'), ram, tool('arm_cov.dat'), os.path.join(src, 'arm7_nat.c'), tool('arm_hot.dat')])
    run([tool('gen_hand_tab.py'), ram, tool('arm_hand_addrs.txt'), os.path.join(src, 'arm7_hand_tab.h')])

    print('checking the results')
    bad = 0
    for line in open(tool('regen_hashes.txt')):
        want, rel = line.split(None, 1)
        rel = rel.strip()
        p = os.path.join(src, rel)
        got = hashlib.sha1(open(p, 'rb').read()).hexdigest() if os.path.exists(p) else 'missing'
        if got != want:
            print(f'  DIFFERENT: {rel}')
            bad += 1
    shutil.rmtree(work, ignore_errors=True)
    if bad:
        sys.exit(f'{bad} files differ from the release build. Check that wpd_extract.py accepted your disc.')
    print('All generated files match the release build.')


if __name__ == '__main__':
    main()
