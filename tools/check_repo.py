#!/usr/bin/env python3
"""check_repo.py - run before every push: makes sure no game data or generated code is about to go to GitHub.

Looks at every file git would publish (tracked or staged) and stops if it finds:
  - a file that regen.py generates from the game (src/gen, arm7_nat.c, ...);
  - a disc image or game file by name (.bin/.cue/.gdi/.cdi/.chd/.iso, 1ST_READ, SBL, track files);
  - a file whose SHA-1 is one of the generated files of the release build (regen_hashes.txt), even if renamed;
  - any file over 3 MB (the repository's own files are all smaller).
Usage (in the repository folder, after `git add`):  python tools/check_repo.py
"""
import hashlib
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GENERATED = re.compile(r'^src/(gen/|arm7_nat\.c$|arm7_hand_tab\.h$|natstrip\.c$|natstrip_uv\.c$|native_helpers\.inc$|native_gen_)')
GAME_NAME = re.compile(r'(\.(bin|cue|gdi|cdi|chd|iso|vpk|tga)$)|(^|/)(1ST_READ|SBL|track\d\d)', re.I)


def main():
    files = subprocess.run(['git', 'ls-files', '--cached'], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split('\n')
    files = [f for f in files if f]
    known = {line.split()[0] for line in open(os.path.join(ROOT, 'recompiler', 'regen_hashes.txt'))}
    problems = []
    for f in files:
        p = os.path.join(ROOT, f)
        if GENERATED.search(f):
            problems.append(f'{f}: generated from the game (remove it with: git rm --cached "{f}")')
            continue
        if GAME_NAME.search(f):
            problems.append(f'{f}: looks like a game file or a build')
        if os.path.isfile(p):
            if os.path.getsize(p) > 3 << 20:
                problems.append(f'{f}: bigger than 3 MB')
            if hashlib.sha1(open(p, 'rb').read()).hexdigest() in known:
                problems.append(f'{f}: identical to a generated file of the release build')
    print(f'{len(files)} files checked.')
    if problems:
        print('DO NOT PUSH:')
        for x in problems:
            print('  ' + x)
        sys.exit(1)
    print('OK: no game data or generated code found.')


if __name__ == '__main__':
    main()
