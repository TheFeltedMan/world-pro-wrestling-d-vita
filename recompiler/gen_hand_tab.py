#!/usr/bin/env python3
"""gen_hand_tab.py - arm7_hand_tab.h: the sound driver's words that the hand-written driver code (arm7_hand.c) relies on.
At start-up the port compares them with the driver the game loaded; any difference turns the hand-written code off.
The word addresses (arm_hand_addrs.txt) are the port's own data; the words themselves come from your disc.
Usage: gen_hand_tab.py sound_ram.bin arm_hand_addrs.txt out.h
"""
import struct
import sys

ram = open(sys.argv[1], 'rb').read()
addrs = [int(l, 16) for l in open(sys.argv[2]) if l.strip()]
out = ['/* arm7_hand_tab.h - generated from crowd/arm/cov1.ram (the sound program the hand-written code was written against):',
       '   every code and literal word the hand-written code relies on; any difference turns the hand-written code off. */',
       'static const uint32_t hand_words[][2] = {']
for a in addrs:
    out.append(f'    {{ 0x{a:05X}u, 0x{struct.unpack_from("<I", ram, a)[0]:08X}u }},')
out.append('};')
open(sys.argv[3], 'w').write('\n'.join(out) + '\n')
