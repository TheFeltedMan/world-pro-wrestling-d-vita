#!/usr/bin/env python3
"""
wpd_extract.py - game files for the PS Vita port of Fire Pro Wrestling D, from YOUR OWN disc image.

The port ships no game data. This tool checks your 50-track BIN/CUE dump of Fire Pro Wrestling D
(Japan) (T-18805M), patched with KactusKen's English translation v1.1 (Real Names), and writes the
files the Vita needs (1ST_READ.BIN with the port's 3-byte fix, and tracks 03-50) into a folder that
you copy to ux0:data/wpd/ on the Vita. Your disc image itself is never changed.

Optional: Spike's downloadable moves. Point --dlc at a folder with your own copies of the move files
(FIREPROD.Wnn saves as .VMS files, or Flycast/emulator memory card images of 128 KB) and the tool
packs them into dlc_moves.bin; the port then has those moves from the start, with no memory card.
They are found in name order and the first file for each move slot is used.

Needs Python 3.8 or newer and nothing else.
Usage:  python wpd_extract.py "path/to/Fire Pro Wrestling D (Japan).cue"  [--out FOLDER] [--dlc FOLDER]
        python wpd_extract.py --dlc FOLDER [--out FOLDER]      (only the moves, for an existing copy)
"""
import argparse
import hashlib
import os
import re
import shutil
import struct
import sys

# The original disc (Redump, 50 tracks): track -> (bytes, SHA-1)
CLEAN = {
    1: (1996848, "88d56879b1c45c3cba55b1bb3e799474c293dfa7"),
    2: (2088576, "0ecd537e42946f3e74c80c9fcb8d0bccccfc96f1"),
    3: (104254752, "746cc2baa2407da0b7eb63805fad1911ca42ff73"),
    4: (11974032, "d0637cc1361d8a9f6382171cb6160496ac9819d2"),
    5: (10574592, "c70e387a9f55f43c3393305d23992b23639e0a04"),
    6: (13020672, "2d40d0a06c31a9ee25cbd841620ef78020a4c2c5"),
    7: (12846624, "5538523523e990ce7e6f6a9a31e0a1c5b5cce178"),
    8: (13246464, "9dcca3592d13a90d327ee821bb13431c9adc9584"),
    9: (10649856, "e7e930821f6ed2e7c9b85b2fcd9d40b254484fd7"),
    10: (9457392, "9ab5cf5ffe8e7363bb3138d6dfc9fa243f6fc766"),
    11: (15610224, "e50d7b2434a8a07ff5c0b2e3104aebba0960d7f3"),
    12: (13055952, "b6a13373a1ca5204166fc39e94e1bd75e4b94719"),
    13: (11414256, "c1de7047eba1dde62c343de3510d8c55f0090946"),
    14: (12463248, "700a1d643f8289ae9289b82f8d122fcd4e14843f"),
    15: (13719216, "e8a56bc276d632b70a98db517877bde1cf405214"),
    16: (9330384, "afd375add8ec9f82240d328250f8f7ff6ade2cf4"),
    17: (10750992, "188c2f218615e3baa095df51b979d92dbbc8ed4b"),
    18: (13676880, "19edbc58cb92e6465f9c241597399d38d7f83e54"),
    19: (15596112, "824d679389b4195c371baffed607996321d2da3f"),
    20: (13157088, "efc730daa3bdb83f62388d4a2f8f6eb2babf0d1a"),
    21: (14408352, "c134d19933c8159a7f3818922e2242ec0def788c"),
    22: (22536864, "8eeb7df90c04ae2eb90a668a4d4e8cab539fe67a"),
    23: (10271184, "fef91f950900be1634f120dc68c573b3a16da5c3"),
    24: (16551024, "d8a313c19d5e7ae84b004301fa0ebdd68c9cbf34"),
    25: (9422112, "e25df585457569895bda19052849d0cbe201383d"),
    26: (9946608, "6d04861e0308b68977de304277fd11f9decb4afe"),
    27: (18260928, "fda7a3c8a790682c53a111187a9c5d2e479b51fb"),
    28: (10266480, "6564b30f5e4c2ff4a7090d31f1177564e764e918"),
    29: (11461296, "1ac6cc211d99d48de2c19f82a98958dfd9f1faed"),
    30: (15810144, "662582ec0f686eb5a8f4bea207e58bbf88baf8cb"),
    31: (15081024, "21052f07e764e33fb96d64b8e6d2a24cc79678c0"),
    32: (44361072, "babe930e41402e707b2db1c5261b0dd027920b88"),
    33: (42552384, "a1d6b01a3f696e082332885b32da534667299491"),
    34: (41964384, "914db6adb5e69f865c09dc4e65afaa0e1be5d0d7"),
    35: (47860848, "8a3c338a78918c5deee51a88e68e1cf9462d5ccb"),
    36: (44678592, "3cfa3f75a1942acae50684fe6da9a8e6723982c3"),
    37: (41030640, "625e81905b5e29e0f27c57e12200b3e612e99820"),
    38: (43067472, "ca881478754853aae9d4844035a3ec2638cfb124"),
    39: (43504944, "72483cf5828be2db5604af14ba133e0ce85d0dad"),
    40: (44619792, "9cba92784c5c3883e4e1f2f35b06ef6e914bc607"),
    41: (46800096, "121fd43ea8869604e47b7690fc6084876791f6f2"),
    42: (35755104, "c38ab73244bbf44288424e51ede32bb60982e2a6"),
    43: (44067072, "00807d22202a8bf09802e30287a1474dbc60caec"),
    44: (20707008, "0365cc75e2aa5762489824434e468e9a25291927"),
    45: (10807440, "ee34fe178bab14651d01d0392fcff55913249d26"),
    46: (20264832, "d6e85eb9e71eb10bd9a63e922fb1aa68d9750dd4"),
    47: (1980384, "b8850a332c3889207b737cfe423ef4faf57853af"),
    48: (4614624, "973df6d0fb03d5edbf12572f8bf1bc9d2755336b"),
    49: (26300064, "043fa811a343abd00db5430c8a5bbfe6c1e01feb"),
    50: (112009296, "c6037b763e59b801101b9538cbf3ec406e14490b"),
}

# Patched results of Track 03 / Track 50 for each variant of the English translation v1.1
# (from the patch's README.txt). Only one of them is supported: the port was compiled from it.
SUPPORTED = "English v1.1 (Real Names)"
VARIANTS = {
    # name: (track 03 SHA-1, track 50 SHA-1)
    "English v1.1 (Real Names)":                ("f987590f5ac1b657ea13680fef5d17e00a745c98", "08f31083b0f8190a76a7c93d5d9386544bbfdad6"),
    "English v1.1 (Parody Names)":              ("27cdd572c6a1831dd5f3b901269b40078b305f8b", "191cd790a047c295c8db1e7f5499e3a44e002639"),
    "English v1.1 (Real Names) (All Unlocked)": ("9f5e2392fd618ef0a93214b8159e8c645bed590e", "a7100e6ef3444024525dcd1c1750b319cfa1589b"),
    "English v1.1 (Parody Names) (All Unlocked)": ("f3584d409a66f6504eb72ef06509486edd014c90", "3eb0cc8df608e1da56a3a8acdc628794736343e9"),
    "Japanese v1.1 (All Unlocked)":             ("b04317789869b393af6241f6c373e09ab4699ea0", "0bef97b19f63333e41daa05ac643778f0d01489b"),
}

# 1ST_READ.BIN of the supported disc, and the port's own 3-byte fix on top of it
FIRST_READ_SHA1 = "522576615ce3928feea60b661b1c93913cbe4ff3"
FIRST_READ_FIX = [(575460, 0xD4, 0x7C), (575461, 0xA4, 0xB1), (766332, 0x00, 0x40)]   # (offset, before, after)
FIRST_READ_FIXED_SHA1 = "cbccd4d618870581a338ed99540b320d04f40e16"

TRANSLATION_URL = "https://github.com/kactusken/Fire-Pro-Wrestling-D-English/releases/tag/v1.1"
GUIDE_URL = "https://github.com/kactusken/Fire-Pro-Wrestling-D-English/blob/main/docs/HOW_TO_PATCH.md"

SECTOR, USER_OFF, USER_LEN, HD_START_LBA = 2352, 16, 2048, 45000


def die(msg):
    print()
    print("STOPPED: " + msg)
    sys.exit(1)


def sha1_file(path, label):
    h = hashlib.sha1()
    size = os.path.getsize(path)
    done = 0
    with open(path, "rb") as f:
        while True:
            b = f.read(4 << 20)
            if not b:
                break
            h.update(b)
            done += len(b)
            if size > 50 << 20:
                print(f"\r  checking {label}: {100 * done // size:3d}%", end="", flush=True)
    if size > 50 << 20:
        print("\r" + " " * 60 + "\r", end="")
    return h.hexdigest()


def find_tracks(src):
    """Track number -> file, from the .cue (or from '(Track NN).bin' names in the folder)."""
    tracks = {}
    if os.path.isfile(src) and src.lower().endswith(".cue"):
        folder = os.path.dirname(os.path.abspath(src))
        cur = None
        with open(src, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                s = line.strip()
                m = re.match(r'FILE\s+"(.+)"\s+BINARY', s, re.I)
                if m:
                    cur = os.path.join(folder, m.group(1))
                    continue
                m = re.match(r"TRACK\s+(\d+)\s", s, re.I)
                if m and cur:
                    tracks[int(m.group(1))] = cur
    elif os.path.isdir(src):
        for name in os.listdir(src):
            m = re.search(r"\(Track (\d+)\)\.bin$", name, re.I)
            if m:
                tracks[int(m.group(1))] = os.path.join(src, name)
    else:
        die("give the disc's .cue file or the folder that holds its 50 .bin files.")
    return tracks


class Disc:
    """Reads 2048-byte sectors of the high-density area (track 3 at LBA 45000, the others back to back)."""
    def __init__(self, tracks):
        self.ranges = []
        lba = HD_START_LBA
        for n in sorted(k for k in tracks if k >= 3):
            sectors = os.path.getsize(tracks[n]) // SECTOR
            self.ranges.append((lba, lba + sectors, tracks[n]))
            lba += sectors

    def read(self, lba, count):
        out = bytearray()
        for i in range(count):
            for a, b, path in self.ranges:
                if a <= lba + i < b:
                    with open(path, "rb") as f:
                        f.seek((lba + i - a) * SECTOR + USER_OFF)
                        out += f.read(USER_LEN)
                    break
            else:
                die(f"sector {lba + i} is outside the disc's tracks.")
        return bytes(out)


def read_root_file(disc, wanted):
    pvd = disc.read(HD_START_LBA + 16, 1)
    if pvd[1:6] != b"CD001":
        die("no file system found on track 3. Is this a Dreamcast disc?")
    root_lba, root_size = struct.unpack("<I", pvd[158:162])[0], struct.unpack("<I", pvd[166:170])[0]
    data = disc.read(root_lba, (root_size + USER_LEN - 1) // USER_LEN)[:root_size]
    pos = 0
    while pos < len(data):
        n = data[pos]
        if n == 0:
            pos = (pos // USER_LEN + 1) * USER_LEN
            continue
        rec = data[pos:pos + n]
        pos += n
        name = rec[33:33 + rec[32]].decode("ascii", "replace").split(";")[0]
        if name.upper() == wanted:
            lba, size = struct.unpack("<I", rec[2:6])[0], struct.unpack("<I", rec[10:14])[0]
            return disc.read(lba, (size + USER_LEN - 1) // USER_LEN)[:size]
    die(f"{wanted} not found on the disc.")


# ---------------------------------------------------------------- downloadable moves (--dlc)
DLC_POOL_ROOM = 0x78000 - 0x800     # the game's pool for card moves (0x8C1F4040), as the port fills it
DLC_SLOTS = 100


def vms_payload(data):
    """A FIREPROD.Wnn save's move data (VMS header skipped, bytes decoded), or None."""
    if len(data) < 0x280:
        return None
    n = struct.unpack_from("<I", data, 0x48)[0]
    if n < 0x34 or 0x280 + n > len(data):
        return None
    return bytes(~b & 0xFF for b in data[0x280:0x280 + n])


def vmu_image_files(d):
    """[(name, raw file bytes)] of a 128 KB memory card image."""
    B = 512
    root = d[255 * B:256 * B]
    fat_b, _, dir_b, dir_n = struct.unpack_from("<HHHH", root, 0x46)
    if fat_b > 255 or dir_b > 255 or dir_n > 255:
        return []
    fat = struct.unpack_from("<256H", d, fat_b * B)
    out = []
    for k in range(dir_n):
        if dir_b - k < 0:
            break
        blk = d[(dir_b - k) * B:(dir_b - k + 1) * B]
        for e in range(0, B, 32):
            if blk[e] not in (0x33, 0xCC):
                continue
            first = struct.unpack_from("<H", blk, e + 2)[0]
            size = struct.unpack_from("<H", blk, e + 0x18)[0]
            data, b = bytearray(), first
            for _ in range(size):
                if b > 255:
                    break
                data += d[b * B:(b + 1) * B]
                b = fat[b]
            out.append((blk[e + 4:e + 16].decode("ascii", "replace").strip(), bytes(data)))
    return out


def dlc_moves(folder):
    """{slot: (move bytes, source)} from the folder's .VMS files and memory card images."""
    if not os.path.isdir(folder):
        die(f"--dlc: {folder} is not a folder.")
    moves = {}
    def add(data, src):
        p = vms_payload(data)
        if p is None:
            return
        slot, size = struct.unpack_from("<HI", p, 2)
        if slot >= DLC_SLOTS or size < 0x34 or size > len(p) or slot in moves:
            return
        moves[slot] = (p[:size], src)
    for name in sorted(os.listdir(folder), key=str.upper):
        path = os.path.join(folder, name)
        if not os.path.isfile(path):
            continue
        ext = os.path.splitext(name)[1].upper()
        if ext == ".VMS":
            with open(path, "rb") as f:
                add(f.read(), name)
        elif os.path.getsize(path) == 128 * 1024:
            with open(path, "rb") as f:
                img = f.read()
            for fname, data in vmu_image_files(img):
                if fname.startswith("FIREPROD.W"):
                    add(data, f"{name}:{fname}")
    return moves


def write_dlc(folder, out):
    moves = dlc_moves(folder)
    if not moves:
        die(f"--dlc: no Fire Pro Wrestling D move files (FIREPROD.Wnn) found in {folder}.")
    offs, pool = [0xFFFFFFFF] * DLC_SLOTS, bytearray()
    for slot in sorted(moves):
        p = moves[slot][0]
        offs[slot] = len(pool)
        pool += p + bytes(-len(p) & 3)
    if len(pool) > DLC_POOL_ROOM:
        die(f"--dlc: the moves take {len(pool)} bytes; the game has room for {DLC_POOL_ROOM}.")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "dlc_moves.bin"), "wb") as f:
        f.write(b"WPDDLC1\0" + struct.pack(f"<II{DLC_SLOTS}I", len(moves), len(pool), *offs) + pool)
    for slot in sorted(moves):
        p, src = moves[slot]
        try:
            title = p[8:0x34].split(b"\0")[0].decode("cp932")
        except UnicodeDecodeError:
            title = "?"
        title = "".join(chr(ord(c) - 0xFEE0) if "\uff01" <= c <= "\uff5e" else " " if c == "\u3000" else c for c in title)
        print(f"     slot {slot:2d}  {title:<30}  {src}")
    print(f"     dlc_moves.bin: {len(moves)} moves, {len(pool)} bytes")


def main():
    ap = argparse.ArgumentParser(description="Builds the game files for the PS Vita port of Fire Pro Wrestling D from your own disc image.")
    ap.add_argument("disc", nargs="?", help="the disc's .cue file (or the folder with its 50 .bin files)")
    ap.add_argument("--out", default="wpd", help="output folder (default: ./wpd)")
    ap.add_argument("--dlc", metavar="FOLDER", help="also pack your own downloadable move files from this folder into dlc_moves.bin")
    args = ap.parse_args()
    if not args.disc:
        if not args.dlc:
            ap.error("give the disc's .cue file (and/or --dlc FOLDER)")
        print("Fire Pro Wrestling D for PS Vita - downloadable moves")
        write_dlc(args.dlc, os.path.abspath(args.out))
        print()
        print("Done. Copy dlc_moves.bin to ux0:data/wpd/ on your Vita.")
        return

    print("Fire Pro Wrestling D for PS Vita - game file extractor")
    print("Nothing on your disc image is changed; the files are copied into the output folder.")
    print()
    tracks = find_tracks(args.disc)
    missing = [n for n in range(3, 51) if n not in tracks or not os.path.isfile(tracks[n])]
    if missing:
        die("these tracks are missing: " + ", ".join(str(n) for n in missing) + ".\n"
            "This tool needs the 50-track BIN/CUE dump of Fire Pro Wrestling D (Japan) (T-18805M).")

    # 1. tracks 4-49 must be the original disc's; tracks 3 and 50 tell which version this is
    print("1/3  Checking the disc (about 1.1 GB; this takes a minute or two)")
    for n in range(4, 50):
        size, want = CLEAN[n]
        if os.path.getsize(tracks[n]) != size or sha1_file(tracks[n], f"track {n}") != want:
            die(f"track {n} ({os.path.basename(tracks[n])}) is not the one on the original disc.\n"
                "Use an unaltered 50-track BIN/CUE dump of Fire Pro Wrestling D (Japan) (Redump).")
    t03, t50 = sha1_file(tracks[3], "track 3"), sha1_file(tracks[50], "track 50")
    if (t03, t50) == (CLEAN[3][1], CLEAN[50][1]):
        die("this is the original Japanese disc. The Vita port uses the English translation, so patch the\n"
            f"disc first with \"{SUPPORTED}\" (both of its files: the main one and the \"(Track 03)\" one).\n"
            f"  Patch: {TRANSLATION_URL}\n  How to patch: {GUIDE_URL}\nThen run this tool again on the patched disc.")
    found = next((name for name, h in VARIANTS.items() if h == (t03, t50)), None)
    if found != SUPPORTED:
        if found:
            die(f"this disc is patched with \"{found}\". The Vita port works only with \"{SUPPORTED}\":\n"
                "start again from the original Japanese disc and apply that patch.")
        die("tracks 3 and 50 do not match the original disc or any version of the English translation v1.1.\n"
            "A track may have been patched twice, or with another patch. Start again from the original Japanese disc.\n"
            f"  Patch: {TRANSLATION_URL}")
    print(f"     OK: Fire Pro Wrestling D, {SUPPORTED}")

    # 2. the program file, with the port's fix
    print("2/3  Taking 1ST_READ.BIN from the disc")
    prog = bytearray(read_root_file(Disc(tracks), "1ST_READ.BIN"))
    if hashlib.sha1(prog).hexdigest() != FIRST_READ_SHA1:
        die("1ST_READ.BIN on the disc is not the expected one.")
    for off, before, after in FIRST_READ_FIX:
        if prog[off] != before:
            die("1ST_READ.BIN is not the expected one.")
        prog[off] = after
    if hashlib.sha1(prog).hexdigest() != FIRST_READ_FIXED_SHA1:
        die("internal error: the fixed 1ST_READ.BIN does not check out.")

    # 3. the output folder
    out = os.path.abspath(args.out)
    print(f"3/3  Writing {out}")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "1ST_READ.BIN"), "wb") as f:
        f.write(prog)
    for n in range(3, 51):
        dst = os.path.join(out, f"track{n:02d}.bin")
        print(f"\r     track{n:02d}.bin", end="", flush=True)
        shutil.copyfile(tracks[n], dst)
        if os.path.getsize(dst) != os.path.getsize(tracks[n]):
            die(f"copying {dst} failed (disk full?).")
    print("\r     49 files written (1ST_READ.BIN, track03.bin - track50.bin)")
    if args.dlc:
        print("     downloadable moves:")
        write_dlc(args.dlc, out)
    print()
    print("Done. Copy the whole output folder to your Vita as ux0:data/wpd/")
    print("(for example with VitaShell over USB or FTP), then install the VPK and start the game.")


if __name__ == "__main__":
    main()
