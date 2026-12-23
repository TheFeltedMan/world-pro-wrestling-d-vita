#!/bin/bash
# mk_relink_kit.sh - builds relink-kit.zip from the current Vita build (run after `make` in ~/wpd_vita/vita/build).
# LGPL-3.0 section 4 (vitaGL, vitaShaRK) and LGPL-2.1 (pthread-embedded): the port's object files plus the exact link steps,
# so anyone can relink the VPK with modified versions of those libraries.
set -e
B=~/wpd_vita/vita/build
OUT=${1:-/mnt/f/WPD/release/assets/relink-kit.zip}
K=$(mktemp -d)/relink-kit
mkdir -p "$K/obj" "$K/sce_sys/livearea/contents"
cd "$B"
LINK=$(cat CMakeFiles/wpd_bench.dir/link.txt)
OBJS=""
i=0
for o in $(echo "$LINK" | grep -o '[^ ]*\.obj'); do
    n=$(printf '%02d_%s' $i "$(basename "$o")"); cp "$o" "$K/obj/$n"; OBJS="$OBJS obj/$n"; i=$((i+1))
done
LIBS=$(echo "$LINK" | grep -o ' -l[^ ]*' | tr -d '\n')
cp ../sce_sys/icon0.png ../sce_sys/pic0.png "$K/sce_sys/"
cp ../sce_sys/livearea/contents/* "$K/sce_sys/livearea/contents/"
cat > "$K/link.sh" <<EOF
#!/bin/bash
# Relinks the Fire Pro Wrestling D Vita port exactly as the release build did.
# Needs VitaSDK (\$VITASDK). To use a modified vitaGL / vitaShaRK / pthread-embedded, build and install it into VitaSDK
# (or put its .a files in a folder and add -L<folder> in front of the -l options below), then run: ./link.sh
set -e
cd "\$(dirname "\$0")"
V=\${VITASDK:?set VITASDK}/bin
\$V/arm-vita-eabi-gcc -Wl,-q -O2 -Wl,-z,nocopyreloc$OBJS -o wpd_bench $LIBS
\$V/vita-elf-create wpd_bench wpd_bench.velf
\$V/vita-make-fself -c wpd_bench.velf eboot.bin
\$V/vita-mksfoex -s APP_VER=01.00 -s TITLE_ID=WPDB00001 "Fire Pro Wrestling D" param.sfo
\$V/vita-pack-vpk -s param.sfo -b eboot.bin \\
  -a sce_sys/icon0.png=sce_sys/icon0.png -a sce_sys/pic0.png=sce_sys/pic0.png \\
  -a sce_sys/livearea/contents/bg0.png=sce_sys/livearea/contents/bg0.png \\
  -a sce_sys/livearea/contents/frame1.png=sce_sys/livearea/contents/frame1.png \\
  -a sce_sys/livearea/contents/template.xml=sce_sys/livearea/contents/template.xml \\
  FirePro_D_Vita.vpk
echo "Done: FirePro_D_Vita.vpk"
EOF
chmod +x "$K/link.sh"
cat > "$K/README.txt" <<'EOF'
Relink kit for the Fire Pro Wrestling D PS Vita port

The VPK statically links vitaGL and vitaShaRK (LGPL-3.0) and VitaSDK's pthread-embedded (LGPL-2.1). This kit lets you
relink the port with modified versions of them:

  obj/       the port's object files, exactly as linked into the release VPK
  sce_sys/   the LiveArea images of the VPK
  link.sh    the release build's link and packaging steps

Run ./link.sh with VitaSDK installed. With unmodified libraries of the versions named in THIRD_PARTY_NOTICES.md it
rebuilds the release's eboot.bin.

Some of the object files are compiled from code translated from the game's own program (Fire Pro Wrestling D,
Spike, 2001). Like the VPK, they are only useful together with your own copy of the game and are provided only so that
the libraries above can be relinked.
EOF
mkdir -p "$(dirname "$OUT")"
rm -f "$OUT"
(cd "$(dirname "$K")" && python3 -c "import shutil,sys; shutil.make_archive(sys.argv[1], 'zip', '.', 'relink-kit')" "${OUT%.zip}")
echo "kit: $OUT ($(ls "$K/obj" | wc -l) objects)"
