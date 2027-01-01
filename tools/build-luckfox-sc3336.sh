#!/usr/bin/env bash
# The SC3336 camera module with its two 60 fps modes (1152x648, 1920x1080), and
# the image tuning files that go with them, for the Luckfox Pico
# (docs/luckfox-rv1103.md):
#
#   LUCKFOX_SDK=<checkout of LuckfoxTECH/luckfox-pico> tools/build-luckfox-sc3336.sh
#
# -> out/luckfox/sc3336.ko, out/luckfox/iq/ and out/luckfox/iq-1080/. The SDK
# checkout is not modified; it also needs sysdrv/source/kernel here, of the same
# kernel release as the board's image: a module for another one does not load.
set -euo pipefail
cd "$(dirname "$0")/.."

SDK="$(cd "${LUCKFOX_SDK:?set LUCKFOX_SDK to a luckfox-pico checkout}" && pwd)"
TRIPLE=arm-rockchip830-linux-uclibcgnueabihf
KERNEL="$SDK/sysdrv/source/kernel"
BASE="$PWD/toolchain/luckfox/kernel"
RELEASE="$(sed -n 's/^\(VERSION\|PATCHLEVEL\|SUBLEVEL\) = //p' "$KERNEL/Makefile" 2>/dev/null | paste -sd.)" || true
OBJ="$BASE/obj-$RELEASE"
[ -n "$RELEASE" ] || { echo "error: no kernel source in $SDK" >&2; exit 1; }

rm -rf "$BASE/sc3336"
mkdir -p "$OBJ" "$BASE/sc3336/drivers/media/i2c" out/luckfox
: > "$BASE/build.log"
cp "$KERNEL/drivers/media/i2c/sc3336.c" "$BASE/sc3336/drivers/media/i2c/"
patch -s -d "$BASE/sc3336" -p1 < drone/venc_rkmpi/sc3336-60fps.patch
MOD="$BASE/sc3336/drivers/media/i2c"
# The source includes "../platform/rockchip/...", relative to its own folder.
printf 'obj-m := sc3336.o\nccflags-y := -I$(srctree)/drivers/media/i2c\n' > "$MOD/Makefile"

# LOCALVERSION= : the board's kernel release has no git suffix. CC= : the kernel's own compiler
# wrapper hides error messages.
CROSS="$SDK/tools/linux/toolchain/$TRIPLE/bin/$TRIPLE-"
KMAKE="make -C '$KERNEL' O='$OBJ' ARCH=arm LOCALVERSION= \
  CROSS_COMPILE='$CROSS' CC='${CROSS}gcc' -j$(nproc)"
BUILD="set -e; export NIX_HARDENING_ENABLE=
  [ -f '$OBJ/.config' ] || $KMAKE luckfox_rv1106_linux_defconfig
  $KMAKE modules_prepare
  $KMAKE M='$MOD' KBUILD_MODPOST_WARN=1 modules"
run=(bash)
if command -v nix-build > /dev/null; then
  # The kernel's scripts name /usr/bin/awk and the like.
  nix-build -o "$BASE/fhs" -E 'with import <nixpkgs> {}; buildFHSEnv {
    name = "kbuild"; runScript = "bash"; targetPkgs = p: with p; [
      gnumake gcc bc flex bison openssl openssl.dev elfutils elfutils.dev perl gawk ]; }' \
    > "$BASE/build.log" 2>&1
  run=("$BASE/fhs/bin/kbuild")
fi
"${run[@]}" -c "$BUILD" >> "$BASE/build.log" 2>&1 ||
  { tail -30 "$BASE/build.log" >&2; exit 1; }
"${CROSS}strip" --strip-debug \
  "$MOD/sc3336.ko" -o out/luckfox/sc3336.ko
strings out/luckfox/sc3336.ko | grep '^vermagic='

# The tuning file's lens shading grid is per resolution, so each 60 fps mode
# gets its own copy with the 2304x1296 grid resized: sixteen sections a side,
# whole numbers that add up to the size. The crop mode keeps the full
# picture's gains, a little too strong at its corners.
python3 -I - "$SDK/media/isp/release_camera_engine_rkaiq_rv1106_$TRIPLE/isp_iqfiles" out/luckfox <<'E2'
import json, os, sys
name = "sc3336_CMK-OT2119-PC1_30IRC-F16.json"
for out, w, h, ys in (("iq", 1152, 648, [40, 41]), ("iq-1080", 1920, 1080, [67, 68])):
    text = open(f"{sys.argv[1]}/{name}").read().replace('"2304x1296', f'"{w}x{h}')
    iq = json.loads(text)
    iq["sensor_calib"]["resolution"] = {"width": w, "height": h}
    for scene in iq["main_scene"]:
        for sub in scene["sub_scene"]:
            for res in sub["scene_isp32"]["lsc_v2"]["common"]["resolutionAll"]:
                res["lsc_sect_size_x"] = [w // 16] * 16
                res["lsc_sect_size_y"] = ys * 8
    os.makedirs(f"{sys.argv[2]}/{out}", exist_ok=True)
    json.dump(iq, open(f"{sys.argv[2]}/{out}/{name}", "w"))
E2
ls -l out/luckfox/sc3336.ko out/luckfox/iq out/luckfox/iq-1080
