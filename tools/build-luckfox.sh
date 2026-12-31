#!/usr/bin/env bash
# Cross-build maburd for the Luckfox Pico (RV1103, SC3336 camera). A spike:
# docs/luckfox-rv1103.md says what works and what is missing.
#
#   LUCKFOX_SDK=<checkout of LuckfoxTECH/luckfox-pico> tools/build-luckfox.sh
#
# The SDK supplies the sysroot, binutils and media libraries. Its GCC 8.3
# rejects mabur's C++20 (defaulted operator==, <span>), so the first run
# builds GCC 13 over the same sysroot into toolchain/luckfox/ (minutes; later
# runs skip it). libstdc++ is linked statically and kept out of the dynamic
# symbols, so the vendor libraries keep using the board's own copy.
set -euo pipefail
cd "$(dirname "$0")/.."
SDK="$(cd "${LUCKFOX_SDK:?set LUCKFOX_SDK to a luckfox-pico checkout}" && pwd)"
TRIPLE=arm-rockchip830-linux-uclibcgnueabihf
VENDOR="$SDK/tools/linux/toolchain/$TRIPLE"
SYSROOT="$VENDOR/$TRIPLE/sysroot"
[ -d "$SYSROOT" ] || { echo "error: no toolchain in $SDK" >&2; exit 1; }

BASE="$PWD/toolchain/luckfox"
export LUCKFOX_SDK="$SDK" LUCKFOX_GCC="$BASE/gcc" LUCKFOX_STAGING="$BASE/staging"
mkdir -p "$BASE" out/luckfox

if [ ! -e "$LUCKFOX_GCC/.done" ]; then
  src="$(nix-build '<nixpkgs>' -A gcc13.cc.src --no-out-link)"
  rm -rf "$BASE/gcc-src" "$BASE/gcc-build" "$LUCKFOX_GCC"
  mkdir -p "$BASE/gcc-src" "$BASE/gcc-build"
  tar xf "$src" -C "$BASE/gcc-src" --strip-components=1
  ( cd "$BASE/gcc-build"
    export PATH="$PATH:$VENDOR/bin"
    # NIX_HARDENING_ENABLE: GCC's own sources fail -Werror=format-security.
    nix-shell -p gmp mpfr libmpc flex bison texinfo --run "
      export NIX_HARDENING_ENABLE=
      ../gcc-src/configure --target=$TRIPLE --prefix='$LUCKFOX_GCC' \
        --with-sysroot='$SYSROOT' --with-as='$VENDOR/bin/$TRIPLE-as' \
        --with-ld='$VENDOR/bin/$TRIPLE-ld' \
        --with-arch=armv7-a --with-tune=cortex-a7 --with-fpu=neon-vfpv4 --with-float=hard \
        --enable-languages=c,c++ --enable-threads=posix --enable-tls \
        --disable-shared --disable-bootstrap --disable-multilib --disable-nls \
        --disable-libsanitizer --disable-libgomp --disable-libssp \
        --disable-libquadmath --disable-libitm --disable-libvtv --disable-werror &&
      make -j$(nproc) MAKEINFO=true && make install MAKEINFO=true"
  ) > "$BASE/gcc.log" 2>&1 || { tail -30 "$BASE/gcc.log" >&2; exit 1; }
  touch "$LUCKFOX_GCC/.done"
  rm -rf "$BASE/gcc-src" "$BASE/gcc-build"
fi

[ -e toolchain/pkg-config ] ||
  nix-build -E 'with import <nixpkgs> {}; pkg-config' -o toolchain/pkg-config
export PATH="$(readlink -f toolchain/pkg-config)/bin:$PATH"

# Unpatched, unlike tools/build-arm.sh: that patch is for the TX writer
# running at nice -20, which maburd only does on a two-core drone.
LIBUSB_VER=1.0.27
if [ ! -e "$LUCKFOX_STAGING/lib/libusb-1.0.a" ]; then
  ( cd "$BASE"
    [ -e "libusb-$LIBUSB_VER.tar.bz2" ] ||
      curl -fLO "https://github.com/libusb/libusb/releases/download/v$LIBUSB_VER/libusb-$LIBUSB_VER.tar.bz2"
    rm -rf "libusb-$LIBUSB_VER" && tar xf "libusb-$LIBUSB_VER.tar.bz2" && cd "libusb-$LIBUSB_VER"
    ./configure --host="$TRIPLE" --prefix="$LUCKFOX_STAGING" --enable-static --disable-shared \
      --disable-udev CC="$LUCKFOX_GCC/bin/$TRIPLE-gcc" \
      AR="$VENDOR/bin/$TRIPLE-ar" RANLIB="$VENDOR/bin/$TRIPLE-ranlib"
    make -j"$(nproc)" && make install ) > "$BASE/libusb.log" 2>&1 ||
    { tail -30 "$BASE/libusb.log" >&2; exit 1; }
fi
unset PKG_CONFIG_PATH || true
export PKG_CONFIG_LIBDIR="$LUCKFOX_STAGING/lib/pkgconfig" PKG_CONFIG_SYSROOT_DIR=""
# devourer includes <libusb-1.0/libusb.h>, the .pc file only gives its subdir.
export CPATH="$LUCKFOX_STAGING/include"

# Same radio selection as tools/build-arm.sh: the 8812EU only.
cmake -S . -B build-luckfox -DCMAKE_TOOLCHAIN_FILE=cmake/arm-luckfox.cmake \
  -DCMAKE_BUILD_TYPE=Release -DMABUR_BUILD_TESTS=OFF -DMABUR_BUILD_LINKBENCH=OFF \
  -DMABUR_VENC=rkmpi -DMABUR_BOARD=rv1103_fpv_luckfox-pico-mini-b \
  -DCMAKE_AR="$VENDOR/bin/$TRIPLE-ar" -DCMAKE_RANLIB="$VENDOR/bin/$TRIPLE-ranlib" \
  -DDEVOURER_JAGUAR1=OFF -DDEVOURER_8814=OFF -DDEVOURER_JAGUAR2_8822B=OFF \
  -DDEVOURER_JAGUAR2_8821C=OFF -DDEVOURER_JAGUAR3_8822C=OFF \
  -DDEVOURER_JAGUAR3_8822E=ON -DDEVOURER_8733B=OFF -DDEVOURER_KESTREL_8852B=OFF \
  -DDEVOURER_KESTREL_8852C=OFF -DDEVOURER_LOG_MAX_LEVEL=WARN
cmake --build build-luckfox -j"$(nproc)" --target maburd maburcam
for exe in maburd maburcam; do
  "$VENDOR/bin/$TRIPLE-strip" build-luckfox/drone/$exe -o out/luckfox/$exe
done

# For an image without the SDK's own root filesystem (firmware/): the uClibc
# loader and the vendor libraries, each told to look in /oem/usr/lib, where
# that image keeps them apart from its glibc ones.
MEDIA="$SDK/media"
rm -rf out/luckfox/lib && mkdir out/luckfox/lib
cp -L "$SYSROOT"/lib/{ld-uClibc.so.0,libc.so.0,libstdc++.so.6,libgcc_s.so.1} \
  "$MEDIA/rockit/rockit/lib/lib32/librockit.so" \
  "$MEDIA/isp/release_camera_engine_rkaiq_rv1106_$TRIPLE/lib/librkaiq.so" \
  "$MEDIA/mpp/release_mpp_rv1106_$TRIPLE/lib/librockchip_mpp.so.1" \
  "$MEDIA/rga/release_rga_rv1106_$TRIPLE/lib/librga.so" out/luckfox/lib/
chmod u+w out/luckfox/lib/*
nix-shell -p patchelf --run "patchelf --force-rpath --set-rpath /oem/usr/lib \
  out/luckfox/lib/{librockit.so,librkaiq.so,librockchip_mpp.so.1,librga.so,libstdc++.so.6,libgcc_s.so.1}"
cp "$SDK/sysdrv/drv_ko/rockit/release_rockit-ko_rv1106_arm/hpmcu_wrap.bin" out/luckfox/
sed -n 's/^\(VERSION\|PATCHLEVEL\|SUBLEVEL\) = //p' "$SDK/sysdrv/source/kernel/Makefile" \
  2>/dev/null | paste -sd. > out/luckfox/kernel-release || true
git -C "$(sed -n 's/^DEVOURER_DIR:[A-Z]*=//p' build-luckfox/CMakeCache.txt)" rev-parse HEAD > out/luckfox/devourer-version
"$VENDOR/bin/$TRIPLE-readelf" -d out/luckfox/maburd | grep -E 'NEEDED|R.*PATH'
