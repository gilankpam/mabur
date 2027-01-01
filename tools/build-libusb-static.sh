#!/usr/bin/env bash
# Builds the static libusb that maburd links, for the bench cross-build
# (tools/build-arm.sh) and the released image (firmware/package/mabur):
#   tools/build-libusb-static.sh <cc> <host-triple> <prefix>
# Patched (tools/patches/libusb-*.patch says why). Static so that the fix is
# inside maburd: an over-the-air update replaces that one file, not the
# image's libusb. Does nothing when <prefix> already holds this build.
set -euo pipefail
[ $# -eq 3 ] || { echo "usage: $0 <cc> <host-triple> <prefix>" >&2; exit 2; }
cc=$1 triple=$2 prefix=$3
ver=1.0.27
sha256=ffaa41d741a8a3bee244ac8e54a72ea05bf2879663c098c82fc5757853441575
patch_file="$(cd "$(dirname "$0")" && pwd)/patches/libusb-$ver-retry-sleep.patch"
stamp="$prefix/libusb-retry-sleeps"
[ -e "$stamp" ] && exit 0

mkdir -p "$prefix/src"
cd "$prefix/src"
tarball="libusb-$ver.tar.bz2"
[ -e "$tarball" ] ||
  curl -fL --retry 3 -o "$tarball" "https://github.com/libusb/libusb/releases/download/v$ver/$tarball"
echo "$sha256  $tarball" | sha256sum -c - >&2 || { rm -f "$tarball"; exit 1; }
rm -rf "libusb-$ver"
tar xf "$tarball"
cd "libusb-$ver"
patch -p1 < "$patch_file" || { echo "error: libusb patch did not apply" >&2; exit 1; }
# A calling make's flags would otherwise reach this one.
unset MAKEFLAGS MAKELEVEL MFLAGS
# cc may carry arguments, as configure's CC allows.
./configure --host="$triple" --prefix="$prefix" \
  --enable-static --disable-shared --disable-udev CC="$cc"
make -j"$(nproc)"
make install
touch "$stamp"
