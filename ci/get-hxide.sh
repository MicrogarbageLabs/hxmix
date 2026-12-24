#!/usr/bin/env bash
# ci/get-hxide.sh [DIR] -- downloads hxide's Linux release into DIR (default: hxide)
# and checks it against the release's sha256 list. The release has everything
# hxide dist needs: hxide, clang and lld, and MinGW-w64 for the Windows
# package. The release workflow runs this; it works the same anywhere else.
#
# HXIDE_VERSION picks the release (default below). Run DIR/hxide, or put DIR
# on the PATH: hxide finds its toolchain from where it is.
set -euo pipefail

ver=${HXIDE_VERSION:-v0.2.4}
dir=${1:-hxide}
url=https://github.com/MicrogarbageLabs/hxide/releases/download/$ver
name=hxide-$ver-linux-x86_64.tar.xz

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
curl -sSfL --retry 3 -o "$tmp/$name" "$url/$name"
curl -sSfL --retry 3 -o "$tmp/sha256.txt" "$url/hxide-$ver-sha256.txt"
(cd "$tmp" && grep " $name\$" sha256.txt | sha256sum -c --quiet -)

mkdir -p "$dir"
tar xJf "$tmp/$name" -C "$dir" --strip-components=1
echo "hxide $ver in $dir"
