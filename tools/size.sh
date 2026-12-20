#!/bin/sh
# The core's size, compiled freestanding (-Os, no malloc), and what it still needs.
set -e
cd "$(dirname "$0")/.."
mkdir -p build
${CC:-cc} -std=c11 -Wall -Wextra -Os -ffreestanding -DHXM_NO_MALLOC -Iinclude -c src/hxmix.c -o build/hxmix_fs.o
size build/hxmix_fs.o
echo "undefined symbols:"
nm -u build/hxmix_fs.o
