#!/bin/sh
# basic.c's threaded tests under ThreadSanitizer. setarch -R: newer kernels
# randomise mmap more than TSan accepts. hxide builds and runs them: the one on
# your PATH, else ../hxide's own build, else HXIDE=path/to/hxide.
set -e
cd "$(dirname "$0")/.."
hx=${HXIDE:-$(command -v hxide || echo ../hxide/build/boot/hxide)}
setarch -R "$hx" test tsan -t lib --filter threads
