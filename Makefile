# hxmix -- nothing here is needed to use the mixer: add include/ to your
# include path and compile src/hxmix.c (plus one out/ file if you want a
# device). This builds the tests and the demo.
#
#   make            the tests, then the demo (ALSA)
#   make test       exact (bit-exact against the HX-422 model) + basic + wav + ima + output
#   make imapack    tools/imapack: pack WAV effects into IMA ADPCM (./build/imapack in.wav out.wav)
#   make tsan       basic under ThreadSanitizer
#   make demo       examples/demo with ALSA      (./build/demo)
#   make demo-null  examples/demo with no device
#   make demo-win   examples/demo with WASAPI, for Windows (MinGW-w64; under
#                   MSYS2 on Windows: make demo-win WIN_CC=gcc)
#   make size       the core's size, freestanding

CC      ?= cc
CFLAGS  ?= -O2
WARN    := -std=c11 -Wall -Wextra
INC     := -Iinclude
B       := build

all: test demo

$(B):
	mkdir -p $(B)

$(B)/hxmix.o: src/hxmix.c src/hxmix_tables.inc include/hxmix.h | $(B)
	$(CC) $(WARN) $(CFLAGS) $(INC) -c $< -o $@

# the model is the cart's C, written as gnu C with its own warnings; leave it be
$(B)/exact: tests/exact.c tests/ref/mix_ref.c $(B)/hxmix.o
	$(CC) -std=gnu11 $(CFLAGS) -w $(INC) -Itests $< $(B)/hxmix.o -lm -o $@

$(B)/basic: tests/basic.c $(B)/hxmix.o
	$(CC) $(WARN) $(CFLAGS) $(INC) $< $(B)/hxmix.o -lpthread -o $@

$(B)/wav: tests/wav.c src/hxm_wav.c include/hxm_wav.h $(B)/hxmix.o
	$(CC) $(WARN) -O1 -g -fsanitize=address,undefined $(INC) tests/wav.c src/hxm_wav.c src/hxmix.c -o $@

$(B)/ima: tests/ima.c src/hxm_wav.c include/hxm_wav.h $(B)/hxmix.o
	$(CC) $(WARN) -O1 -g -fsanitize=address,undefined $(INC) tests/ima.c src/hxm_wav.c src/hxmix.c -lm -o $@

imapack: | $(B)
	$(CC) $(WARN) $(CFLAGS) $(INC) tools/imapack.c src/hxm_wav.c -lm -o $(B)/imapack

$(B)/output: tests/output.c $(B)/hxmix.o
	$(CC) $(WARN) $(CFLAGS) $(INC) $< $(B)/hxmix.o -lm -o $@

test: $(B)/exact $(B)/basic $(B)/wav $(B)/ima $(B)/output
	$(B)/exact 1 3000000
	$(B)/exact 2 3000000
	$(B)/exact 3 3000000
	$(B)/basic
	$(B)/wav
	$(B)/ima
	$(B)/output

# setarch -R: newer kernels randomise mmap more than TSan accepts
tsan: | $(B)
	$(CC) $(WARN) -O1 -g -fsanitize=thread $(INC) tests/basic.c src/hxmix.c -lpthread -o $(B)/basic_tsan
	setarch -R $(B)/basic_tsan

demo: $(B)/hxmix.o
	$(CC) $(WARN) $(CFLAGS) $(INC) examples/demo.c $(B)/hxmix.o out/hxm_out_alsa.c -lm -ldl -lpthread -o $(B)/demo

WIN_CC ?= x86_64-w64-mingw32-gcc
demo-win: | $(B)
	$(WIN_CC) $(WARN) $(CFLAGS) $(INC) examples/demo.c src/hxmix.c out/hxm_out_wasapi.c -static -lole32 -lpthread -lm -o $(B)/demo.exe

demo-null: $(B)/hxmix.o
	$(CC) $(WARN) $(CFLAGS) $(INC) examples/demo.c $(B)/hxmix.o out/hxm_out_null.c -lm -lpthread -o $(B)/demo-null

size: | $(B)
	$(CC) $(WARN) -Os -ffreestanding -DHXM_NO_MALLOC $(INC) -c src/hxmix.c -o $(B)/hxmix_fs.o
	size $(B)/hxmix_fs.o
	@echo "undefined symbols:"; nm -u $(B)/hxmix_fs.o

tables: | $(B)
	$(CC) -O1 tools/tables.c -lm -o $(B)/tables && $(B)/tables

clean:
	rm -rf $(B)

.PHONY: imapack demo-win all test tsan demo demo-null size tables clean
