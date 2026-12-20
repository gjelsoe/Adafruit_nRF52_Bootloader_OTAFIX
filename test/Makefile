# Host test for the MeshCore .mota in-place apply — runs the REAL bootloader apply (ota_delta.c) over a
# simulated flash, NO hardware. See README.md.
#
#   make check                                  # apply the committed vector, assert success
#   ./apply_sim <base.img> <delta.mota> <new.img>   # debug any scenario (e.g. real firmware images)

CC      ?= gcc
CFLAGS  ?= -std=c11 -O2 -Wall -Wextra -Wno-unused-parameter
SRC      = ../src
INC      = -I $(SRC) -I $(SRC)/detools

apply_sim: apply_sim.c $(SRC)/ota_delta.c $(SRC)/ota_lzma.c $(SRC)/detools/detools.c $(SRC)/sha256.c \
           $(SRC)/ota_delta.h $(SRC)/ota_layout.h
	$(CC) $(CFLAGS) -DOTA_DELTA_HOST_TEST $(INC) apply_sim.c $(SRC)/detools/detools.c $(SRC)/sha256.c $(SRC)/ota_lzma.c -o $@

# Regression test for the -flto flash-readback aliasing bug (positive + negative behaviour + source guard).
readback_test: readback_test.c $(SRC)/ota_delta.c $(SRC)/ota_lzma.c $(SRC)/detools/detools.c $(SRC)/sha256.c \
               $(SRC)/ota_delta.h $(SRC)/ota_layout.h
	$(CC) $(CFLAGS) -DOTA_DELTA_HOST_TEST $(INC) readback_test.c $(SRC)/detools/detools.c $(SRC)/sha256.c $(SRC)/ota_lzma.c -o $@

# Power-cut sweep: cut power before every flash op of the apply (and, with the last arg 1, again before every
# op of the resumed apply); every case must end in the new image (or the untouched old one before commit).
powerloss_sim: powerloss_sim.c $(SRC)/ota_delta.c $(SRC)/ota_lzma.c $(SRC)/detools/detools.c $(SRC)/sha256.c \
               $(SRC)/ota_delta.h $(SRC)/ota_layout.h
	$(CC) $(CFLAGS) -DOTA_DELTA_HOST_TEST $(INC) powerloss_sim.c $(SRC)/detools/detools.c $(SRC)/sha256.c $(SRC)/ota_lzma.c -o $@

# Low vs high staging layout: each GPREGRET request only scans, journals and writes in its own layout.
layout_test: layout_test.c $(SRC)/ota_delta.c $(SRC)/ota_lzma.c $(SRC)/detools/detools.c $(SRC)/sha256.c \
             $(SRC)/ota_delta.h $(SRC)/ota_layout.h
	$(CC) $(CFLAGS) -DOTA_DELTA_HOST_TEST $(INC) layout_test.c $(SRC)/detools/detools.c $(SRC)/sha256.c $(SRC)/ota_lzma.c -o $@

# Bootloader images (codec 5): checks before the MBR copy, both layouts, refusals leave everything untouched.
bl_update_test: bl_update_test.c $(SRC)/ota_delta.c $(SRC)/ota_lzma.c $(SRC)/detools/detools.c $(SRC)/sha256.c \
                $(SRC)/ota_delta.h $(SRC)/ota_layout.h $(SRC)/ota_bl_info.h
	$(CC) $(CFLAGS) -DOTA_DELTA_HOST_TEST $(INC) bl_update_test.c $(SRC)/detools/detools.c $(SRC)/sha256.c $(SRC)/ota_lzma.c -o $@

check: apply_sim readback_test powerloss_sim layout_test bl_update_test
	./apply_sim vectors/base.img vectors/delta.mota vectors/new.img
	@echo
	./readback_test
	@echo
	./powerloss_sim vectors/base.img vectors/delta.mota vectors/new.img 1 1
	./powerloss_sim vectors/base.img vectors/delta.mota vectors/new.img 0 1
	./powerloss_sim vectors_big/base.img vectors_big/delta.mota vectors_big/new.img 1 0
	./apply_sim vectors/base.img vectors/delta.mota vectors/new.img high
	@echo
	./powerloss_sim vectors/base.img vectors/delta.mota vectors/new.img 1 1 1
	./powerloss_sim vectors_big/base.img vectors_big/delta.mota vectors_big/new.img 1 0 1
	@echo
	./layout_test vectors/base.img vectors/delta.mota vectors/new.img
	./layout_test vectors_big/base.img vectors_big/delta.mota vectors_big/new.img
	@echo
	@echo "== codec 5: a bootloader image, copied by the MBR =="
	./bl_update_test vectors_bl/bl_t096.img vectors_bl/bl_t096_page_uf2.mota
	@echo
	@echo "== codec 4: the same deltas wrapped in LZMA (ota_lzma.c) =="
	./apply_sim vectors_big_lzma/base.img vectors_big_lzma/delta.mota vectors_big_lzma/new.img
	./powerloss_sim vectors_lzma/base.img vectors_lzma/delta.mota vectors_lzma/new.img 1 1
	./powerloss_sim vectors_big_lzma/base.img vectors_big_lzma/delta.mota vectors_big_lzma/new.img 1 0
	./powerloss_sim vectors_big_lzma/base.img vectors_big_lzma/delta.mota vectors_big_lzma/new.img 1 0 1
	./layout_test vectors_big_lzma/base.img vectors_big_lzma/delta.mota vectors_big_lzma/new.img

clean:
	rm -f apply_sim readback_test powerloss_sim layout_test bl_update_test

.PHONY: check clean
