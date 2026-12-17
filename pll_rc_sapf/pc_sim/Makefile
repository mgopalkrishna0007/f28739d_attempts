# Builds the board controller/plant code (../sapf_rc.c, unchanged) for a PC.
# Single precision, no fused multiply-add: the same arithmetic as the C28x FPU.
CC      ?= gcc
CFLAGS  ?= -O2 -std=c99 -Wall -Wextra -ffp-contract=off -fno-fast-math
LDLIBS  = -lm

all: sapf_sim

sapf_sim: sim_main.c ../sapf_rc.c ../sapf_rc.h
	$(CC) $(CFLAGS) -o $@ sim_main.c ../sapf_rc.c $(LDLIBS)

clean:
	rm -f test_blocks blk_*.csv
	rm -f sapf_sim *.csv

test_blocks: test_blocks.c ../sapf_rc.c ../sapf_rc.h
	$(CC) $(CFLAGS) -o $@ test_blocks.c ../sapf_rc.c $(LDLIBS)

test: test_blocks
	./test_blocks .
	python3 test_blocks.py .
