#!/bin/bash
# Build and run the SLM testbench: the ST DMA chip with the laser printer behind it,
# driven as Atari's SLM.SYS does.  The engine runs 10 times its speed here.
set -e
cd "$(dirname "$0")"
R=../../rtl/falcon
rm -rf obj_dir; mkdir -p obj_dir
verilator --cc --exe --build -j 4 -O3 -Wno-fatal -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-BLKSEQ \
	--top-module tb_slm_top -GBLOCK_HZ=${BLOCK_HZ:-87720} --Mdir obj_dir \
	tb_slm_top.sv $R/falcon_fdc.sv $R/falcon_fdc_ncr5380.sv $R/falcon_slm.sv tb_slm.cpp \
	-CFLAGS "-O2" -o tb_slm > obj_dir/build.log 2>&1 \
	|| { cat obj_dir/build.log; echo "RESULT: FAIL (build)"; exit 1; }
./obj_dir/tb_slm
