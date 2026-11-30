#!/bin/bash
# tb/ttshift/run.sh -- the TT shifter's palette read-back
cd "$(dirname "$0")" && rm -rf obj_dir &&
verilator -Wno-fatal --cc ../../rtl/falcon/falcon_ttshift.sv --exe tb_ttshift.cpp -o tb >/dev/null 2>&1 &&
make -s -C obj_dir -f Vfalcon_ttshift.mk >/dev/null 2>&1 && ./obj_dir/tb
