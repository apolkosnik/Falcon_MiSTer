#!/bin/bash
# The MC68030 (rtl/cpu/mc68030) with its clock enable against the same
# processor on gated clocks: every pin, register and instruction the same.
#   CLOCKS=processor clocks a run   CPU_DIR=another copy of rtl/cpu/mc68030
set -euo pipefail
cd "$(dirname "$0")"
M=${CPU_DIR:-../../rtl/cpu/mc68030}
mkdir -p obj
verilator --cc --exe --build -j 8 -O3 -Wno-fatal -Wno-lint -Wno-style --top-module tb_ce --Mdir obj/vl -I$M \
 $M/mc68030_{pkg,ucode_rom,pipe_au,regfile,eu,pmmu,cache_biu,top}.sv tb_ce.sv tb_ce.cpp -CFLAGS "-O2 -std=c++17" \
 > obj/build.log 2>&1 || { tail -30 obj/build.log; echo "RESULT: FAIL (build)"; exit 1; }
./obj/vl/Vtb_ce ${CLOCKS:-400000}
