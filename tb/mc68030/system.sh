#!/bin/bash
# The MC68882 (rtl/fpu/mc68882) in the whole system: fpurom.py's ROM on
# tb/system (BRINGUP="FALCON_ONLY NO_ENGINE MC68030 MC68882"), in turbo and at the
# Falcon's 16 MHz, its results against Python's arithmetic; then snooprom.py's:
# the MC68030's data cache follows the blitter's writes; and excrom.py's: the
# 68882's exceptions, their stack frames and FSAVE frames.
#   OBJ=directory of a built tb/system (default obj_mc, built when missing)
set -euo pipefail
cd "$(dirname "$0")"
OBJ=${OBJ:-obj_mc}; T=../system; mkdir -p obj
[ -x $T/$OBJ/Vtb_top ] || BRINGUP="FALCON_ONLY NO_ENGINE MC68030 MC68882" OBJ=$OBJ $T/build.sh > obj/system.log 2>&1
python3 -I fpurom.py gen obj/fpu
python3 -I $T/rom2hex64.py obj/fpu.bin obj/fpu.hex
python3 -I snooprom.py gen obj/snoop.bin
python3 -I $T/rom2hex64.py obj/snoop.bin obj/snoop.hex
python3 -I excrom.py gen obj/exc.bin
python3 -I $T/rom2hex64.py obj/exc.bin obj/exc.hex
rc=0
for m in turbo falcon; do
	f=""; [ $m = turbo ] && f=--turbo
	for t in fpu snoop exc; do
		(cd $T && ./$OBJ/Vtb_top +rom=../mc68030/obj/$t.hex --ms 60 $f --done F00 --dump 1000:2000:../mc68030/obj/${t}_$m.bin) > obj/${t}_$m.log 2>&1
		grep -q "done marker" obj/${t}_$m.log || { echo "$t, $m: the program did not finish"; rc=1; continue; }
		echo "$t, $m:"; python3 -I ${t}rom.py check obj/${t}_$m.bin || rc=1
	done
done
exit $rc
