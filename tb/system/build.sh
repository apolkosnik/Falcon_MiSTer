#!/bin/sh
# Build the full-system simulation of the real RTL.
#   BRINGUP="NO_IDE NO_FDC NO_DSP NO_FPU" ./build.sh   leaves those devices out
#   BRINGUP="MBOX_TEST" ./build.sh                     mailbox latency probe on d3
#   BRINGUP="CPU060 NO_DSP NO_FPU" OBJ=obj_060 ./build.sh   the ap060 variant (AP68060)
#   BRINGUP="CPU040 NO_DSP NO_FPU" OBJ=obj_040 ./build.sh   the ap040 variant (AP68040)
#   BRINGUP="MC68030 MC68882" OBJ=obj_mc ./build.sh    Falcon.qpf / FalconFPU.qpf: the MacIIfx core's
#                                                      MC68030 and (MC68882) its 68882 in the FPGA
#   BRINGUP="... NO_ENGINE"                            without Hatari's FPU engine (no --fpu, no HATARI source)
#   RTL=/abs/path/rtl OBJ=obj_x ./build.sh             builds another copy of rtl/
set -e
cd "$(dirname "$0")"
R=${RTL:-../../rtl}
DEFS=""
SRCS="$R/falcon/falcon_system.sv $R/falcon/falcon_memarb.sv $R/falcon/falcon_combel.sv
 $R/falcon/falcon_videl.sv $R/falcon/falcon_psg.sv $R/falcon/falcon_mfp.sv $R/falcon/falcon_mfp_timer.sv $R/falcon/falcon_mfp_usart.sv $R/scc/scc.v $R/scc/scc_chan.v
 $R/falcon/falcon_acia.sv $R/falcon/falcon_ikbd.sv $R/falcon/falcon_ikbd_keymap.sv $R/falcon/falcon_nvram.sv $R/falcon/falcon_mbox_test.sv $R/falcon/falcon_fpu_bridge.sv
 $R/falcon/falcon_blitter.sv $R/falcon/falcon_crossbar.sv $R/falcon/falcon_ttdma.sv $R/falcon/falcon_ttshift.sv $R/scu/scu.v $R/vme/vme_atw800.sv $R/vme/vme_et4000.sv"
# the processor: the AP68030 with its bus bridge and Falcon timing, or the AP68060 (CPU060)
A60=$R/AP68060/rtl
A40=$R/AP68040/rtl
case " $BRINGUP " in
*" CPU040 "*) DEFS="$DEFS +define+FALCON_CPU040 +define+FALCON_CPU060"; CDEFS="-DFALCON_CPU060"; CPUINC="-I$A40 -I$A40/fpu -I$A40/gen -I$A60/fastram"
	CPUSRC="$A40/ap68040_pkg.sv $A40/gen/ap68040_upkg.sv $A40/ap68040_alu.sv $A40/ap68040_alu_slow.sv $A40/ap68040_muldiv.sv $A40/ap68040_biu.sv
	 $A40/ap68040_ram.sv $A40/ap68040_atc.sv $A40/ap68040_dmu.sv $A40/ap68040_predec.sv $A40/ap68040_fetch.sv $A40/ap68040_decode.sv
	 $A40/ap68040_useq.sv $A40/fpu/ap040_fpu.v $A40/ap68040_fpif.sv $A40/ap68040_backend.sv $A40/ap68040_snoop.sv $A40/ap68040.sv
	 $A60/fastram/ap030_async_fifo.v $A60/fastram/ap030_fastram_fe.v $A60/fastram/ap030_fastram_be.v
	 $A60/fastram/ap030_l2ram.sv $A60/fastram/ap060_fastram_bus.sv $A60/fastram/ap060_fastram.sv
	 $R/falcon/falcon_cpubus040.sv $R/falcon/falcon_ddr_arb.sv" ;;
*" CPU060 "*) DEFS="$DEFS +define+FALCON_CPU060"; CDEFS="-DFALCON_CPU060"; CPUINC="-I$A60 -I$A60/fpu -I$A60/gen -I$A60/fastram"
	CPUSRC="$A60/ap68060_pkg.sv $A60/gen/ap68060_upkg.sv $A60/ap68060_alu.sv $A60/ap68060_alu_slow.sv $A60/ap68060_muldiv.sv $A60/ap68060_biu.sv
	 $A60/ap68060_ram.sv $A60/ap68060_atc.sv $A60/ap68060_dmu.sv $A60/ap68060_predec.sv $A60/ap68060_fetch.sv $A60/ap68060_decode.sv
	 $A60/ap68060_useq.sv $A60/fpu/ap040_fpu.v $A60/ap68060_fpif.sv $A60/ap68060_backend.sv $A60/ap68060_snoop.sv $A60/ap68060.sv
	 $A60/fastram/ap030_async_fifo.v $A60/fastram/ap030_fastram_fe.v $A60/fastram/ap030_fastram_be.v
	 $A60/fastram/ap030_l2ram.sv $A60/fastram/ap060_fastram_bus.sv $A60/fastram/ap060_fastram.sv
	 $R/falcon/falcon_cpubus060.sv $R/falcon/falcon_ddr_arb.sv" ;;
*" MC68030 "*) DEFS="$DEFS +define+FALCON_MC68030"; CDEFS="-DFALCON_MC68030"; CPUINC="-I$R/cpu/mc68030"
	M=$R/cpu/mc68030
	CPUSRC="$M/mc68030_pkg.sv $M/mc68030_ucode_rom.sv $M/mc68030_pipe_au.sv $M/mc68030_regfile.sv $M/mc68030_eu.sv
	 $M/mc68030_pmmu.sv $M/mc68030_cache_biu.sv $M/mc68030_top.sv
	 $R/falcon/falcon_cpubus.sv $R/falcon/falcon_cpuclk.sv $R/falcon/falcon_tstat.sv $R/falcon/falcon_l2.sv" ;;
*) CPUINC="-I$R/AP68030/rtl -I$R/AP68030/rtl/core"
	CPUSRC="$R/AP68030/rtl/*.v $R/falcon/falcon_cpubus.sv $R/falcon/falcon_cpuclk.sv $R/falcon/falcon_pipescan.sv $R/falcon/falcon_tstat.sv $R/falcon/falcon_l2.sv" ;;
esac
case " $BRINGUP " in *" MC68882 "*) DEFS="$DEFS +define+FALCON_MC68882"; F=$R/fpu/mc68882
	CPUINC="$CPUINC -I$F"; CPUSRC="$CPUSRC $F/mc68882_pkg.sv $F/mc68882_reg_rom.sv $F/mc68882_apu.sv $F/mc68882_cir_biu.sv $F/mc68882_top.sv" ;; esac
case " $BRINGUP " in *" NO_IDE "*) DEFS="$DEFS +define+FALCON_NO_IDE" ;; *) SRCS="$SRCS $(ls $R/falcon/falcon_ide*.sv)" ;; esac
case " $BRINGUP " in *" NO_FDC "*) DEFS="$DEFS +define+FALCON_NO_FDC" ;; *) SRCS="$SRCS $(ls $R/falcon/falcon_fdc*.sv)" ;; esac
case " $BRINGUP " in *" MBOX_TEST "*) DEFS="$DEFS +define+FALCON_MBOX_TEST" ;; esac
case " $BRINGUP " in *" FALCON_ONLY "*) DEFS="$DEFS +define+TB_FALCON_ONLY" ;; esac   # falcon_system TT=0, as Falcon.sv builds a Falcon
case " $BRINGUP " in *" NO_FPU "*) DEFS="$DEFS +define+FALCON_NO_FPU" ;; esac
case " $BRINGUP " in *" NO_DSP "*) DEFS="$DEFS +define+FALCON_NO_DSP" ;; *) SRCS="$SRCS $(ls $R/falcon/dsp/*.sv)" ;; esac
# the 68882 engine for --fpu (Hatari's fpp.c, tools/falcon_fpu/engine)
FPE=../../tools/falcon_fpu/engine
LIBFPE="$PWD/$FPE/build/host/libfpe.a"
case " $BRINGUP " in *" NO_ENGINE "*) CDEFS="$CDEFS -DTB_NO_ENGINE"; LIBFPE="" ;; *) HOST_ONLY=1 $FPE/build.sh > /dev/null ;; esac
# the .mem tables (PSG volumes, opcode table) are found relative to the project root, as in Quartus
[ -n "$RTL" ] || { mkdir -p rtl/falcon && ln -sf ../../$R/falcon/falcon_psg_vol.mem rtl/falcon/falcon_psg_vol.mem; ln -sf ../../$R/falcon/falcon_optbl.mem rtl/falcon/falcon_optbl.mem; }
verilator --cc --exe --build -j 16 -O3 --x-assign fast --x-initial fast \
	-Wno-fatal -Wno-WIDTH -Wno-CASEINCOMPLETE -Wno-PINMISSING -Wno-TIMESCALEMOD -Wno-MULTIDRIVEN -Wno-UNOPTFLAT \
	--top-module tb_top -Mdir ${OBJ:-obj_dir} $DEFS \
	$CPUINC -I$R/falcon -I$R/falcon/dsp \
	-CFLAGS "-I$PWD/$FPE -I$PWD/$FPE/.. $CDEFS" -LDFLAGS "$LIBFPE -lm" \
	tb_top.sv ddr3_model.sv $CPUSRC $SRCS sim_main.cpp
