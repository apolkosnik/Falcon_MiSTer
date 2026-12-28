derive_pll_clocks
derive_clock_uncertainty

# core specific constraints
# The core runs on clk_sys (32 MHz, PLL output 0).  The ap060 build's
# processor runs on clk_cpu (50 MHz, PLL output 1): falcon_cpubus060 crosses
# between the two with toggles and synchronisers and holds the crossing
# fields steady (ap030_async_fifo for the snoops), so the clocks are
# asynchronous.  In the MC68030 builds
# (Falcon, FalconFPU, TT030) output 1 is 64 MHz, twice clk_sys and in phase
# with it, and the processor passes data between the two on every edge: they
# are related clocks and are timed as such.
set cpu_clk [get_clocks {emu|pll|pll_inst|altera_pll_i|general[1].gpll~PLL_OUTPUT_COUNTER|divclk}]
if {[get_collection_size $cpu_clk] > 0 && [get_clock_info -period $cpu_clk] > 18.0} {
	set_clock_groups -asynchronous -group $cpu_clk
}

# The MC68882's 64 MHz divide, square root and remainder steppers load their
# operands from 32 MHz registers only when clk40_ph1_w is set (mc68882_apu.sv):
# in the middle of a clk_sys cycle, never on the edge the two clocks share.
# The operands' hold is therefore against the 64 MHz edge before the shared one.
# The load enables, clk40_ph1_w among them, keep the default check, and the
# setup (one 64 MHz period) is unchanged.
if {[get_collection_size $cpu_clk] > 0 && [get_clock_info -period $cpu_clk] < 18.0} {
	foreach {from to} {
		fmod_ld_a64_40_q[*]   fmod_a_q[*]
		fmod_diff_val_40_q[*] fmod_diff_q[*]
		reg_man_q[4][*]       ds80_w_q[*]
		reg_man_q[2][*]       ds80_c_q[*]
		reg_man_q[1][*]       ds80_b_q[*]
	} {
		set f [get_registers -nowarn "*|mc68882_apu:*|$from"]
		set t [get_registers -nowarn "*|mc68882_apu:*|$to"]
		if {[get_collection_size $f] > 0 && [get_collection_size $t] > 0} {
			set_multicycle_path -hold -end 1 -from $f -to $t
		}
	}
}

# LTC2308: gated 8 MHz SCK from clk_sys, with 2 us CONVST and two
# clk_sys cycles (62.5 ns) before the first SDO capture / between SCK edges.
# Budget: 18 ns output Tco + 2 ns board + 15 ns ADC enable/data-valid
# + 2 ns board + 18 ns input Tsu = 55 ns. The board allowance is assumed.
# Clock-referenced budgets include PLL clock insertion; SCK is not a
# continuous generated clock. SDI changes on SCK falling, sampled on rising.
set_max_delay 18.000 -from [get_ports ADC_SDO]
set_min_delay 0.000 -from [get_ports ADC_SDO]
set_max_delay 18.000 -to [get_ports {ADC_SCK ADC_SDI ADC_CONVST}]
set_min_delay 0.000 -to [get_ports {ADC_SCK ADC_SDI ADC_CONVST}]
