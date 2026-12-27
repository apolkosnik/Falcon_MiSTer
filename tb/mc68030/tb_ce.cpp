// The MC68030's clock enable against a real gated clock (see tb_ce.sv).
//   tb_ce [processor clocks per run]
// Each run is a random program: aligned and misaligned operands of every size
// in all the common addressing modes, MOVEM, multiply/divide, shifts, bit
// fields, TAS/CAS, MOVES, subroutines, loops, traps, both caches on, off and
// cleared, and autovectored interrupts at random times.
#include "Vtb_ce.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
static uint32_t rs = 1;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
static void clock1(Vtb_ce &t) {                 // rising edge of both, then clk2x alone
	t.clk = 1; t.clk2x = 1; t.eval(); t.clk2x = 0; t.eval();
	t.clk = 0; t.clk2x = 1; t.eval(); t.clk2x = 0; t.eval();
}
static bool same(Vtb_ce &x, Vtb_ce &y) {
	return x.a == y.a && x.d_o == y.d_o && x.fc == y.fc && x.siz == y.siz && x.rw == y.rw && x.as_n == y.as_n &&
	       x.ds_n == y.ds_n && x.pc == y.pc && x.sr == y.sr && x.halted == y.halted && x.tm_inst == y.tm_inst &&
	       x.tm_pop == y.tm_pop && x.tm_md == y.tm_md && !memcmp(&x.regs, &y.regs, sizeof x.regs);
}

static std::vector<uint16_t> prog;
static void w(uint16_t v) { prog.push_back(v); }
static void l(uint32_t v) { w(v >> 16); w(v); }
static uint32_t pick(uint32_t n) { return rnd() % n; }
static const uint32_t CODE = 0x1000, DATA = 0x20000;
static void setan(int n) { w(0x41F9 | n << 9); l(DATA + pick(0x3000)); }             // LEA abs.l,An (any alignment)
static uint16_t ea(std::vector<uint16_t> &x, bool store, bool dn) {                    // a memory (or Dn) operand
	int an = pick(6);
	switch (pick(dn ? 9 : 8)) {
	case 0: case 1: return 0x10 | an;
	case 2: return 0x18 | an;
	case 3: return 0x20 | an;
	case 4: case 5: x.push_back(pick(256) - 128); return 0x28 | an;
	case 6: x.push_back(0x7000 | (uint8_t)pick(100)); return 0x30 | an;                 // (d8,An,D7.W), D7 a loop counter
	case 7: { uint32_t a = DATA + pick(0x3000); x.push_back(a >> 16); x.push_back(a); return 0x39; }
	default: return pick(7);
	}
	(void)store;
}
static void fin(uint16_t op, const std::vector<uint16_t> &x) { w(op); for (uint16_t v : x) w(v); }
static void insn() {
	std::vector<uint16_t> x; uint16_t e; int d = pick(7), sz = pick(3);
	static const uint16_t mv[3] = {0x1000, 0x3000, 0x2000};
	switch (pick(24)) {
	case 0: case 1: case 2: e = ea(x, false, true); fin(mv[sz] | d << 9 | e, x); break;            // MOVE <ea>,Dn
	case 3: case 4: case 5: e = ea(x, true, false); fin(mv[sz] | (e & 7) << 9 | (e >> 3) << 6 | d, x); break;   // MOVE Dn,<ea>
	case 6: { e = ea(x, false, false); int a2 = pick(6); fin(mv[sz] | a2 << 9 | (pick(2) ? 3 : 2) << 6 | e, x); break; } // MOVE <ea>,(An)[+]
	case 7: { static const uint16_t o[5] = {0xD000, 0x9000, 0xC000, 0x8000, 0xB000}; e = ea(x, false, true); fin(o[pick(5)] | d << 9 | sz << 6 | e, x); break; }
	case 8: { static const uint16_t o[4] = {0xD100, 0x9100, 0xC100, 0x8100}; e = ea(x, true, false); fin(o[pick(4)] | d << 9 | sz << 6 | e, x); break; }
	case 9: e = ea(x, true, true); fin((pick(2) ? 0x5000 : 0x5100) | pick(8) << 9 | sz << 6 | e, x); break;     // ADDQ/SUBQ
	case 10: { int an = pick(6); w(0x48D0 | an); w(rnd() & 0x7F7F & 0xC0FF); break; }                             // MOVEM regs,(An)
	case 11: { int an = pick(6); w(0x4CD0 | an); w(rnd() & 0x7F); break; }                                        // MOVEM (An),D0-D6
	case 12: e = ea(x, false, true); fin((pick(2) ? 0xC0C0 : 0xC1C0) | d << 9 | e, x); break;                    // MULU/S.W
	case 13: e = ea(x, false, true); fin((pick(2) ? 0x80C0 : 0x81C0) | d << 9 | e, x); break;                    // DIVU/S.W (may trap)
	case 14: { int r = pick(7); x.push_back(d << 12 | (pick(2) ? 0x800 : 0) | (pick(2) ? 0x400 : 0) | r);
	           std::vector<uint16_t> y; e = ea(y, false, true); x.insert(x.end(), y.begin(), y.end()); fin((pick(2) ? 0x4C00 : 0x4C40) | e, x); break; }
	case 15: w(0xE000 | pick(8) << 9 | pick(2) << 8 | sz << 6 | pick(8) << 3 | d); break;                        // shifts
	case 16: { static const uint16_t o[8] = {0xE8C0, 0xE9C0, 0xEAC0, 0xEBC0, 0xECC0, 0xEDC0, 0xEEC0, 0xEFC0};
	           w(o[pick(8)] | (pick(2) ? d : 0x10 | pick(6))); w(pick(7) << 12 | pick(32) << 6 | pick(32)); break; } // bit fields
	case 17: if (pick(2)) w(0x4AD0 | pick(6)); else { w((pick(2) ? 0x0CD0 : 0x0ED0) | pick(6)); w(pick(7) << 6 | d); } break; // TAS, CAS
	case 18: { uint32_t n = 1 + pick(3); w(0x6000 | (pick(16) == 1 ? 0 : pick(16)) << 8 | n * 2);                 // Bcc over n words
	           if ((prog.back() & 0xFF00) == 0x6100) prog.back() = 0x6600 | n * 2; for (uint32_t i = 0; i < n; i++) w(0x5280 | pick(7)); break; }
	case 19: { w(0x3E3C); w(pick(12)); size_t t = prog.size(); for (int i = 1 + pick(4); i > 0; i--) w(0xD080 | pick(7) << 9 | pick(7));
	           w(0x51CF); w((uint16_t)(-(int)((prog.size() - t) * 2))); break; }                                    // DBRA loop
	case 20: w(0x4E40 | pick(16)); break;                                                                         // TRAP
	case 21: w(0x4EB9); l(CODE - 0x100 + 0x10 * pick(4)); break;                                                  // JSR
	case 22: if (pick(3)) setan(pick(6)); else { static const uint32_t c[5] = {0x3111, 0x3919, 0x2101, 0x0101, 0x0808};
	           w(0x203C); l(c[pick(5)]); w(0x4E7B); w(0x0002); } break;                                             // An, or the caches
	default: { int an = pick(6); w(0x0E00 | sz << 6 | 0x10 | an); w(d << 12 | (pick(2) ? 0x800 : 0)); break; }      // MOVES
	}
}
int main(int argc, char **argv) {
	long N = argc > 1 ? atol(argv[1]) : 400000;
	int bad = 0; long total = 0;
	for (int run = 0; run < 24 && !bad; run++) {
		Vtb_ce a{"ce"}, b{"gated"};
		rs = 0x1234567 + run * 7919; for (int i = 0; i < 20; i++) rnd();
		int style = run % 4;                     // ce: 1/2, 1/4, random, bursts
		// memory: vectors to an RTE, four subroutines, the program, random data
		std::vector<uint32_t> ram(131072), rom(131072);
		for (uint32_t i = 0; i < 131072; i++) ram[i] = rnd();
		for (int i = 0; i < 256; i++) ram[i] = 0x800;
		ram[0x800 / 4] = 0x4E734E71;
		for (int i = 0; i < 4; i++) { static const uint32_t r[4] = {0x4E754E71, 0x52804E75, 0x20104E75, 0x4E714E75}; ram[(CODE - 0x100) / 4 + i * 4] = r[i]; }
		rom[0] = 0x0001F000; rom[1] = CODE;
		prog.clear();
		w(0x203C); l(5); w(0x4E7B); w(0x0000); w(0x4E7B); w(0x0001);                     // SFC, DFC = supervisor data
		w(0x203C); l(0x3111); w(0x4E7B); w(0x0002); w(0x46FC); w(0x2000);
		size_t top = prog.size();
		for (int i = 0; i < 6; i++) setan(i);
		while (prog.size() < 3000) { if (!pick(12)) for (int i = 0; i < 6; i++) setan(i); insn(); }
		w(0x4EF9); l(CODE + top * 2);
		if (prog.size() & 1) w(0x4E71);
		for (size_t i = 0; i < prog.size(); i += 2) ram[CODE / 4 + i / 2] = prog[i] << 16 | prog[i + 1];
		for (Vtb_ce *t : {&a, &b}) {
			t->reset = 1; t->ipl_n = 7; t->p16 = run & 1; t->stm = (run >> 1) & 1; t->waits = run % 3; t->ce = 1; t->ld_we = 1;
			for (uint32_t i = 0; i < 131072; i++) {
				t->ld_addr = i * 4; t->ld_data = ram[i]; clock1(*t);
				t->ld_addr = 0x200000 | i * 4; t->ld_data = rom[i]; clock1(*t);
			}
			t->ld_we = 0;
			for (int i = 0; i < 20; i++) clock1(*t);
			t->reset = 0;
		}
		long inst = 0, sys = 0, irq = 0; int burst = 0, bce = 1, ipl = 7, hold = 0;
		for (long c = 0; c < N;) {
			bool ce = style == 0 ? (sys & 1) : style == 1 ? !(sys & 3) : style == 2 ? (rnd() & 1) : bce;
			if (style == 3 && --burst <= 0) { bce = !bce; burst = 1 + rnd() % 9; }
			sys++;
			a.ce = ce; a.eval();
			if (ce) {
				if (hold > 0) { if (!--hold) ipl = 7; } else if (!(rnd() % 700)) { ipl = 7 - (1 + rnd() % 7); hold = 60; irq++; }
				a.ipl_n = b.ipl_n = ipl;
				a.eval(); b.eval();
				inst += b.retire;
				c++;
				clock1(b);
			}
			clock1(a);
			if (!same(a, b)) {
				printf("run %d: differs at processor clock %ld (ce %d): pc %08x/%08x a %08x/%08x as %d/%d d_o %08x/%08x sr %04x/%04x\n",
				       run, c, ce, a.pc, b.pc, a.a, b.a, a.as_n, b.as_n, a.d_o, b.d_o, a.sr, b.sr);
				bad = 1; break;
			}
			if (b.halted) { printf("run %d: halted at pc %08x\n", run, b.pc); bad = 1; break; }
		}
		total += inst;
		printf("run %2d: %s port, %s RAM, %d waits, ce %s: %ld instructions, %ld interrupts: %s\n", run, run & 1 ? "16-bit" : "32-bit",
		       (run >> 1) & 1 ? "STERM" : "DSACK", run % 3, (const char *[]){"1/2", "1/4", "random", "bursts"}[style], inst, irq, bad ? "FAIL" : "same");
	}
	if (total < 24 * N / 60) { printf("too few instructions: %ld\n", total); bad = 1; }
	printf("RESULT: %s\n", bad ? "FAIL" : "PASS");
	return bad;
}
