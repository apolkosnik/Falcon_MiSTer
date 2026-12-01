// tb_slm.cpp - the SLM laser printer on the ACSI bus: falcon_fdc + falcon_slm, driven
// as Atari's SLM.SYS drives them (the sequence is from a Hatari trace of that driver),
// with a stand-in here for the HPS program's side of the ring.
#include "Vtb_slm_top.h"
#include "verilated.h"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>

static Vtb_slm_top *d;
static int fails;
static uint64_t cyc;
static uint8_t ram[1 << 24];          // ST RAM, for the DMA
static uint8_t mb[0x10000];           // the mailbox at $EC0000
static bool hps_on = true;
static uint64_t stall_from, stall_to;
static std::vector<uint8_t> taken;    // what the HPS side has taken since the last page
static std::vector<std::vector<uint8_t>> pages;
static unsigned hps_pages, hps_lost, lost_seen;
static int W = 2400, L = 3300;

static unsigned m16(int o) { return (mb[o] << 8) | mb[o + 1]; }
static void p16(int o, unsigned v) { mb[o] = v >> 8; mb[o + 1] = v; }

static void hps_step() {
	if (!hps_on) return;
	if (cyc % 3200000 == 0) p16(2, m16(2) + 1);            // heartbeat, ten a second
	if (cyc % 20000 != 0 || (cyc >= stall_from && cyc < stall_to)) return;
	unsigned head = m16(4), tail = m16(6);
	while (tail != head) {
		int o = 0x8000 + 2 * (tail & 16383);
		taken.push_back(mb[o]); taken.push_back(mb[o + 1]);
		tail = (tail + 1) & 0xFFFF;
	}
	p16(6, tail);
	// the counts are written after the page's last word
	if (m16(0xE) != hps_lost) { hps_lost = m16(0xE); lost_seen++; taken.clear(); }
	if (m16(0xC) != hps_pages) { hps_pages = m16(0xC); pages.push_back(taken); taken.clear(); }
}

static int dlat, mlat; static bool dbusy, mbusy;
static void tick() {
	bool dack = false, mack = false; unsigned dr = 0, mr = 0;
	if (d->dma_req && !dbusy) { dbusy = true; dlat = 3; }
	if (dbusy && --dlat <= 0) {
		unsigned a = (d->dma_addr << 1) & 0xFFFFFE;
		if (d->dma_we) { ram[a] = d->dma_wdata >> 8; ram[a + 1] = d->dma_wdata; }
		else dr = (ram[a] << 8) | ram[a + 1];
		dack = true; dbusy = false;
	}
	// (the request is still up in the clock after its ack: not a new one)
	if (d->m_req && !mbusy && !d->m_ack) { mbusy = true; mlat = 4; }
	if (mbusy && --mlat <= 0) {
		unsigned a = (d->m_addr << 1) & 0xFFFFFE;
		if ((a & 0xFF0000) != 0xEC0000) { printf("FAIL: ring access at %06X\n", a); fails++; }
		a &= 0xFFFF;
		if (d->m_we) { mb[a] = d->m_wdata >> 8; mb[a + 1] = d->m_wdata; }
		else mr = (mb[a] << 8) | mb[a + 1];
		mack = true; mbusy = false;
	}
	hps_step();
	d->clk = 1; d->eval(); cyc++;
	d->dma_ack = dack; d->dma_rdata = dr; d->m_ack = mack; d->m_rdata = mr;
	d->clk = 0; d->eval();
}
static void ticks(uint64_t n) { while (n--) tick(); }

static unsigned bus(bool we, int reg, unsigned din, bool lds_only = false) {
	d->bus_stb = 1; d->bus_we = we; d->bus_addr = reg; d->bus_uds = !lds_only; d->bus_lds = 1; d->bus_din = din;
	unsigned r = 0;
	for (int n = 0;; n++) {
		tick(); d->bus_stb = 0;
		if (d->bus_ack) { r = d->bus_dout; break; }
		if (n > 100) { printf("FAIL: bus timeout\n"); fails++; break; }
	}
	d->bus_we = 0; tick();
	return r;
}
static void mode(unsigned m) { bus(true, 3, m); }
static void data(unsigned v) { bus(true, 2, v); }
static unsigned rdata() { return bus(false, 2, 0) & 0xFF; }
static void setaddr(unsigned a) { bus(true, 6, a & 0xFF, true); bus(true, 5, (a >> 8) & 0xFF, true); bus(true, 4, (a >> 16) & 0xFF, true); }
static unsigned getaddr1() { return ((bus(false, 4, 0) & 0xFF) << 16) | ((bus(false, 5, 0) & 0xFF) << 8) | (bus(false, 6, 0) & 0xFF); }
// three byte reads of a running count: taken twice until both agree
static unsigned getaddr() { for (;;) { unsigned a = getaddr1(), b = getaddr1(); if (a == b) return a; } }
static bool wait_irq(uint64_t max) { while (max--) { if (d->irq) return true; tick(); } return d->irq; }

// six command bytes as the driver sends them; false if one is not acknowledged
static bool command(const uint8_t *c, uint64_t patience = 20000) {
	for (int i = 0; i < 6; i++) {
		mode(i ? 0x8a : 0x88); data(c[i]);
		if (i == 0) mode(0x8a);
		if (!wait_irq(patience)) return false;
	}
	return true;
}
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static std::vector<uint8_t> src;
// the page by DMA: 4 lines a block, restarted when the address is the block's end + 32
static bool send_page(unsigned base, bool stop_early = false) {
	int bpl = W / 8, blk = 4 * bpl, nblk = L / 4;
	for (int b = 0; b < nblk; b++) {
		unsigned s = base + b * blk;
		setaddr(s); mode(0x92); mode(0x192); data(3); mode(0x112);
		if (stop_early && b == 10) return true;
		uint64_t t0 = cyc;
		while (getaddr() != s + blk + 32) {
			if (cyc - t0 > 40000000) { printf("FAIL: block %d: the address stays at %06X, want %06X\n", b, getaddr(), s + blk + 32); fails++;
				return false; }
		}
	}
	return true;
}

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);
	d = new Vtb_slm_top;
	const unsigned BASE = 0x1B604E;
	// --- no HPS program: nothing on the bus ---
	hps_on = false;
	d->por = 1; d->reset = 1; ticks(8); d->por = 0; ticks(8); d->reset = 0; ticks(300000);
	static const uint8_t inq[6] = {0xF2, 0, 0, 0, 0, 0x80};
	CHECK(!command(inq), "no HPS program, but the INQUIRY was acknowledged");
	mode(0x8a); CHECK(rdata() == 0xFF, "no HPS program: the status reads %02X", rdata());

	// --- the HPS program appears ---
	// the counts in memory are not zero: a core that started again goes on from them
	p16(0xC, 41); p16(0xE, 7); hps_pages = 41; hps_lost = 7;
	p16(0, 0x534C); p16(8, W); p16(0xA, L); p16(4, 0); p16(6, 0);
	hps_on = true; ticks(8000000);

	// a hard disk command (the boot ROM's read of sector 0) gets no answer
	static const uint8_t rd0[6] = {0xE8, 0, 0, 0, 1, 0};
	CHECK(!command(rd0), "READ(6) was acknowledged");
	// another ID is not this printer
	static const uint8_t inq3[6] = {0x72, 0, 0, 0, 0, 0x80};
	CHECK(!command(inq3), "an INQUIRY for ID 3 was acknowledged");

	// INQUIRY, read byte by byte
	CHECK(command(inq), "INQUIRY not acknowledged");
	mode(0x8a);
	uint8_t r[40];
	for (int i = 0; i < 30; i++) { CHECK(i == 0 || d->irq, "INQUIRY: no interrupt before byte %d", i); r[i] = rdata(); }
	ticks(4);
	CHECK(!d->irq, "INQUIRY: the interrupt stays after the last byte");
	CHECK(r[0] == 0 && r[1] == 2 && r[5] == 24 && !memcmp(r + 6, "PAGE PRINTER    SLM804  ", 24),
	      "INQUIRY reply: %02X %02X .. %02X '%.24s'", r[0], r[1], r[5], r + 6);

	// INQUIRY by DMA (control bit 7 clear), set up as the driver does: status 2, nothing
	// in memory, and the driver then asks again byte by byte
	{
		static const uint8_t inqd[6] = {0xF2, 0, 0, 0, 0, 0};
		const unsigned A = 0x1B48D0;
		memset(ram + A, 0xEE, 64);
		setaddr(A); mode(0x98); mode(0x198); mode(0x98); data(1);
		CHECK(command(inqd), "INQUIRY by DMA not acknowledged");
		mode(0x8a); CHECK(rdata() == 2, "INQUIRY by DMA: status");
		ticks(2000);
		CHECK(ram[A] == 0xEE && ram[A + 5] == 0xEE, "INQUIRY by DMA wrote memory");
	}

	// MODE SENSE
	static const uint8_t ms[6] = {0xFA, 0, 0, 0, 0, 0};
	CHECK(command(ms), "MODE SENSE not acknowledged");
	mode(0x8a);
	for (int i = 0; i < 12; i++) r[i] = rdata();
	CHECK(r[0] == 0 && r[1] == 10 && ((r[2] << 8) | r[3]) == L && ((r[4] << 8) | r[5]) == W,
	      "MODE SENSE reply: %02X %02X %02X%02X %02X%02X", r[0], r[1], r[2], r[3], r[4], r[5]);

	// MODE SELECT with data
	static const uint8_t msel[6] = {0xF5, 0, 0, 0, 0, 0};
	CHECK(command(msel), "MODE SELECT not acknowledged");
	static const uint8_t seld[4] = {3, 0x11, 0x22, 0x33};
	for (int i = 0; i < 4; i++) { mode(0x8a); data(seld[i]); CHECK(wait_irq(20000), "MODE SELECT data byte %d not acknowledged", i); }
	mode(0x8a); CHECK(rdata() == 0, "MODE SELECT status");

	// --- a page ---
	int size = W / 8 * L;
	src.resize(size);
	unsigned x = 12345;
	for (int i = 0; i < size; i++) { x = x * 1103515245u + 12345u; src[i] = x >> 16; }
	memcpy(ram + BASE, src.data(), size);
	static const uint8_t prt[6] = {0xEA, 0, 0, 0, 0, 0};
	for (int pg = 0; pg < 2; pg++) {
		CHECK(command(prt), "PRINT not acknowledged");
		mode(0x8a); CHECK(rdata() == 0, "PRINT status");
		uint64_t t0 = cyc;
		// page 2: the HPS side stops for a second in the middle: the ring fills, the paper waits
		if (pg == 1) { stall_from = cyc + 3000000; stall_to = stall_from + 32000000; }
		if (!send_page(BASE)) break;
		CHECK(wait_irq(3000000), "page %d: no interrupt at its end", pg + 1);
		mode(0x8a); CHECK(rdata() == 0, "page %d: end status", pg + 1);
		ticks(100000);
		CHECK((int)pages.size() == pg + 1, "page %d: the HPS side has %d pages", pg + 1, (int)pages.size());
		if ((int)pages.size() == pg + 1) {
			CHECK((int)pages[pg].size() == size, "page %d: %d bytes, want %d", pg + 1, (int)pages[pg].size(), size);
			if ((int)pages[pg].size() == size && memcmp(pages[pg].data(), src.data(), size)) {
				int i = 0; while (pages[pg][i] == src[i]) i++;
				CHECK(false, "page %d differs from byte %d", pg + 1, i);
			}
		}
		printf("page %d: %.2f s at this build's speed\n", pg + 1, (cyc - t0) / 32e6);
	}

	// --- Calamus's driver when it is loaded: the same calls, in its order, read as it reads
	{
		auto cal_cmd = [&](unsigned op, unsigned c5, const char *what) {
			mode(0x88);
			for (int i = 0; i < 6; i++) {
				data(i == 0 ? (0xE0 | op) : i == 5 ? c5 : 0); mode(0x8a);
				if (i < 5 || c5 == 0) CHECK(wait_irq(400000), "%s: byte %d not acknowledged", what, i);
			}
		};
		auto cal_read = [&](const char *what) -> int {
			if (!wait_irq(400000)) { CHECK(false, "%s: no interrupt before a read", what); return -1; }
			mode(0xca); return rdata();
		};
		cal_cmd(0x1A, 0, "sense 1"); cal_read("sense 1"); int n = cal_read("sense 1 length"); for (int i = 0; i < n; i++) cal_read("sense 1 data");
		cal_cmd(0x15, 0x80, "select, no data"); CHECK(cal_read("select, no data") == 0, "select, no data: status");
		cal_cmd(0x1A, 0, "sense 2"); cal_read("sense 2"); n = cal_read("sense 2 length"); for (int i = 0; i < n; i++) cal_read("sense 2 data");
		cal_cmd(0x15, 0, "select with data");
		static const uint8_t sd[11] = {10, 0x0c, 0xe4, 0x09, 0x60, 0, 0, 0, 0, 1, 0};
		for (int i = 0; i < 11; i++) { data(sd[i]); mode(0x8a); CHECK(wait_irq(400000), "select data %d not acknowledged", i); }
		CHECK(cal_read("select with data") == 0, "select with data: status");
		cal_cmd(0x03, 0, "request sense"); CHECK(cal_read("request sense") == 0, "request sense: the byte");
		cal_cmd(0x1A, 0, "sense 3"); CHECK(cal_read("sense 3") == 0, "sense 3: status"); n = cal_read("sense 3 length");
		CHECK(n == 10, "sense 3: length %d", n);
		for (int i = 0; i < n; i++) cal_read("sense 3 data");
	}

	// --- a page as Calamus's SLM804 driver sends it: REQUEST SENSE first, then one DMA for
	// the whole page, the sector count topped up as the address moves, the interrupt line
	// watched from the start for the end of the page ---
	{
		static const uint8_t rs[6] = {0xE3, 0, 0, 0, 0, 0};
		CHECK(command(rs), "REQUEST SENSE not acknowledged");
		mode(0xca); CHECK(rdata() == 0, "REQUEST SENSE: the byte");
		mode(0x1d0); mode(0xd0); mode(0x1d0); setaddr(BASE); mode(0x88); mode(0x188); mode(0x88);
		for (int i = 0; i < 5; i++) { data(i ? 0 : 0xEA); mode(0x8a); CHECK(wait_irq(20000), "PRINT byte %d not acknowledged", i); }
		data(0); mode(0x116); data(63); mode(0x116);
		ticks(4);
		CHECK(!d->irq, "the interrupt of PRINT's last byte is still there after the switch to DMA");
		size_t before = pages.size();
		unsigned lo = bus(false, 6, 0) & 0xFF;
		uint64_t t0 = cyc;
		while (!d->irq && cyc - t0 < 400000000ull) {
			unsigned l = bus(false, 6, 0) & 0xFF;
			if (l != lo) { lo = l; data(63); }
		}
		CHECK(d->irq, "Calamus page: no interrupt at its end");
		mode(0x1ca); CHECK(rdata() == 0, "Calamus page: end status");
		ticks(100000);
		CHECK(pages.size() == before + 1 && pages.back() == src, "Calamus page is not the page sent");
		printf("page as Calamus sends it: %.2f s at this build's speed\n", (cyc - t0) / 32e6);
	}

	// --- the data runs dry: status 8, and the HPS side drops the part ---
	CHECK(command(prt), "PRINT not acknowledged");
	mode(0x8a); rdata();
	send_page(BASE, true);
	CHECK(wait_irq(40000000), "dry: no interrupt");
	mode(0x8a); CHECK(rdata() == 8, "dry: status");
	ticks(100000);
	CHECK(lost_seen == 1 && pages.size() == 3 && taken.empty(), "dry: lost %u, pages %d, left over %d", lost_seen, (int)pages.size(), (int)taken.size());
	// and the next page is whole
	CHECK(command(prt), "PRINT not acknowledged");
	mode(0x8a); rdata();
	if (send_page(BASE)) {
		CHECK(wait_irq(3000000), "page after dry: no interrupt");
		ticks(100000);
		CHECK(pages.size() == 4 && pages.back() == src, "page after dry is not the page sent");
	}

	printf(fails ? "RESULT: %d FAILED\n" : "RESULT: all pass\n", fails);
	return fails != 0;
}
