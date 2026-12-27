// Full-system simulation driver for the Falcon core.
//
//   ./obj_dir/Vtb_top +rom=etos512us.hex [options]
//     --ms N            simulated milliseconds to run (default 3000)
//     --ide0 FILE       IDE master image      --ide1 FILE  IDE slave image
//     --fda FILE        floppy A image (.ST)  --fdb FILE   floppy B image
//     --scsi0/--scsi1 FILE  SCSI hard disks    --scsicd FILE SCSI ID 2 CD-ROM (.iso)
//     --frames DIR      write every captured frame as DIR/frame_NNNN.ppm
//     --frame-every N   only every Nth frame (default 1)
//     --monitor M       0 mono, 1 RGB, 2 VGA (default), 3 TV
//     --ram MB          4 or 14 (default 14)
//     --ramtos          the ROM image is a RAM TOS behind its loader (TOS 4.92)
//     --turbo           CPU on every clock (OSD 32 MHz turbo); default: the
//                       Falcon's 16 MHz (8 MHz by $FF8007 bit 0)
//     --tstat           the timing counters at $FFF000 (OSD "Timing counters")
//     --fastram N       ap060 CT60 mode: Fast RAM 0 off, 1 64 MB, 2 128 MB, 3 240 MB
//     --tt              TT030 mode (work in progress): 32-bit decode, turbo timing
//     --ttram MB        TT-RAM with --tt: 64, 128 or 256
//     --pctrace N       print the PC every N clocks
//     --pcjump LO:HI    when the PC enters [LO,HI] (hex): print the time and
//                       the 24 distinct PC values before it, then stop
//     --fetchwatch LO:HI[:T]  when the CPU fetches code from [LO,HI] (hex, a read
//                       with FC 2 or 6 on the bus) from T ms on: print the 64 CPU
//                       bus transfers before it (time, address, FC, R/W, PC);
//                       the first 8 such fetches
//     --berrtrace       print every bus error cycle
//     --arbtrace        print every change of bus ownership (and the snoop count)
//     --iotrace A:B     print device bus accesses with address in [A,B] (hex)
//     --key T:CODE      at time T ms press PS/2 set 2 CODE (hex, E0xx = extended) for 50 ms
//     --mouse T:DX:DY:B at time T ms send a mouse packet
//     --mousestream T:P:DX:DY  from time T ms on, a mouse packet every P ms
//     --fpu             play the HPS FPU service (tools/falcon_fpu): MAGIC,
//                       VERSION 4 and a heartbeat every 10 ms in the mailbox
//                       at $E90000, and every request executed by the same
//                       68882 engine (libfpe) the ARM service uses
//     --cptrace         print every coprocessor (FPU) interface register access
//     --cookies         print the TOS cookie jar at the end
//     --net             a DaynaPORT at SCSI ID 4, its rings served as tools/falcon_net does:
//                       one ARP request queued for reception after 2 ms, every frame
//                       sent printed
//     --vme N           TT: the VME card, an ATW800/2: 1 2 MB at $FEC00000, 2 2 MB at $FEA00000, 3 4 MB at $FEA00000;
//                       4 a Nova ET4000
//     --text ADDR       print the NUL-terminated text at guest ADDR (hex) at the end;
//                       --text @ADDR follows the pointer at ADDR
//     --done ADDR       end the run once the long at guest ADDR (hex) reads $D0E0600D
//     --dump A:LEN:FILE write LEN bytes of guest memory from A (hex) to FILE at the end
//     +ram=FILE         (plusarg) preload guest RAM from 0 with a rom2hex64.py image
//     --watch A,B,...   print (the first 20 times) when the PC reaches any of these (hex)
//     --resettrace      at every return to the ROM's reset entry ($E00030) after start-up,
//                       print the last 512 distinct PCs before it
#include "Vtb_top.h"
#include "Vtb_top__Dpi.h"
#include "verilated.h"
#include "svdpi.h"
#ifndef TB_NO_ENGINE
#include "fpu_request.h"
#endif
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>
#include <sys/stat.h>

static const double CLK_HZ = 32e6;

struct Disk {
    FILE *f = nullptr;
    uint64_t size = 0;
    bool ro = false;
    // block transfer state
    int phase = 0;       // 0 idle, 1 delay, 2 read stream, 3 write stream, 4 finish
    int delay = 0;
    int idx = 0;
    uint32_t lba = 0;
    uint8_t buf[16384];
    int nblk = 1;
};

struct Event { double t; int kind; int a, b, c; };

// guest memory through the DDR3 model (DDR3 byte k = guest byte k)
static uint8_t guest_rd8(uint32_t a)
{
    return (uint8_t)(ddr_peek(a >> 3) >> (8 * (a & 7)));
}
static uint32_t guest_rd32(uint32_t a)
{
    return (uint32_t)guest_rd8(a) << 24 | (uint32_t)guest_rd8(a + 1) << 16 | (uint32_t)guest_rd8(a + 2) << 8 | guest_rd8(a + 3);
}
static void guest_wr16(uint32_t a, uint16_t v)   // a even
{
    uint64_t d = ((uint64_t)(v >> 8) << (8 * (a & 7))) | ((uint64_t)(v & 0xFF) << (8 * ((a + 1) & 7)));
    ddr_poke(a >> 3, d, (uint8_t)(3u << (a & 7)));
}
static void guest_wr8(uint32_t a, uint8_t v)
{
    ddr_poke(a >> 3, (uint64_t)v << (8 * (a & 7)), (uint8_t)(1u << (a & 7)));
}
static uint16_t guest_rd16(uint32_t a) { return (uint16_t)(guest_rd8(a) << 8 | guest_rd8(a + 1)); }

// the HPS network service (tools/falcon_net) on the DDR3 model: guest $EA0000
static unsigned net_txt;
static void net_queue_test(void)
{
    const uint32_t NB = 0xEA0000;
    // an ARP request for 192.168.2.240 from 192.168.2.239, as falcon_net answers a
    // receive: [len16][0 0 0][flags] frame CRC
    static const uint8_t f[42] = {
        0xff,0xff,0xff,0xff,0xff,0xff, 0x02,0x00,0x00,0x00,0x00,0x01, 0x08,0x06,
        0x00,0x01, 0x08,0x00, 6, 4, 0x00,0x01, 0x02,0x00,0x00,0x00,0x00,0x01,
        192,168,2,239, 0,0,0,0,0,0, 192,168,2,240 };
    uint8_t a[6 + 60 + 4] = {0};
    a[0] = 0; a[1] = 64;
    for (int i = 0; i < 42; i++) a[6 + i] = f[i];
    unsigned head = guest_rd16(NB + 0x10) & 15;
    uint32_t slot = NB + 0x1000 + head * 0x800;
    guest_wr16(slot, sizeof a);
    for (unsigned i = 0; i < sizeof a; i += 2) guest_wr16(slot + 4 + i, (uint16_t)(a[i] << 8 | a[i + 1]));
    guest_wr16(NB + 0x10, (head + 1) & 15);
    printf("NET: queued a %u byte answer in receive slot %u\n", (unsigned)sizeof a, head);
}
static void net_serve(void)
{
    const uint32_t NB = 0xEA0000;
    unsigned head = guest_rd16(NB + 0x14) & 15;
    while (net_txt != head) {
        uint32_t slot = NB + 0x9000 + net_txt * 0x800;
        unsigned len = guest_rd16(slot), flags = guest_rd16(slot + 2);
        printf("NET: sent %u bytes (flags %02x):", len, flags);
        for (unsigned i = 0; i < len && i < 24; i++) printf(" %02x", guest_rd8(slot + 4 + i));
        printf("\n");
        net_txt = (net_txt + 1) & 15;
        guest_wr16(NB + 0x16, net_txt);
    }
}

// the HPS FPU service (tools/falcon_fpu/falcon_fpu.c) on the DDR3 model
static uint16_t fpu_seen;
#ifdef TB_NO_ENGINE              // built without Hatari's 68882 engine: no --fpu
static void fpe_reset(void) {}
static void fpu_serve(void) {}
#else
static void fpu_serve(void)
{
    const uint32_t MB = 0xE90000;
    uint16_t seq = guest_rd16(MB + 0x100);
    if (seq == fpu_seen) return;
    fpu_seen = seq;
    uint8_t in[FPU_REQ_MAX], out[FPE_MAXIO];
    uint16_t kind = guest_rd16(MB + 0x102), cmd = guest_rd16(MB + 0x104), aux = guest_rd16(MB + 0x106);
    int n = fpu_kind_has_data(kind) ? guest_rd16(MB + 0x108) : 0, out_len = 0;
    uint32_t iaddr = (uint32_t)guest_rd16(MB + 0x10A) << 16 | guest_rd16(MB + 0x10C);
    if (n > FPU_REQ_MAX) n = FPU_REQ_MAX;
    for (int i = 0; i < n; i++) in[i] = guest_rd8(MB + 0x110 + i);
    uint16_t flags = fpu_request(kind, cmd, aux, iaddr, in, n, out, &out_len);
    for (int i = 0; i < out_len; i++) guest_wr8(MB + 0x210 + i, out[i]);
    uint32_t fpsr = fpe_fpsr();
    guest_wr16(MB + 0x202, flags);
    guest_wr16(MB + 0x200, fpu_status(seq, flags, fpsr));      // STATUS last
}
#endif

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_top *top = new Vtb_top;

    double run_ms = 3000;
    std::string frames_dir;
    int frame_every = 1, monitor = 2, ram = 14, ramtos = 0, tt = 0, ttram = 0;
    long pctrace = 0;
    bool arbtrace = false;
    uint32_t pcjump_lo = 1, pcjump_hi = 0;   // empty range: off
    uint32_t fetchwatch_lo = 1, fetchwatch_hi = 0; double fetchwatch_from = 0;
    bool berrtrace = false;
    unsigned io_lo = 1, io_hi = 0;
    double io_from = 0;
    Disk disk[7];
    bool net = false;
    int vme = 0;
    bool fpu_service = false, cptrace = false, cookies = false, turbo = false, tstat = false;
    int fastram = 0;
    uint32_t text_addr = 0, done_addr = 0;
    std::string dump_spec;      // --dump ADDR:LEN:FILE  guest memory written to FILE at the end
    bool text_ptr = false;   // --text @ADDR: the text is where the long at ADDR points
    std::vector<uint32_t> watch; std::vector<int> watch_n;
    bool resettrace = false;
    uint32_t pcring[512] = {0}; unsigned pcr = 0; uint32_t last_pc = 0xFFFFFFFF;
    uint32_t srring[16] = {0}, pcring16[16] = {0}; unsigned sr16 = 0; int uberr_n = 0;
    double wrlat_ms = 0, rdlat_ms = 0;
    double ms_t = 0, ms_p = 0; int ms_dx = 0, ms_dy = 0; long ms_sent = 0;   // --mousestream
    std::vector<Event> events;

    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() { return std::string(i + 1 < argc ? argv[++i] : ""); };
        auto open_disk = [&](int n) {
            std::string fn = next();
            disk[n].f = fopen(fn.c_str(), "r+b");
            if (!disk[n].f) { disk[n].f = fopen(fn.c_str(), "rb"); disk[n].ro = true; }
            if (!disk[n].f) { fprintf(stderr, "cannot open %s\n", fn.c_str()); exit(1); }
            fseek(disk[n].f, 0, SEEK_END); disk[n].size = ftell(disk[n].f);
        };
        if (a == "--wrlat") wrlat_ms = atof(next().c_str());
        else if (a == "--rdlat") rdlat_ms = atof(next().c_str());
        else if (a == "--ms") run_ms = atof(next().c_str());
        else if (a == "--fda") open_disk(0);
        else if (a == "--fdb") open_disk(1);
        else if (a == "--ide0") open_disk(2);
        else if (a == "--ide1") open_disk(3);
        else if (a == "--scsi0") open_disk(4);
        else if (a == "--scsi1") open_disk(5);
        else if (a == "--scsicd") open_disk(6);
        else if (a == "--frames") frames_dir = next();
        else if (a == "--frame-every") frame_every = atoi(next().c_str());
        else if (a == "--monitor") monitor = atoi(next().c_str());
        else if (a == "--ram") ram = atoi(next().c_str());
        else if (a == "--ramtos") ramtos = 1;
        else if (a == "--tt") tt = 1;
        else if (a == "--ttram") ttram = atoi(next().c_str());
        else if (a == "--pctrace") pctrace = atol(next().c_str());
        else if (a == "--arbtrace") arbtrace = true;
        else if (a == "--fetchwatch") { std::string v = next(); size_t c = v.find(':');
            fetchwatch_lo = (uint32_t)strtoul(v.c_str(), nullptr, 16); fetchwatch_hi = (uint32_t)strtoul(v.c_str() + c + 1, nullptr, 16);
            size_t c2 = v.find(':', c + 1); if (c2 != std::string::npos) fetchwatch_from = atof(v.c_str() + c2 + 1); }
        else if (a == "--pcjump") { std::string v = next(); size_t c = v.find(':');
            pcjump_lo = (uint32_t)strtoul(v.c_str(), nullptr, 16); pcjump_hi = (uint32_t)strtoul(v.c_str() + c + 1, nullptr, 16); }
        else if (a == "--berrtrace") berrtrace = true;
        else if (a == "--iotrace") sscanf(next().c_str(), "%x:%x", &io_lo, &io_hi);
        else if (a == "--iofrom") io_from = atof(next().c_str());
        else if (a == "--key") { double t; unsigned c; sscanf(next().c_str(), "%lf:%x", &t, &c); events.push_back({t, 0, (int)c, 0, 0}); }
        else if (a == "--mouse") { double t; int dx, dy, b; sscanf(next().c_str(), "%lf:%d:%d:%d", &t, &dx, &dy, &b); events.push_back({t, 1, dx, dy, b}); }
        else if (a == "--mousestream") sscanf(next().c_str(), "%lf:%lf:%d:%d", &ms_t, &ms_p, &ms_dx, &ms_dy);
#ifndef TB_NO_ENGINE
        else if (a == "--fpu") fpu_service = true;
#endif
        else if (a == "--turbo") turbo = true;
        else if (a == "--fastram") fastram = atoi(next().c_str()) & 3;
        else if (a == "--tstat") tstat = true;
        else if (a == "--net") net = true;
        else if (a == "--vme") vme = atoi(next().c_str());
        else if (a == "--cptrace") cptrace = true;
        else if (a == "--cookies") cookies = true;
        else if (a == "--text") { std::string t = next(); text_ptr = t[0] == '@'; text_addr = (uint32_t)strtoul(t.c_str() + text_ptr, nullptr, 16); }
        else if (a == "--watch") { std::string w = next(); size_t q = 0; while (q < w.size()) { size_t e = w.find(',', q); if (e == std::string::npos) e = w.size(); watch.push_back((uint32_t)strtoul(w.substr(q, e - q).c_str(), nullptr, 16)); q = e + 1; } }
        else if (a == "--resettrace") resettrace = true;
        else if (a == "--done") done_addr = (uint32_t)strtoul(next().c_str(), nullptr, 16);
        else if (a == "--dump") dump_spec = next();
    }
    if (!frames_dir.empty()) mkdir(frames_dir.c_str(), 0755);
    svSetScope(svGetScopeFromName("TOP.tb_top.ddr"));
    uint16_t fpu_hb = 0;
    bool cp_pend = false, cp_we = false;
    unsigned cp_off = 0;
    uint32_t cp_wd = 0;

    static const int mon_map[4] = {0, 1, 2, 3};
    top->monitor = mon_map[monitor & 3];
    top->ram_mb = ram;
    top->ram_tos = ramtos;
    top->cpu_turbo = turbo;
    top->tt_mode = tt;
    top->ttram_sel = ttram == 64 ? 1 : ttram == 128 ? 2 : ttram == 256 ? 3 : 0;
    top->tstat_en = tstat;
    top->fast_ram = fastram;
    top->net_on = net;
    top->vme_sel = vme;
    top->joy0 = 0;
    top->ps2_key = 0;
    top->ps2_mouse = 0;
    // RTC: 2026-10-01 12:00:00, Thursday (BCD), bit 64 toggles to latch
    top->rtc[0] = 0x12000000u | 0x00;          // [7:0] sec, [15:8] min, [23:16] hour, [31:24] day
    top->rtc[0] = 0x01120000u;
    top->rtc[1] = 0x00042610u;                 // [39:32] month, [47:40] year, [55:48] weekday
    top->rtc[2] = 0;
    top->img_readonly = 0;
    top->img_size = 0;
    top->img_mounted = 0;
    top->sd_ack = 0;
    top->sd_buff_wr = 0;
    top->sd_buff_addr = 0;
    top->sd_buff_dout = 0;

    uint64_t cyc = 0;
    const uint64_t total = (uint64_t)(run_ms * 1e-3 * CLK_HZ);
    int mount_step = 0;

    // video capture
    std::vector<uint8_t> fb;
    int fx = 0, fy = 0, maxx = 0, frame_no = 0;
    bool prev_hb = true, prev_vb = true;
    fb.resize(2048 * 1200 * 3);

    // keyboard/mouse
    bool key_toggle = false, mouse_toggle = false;
    uint32_t prev_pc = 0;
    bool prev_berr = false, rtc_toggle = false;

#ifdef FALCON_CPU060
    // one system clock (32 MHz, 31.25 ns) with the processor's 50 MHz
    // (20 ns) edges where they fall, in picoseconds
    uint64_t t_clk = 15625, t_cpu = 10000;
    auto tick = [&]() {
        for (int edges = 0; edges < 2; ) {
            if (t_cpu < t_clk) {
                t_cpu += 10000;
                top->clk_cpu = !top->clk_cpu;
            } else {
                if (t_cpu == t_clk) { top->clk_cpu = !top->clk_cpu; t_cpu += 10000; }
                t_clk += 15625;
                top->clk = !top->clk; edges++;
            }
            top->eval();
        }
        cyc++;
    };
#elif defined(FALCON_MC68030)
    // the MC68030's second clock: 64 MHz, in phase with the system clock
    auto tick = [&]() {
        top->clk = 0; top->clk_cpu = 1; top->eval();
        top->clk_cpu = 0; top->eval();
        top->clk = 1; top->clk_cpu = 1; top->eval();
        top->clk_cpu = 0; top->eval();
        cyc++;
    };
#else
    auto tick = [&]() {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        cyc++;
    };
#endif

    while (cyc < total && !Verilated::gotFinish()) {
        double now_ms = cyc / CLK_HZ * 1e3;
        top->por = cyc < 300;
        top->cold_reset = cyc < 400;
        // with --fpu the CPU leaves reset once the FPU service is seen (TOS 3.06 runs
        // FRESTORE 0.08 ms after reset; on the MiSTer the service runs before the core
        // leaves reset), at most 100 ms
        top->reset = cyc < 600 || (fpu_service && !top->dbg_fpu_present && cyc < (uint64_t)(CLK_HZ / 10));

        // the MiSTer announces the RTC once after start
        if (cyc == 1000) { rtc_toggle = !rtc_toggle; top->rtc[2] = rtc_toggle; }

        // mount the images once, one slot per clock pulse like hps_io
        if (cyc >= 2000 && mount_step < 7) {
            int n = mount_step;
            if (top->img_mounted) top->img_mounted = 0;
            else {
                if (disk[n].f) {
                    top->img_size = disk[n].size;
                    top->img_readonly = disk[n].ro;
                    top->img_mounted = 1 << n;
                }
                mount_step++;
            }
        } else if (mount_step >= 7 && top->img_mounted) top->img_mounted = 0;

        // scripted input
        if (ms_p > 0 && now_ms >= ms_t) {
            mouse_toggle = !mouse_toggle;
            int st = 8 | (ms_dx < 0 ? 0x10 : 0) | (ms_dy < 0 ? 0x20 : 0);
            top->ps2_mouse = (mouse_toggle << 24) | ((ms_dy & 0xFF) << 16) | ((ms_dx & 0xFF) << 8) | st;
            ms_t += ms_p;
            ms_sent++;
        }
        for (auto &e : events) {
            if (e.kind < 0) continue;
            if (now_ms >= e.t) {
                if (e.kind == 0) {          // key press
                    key_toggle = !key_toggle;
                    top->ps2_key = (key_toggle << 10) | (1 << 9) | ((e.a & 0xE000) == 0xE000 ? 1 << 8 : 0) | (e.a & 0xFF);
                    e.kind = 2; e.t += 50;
                } else if (e.kind == 2) {   // key release
                    key_toggle = !key_toggle;
                    top->ps2_key = (key_toggle << 10) | ((e.a & 0xE000) == 0xE000 ? 1 << 8 : 0) | (e.a & 0xFF);
                    e.kind = -1;
                } else if (e.kind == 1) {
                    mouse_toggle = !mouse_toggle;
                    int st = (e.c & 7) | 8 | (e.a < 0 ? 0x10 : 0) | (e.b < 0 ? 0x20 : 0);
                    top->ps2_mouse = (mouse_toggle << 24) | ((e.b & 0xFF) << 16) | ((e.a & 0xFF) << 8) | st;
                    e.kind = -1;
                }
            }
        }

        // hps_io block protocol
        uint32_t lba[7];
        for (int n = 0; n < 7; n++) lba[n] = top->sd_lba_f[n];
        for (int n = 0; n < 7; n++) {
            Disk &d = disk[n];
            bool rd = (top->sd_rd >> n) & 1, wr = (top->sd_wr >> n) & 1;
            if (d.phase == 0 && (rd || wr)) {
                d.lba = lba[n];
                d.nblk = (int)((top->sd_blk_cnt_f >> (6 * n)) & 63) + 1;
                d.phase = 1; d.delay = 200 + (rand() & 255); d.idx = 0;
                if (rd) {
                    memset(d.buf, 0, sizeof d.buf);
                    if (d.f && (uint64_t)d.lba * 512 < d.size) { fseek(d.f, (long)d.lba * 512, SEEK_SET); if (fread(d.buf, 1, 512 * d.nblk, d.f) != 512u * d.nblk) {} }
                }
                d.idx = rd ? 0 : -1000;   // negative: write
                if (n >= 4) d.delay += (int)((rd ? rdlat_ms : wrlat_ms) * 1e-3 * CLK_HZ);
            }
        }
        top->sd_buff_wr = 0;
        for (int n = 0; n < 7; n++) {
            Disk &d = disk[n];
            if (d.phase == 1) {
                if (--d.delay <= 0) { d.phase = d.idx < 0 ? 3 : 2; d.idx = 0; top->sd_ack |= 1 << n; }
                break;
            }
            if (d.phase == 2) {           // HPS -> core
                if (cyc & 1) {
                    top->sd_buff_addr = d.idx; top->sd_buff_dout = d.buf[d.idx]; top->sd_buff_wr = 1;
                    if (++d.idx == 512 * d.nblk) d.phase = 4;
                }
                break;
            }
            if (d.phase == 3) {           // core -> HPS: address now, data next clock
                if (d.idx > 0) d.buf[d.idx - 1] = (uint8_t)(top->sd_buff_din_f >> (8 * n));
                if (d.idx == 512 * d.nblk) {
                    if (n >= 4 && getenv("HPSLOG")) printf("[%9.3f ms] HPS WR slot %d lba %u n %d\n", cyc/CLK_HZ*1e3, n, d.lba, d.nblk);
                    if (d.f && !d.ro) { fseek(d.f, (long)d.lba * 512, SEEK_SET); fwrite(d.buf, 1, 512 * d.nblk, d.f); fflush(d.f); }
                    d.phase = 4;
                } else { top->sd_buff_addr = d.idx; d.idx++; }
                break;
            }
            if (d.phase == 4) { top->sd_ack &= ~(1 << n); d.phase = 5; break; }
            if (d.phase == 5) { if (!(((top->sd_rd | top->sd_wr) >> n) & 1)) d.phase = 0; }
        }

        bool fpu_was = top->dbg_fpu_present;
        tick();
        // the service starts after the DDR3 model's initial block has cleared
        // the memory (first evaluation)
        if (fpu_service && cyc == 100) {
            fpe_reset();
            fpu_seen = guest_rd16(0xE90100);
            guest_wr16(0xE90200, fpu_seen);
            guest_wr16(0xE90004, 4);          // VERSION
            guest_wr16(0xE90000, 0x4650);     // MAGIC "FP"
        }
        if (net && cyc == 64000) net_queue_test();
        if (net && cyc > 100 && (cyc & 255) == 0) net_serve();
        if (fpu_service && cyc % 320000 == 0) guest_wr16(0xE90002, ++fpu_hb);   // 10 ms
        if (fpu_service && cyc > 100 && (cyc & 31) == 0) fpu_serve();       // ~1 us poll
        if (top->dbg_fpu_present != fpu_was)
            printf("[%10.3f ms] FPU %s\n", cyc / CLK_HZ * 1e3, top->dbg_fpu_present ? "present" : "absent");
        if (cptrace) {
            if (top->dbg_cp_req) { cp_pend = true; cp_we = top->dbg_cp_we; cp_off = top->dbg_cp_off; cp_wd = top->dbg_cp_wdata; }
            if (top->dbg_cp_ack && cp_pend) {
                cp_pend = false;
                if (top->dbg_cp_berr) printf("[%10.3f ms] CP %s CIR %02X  BERR  pc=%08x\n", cyc / CLK_HZ * 1e3, cp_we ? "W" : "R", cp_off, top->dbg_pc);
                else if (cp_we) printf("[%10.3f ms] CP W CIR %02X = %08x  pc=%08x\n", cyc / CLK_HZ * 1e3, cp_off, cp_wd, top->dbg_pc);
                else printf("[%10.3f ms] CP R CIR %02X -> %08x  pc=%08x\n", cyc / CLK_HZ * 1e3, cp_off, (uint32_t)top->dbg_cp_rdata, top->dbg_pc);
            }
        }

        // video
        if (top->ce_pix) {
            bool hb = top->hblank, vb = top->vblank;
            if (!hb && !vb) {
                if (fx < 2048 && fy < 1200) {
                    uint8_t *p = &fb[(fy * 2048 + fx) * 3];
                    p[0] = top->r; p[1] = top->g; p[2] = top->b;
                }
                fx++;
            }
            if (hb && !prev_hb) { if (fx > 0) { if (fx > maxx) maxx = fx; fy++; } fx = 0; }
            if (vb && !prev_vb) {
                if (fy > 0) {
                    if (!frames_dir.empty() && (frame_no % frame_every) == 0) {
                        char fn[512]; snprintf(fn, sizeof fn, "%s/frame_%04d.ppm", frames_dir.c_str(), frame_no);
                        FILE *o = fopen(fn, "wb");
                        fprintf(o, "P6\n%d %d\n255\n", maxx, fy);
                        for (int y = 0; y < fy; y++) fwrite(&fb[y * 2048 * 3], 1, maxx * 3, o);
                        fclose(o);
                    }
                    printf("[%9.3f ms] frame %d: %dx%d\n", now_ms, frame_no, maxx, fy);
                    frame_no++;
                }
                fx = 0; fy = 0; maxx = 0;
            }
            prev_hb = hb; prev_vb = vb;
        }

        if (top->dbg_pc != last_pc) {
            last_pc = top->dbg_pc;
            pcring16[sr16 & 15] = last_pc; srring[sr16++ & 15] = top->dbg_sr;
            if (resettrace) {
                if (last_pc == 0x00E00030u && now_ms > 5.0) {
                    printf("[%9.3f ms] RESET ENTRY; the last distinct PCs, oldest first:\n", now_ms);
                    for (unsigned k = 0; k < 512; k++) { uint32_t v = pcring[(pcr + k) & 511]; if (v) printf("  %08x\n", v); }
                    fflush(stdout);
                }
                pcring[pcr++ & 511] = last_pc;
            }
            for (size_t k = 0; k < watch.size(); k++) {
                if (watch_n.size() < watch.size()) watch_n.resize(watch.size(), 0);
                if (last_pc == watch[k] && watch_n[k] < 20) { watch_n[k]++; printf("[%9.3f ms] PC %08x (watch, #%d)\n", now_ms, last_pc, watch_n[k]); fflush(stdout); }
            }
        }
        if (pctrace && (cyc % pctrace) == 0 && top->dbg_pc != prev_pc) {
            printf("[%9.3f ms] pc=%08x ipl=%d\n", now_ms, top->dbg_pc, top->dbg_ipl);
            prev_pc = top->dbg_pc;
        }
        if (fetchwatch_lo <= fetchwatch_hi) {
            struct Xfer { double t; uint32_t a, pc; int fc, rw; };
            static Xfer ring[64]; static int ring_n = 0; static bool prev_as = false;
            static bool armed = false;   // once code has been fetched outside the range (the reset vectors are read as code)
            bool as = top->dbg_as;
            if (as && !prev_as) {
                uint32_t ad = top->dbg_a; int fc = top->dbg_fc;
                bool code = top->dbg_rw && (fc == 2 || fc == 6);
                if (code && (ad < fetchwatch_lo || ad > fetchwatch_hi)) armed = true;
                static int hits = 0;
                if (armed && code && ad >= fetchwatch_lo && ad <= fetchwatch_hi && now_ms >= fetchwatch_from && hits < 8) {
                    hits++;
                    printf("[%9.3f ms] code fetch at %08x fc=%d (pc=%08x); the transfers before it:\n", now_ms, ad, fc, top->dbg_pc);
                    for (int i = 0; i < 64; i++) { const Xfer &x = ring[(ring_n + i) % 64]; if (x.t > 0)
                        printf("  [%9.3f ms] a=%08x fc=%d %s pc=%08x\n", x.t, x.a, x.fc, x.rw ? "rd" : "wr", x.pc); }
                }
                ring[ring_n] = Xfer{now_ms, ad, top->dbg_pc, fc, (int)top->dbg_rw}; ring_n = (ring_n + 1) % 64;
            }
            prev_as = as;
        }
        if (pcjump_lo <= pcjump_hi) {
            static uint32_t ring[24]; static double ring_t[24]; static int ring_n = 0; static uint32_t last = 0xFFFFFFFF;
            static bool armed = false;   // once the PC has been outside the range (it starts at 0)
            uint32_t pc = top->dbg_pc;
            if (top->dbg_retire && pc != last) {
                last = pc;
                if (pc < pcjump_lo || pc > pcjump_hi) armed = true;
                else if (armed) {
                    printf("[%9.3f ms] PC enters %08x (ipl=%d); before it:\n", now_ms, pc, top->dbg_ipl);
                    for (int i = 0; i < 24; i++) { int k = (ring_n + i) % 24; if (ring_t[k] > 0) printf("  [%9.3f ms] pc=%08x\n", ring_t[k], ring[k]); }
                    break;
                }
                ring[ring_n] = pc; ring_t[ring_n] = now_ms; ring_n = (ring_n + 1) % 24;
            }
        }
        if (arbtrace) {
            static bool prev_own = false; static long snoops = 0;
            if (top->dbg_snoop) snoops++;
            if (top->dbg_busown != prev_own) {
                printf("[%9.3f ms] bus %s (snoops so far %ld) pc=%08x\n", now_ms, top->dbg_busown ? "taken from the CPU" : "back to the CPU", snoops, top->dbg_pc);
                prev_own = top->dbg_busown;
            }
        }
        if (berrtrace && top->dbg_berr && !prev_berr)
        {
            printf("[%9.3f ms] BERR a=%08x fc=%d %s pc=%08x sr=%04x st=%d own=%x ifc=%d dfc=%d\n", now_ms, top->dbg_a, top->dbg_fc, top->dbg_rw ? "rd" : "wr",
                   top->dbg_pc, top->dbg_sr, top->dbg_state, top->dbg_owner, top->dbg_cfc >> 3, top->dbg_cfc & 7);
            // a supervisor cycle at a user address (ASV: $80000000 up, translated only for user FCs):
            // the PCs and SRs that led to it
            if ((top->dbg_a >> 31) && top->dbg_fc >= 5 && top->dbg_a < 0xFE000000u && uberr_n < 60) {
                uberr_n++;
                for (unsigned k = 0; k < 16; k++) printf("    %08x sr=%04x\n", pcring16[(sr16 + k) & 15], srring[(sr16 + k) & 15]);
            }
        }
        prev_berr = top->dbg_berr;

        // device bus trace: print on the acknowledge (read data valid)
        {
            static unsigned t_addr; static bool t_we, t_pend; static unsigned t_din; static int t_u, t_l;
            if (top->dbg_dev_stb) { t_addr = top->dbg_dev_addr; t_we = top->dbg_dev_we; t_din = top->dbg_dev_din; t_u = top->dbg_dev_uds; t_l = top->dbg_dev_lds; t_pend = true; }
            if (t_pend && top->dbg_dev_ack) {
                t_pend = false;
                if (t_addr >= io_lo && t_addr <= io_hi && now_ms >= io_from) {
                    if (t_we) printf("[%9.3f ms] IOW %06x %s = %04x pc=%08x\n", now_ms, t_addr, t_u && t_l ? "w" : t_u ? "e" : "o", t_din, top->dbg_pc);
                    else printf("[%9.3f ms] IOR %06x %s -> %04x pc=%08x\n", now_ms, t_addr, t_u && t_l ? "w" : t_u ? "e" : "o", top->dbg_dev_dout, top->dbg_pc);
                }
            }
        }

        if (top->dbg_halted) { printf("[%9.3f ms] CPU HALTED (double bus fault) pc=%08x\n", now_ms, top->dbg_pc); break; }
        if (done_addr && (cyc & 32767) == 0 && guest_rd32(done_addr) == 0xD0E0600Du) {
            printf("[%9.3f ms] done marker at %06x\n", now_ms, done_addr);
            break;
        }
    }
    printf("simulated %.3f ms, %llu clocks\n", cyc / CLK_HZ * 1e3, (unsigned long long)cyc);
    if (fpu_service)
        printf("FPU mailbox: MAGIC %04x HEARTBEAT %04x\n", guest_rd32(0xE90000) >> 16, guest_rd32(0xE90000) & 0xFFFF);
    if (!dump_spec.empty()) {
        unsigned long da = 0, dl = 0; char fn[512] = {0};
        if (sscanf(dump_spec.c_str(), "%lx:%lx:%511s", &da, &dl, fn) == 3) {
            FILE *df = fopen(fn, "wb");
            for (unsigned long i = 0; df && i < dl; i++) fputc(guest_rd8((uint32_t)(da + i)), df);
            if (df) fclose(df);
            printf("dumped %06lx..%06lx to %s\n", da, da + dl, fn);
        }
    }
    if (text_addr) {
        if (text_ptr) text_addr = guest_rd32(text_addr) & 0xFFFFFFF;   // TT-RAM too
        printf("text at %06x:\n", text_addr);
        for (uint32_t i = 0; i < 65536; i++) {
            uint8_t c = guest_rd8(text_addr + i);
            if (!c) break;
            if (c != 13) putchar(c >= 32 || c == 10 ? c : '?');
        }
        printf("\n");
    }
    if (cookies) {
        uint32_t jar = guest_rd32(0x5A0) & 0xFFFFFF;
        printf("cookie jar at %06x\n", jar);
        for (int i = 0; jar && i < 64; i++) {
            uint32_t id = guest_rd32(jar + 8 * i), val = guest_rd32(jar + 8 * i + 4);
            if (!id) break;
            char n[5] = { (char)(id >> 24), (char)(id >> 16), (char)(id >> 8), (char)id, 0 };
            for (int k = 0; k < 4; k++) if (n[k] < 32 || n[k] > 126) n[k] = '?';
            printf("  %s = %08x\n", n, val);
        }
    }
    if (ms_p > 0) printf("mouse stream: %ld packets sent\n", ms_sent);
    top->final();
    delete top;
    return 0;
}
