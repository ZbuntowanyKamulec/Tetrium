// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Tetrium Verilator test harness
//
//  SingleStepTests mode:   Vtetrium_core [-v] [-f N] [-n N] [-l LAT] file.bin ...
//      one compact line per file: "<name> PASS n/n avg_cyc=x" / "<name> FAIL k/n first=i"
//  Lockstep vs 86Box:      Vtetrium_core -k [-kr] [-rb] [-i N] prog.com ...
//      runs the program pipelined; after every retired instruction the 86Box
//      interpreter (tb/x86ref) is stepped and registers, flags and stores are
//      compared.  -kr: resynchronise after a mismatch and list them by opcode.
//      one line per program: "<name> LOCK OK ..." or "<name> LOCK MISMATCH ..."
//      -rom: the file is a 64 / 128 KB ROM (test386) mapped below 1 MB, run from F000:FFF0;
//      prints the POST codes written to port 190h, port E9h output goes to <file>.out
//  Random differential:    Vtetrium_core -r prog.bin ...
//      runs each program single-stepped and fully pipelined (random bus timing),
//      compares registers + all memory after N retired instructions.
//      one line per program: "<name> OK ... ipc=x" or "<name> MISMATCH ..."
#include "Vtetrium_core.h"
#include "x86ref.h"
#include "verilated.h"
#ifdef TRACE
#include "verilated_fst_c.h"
static VerilatedFstC *tfp = nullptr;
static long tstart = 0, tlen = 0, tglob = 0;
#endif
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <string>
#include <vector>
#include <algorithm>
#include <map>
#include <deque>
#include <map>

#if VM_COVERAGE
// RTL line / branch coverage (make COV=1): with VCOV_DIR set, written at exit to
// VCOV_DIR/<pid>.dat (tools/vcov.py merges and reports)
#include "verilated_cov.h"
#include <unistd.h>
static bool vcov_done = false;
static void vcov_dump() {
    const char *d = getenv("VCOV_DIR");
    if (vcov_done || !d) return;
    vcov_done = true;
    char fn[1024];
    snprintf(fn, sizeof fn, "%s/%d.dat", d, (int)getpid());
    Verilated::defaultContextp()->coveragep()->write(fn);
}
#endif

#ifdef UCOV
// microcode coverage: ROM addresses of the uops that completed in E (tetrium_core.sv uc_hit).
// With UCOV_DIR set, written at exit to UCOV_DIR/<pid>.txt (tools/ucov.py merges and reports).
#include <csignal>
#include <unistd.h>
static uint8_t ucov[1 << 12];
extern "C" void uc_hit(int a) { ucov[a & 0xFFF] = 1; }
static void ucov_dump() {
    static bool done = false;
    const char *d = getenv("UCOV_DIR");
    if (done || !d) return;
    done = true;
    char fn[1024];
    snprintf(fn, sizeof fn, "%s/%d.txt", d, (int)getpid());
    FILE *f = fopen(fn, "w");
    if (!f) return;
    for (int a = 0; a < (1 << 12); a++) if (ucov[a]) fprintf(f, "%x\n", a);
    fclose(f);
}
static void ucov_sig(int s) {
    ucov_dump();
#if VM_COVERAGE
    vcov_dump();
#endif
    signal(s, SIG_DFL); raise(s);
}
#endif


static const int gmap[8] = {0, 2, 3, 1, 8, 9, 10, 11};   // core order AX CX DX BX SP BP SI DI -> test idx

static uint8_t mem[1 << 24];             // 16 MB of RAM behind the bus
#define MEM1M (1 << 20)                  // the real-mode tests only use (and clear) the first megabyte

// ------------------------------------------------------------------ bus model
// self-modifying-code detector for the random differential test: the
// reference run notes when each byte was last written (in retired insns) and
static bool io_rec = false;                                        // record I/O writes (-rom)
static std::vector<std::pair<uint16_t, uint8_t>> io_log;
// OUT data, byte by byte in order (port, value): the DUT's I/O write cycles and the model's OUTs,
// compared as they come (the DUT's write may be on the bus after its instruction retired)
static std::deque<std::pair<uint16_t, uint8_t>> dut_o, ref_o;
static bool ref_a20 = true;           // the model's A20 gate (port 92h bit 1)
// Wishbone data width of the build (make sim BW=64 passes -DBUS_DW to both)
#ifndef HAS_FPU                                  // x87 FPU (TetriumDX): the model is an i486DX
#define HAS_FPU 1
#endif
#ifndef CPU_SIG                                  // processor configuration (tetrium_cfg.svh)
#define CPU_SIG (HAS_FPU ? 0x480 : 0x45B)
#endif
#ifndef HAS_CPUID
#define HAS_CPUID 1
#endif
#ifndef BUS_DW
#define BUS_DW 64
#endif
static const int BB = BUS_DW / 8;                                   // bytes per beat
static const int AB = BB == 2 ? 1 : BB == 4 ? 2 : BB == 8 ? 3 : 4;  // wb_adr = byte address >> AB
struct Req { uint32_t adr; uint16_t sel; bool we; uint8_t dat[16]; uint8_t tga; long t; };
static void bus_get(const Vtetrium_core *t, uint8_t *o) {
#if BUS_DW == 128
    for (int i = 0; i < 4; i++) for (int b = 0; b < 4; b++) o[i * 4 + b] = t->wb_dato[i] >> (8 * b);
#else
    uint64_t v = t->wb_dato; for (int b = 0; b < BB; b++) o[b] = v >> (8 * b);
#endif
}
static void bus_set(Vtetrium_core *t, const uint8_t *in) {
#if BUS_DW == 128
    for (int i = 0; i < 4; i++) { uint32_t w = 0; for (int b = 0; b < 4; b++) w |= (uint32_t)in[i * 4 + b] << (8 * b); t->wb_dati[i] = w; }
#else
    uint64_t v = 0; for (int b = 0; b < BB; b++) v |= (uint64_t)in[b] << (8 * b); t->wb_dati = v;
#endif
}
struct Bus {
    std::deque<Req> pend;
    int lat = 1;            // fixed latency (cycles from accept to ack)
    int rnd = 0;            // random latency / stall mode
    uint32_t rs = 1;
    long last_ack = 0;
    uint32_t rnd32() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
    void reset(uint32_t seed) { pend.clear(); rs = seed | 1; last_ack = 0; }
};

// DMA controller (I/O ports C8-DF), for the snoop tests (tests/dma.s):
//   C8 command (written last: 1 = fill with the PRNG bytes, 2 = copy), CC flag value,
//   D0 source, D4 destination (physical), D8 length (16 bit), DA PRNG seed, DC flag address.
// Works in chunks of 1-16 bytes with random gaps; every line written is snooped
// (snoop_v, one line per cycle, after its bytes are in memory); when the last chunk's
// snoops are out, the flag dword is written (and snooped).  PRNG: x = x * 25173 + 13849
// (16 bit), byte = x >> 8.  DMANOISE=N: also a spurious snoop of a random line in
// 10000-6FFFF about every N cycles.
struct Dma {
    uint8_t r[24] = {0};
    bool act = false, fl = false;
    int mode = 0, gap = 0;
    uint32_t src = 0, dst = 0, len = 0, pos = 0, flagp = 0, flagv = 0;
    uint16_t x = 0;
    std::deque<uint32_t> snq;
    uint32_t rs = 7;
    long n_dma = 0, n_snoop = 0;
    uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }
    uint32_t r32(int o) { return r[o] | r[o + 1] << 8 | r[o + 2] << 16 | (uint32_t)r[o + 3] << 24; }
    void reset(uint32_t seed) { act = false; snq.clear(); rs = seed | 1; memset(r, 0, sizeof r); }
    void io(uint16_t port, uint8_t v) {
        if (port < 0xC8 || port >= 0xE0) return;
        r[port - 0xC8] = v;
        if (port == 0xC8 && (v == 1 || v == 2)) {
            mode = v; flagv = r32(4); src = r32(8); dst = r32(12); len = r[16] | r[17] << 8;
            x = r[18] | r[19] << 8; flagp = r32(20); pos = 0; act = true; fl = false; gap = rnd() % 8; n_dma++;
        }
    }
    void push_line(uint32_t a) { uint32_t l = a >> 4; if (snq.empty() || snq.back() != l) snq.push_back(l); }
    // one cycle: memory writes of this cycle, then the snoop to present
    void tick(uint8_t *m, bool &sv, uint32_t &sl) {
        static const long noise = getenv("DMANOISE") ? atol(getenv("DMANOISE")) : 0;
        if (act && !fl) {
            if (gap > 0) gap--;
            else {
                uint32_t n = 1 + rnd() % 16;
                if (n > len - pos) n = len - pos;
                for (uint32_t k = 0; k < n; k++) {
                    uint8_t b;
                    if (mode == 1) { x = (uint16_t)(x * 25173u + 13849u); b = x >> 8; }
                    else b = m[(src + pos + k) & 0xFFFFFF];
                    m[(dst + pos + k) & 0xFFFFFF] = b;
                    push_line(dst + pos + k);
                }
                pos += n;
                gap = (rnd() % 3 == 0) ? 0 : rnd() % 12;
                if (pos >= len) fl = true;
            }
        } else if (act && fl && snq.empty()) {
            for (int k = 0; k < 4; k++) m[(flagp + k) & 0xFFFFFF] = flagv >> (8 * k);
            push_line(flagp);
            act = false;
        }
        sv = false;
        static const bool nosn = getenv("DMANOSNOOP") != nullptr;          // (test check: must fail)
        if (!snq.empty()) { sv = !nosn; sl = snq.front(); snq.pop_front(); n_snoop++; }
        else if (noise && rnd() % noise == 0) { sv = true; sl = (0x10000 + rnd() % 0x60000) >> 4; }
    }
};

struct Sim {
    Vtetrium_core *top;
    Dma dma;
    int trace = 0;
    Bus bus;
    long cyc = 0;
    long irq_per = 0, irq_next = 0, n_inta = 0;   // -i N: raise INTR every N cycles
    long nmi_per = 0, n_nmi = 0;                   // LOCKNMI=N: an NMI edge every N cycles (lockstep)
    bool nmi_seen = false, nmi_new = false;        // an NMI taken (new: this cycle, after its retire)
    uint32_t nmi_ecx = 0, inta_ecx = 0;            // ECX when NMI / INTR was taken (a REP left there)
    // the board's x87 error logic (HAS_FPU): FERR# rising -> IRQ 13 (vector 75h, below the periodic
    // IRQ 0 at vector 8), OUT F0h clears it and sets the IGNNE# latch while FERR# is up, which
    // inactive FERR# clears (86Box cpu_write port F0h, x87_ferr_clear)
    bool per_p = false, i13_p = false, fe_q = false, ign = false;
    bool fb_q = false;                             // x87 unit busy in the last cycle (fpu_busy)
    int inta_v = 8;                                // the vector of the INTA cycle in flight
    uint32_t fe_n = 0;                             // FERR# assertions (rising edges)
    int a20m = 1;           // A20 masked: 20-bit address wrap for the real-mode tests
    // lockstep: stores leaving W (program order, byte granular), INTA since the last retire
    bool lock = false, inta_seen = false;
    std::deque<std::pair<uint32_t, uint8_t>> dq;
    std::vector<uint32_t> *wtrack = nullptr;   // addresses written on the bus (80386 tests: cleanup)
    void init_regs32(const uint32_t *gpr, const uint16_t *seg6, uint32_t ip, uint32_t fl) {
        for (int i = 0; i < 8; i++) top->init_gpr[i] = gpr[i];
        for (int i = 0; i < 6; i++) top->init_seg[i] = seg6[i];
        top->init_csbase = (uint32_t)seg6[1] << 4;
        top->init_cr0 = 0x00000010;                     // caches on (as a BIOS leaves them)
        top->init_ip = ip; top->init_flags = fl;
    }
    void init_regs(const uint16_t *r) {
        for (int i = 0; i < 8; i++) top->init_gpr[i] = r[gmap[i]];
        top->init_seg[0] = r[7]; top->init_seg[1] = r[4]; top->init_seg[2] = r[5]; top->init_seg[3] = r[6];
        top->init_seg[4] = 0; top->init_seg[5] = 0;
        top->init_csbase = (uint32_t)r[4] << 4;
        top->init_cr0 = 0x00000010;
        top->init_ip = r[12];
        top->init_flags = r[13];
    }
    void reset() {
        top->intr = 0; top->nmi = 0; top->snoop_v = 0; top->flush = 0; top->a20m = a20m; dma.reset(bus.rs);
        top->wb_ack = 0; top->wb_stall = 0; { uint8_t z[16] = {0}; bus_set(top, z); }
        top->rst = 1;
        for (int c = 0; c < 3; c++) { top->clk = 0; top->eval(); top->clk = 1; top->eval(); }
        top->rst = 0;
        cyc = 0; irq_next = irq_per; n_inta = 0;
        per_p = i13_p = fe_q = ign = fb_q = false; fe_n = 0; top->ignne = 0;
    }
    // one clock cycle including the memory model
    // the x87 unit is running, or ended last cycle (FERR# for what it raised follows a cycle later)
    bool fpu_busy() const { return top->dbg_fpu_busy || fb_q; }
    void tick() {
        top->clk = 0; top->eval();
        top->wb_ack = 0;
        if (!bus.pend.empty() && bus.pend.front().t <= cyc) {
            Req r = bus.pend.front(); bus.pend.pop_front();
            top->wb_ack = 1;
            uint8_t d[16] = {0};
            if (r.tga == 0) {
                for (int b = 0; b < BB; b++) {
                    uint32_t a = (r.adr << AB) + b;
                    // the BIOS alias at the top of the 4 GB (i486 reset: FFFFFFF0) = E0000-FFFFF
                    // (above the 16 MB of RAM, as 86Box: open bus, reads FF, writes dropped)
                    bool nomem = a >= (1u << 24) && a < 0xFFFE0000u;
                    a = (a >= 0xFFFE0000u) ? (0xE0000 | (a & 0x1FFFF)) : (a & 0xFFFFFF);
                    if (nomem) { if (!r.we) d[b] = 0xFF; }
                    else if (r.we) {
                        if (r.sel >> b & 1) {
                            mem[a] = r.dat[b];
                            if (wtrack) wtrack->push_back(a);
                            static long wlo = getenv("WWATCH") ? strtol(getenv("WWATCH"), nullptr, 16) : -1;
                            if (wlo >= 0 && a >= (uint32_t)wlo && a < (uint32_t)wlo + 16)
                                printf("  write [%05x]=%02x at cycle %ld\n", a, mem[a], cyc);
                        }
                    }
                    else d[b] = mem[a];
                }
            } else if (r.tga == 1) {
                memset(d, 0xFF, sizeof d);
                if (r.we)
                    for (int b = 0; b < BB; b++)
                        if (r.sel >> b & 1) {
                            uint16_t port = (uint16_t)((r.adr << AB) + b);
                            dma.io(port, r.dat[b]);
                            dut_o.push_back({port, r.dat[b]});
                            static const bool le9 = getenv("LOCKE9") != nullptr;       // port E9h console
                            if (le9 && port == 0xE9) { putchar(r.dat[b]); fflush(stdout); }
                            // port 92h (PS/2 system control A): bit 1 = A20 enabled
                            if (port == 0x92) top->a20m = !(r.dat[b] & 2);
                            if (port == 0xF0) { i13_p = false; if (fe_q) ign = true; }
                        }
                if (r.we && io_rec)                      // (-rom: byte OUTs, lowest selected lane)
                    for (int b = 0; b < BB; b++)
                        if (r.sel >> b & 1) {
                            io_log.push_back({(uint16_t)((r.adr << AB) + b), r.dat[b]});
                            static const bool lpost = getenv("LOCKPOST") != nullptr;    // POST codes as they come
                            if (lpost && ((r.adr << AB) + b) == 0x190) printf("  POST %02X at cycle %ld\n", r.dat[b], cyc);
                            break;
                        }
            }
            else d[0] = (uint8_t)inta_v;
            bus_set(top, d);
            static const bool btrace = getenv("BUSTRACE") != nullptr;
            if (btrace) {
                printf("  bus %ld %s t%d a=%08x sel=%x d=", cyc, r.we ? "W" : "R", r.tga, r.adr << AB, r.sel);
                for (int b = BB - 1; b >= 0; b--) printf("%02x", r.we ? r.dat[b] : d[b]);
                printf("\n");
            }
        }
        { bool sv; uint32_t sl = 0; dma.tick(mem, sv, sl); top->snoop_v = sv; if (sv) top->snoop_line = sl; }
        top->wb_stall = bus.rnd ? ((bus.rnd32() & 7) == 0) : 0;
        if (irq_per && !per_p && cyc >= irq_next) per_p = true;
        top->intr = per_p || i13_p;
        top->ignne = ign;
        if (nmi_per) top->nmi = cyc >= nmi_per && (cyc % nmi_per) < 2;      // (from the first period on)
        top->eval();
        if (top->wb_cyc && top->wb_stb && !top->wb_stall) {
            if (top->wb_tga == 2) {
                if (per_p || !i13_p) { per_p = false; irq_next = cyc + irq_per; inta_v = 8; }
                else { i13_p = false; inta_v = 0x75; }
                top->intr = 0; n_inta++; inta_seen = true; inta_ecx = top->dbg_gpr[1];
            }
            long t = cyc + (bus.rnd ? 1 + (bus.rnd32() % 4) : bus.lat);
            if (t <= bus.last_ack) t = bus.last_ack + 1;
            bus.last_ack = t;
            Req q{(uint32_t)top->wb_adr, (uint16_t)top->wb_sel, (bool)top->wb_we, {0}, (uint8_t)top->wb_tga, t};
            bus_get(top, q.dat);
            bus.pend.push_back(q);
        }
        if (lock && top->dbg_st_v)
            for (int k = 0; k < (1 << top->dbg_st_sz); k++)
            {
                // bytes past the first word: at the second word's (physical) address
                uint32_t a = (uint32_t)top->dbg_st_lin + k;
                if ((((uint32_t)top->dbg_st_lin & 3) + k) >= 4) a = ((uint32_t)top->dbg_st_lin4 << 2) + ((((uint32_t)top->dbg_st_lin & 3) + k) & 3);
                if (a < (1u << 24))         // (no RAM above 16 MB: the model logs no write)
                    dq.push_back({a, (uint8_t)(top->dbg_st_data >> (8 * k))});
            }
        // page walker: accessed / dirty bit updates (the model logs them too)
        static const bool dtr = getenv("LOCKTRACE") && getenv("LOCKTRACE")[0] == '2';
        if (lock && dtr && top->dbg_st_v) printf("     dut st [%06x] sz%d %08x\n", (uint32_t)top->dbg_st_lin, (int)top->dbg_st_sz, (uint32_t)top->dbg_st_data);
        if (lock && dtr && top->dbg_pw_v) printf("     dut pw [%06x] %08x\n", (uint32_t)top->dbg_pw_adr << 2, (uint32_t)top->dbg_pw_dat);
        if (lock && top->dbg_pw_v)
            for (int k = 0; k < 4; k++)
                if ((((uint32_t)top->dbg_pw_adr << 2) + k) < (1u << 24))
                    dq.push_back({((uint32_t)top->dbg_pw_adr << 2) + k, (uint8_t)(top->dbg_pw_dat >> (8 * k))});
        fb_q = top->dbg_fpu_busy;
        top->clk = 1; top->eval();
        if (top->dbg_nmi_ack) { nmi_new = true; n_nmi++; nmi_ecx = top->dbg_gpr[1]; }
        if (top->ferr && !fe_q) { fe_n++; i13_p = true; }
        if (!top->ferr) ign = false;
        fe_q = top->ferr;
#ifdef TRACE
        if (tfp && tglob >= tstart && tglob < tstart + tlen) tfp->dump((uint64_t)(tglob * 2));
        tglob++;
#endif
        cyc++;
    }
    void snap(uint16_t *s) {
        for (int i = 0; i < 8; i++) {
            s[gmap[i]] = top->dbg_gpr[i] & 0xFFFF;
        }
        s[7] = top->dbg_seg[0] & 0xFFFF; s[4] = top->dbg_seg[0] >> 16;
        s[5] = top->dbg_seg[1] & 0xFFFF; s[6] = top->dbg_seg[1] >> 16;
        s[12] = top->dbg_ip;
        s[13] = top->dbg_flags;
    }
    // run until n instructions retired (single-step or pipelined), then drain
    bool run(long n, bool step, long maxcyc, long *retired_out) {
        long ret = 0;
        int drain = 0;
        top->sstep = step;
        top->stop_req = n <= 1;
        while (cyc < maxcyc) {
            tick();
            if (top->retire) {
                ret++;
                if (trace) printf("  ret %ld cyc %ld ip=%04x\n", ret, cyc, (unsigned)top->dbg_ip);
                if (ret == n - 1) top->stop_req = 1;
            }
            if (ret >= n || top->halted) {
                if (top->idle && bus.pend.empty()) drain++;
                if (drain > 2) { *retired_out = ret; return true; }
            }
        }
        *retired_out = ret;
        return false;
    }
};

static int skipn = 0;         // -s N: start SST files at test N
static int showcon = 0;       // -con: print the C benchmarks' console buffer (2000:0000)
// ------------------------------------------------------------------ SingleStepTests/80386 (tests/conv386.py)
// A test passes if the DUT matches the 386EX capture.  If it does not, the 86Box model
// runs the same test: a DUT result equal to the model's is counted separately ("ref").
enum { R_CR0, R_CR3, R_EAX, R_EBX, R_ECX, R_EDX, R_ESI, R_EDI, R_EBP, R_ESP,
       R_CS, R_DS, R_ES, R_FS, R_GS, R_SS, R_EIP, R_EFL, R_DR6, R_DR7, R_N };
static const char *R3N[R_N] = {"cr0", "cr3", "eax", "ebx", "ecx", "edx", "esi", "edi", "ebp", "esp",
                               "cs", "ds", "es", "fs", "gs", "ss", "eip", "efl", "dr6", "dr7"};
static const int G386[8] = {R_EAX, R_ECX, R_EDX, R_EBX, R_ESP, R_EBP, R_ESI, R_EDI};   // core / model gpr order
static const int S386[6] = {R_ES, R_CS, R_SS, R_DS, R_FS, R_GS};                       // core segment order

static void run_t386(Sim &S, const std::string &fn, int verbose, int maxn, int showf, long &tp, long &tt) {
    std::string name = fn.substr(fn.find_last_of('/') + 1);
    name = name.substr(0, name.find(".bin"));
    FILE *f = fopen(fn.c_str(), "rb");
    char mg[4]; uint32_t n = 0;
    if (!f || fread(mg, 1, 4, f) != 4 || memcmp(mg, "T386", 4) || fread(&n, 4, 1, f) != 1) {
        printf("%s LOADERR\n", name.c_str()); if (f) fclose(f); return;
    }
    static bool inited = false;
    if (!inited) { ref_set_fpu(HAS_FPU); if (ref_init(16384, nullptr)) { printf("%s REFERR\n", name.c_str()); fclose(f); return; } inited = true; }
    uint8_t *rram = ref_ram();
    int pass = 0, refok = 0, cnt = 0, first = -1, shown = 0;
    long cyc_sum = 0;
    std::vector<uint32_t> wl;
    static uint32_t ir[R_N], fr[R_N], rm[65536], ck[65536];
    for (uint32_t t = 0; t < n; t++) {
        uint32_t fmask, faddr; uint8_t ex[4]; uint16_t nr, nc;
        if (fread(ir, 4, R_N, f) != R_N || fread(fr, 4, R_N, f) != R_N || fread(&fmask, 4, 1, f) != 1 ||
            fread(ex, 1, 4, f) != 4 || fread(&faddr, 4, 1, f) != 1 || fread(&nr, 2, 1, f) != 1 ||
            fread(rm, 4, nr, f) != nr || fread(&nc, 2, 1, f) != 1 || fread(ck, 4, nc, f) != nc) break;
        if ((int)t < skipn || cnt >= maxn) continue;
        cnt++;
        // default IVT (vector v -> 0000:v), then the test's memory
        for (int v = 0; v < 256; v++) { mem[v * 4] = v; mem[v * 4 + 1] = mem[v * 4 + 2] = mem[v * 4 + 3] = 0; }
        for (int k = 0; k < nr; k++) mem[rm[k] >> 8] = rm[k] & 0xFF;
        uint32_t gp[8]; uint16_t sg[6];
        for (int k = 0; k < 8; k++) gp[k] = ir[G386[k]];
        for (int k = 0; k < 6; k++) sg[k] = ir[S386[k]];
        S.init_regs32(gp, sg, ir[R_EIP], ir[R_EFL] & 0xFFFF);
        S.bus.reset(t + 1);
        wl.clear(); S.wtrack = &wl;
        S.a20m = 0; S.reset(); S.a20m = 1;
        long rt;
        bool done = S.run(1, true, 20000, &rt);
        S.wtrack = nullptr;
        cyc_sum += S.cyc;
        uint32_t dg[8], dip, dfl; uint16_t dsg[6];
        for (int k = 0; k < 8; k++) dg[k] = S.top->dbg_gpr[k];
        for (int k = 0; k < 6; k++) dsg[k] = (S.top->dbg_seg[k / 2] >> (16 * (k & 1))) & 0xFFFF;
        dip = S.top->dbg_ip; dfl = S.top->dbg_flags;
        const uint32_t FM = fmask & 0x7FD5;
        char buf[700]; int bl = 0; buf[0] = 0;
        bool ok = done;
        if (!done) bl += snprintf(buf, sizeof(buf), " TIMEOUT retired=%ld", rt);
        else {
            for (int k = 0; k < 8; k++)
                if (dg[k] != fr[G386[k]]) bl += snprintf(buf + bl, sizeof(buf) - bl, " %s=%08x/%08x", R3N[G386[k]], dg[k], fr[G386[k]]);
            for (int k = 0; k < 6; k++)
                if (dsg[k] != (fr[S386[k]] & 0xFFFF)) bl += snprintf(buf + bl, sizeof(buf) - bl, " %s=%04x/%04x", R3N[S386[k]], dsg[k], fr[S386[k]] & 0xFFFF);
            // the captured EIP is one past the HLT that ends the test (the tested HLT itself for F4)
            if (dip + (S.top->halted ? 0 : 1) != fr[R_EIP])
                bl += snprintf(buf + bl, sizeof(buf) - bl, " eip=%08x/%08x", dip + 1, fr[R_EIP]);
            if ((dfl & FM) != (fr[R_EFL] & FM)) bl += snprintf(buf + bl, sizeof(buf) - bl, " efl=%04x/%04x", dfl & FM, fr[R_EFL] & FM);
            for (int k = 0; k < nc; k++) {
                uint32_t a = ck[k] >> 8; uint8_t mm = 0xFF;
                if (ex[0] != 0xFF && a == faddr) mm = fmask & 0xD5;
                if (ex[0] != 0xFF && a == faddr + 1) mm = (fmask >> 8) & 0x7F;
                if ((mem[a] & mm) != (ck[k] & mm) && bl < 500)
                    bl += snprintf(buf + bl, sizeof(buf) - bl, " [%06x]=%02x/%02x", a, mem[a], ck[k] & 0xFF);
            }
            ok = (bl == 0);
        }
        bool rok = false;
        if (!ok && done) {
            // tie-breaker: the 86Box model on the same test
            ref_reset(); ref_set_a20(1);
            for (int v = 0; v < 256; v++) { rram[v * 4] = v; rram[v * 4 + 1] = rram[v * 4 + 2] = rram[v * 4 + 3] = 0; }
            for (int k = 0; k < nr; k++) rram[rm[k] >> 8] = rm[k] & 0xFF;
            ref_state_t rs; memset(&rs, 0, sizeof(rs));
            for (int k = 0; k < 8; k++) rs.gpr[k] = ir[G386[k]];
            rs.seg[REF_ES].sel = ir[R_ES]; rs.seg[REF_CS].sel = ir[R_CS]; rs.seg[REF_SS].sel = ir[R_SS];
            rs.seg[REF_DS].sel = ir[R_DS]; rs.seg[REF_FS].sel = ir[R_FS]; rs.seg[REF_GS].sel = ir[R_GS];
            rs.eip = ir[R_EIP]; rs.eflags = ir[R_EFL] & 0x00037FD7;
            ref_set(&rs, 1); ref_wlog_clear();
            ref_step(); ref_get(&rs);
            rok = true;
            for (int k = 0; k < 8; k++) if (dg[k] != rs.gpr[k]) rok = false;
            for (int k = 0; k < 6; k++) if (dsg[k] != rs.seg[k].sel) rok = false;      // same order: ES CS SS DS FS GS
            if (dip != rs.eip) rok = false;
            if ((dfl & FM) != (rs.eflags & FM)) rok = false;
            int nw; const ref_wr_t *rw = ref_wlog(&nw);
            for (int k = 0; k < nw && rok; k++) {
                uint8_t mm = 0xFF;
                if (ex[0] != 0xFF && rw[k].addr == faddr) mm = fmask & 0xD5;
                if (ex[0] != 0xFF && rw[k].addr == faddr + 1) mm = (fmask >> 8) & 0x7F;
                if ((mem[rw[k].addr] & mm) != (rram[rw[k].addr] & mm)) rok = false;
            }
            for (uint32_t a : wl) if (mem[a] != rram[a] && a != faddr && a != faddr + 1) rok = false;
            for (int k = 0; k < nw; k++) rram[rw[k].addr] = 0;
            for (int k = 0; k < nr; k++) rram[rm[k] >> 8] = 0;
        }
        if (ok) pass++;
        else if (rok) refok++;
        else {
            if (first < 0) first = t;
            if (verbose && shown < showf) { shown++; printf("  %s #%u (exc %02x):%s\n", name.c_str(), t, ex[0], buf); }
        }
        for (int k = 0; k < nr; k++) mem[rm[k] >> 8] = 0;
        for (int k = 0; k < nc; k++) mem[ck[k] >> 8] = 0;
        for (uint32_t a : wl) mem[a] = 0;
    }
    fclose(f);
    tp += pass + refok; tt += cnt;
    if (pass + refok == cnt)
        printf("%-9s PASS %d/%d ref=%d  avg_cyc=%.1f\n", name.c_str(), pass + refok, cnt, refok, cnt ? (double)cyc_sum / cnt : 0.0);
    else printf("%-9s FAIL %d/%d ref=%d first=%d\n", name.c_str(), pass + refok, cnt, refok, first);
    fflush(stdout);
}

// ------------------------------------------------------------------ benchmark (.COM, ends with HLT)
static const int NPERF = 25;
static const char *PN[NPERF] = {"uop_done", "m_valid", "e_valid", "e_busy", "hold_w", "m_stall", "sb_stall",
    "a_valid", "issue", "q_push", "flush_e", "redir_a", "redir_d", "if_fill", "df_fill", "retire", "q_empty", "ldwait", "pt_blk", "fl_ret", "fl_br", "fl_oth", "ra_eff", "ra_inval", "ba_drop"};

static FILE *ipt = nullptr;  // -ipt FILE: IP after every retired instruction (reference run)
static bool ipt_cs = false;  // -iptcs FILE: the same as CS:IP (selector:offset)
static bool run_until_halt(Sim &S, bool step, long maxcyc, long *ret, long *pc) {
    long r = 0;
    for (int i = 0; i < NPERF; i++) pc[i] = 0;
    S.top->sstep = step; S.top->stop_req = 0;
    int idle = 0;
    while (S.cyc < maxcyc) {
        S.tick();
        uint32_t p = S.top->dbg_perf;
        for (int i = 0; i < NPERF; i++) pc[i] += (p >> i) & 1;
        if (S.top->retire) {
            r++;
            if (ipt && step) {
                if (ipt_cs) fprintf(ipt, "%04x:%04x\n", (unsigned)(S.top->dbg_seg[0] >> 16), (unsigned)S.top->dbg_ip);
                else fprintf(ipt, "%04x\n", (unsigned)S.top->dbg_ip);
            }
        }
        // NMISHUT=1: an NMI pulse whenever the core is in shutdown (it leaves shutdown by NMI)
        static const bool nmishut = getenv("NMISHUT") != nullptr;
        S.top->nmi = nmishut && S.top->shutdown && !S.top->nmi;
        if (nmishut && S.top->shutdown) continue;
        if (S.top->halted && S.top->idle && S.bus.pend.empty()) { if (++idle > 2) { *ret = r; return true; } }
    }
    *ret = r;
    return false;
}

static void run_bench(Sim &S, const std::string &fn, int lat, int check, long irq, int rndbus = 0) {
    std::string name = fn.substr(fn.find_last_of('/') + 1);
    FILE *f = fopen(fn.c_str(), "rb");
    if (!f) { printf("%s LOADERR\n", name.c_str()); return; }
    static uint8_t img[0x10000];
    size_t n = fread(img, 1, sizeof(img), f);
    fclose(f);
    uint16_t regs[14] = {0, 0, 0, 0, 0x1000, 0x1000, 0x1000, 0x1000, 0xFFFE, 0, 0, 0, 0x100, 0xF002};
    static uint8_t ref[1 << 20];
    long ra = 0, ca = 0, pca[NPERF], pcb[NPERF];
    uint16_t sa[14], sb[14];
    if (check) {
        memset(mem, 0, MEM1M); memcpy(mem + 0x10000, img, n);
        S.init_regs(regs); S.bus.reset(1); S.bus.rnd = 0; S.bus.lat = 1; S.reset();
        run_until_halt(S, true, 200000000, &ra, pca);
        S.snap(sa); ca = S.cyc;
        memcpy(ref, mem, sizeof(ref));
    }
    memset(mem, 0, MEM1M); memcpy(mem + 0x10000, img, n);
    S.init_regs(regs); S.bus.reset(getenv("DMASEED") ? atoi(getenv("DMASEED")) : 1); S.bus.rnd = rndbus; S.bus.lat = lat;
    S.irq_per = irq; S.reset();
    long rb;
    bool ok = run_until_halt(S, false, 200000000, &rb, pcb);
    S.snap(sb);
    long cb = S.cyc;
    long ninta = S.n_inta;
    S.irq_per = 0;
    // with interrupts: DS:F000-FFFF (ISR counter, stack) and the retire count may differ
    bool memok = true;
    for (int a = 0; a < (1 << 20) && check; a++)
        if (mem[a] != ref[a] && !(irq && a >= 0x1F000 && a < 0x20000)) memok = false;
    const char *st = "";
    if (!ok) st = " TIMEOUT";
    else if (check && (memcmp(sa, sb, sizeof(sa)) || !memok || (!irq && ra != rb))) st = " MISMATCH";
    else if (irq && (ninta == 0 || mem[0x1F000] + 256 * mem[0x1F001] != (ninta & 0xFFFF))) st = " IRQCOUNT";   // 16-bit ISR counter
    if (irq) printf("%-10s interrupts=%ld isr_count=%d\n", name.c_str(), ninta, mem[0x1F000] + 256 * mem[0x1F001]);
    if (showcon) printf("%s", (const char *)mem + 0x20000);
    if (S.dma.n_dma) printf("%-10s dma=%ld snoops=%ld\n", name.c_str(), S.dma.n_dma, S.dma.n_snoop);
    printf("%-10s insns=%-9ld cycles=%-9ld IPC=%.3f  CPI=%.2f%s\n", name.c_str(), rb, cb, (double)rb / cb,
           (double)cb / (rb ? rb : 1), st);
    printf("           ");
    for (int i = 0; i < NPERF; i++) if (i != 15 && (i < 19 || getenv("PERFABS"))) { if (getenv("PERFABS")) printf(" %s=%ld", PN[i], (long)pcb[i]); else printf(" %s=%.1f%%", PN[i], 100.0 * pcb[i] / cb); }
    printf("\n");
    fflush(stdout);
}

// ------------------------------------------------------------------ lockstep vs 86Box (tb/x86ref)
// x87: the instruction at 'p' is a transcendental (D9 F0-F3, F9, FB, FE, FF): its results come
// from the FPU's own algorithm (<= 1 ulp from 86Box's float128 polynomials) and are compared
// with a tolerance, C1 masked; the DUT's values are then copied into the model
static bool x87_trans(const uint8_t *p) {
    int i = 0;
    while (i < 14 && (p[i] == 0x26 || p[i] == 0x2E || p[i] == 0x36 || p[i] == 0x3E || p[i] == 0x64 ||
                      p[i] == 0x65 || p[i] == 0x66 || p[i] == 0x67 || p[i] == 0xF0 || p[i] == 0xF2 || p[i] == 0xF3)) i++;
    if (p[i] != 0xD9) return false;
    uint8_t m = p[i + 1];
    return (m >= 0xF0 && m <= 0xF3) || m == 0xF9 || m == 0xFB || m == 0xFE || m == 0xFF;
}
static const int X87_ULP = 1;      // tolerance of transcendental results (units in the last place)
// 80-bit values within 'ulp' of each other (same sign; the significand may carry into the exponent)
static bool x87_near(uint16_t se0, uint64_t s0, uint16_t se1, uint64_t s1, int ulp) {
    if (se0 == se1 && s0 == s1) return true;
    if ((se0 ^ se1) & 0x8000) return false;
    // as 79-bit magnitudes: exponent above the significand without its explicit bit
    unsigned __int128 a = ((unsigned __int128)(se0 & 0x7FFF) << 63) | (s0 & 0x7FFFFFFFFFFFFFFFull);
    unsigned __int128 b = ((unsigned __int128)(se1 & 0x7FFF) << 63) | (s1 & 0x7FFFFFFFFFFFFFFFull);
    if (((s0 >> 63) != (s1 >> 63)) || !(s0 >> 63)) return false;   // (normals only)
    return (a > b ? a - b : b - a) <= (unsigned __int128)ulp;
}
// compare the DUT's x87 state 'd' with the model's 'm': control / status / tag (empty bits) /
// TOP / registers by stack position / last instruction and operand pointers / FERR#.
// 'trans': the transcendental tolerance (the DUT's results then go into the model, and the contents of
// the registers it left empty)
static int x87_diff(const ref_fpu_t &d, const ref_fpu_t &m, bool trans, char *buf, int bl, int sz) {
    const uint16_t swm = trans ? 0xFDFF : 0xFFFF;          // (C1 = bit 9)
    if ((d.cwd ^ m.cwd) & 0x1F3F) bl += snprintf(buf + bl, sz - bl, " fcw=%04x/%04x", d.cwd, m.cwd);
    if ((d.swd ^ m.swd) & swm) bl += snprintf(buf + bl, sz - bl, " fsw=%04x/%04x", d.swd, m.swd);
    for (int r = 0; r < 8; r++) {                          // r = physical register (R0-R7)
        const bool de = ((d.tag >> (2 * r)) & 3) == 3, me = ((m.tag >> (2 * r)) & 3) == 3;
        if (de != me) { bl += snprintf(buf + bl, sz - bl, " R%d.empty=%d/%d", r, de, me); continue; }
        if (d.st_se[r] == m.st_se[r] && d.st_sig[r] == m.st_sig[r]) continue;
        if (me) {                                          // (an empty register: what a transcendental
            if (trans) ref_set_fpu_st(r, d.st_se[r], d.st_sig[r]);   //  leaves in one it pops is its own
            continue;                                      //  algorithm's, FPATAN's swap; FLDENV may tag it valid)
        }
        if (trans && x87_near(d.st_se[r], d.st_sig[r], m.st_se[r], m.st_sig[r], X87_ULP)) {
            ref_set_fpu_st(r, d.st_se[r], d.st_sig[r]);
            continue;
        }
        bl += snprintf(buf + bl, sz - bl, " ST%d=%04x:%016llx/%04x:%016llx", (r - m.tos) & 7, d.st_se[r],
                       (unsigned long long)d.st_sig[r], m.st_se[r], (unsigned long long)m.st_sig[r]);
    }
    if (trans) ref_set_fpu_sw(0x0200, d.swd);
    if ((d.fop ^ m.fop) & 0x7FF || d.fip != m.fip || d.fcs != m.fcs)
        bl += snprintf(buf + bl, sz - bl, " fip=%04x:%08x,%03x/%04x:%08x,%03x", d.fcs, d.fip, d.fop & 0x7FF, m.fcs, m.fip, m.fop & 0x7FF);
    if (d.fdp != m.fdp || d.fds != m.fds)
        bl += snprintf(buf + bl, sz - bl, " fdp=%04x:%08x/%04x:%08x", d.fds, d.fdp, m.fds, m.fdp);
    if (d.ferr != m.ferr) bl += snprintf(buf + bl, sz - bl, " ferr=%d/%d", d.ferr, m.ferr);
    if (d.ferr_n != m.ferr_n) bl += snprintf(buf + bl, sz - bl, " ferr_asserted=%u/%u", d.ferr_n, m.ferr_n);
    return bl;
}
#if HAS_FPU
// the DUT's x87 state from the core's debug ports (phase 3: dbg_fpu_* in tetrium_core)
static void dut_fpu(const Vtetrium_core *t, ref_fpu_t &d) {
    memset(&d, 0, sizeof d);
    d.cwd = t->dbg_fpu_cw; d.swd = t->dbg_fpu_sw; d.tag = t->dbg_fpu_tag; d.fop = t->dbg_fpu_fop;
    d.fip = t->dbg_fpu_fip; d.fdp = t->dbg_fpu_fdp; d.fcs = t->dbg_fpu_fcs; d.fds = t->dbg_fpu_fds;
    d.tos = (d.swd >> 11) & 7;
    for (int r = 0; r < 8; r++) {                          // dbg_fpu_st: R0-R7, 80 bits each
        const int b = r * 80;
        uint64_t sig = 0;
        for (int k = 0; k < 64; k++) sig |= (uint64_t)((t->dbg_fpu_st[(b + k) >> 5] >> ((b + k) & 31)) & 1) << k;
        uint16_t se = 0;
        for (int k = 0; k < 16; k++) se |= (uint16_t)((t->dbg_fpu_st[(b + 64 + k) >> 5] >> ((b + 64 + k) & 31)) & 1) << k;
        d.st_sig[r] = sig; d.st_se[r] = se;
    }
    d.ferr = t->ferr;
}
#endif
// EFLAGS bits the instruction at 'p' leaves undefined (compared masked, then copied
// from the DUT into the model so they cannot propagate)
static uint32_t undef_flags(const uint8_t *p) {
    int i = 0;
    while (i < 14) {
        uint8_t b = p[i];
        if (b == 0x26 || b == 0x2E || b == 0x36 || b == 0x3E || b == 0x64 || b == 0x65 || b == 0x66 || b == 0x67 ||
            (b >= 0xF0 && b <= 0xF3 && b != 0xF1)) i++;
        else break;
    }
    uint8_t op = p[i], reg = (p[i + 1] >> 3) & 7;
    const uint32_t CF = 1, PF = 4, AF = 0x10, ZF = 0x40, SF = 0x80, OF = 0x800;
    if (op == 0x0F) {
        switch (p[i + 1]) {
            case 0xA3: case 0xAB: case 0xB3: case 0xBB: case 0xBA: return OF | SF | ZF | AF | PF;   // BT*
            case 0xBC: case 0xBD: return OF | SF | AF | PF | CF;                                    // BSF BSR
            case 0xA4: case 0xA5: case 0xAC: case 0xAD: return OF | AF;                             // SHLD SHRD
            case 0xAF: return SF | ZF | AF | PF;                                                    // IMUL
            default: return 0;
        }
    }
    if (op == 0x27 || op == 0x2F) return OF;                        // DAA DAS
    if (op == 0x37 || op == 0x3F) return OF | SF | ZF | PF;         // AAA AAS
    if ((op & 0xC4) == 0x00 || (op & 0xC6) == 0x04) {              // ALU block 00-3F
        int k = (op >> 3) & 7;
        if ((op & 7) < 6 && (k == 1 || k == 4 || k == 6)) return AF;   // OR AND XOR
        return 0;
    }
    switch (op) {
        case 0x80: case 0x81: case 0x82: case 0x83: return (reg == 1 || reg == 4 || reg == 6) ? AF : 0;
        case 0x84: case 0x85: case 0xA8: case 0xA9: return AF;
        case 0x69: case 0x6B: return SF | ZF | AF | PF;
        case 0xC0: case 0xC1: case 0xD2: case 0xD3: return OF | AF;
        case 0xD0: case 0xD1: return AF;
        case 0xD4: case 0xD5: return OF | AF | CF;
        case 0xF6: case 0xF7:
            if (reg <= 1) return AF;
            if (reg == 4 || reg == 5) return SF | ZF | AF | PF;
            if (reg >= 6) return OF | SF | ZF | AF | PF | CF;
            return 0;
        default: return 0;
    }
}

// MOV SS, r/m and POP SS: interrupts are held off for one instruction, 86Box executes
// that instruction in the same step
static bool ss_shadow(const uint8_t *p) {
    int i = 0;
    while (i < 14 && (p[i] == 0x26 || p[i] == 0x2E || p[i] == 0x36 || p[i] == 0x3E || p[i] == 0x64 || p[i] == 0x65 ||
                      p[i] == 0x66 || p[i] == 0x67 || p[i] == 0xF0 || p[i] == 0xF2 || p[i] == 0xF3)) i++;
    return p[i] == 0x17 || (p[i] == 0x8E && ((p[i + 1] >> 3) & 7) == 2);
}

// protected-mode random programs (rgen386.py --pm): GDT at 0x80000 whose selectors equal the
// real-mode segment values (base = selector << 4, 64 KB), test descriptors 08-48, IDT of
// 16-bit interrupt gates at 0x8C000
static void put_desc(uint32_t a, uint32_t base, uint32_t lim, uint8_t acc, uint8_t fl) {
    mem[a] = lim; mem[a + 1] = lim >> 8; mem[a + 2] = base; mem[a + 3] = base >> 8; mem[a + 4] = base >> 16;
    mem[a + 5] = acc; mem[a + 6] = ((lim >> 16) & 0xF) | (fl << 4); mem[a + 7] = base >> 24;
}
// d32 ('RPMD' / 'RPGD', tests/rgen386.py --d32): the code segment is 32-bit; ring ('RPMU' / 'RPMW',
// 'RPGU' / 'RPGW', --r3, W: 32-bit; P / Q ring 2, X / Y ring 1): the program runs at that ring
// (code, stack and data DPL the ring, a 386 TSS
// 68 with SS0:ESP0 = 60:FFFE and an I/O permission bitmap for ports 0-3FF, IDT gates DPL 3 but a
// quarter DPL 0).  Either way the handlers (16-bit code at the same base) are reached through
// selector 38.  The code segment's base is cbase: 10000h, or 1FFF8h + k (k = 1..7, from the seed: a
// second copy of the program there) so that code segments whose base is not a multiple of 8 are tested
// v86 ('RPMV' / 'RPGV', --v86): real-mode programs in V86 mode, the TSS as for r3, 32-bit gates
static void rpm_tables(const uint16_t *ivt, uint16_t cs, uint32_t cbase, bool d32, int ring, bool v86, uint32_t seed) {
    const uint32_t G = 0x80000, I = 0x8C000, T = 0x8F000;
    const bool r3 = ring > 0;                                       // (an outer ring)
    const uint8_t dpl = ring << 5;
    memset(mem + G, 0, 0xB008);
    put_desc(G + cs, cbase, 0xFFFF, 0x9B | dpl, d32 ? 4 : 0);
    for (uint16_t sg : {0x3000, 0x4000, 0x5000, 0x7000, 0xB000}) put_desc(G + sg, sg << 4, 0xFFFF, 0x93 | dpl, 0);
    uint32_t x = seed * 2246822519u + 3266489917u;
    auto rnd = [&](uint32_t n) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x % n; };
    if (r3 || v86) {
        put_desc(G + 0x60, 0x60000, 0xFFFF, 0x93, 0);                // ring 0 stack
        put_desc(G + 0x68, T, 0xE8, 0x89, 0);                        // 386 TSS, I/O map 68-E7 (+ FF)
        memset(mem + T, 0, 0xE9);
        mem[T + 4] = 0xFE; mem[T + 5] = 0xFF; mem[T + 8] = 0x60;    // ESP0, SS0
        mem[T + 0x66] = 0x68;
        for (uint32_t k = 0x68; k < 0xE8; k++) mem[T + k] = rnd(3) ? 0 : (uint8_t)rnd(256);
        mem[T + 0xE8] = 0xFF;
    }
    put_desc(G + 0x08, 0x30000, 0xFFFF, 0x91, 0);         // read-only
    put_desc(G + 0x10, 0x30000, 0x7FFF, 0x97, 0);         // expand-down: 8000-FFFF
    put_desc(G + 0x18, 0x30000, 0xFFFF, 0x13, 0);         // not present
    put_desc(G + 0x20, 0x40000, 0xFFFF, 0xF3, 0);         // DPL 3
    put_desc(G + 0x28, 0x10000, 0xFFFF, 0x99, 0);         // execute-only code
    put_desc(G + 0x30, 0x50000, 0x1FFFF, 0x93, 4);        // 128 KB, B
    put_desc(G + 0x38, cbase, 0xFFFF, 0x9B, 0);           // readable code (the handlers)
    put_desc(G + 0x40, 0x30000, 0x00FF, 0x82, 0);         // LDT (system)
    put_desc(G + 0x48, 0x30000, 0xFFFF, 0x93, 0);         // (RPL 3 selector 4B: #GP)
    for (int v = 0; v < 256; v++) {
        uint32_t a = I + v * 8;
        const uint16_t hs = (d32 || r3 || v86) ? 0x38 : cs;
        mem[a] = ivt[v]; mem[a + 1] = ivt[v] >> 8; mem[a + 2] = hs; mem[a + 3] = hs >> 8;
        mem[a + 4] = 0; mem[a + 5] = (v86 ? 0x8E : 0x86) | (((r3 || v86) && rnd(4)) ? 0x60 : 0); mem[a + 6] = 0; mem[a + 7] = 0;
    }
}

// paging (random programs 'RPG3', tests/rgen386.py --pg): directory 8D000, one table
// 8E000 for the first MB, identity with random twists from the seed: data pages not
// present / read-only / aliased (another data frame) / PCD / supervisor-only, code pages
// not present / supervisor-only (the program's #PF handler sets P, W and U); selectors 50
// (flat) and 58 (the table)
static void rpg_tables(uint32_t seed, uint32_t cbase) {
    const uint32_t G = 0x80000, PD = 0x8D000, PT = 0x8E000;
    put_desc(G + 0x50, 0, 0xFFFFF, 0x93, 0xC);
    put_desc(G + 0x58, PT, 0xFFF, 0x93, 0);
    memset(mem + PD, 0, 0x2000);
    uint32_t pde = PT | 7;
    memcpy(mem + PD, &pde, 4);
    uint32_t x = seed * 747796405u + 2891336453u;
    auto rnd = [&](uint32_t n) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x % n; };
    for (uint32_t p = 0; p < 256; p++) {
        uint32_t e = (p << 12) | 7;
        bool data = (p >= 0x30 && p < 0x60) || (p >= 0xB0 && p < 0xC0);
        if (data) {
            if (rnd(5) == 0) e = ((0x30 + rnd(0x30)) << 12) | 7;           // alias
            if (rnd(3) == 0) e &= ~1u;                                       // not present
            if (rnd(4) == 0) e &= ~2u;                                       // read-only
            if (rnd(6) == 0) e |= 0x10;                                      // PCD
            if (rnd(7) == 0) e &= ~4u;                                       // supervisor only
        } else if ((p >= 0x10 && p < 0x1F) || (cbase != 0x10000 && p >= 0x20 && p < 0x2E)) {   // (not the handlers' page)
            if (rnd(3) == 0) e &= ~1u;                                       // code, not present
            if (rnd(7) == 0) e &= ~4u;                                       // ... supervisor only
        }
        memcpy(mem + PT + p * 4, &e, 4);
    }
}

static int lock_resync = 0;   // -kr
static int lock_step = 0;     // -ks: DUT single-stepped (flush + refetch after every instruction)
static long lock_nret = 0;     // -n N in lock mode: instructions to run of a random program
static int lock_rom = 0;       // -rom: a BIOS-style ROM image (test386) below 1 MB, started at F000:FFF0;
                               //   reports the POST codes (port 190h), port E9h text -> <image>.out
struct RefWr { uint32_t addr; uint8_t val; long grp; long npg; };
// (npg: with paging, the code page after the instruction when it ends within 16 bytes of
// its page: 86Box reads its opcode bytes ahead (fetchdat) and may translate that page,
// setting its accessed bit; the DUT walks a code page only when it fetches from it.  Such
// a PTE write is matched loosely, earlier or later: the SDM allows either.)

static void run_lock(Sim &S, const std::string &fn, int lat, int rnd, long irq) {
    std::string name = fn.substr(fn.find_last_of('/') + 1);
    FILE *f = fopen(fn.c_str(), "rb");
    if (!f) { printf("%s LOADERR\n", name.c_str()); return; }
    static uint8_t img[0x10000];
    // initial state: a .COM image at 1000:0100, or a random program (tests/rgen386.py):
    //   'R386' u32 seed, nretire, gpr[8], u16 seg[6], u32 eip, eflags, u16 ivt[256], u8 code[65536]
    uint32_t gp0[8] = {0, 0, 0, 0, 0xFFFE, 0, 0, 0}, eip0 = 0x100, efl0 = 0x0002, seed = 1, nret = 0;
    uint16_t sg0[6] = {0x1000, 0x1000, 0x1000, 0x1000, 0, 0}, ivt[256];
    char mg[4] = {0};
    static uint8_t romb[0x20000];
    size_t rn = 0;
    if (lock_rom) {
        rn = fread(romb, 1, sizeof(romb), f);
        if (rn != 0x10000 && rn != 0x20000) { printf("%s LOADERR\n", name.c_str()); fclose(f); return; }
        sg0[0] = sg0[2] = sg0[3] = 0; sg0[1] = 0xF000; eip0 = 0xFFF0; gp0[4] = 0;
        gp0[2] = CPU_SIG;                                   // i486 reset: EDX = signature
        fseek(f, 0, SEEK_END);
    }
    size_t n = lock_rom ? 0 : fread(mg, 1, 4, f);
    // the 4th letter: 3 (16-bit code), D (32-bit), U / W (the same at ring 3), P / Q (ring 2),
    // X / Y (ring 1), V (V86)
    const bool rkind = (n == 4) && strchr("3DUWPQXYV", mg[3]) && mg[3];
    bool rpg = rkind && !memcmp(mg, "RPG", 3);                  // ... with paging
    bool rpm = rkind && (!memcmp(mg, "RPM", 3) || rpg);         // ... in protected mode
    bool rd32 = rpm && strchr("DWQY", mg[3]);                   // ... in a 32-bit code segment
    int rring = !rpm ? 0 : strchr("UW", mg[3]) ? 3 : strchr("PQ", mg[3]) ? 2 : strchr("XY", mg[3]) ? 1 : 0;   // ... at a ring
    bool rv86 = rpm && mg[3] == 'V';                            // ... in V86 mode
    // 'RST1' (tests/rstate.py, the random-state fuzzer): u32 seed, nretire, flags (bit 0: paging),
    //   cpte_lo, cpte_hi (physical range of the code pages' PTEs), nchunks, nchunks x (u32 addr,
    //   len, bytes); 16 MB of pseudo-random bytes from the seed, the chunks, real mode at 0100:0000
    const bool rst = (n == 4) && !memcmp(mg, "RST1", 4);
    uint32_t rst_fl = 0, cpte_lo = 0, cpte_hi = 0;
    std::vector<std::pair<uint32_t, std::vector<uint8_t>>> rst_ch;
    bool rprog = (n == 4) && (!memcmp(mg, "R386", 4) || rpm || rst);
    if (rst) {
        uint32_t nch = 0;
        bool okh = fread(&seed, 4, 1, f) == 1 && fread(&nret, 4, 1, f) == 1 && fread(&rst_fl, 4, 1, f) == 1 &&
                   fread(&cpte_lo, 4, 1, f) == 1 && fread(&cpte_hi, 4, 1, f) == 1 && fread(&nch, 4, 1, f) == 1;
        for (uint32_t k = 0; okh && k < nch; k++) {
            uint32_t ca = 0, cl = 0;
            okh = fread(&ca, 4, 1, f) == 1 && fread(&cl, 4, 1, f) == 1 && ca + (uint64_t)cl <= sizeof(mem);
            if (!okh) break;
            rst_ch.push_back({ca, std::vector<uint8_t>(cl)});
            okh = fread(rst_ch.back().second.data(), 1, cl, f) == cl;
        }
        if (!okh) { printf("%s LOADERR\n", name.c_str()); fclose(f); return; }
        if (lock_nret > 0) nret = lock_nret;
        sg0[0] = sg0[2] = sg0[3] = 0; sg0[1] = 0x0100; eip0 = 0; gp0[4] = 0;
    } else if (rprog) {
        bool okh = fread(&seed, 4, 1, f) == 1 && fread(&nret, 4, 1, f) == 1 && fread(gp0, 4, 8, f) == 8 &&
                   fread(sg0, 2, 6, f) == 6 && fread(&eip0, 4, 1, f) == 1 && fread(&efl0, 4, 1, f) == 1 &&
                   fread(ivt, 2, 256, f) == 256 && fread(img, 1, sizeof(img), f) == sizeof(img);
        if (!okh) { printf("%s LOADERR\n", name.c_str()); fclose(f); return; }
        if (lock_nret > 0) nret = lock_nret;
    } else {
        memcpy(img, mg, n);
        n += fread(img + n, 1, sizeof(img) - n, f);
    }
    fclose(f);
    static bool inited = false;
    if (!inited) {
        // the model's OUT: port 92h bit 1 = A20 gate, as on the DUT bus (86Box's own port 92
        // handler also recalculates the mask from inside the instruction)
        static const ref_io_t lio = { nullptr, [](uint16_t port, int size, uint32_t val) {
            for (int i = 0; i < size; i++) {
                ref_o.push_back({(uint16_t)(port + i), (uint8_t)(val >> (8 * i))});
                // (any byte of the OUT: a word / dword at 91h writes 92h too)
                if ((uint16_t)(port + i) == 0x92) { ref_a20 = (val >> (8 * i)) & 2; ref_set_a20(ref_a20); }
            } } };
        ref_set_fpu(HAS_FPU);
        if (ref_init(16384, &lio)) { printf("%s REFERR\n", name.c_str()); return; }
        ref_config(CPU_SIG, HAS_CPUID, 1);
        inited = true;
    }
    const uint64_t ref_cyc0 = ref_cycles();
    // DUT
    memset(mem, 0, rst ? sizeof(mem) : MEM1M + 0x10000);
    if (rst) {
        uint32_t x = seed * 2654435761u + 12345;
        for (uint32_t a = 0; a < sizeof(mem); a++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; mem[a] = x >> 11; }
        for (auto &c : rst_ch) memcpy(mem + c.first, c.second.data(), c.second.size());
    } else if (rprog) {
        // pseudo-random data everywhere, the code segment, IVT -> handlers in the code segment
        uint32_t x = seed * 2654435761u + 12345;
        for (uint32_t a = 0x400; a < MEM1M; a++) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; mem[a] = x >> 11; }
        memcpy(mem + ((uint32_t)sg0[1] << 4), img, sizeof(img));
        // (a second copy at 0x800: programs switch the IDTR base with LIDT)
        for (int v = 0; v < 256; v++)
            for (uint32_t t : {0u, 0x800u}) {
                mem[t + v * 4] = ivt[v] & 0xFF; mem[t + v * 4 + 1] = ivt[v] >> 8;
                mem[t + v * 4 + 2] = sg0[1] & 0xFF; mem[t + v * 4 + 3] = sg0[1] >> 8;
            }
        // protected mode: the code segment's base 1FFF8h + k for k = 1..7 (from the seed), a second
        // copy of the program (the real-mode prologue runs from the first, at 10000h)
        const uint32_t ck = (rpm && !rv86) ? (seed >> 4) & 7 : 0, cbase = ck ? 0x1FFF8 + ck : 0x10000;
        if (ck) memcpy(mem + cbase, img, sizeof(img));
        if (rpm) rpm_tables(ivt, sg0[1], cbase, rd32, rring, rv86, seed);
        if (rpg) rpg_tables(seed, cbase);
    } else if (lock_rom) memcpy(mem + MEM1M - rn, romb, rn);
    else memcpy(mem + 0x10000, img, n);
    io_log.clear(); io_rec = lock_rom; dut_o.clear(); ref_o.clear();
    S.init_regs32(gp0, sg0, eip0, efl0); S.bus.reset(seed); S.bus.rnd = rnd; S.bus.lat = lat;
    // -rom: the i486 reset (CS base FFFF0000, caches off); else caches on (as a BIOS leaves them)
    const uint32_t cr0_0 = getenv("CR0INIT") ? (uint32_t)strtoul(getenv("CR0INIT"), nullptr, 16) : lock_rom ? 0x60000010 : 0x00000010;
    if (lock_rom) S.top->init_csbase = 0xFFFF0000;
    S.top->init_cr0 = cr0_0;
    S.irq_per = irq; S.lock = true; S.dq.clear(); S.inta_seen = false;
    S.nmi_per = getenv("LOCKNMI") ? atol(getenv("LOCKNMI")) : 0; S.nmi_seen = false; S.nmi_new = false; S.n_nmi = 0;
    ref_hold_shutdown(S.nmi_per != 0);     // (with NMIs: shutdown is left by one, in both)
    S.a20m = 0;
    S.reset();
    S.a20m = 1;
    S.top->sstep = lock_step; S.top->stop_req = 0;
    // model: same image, A20 enabled on both sides
    ref_reset();
    ref_set_a20(1); ref_a20 = true;
    uint8_t *rram = ref_ram();
    memset(rram, 0, ref_ram_size()); memcpy(rram, mem, rst ? std::min((size_t)ref_ram_size(), sizeof(mem)) : MEM1M + 0x10000);
    ref_state_t rs;
    memset(&rs, 0, sizeof(rs));
    for (int k = 0; k < 8; k++) rs.gpr[k] = gp0[k];
    for (int k = 0; k < 6; k++) rs.seg[k].sel = sg0[k];            // same order: ES CS SS DS FS GS
    rs.eip = eip0; rs.eflags = efl0 & 0x7FD5;
    ref_set(&rs, 1);
    if (lock_rom) ref_set_csbase(0xFFFF0000);
    ref_set_sys(cr0_0, 0, 0, 0, 0xFFFF, 0, 0x3FF);             // the core's reset values
    ref_wlog_clear();

    std::deque<RefWr> rq;
    std::map<uint32_t, uint8_t> loose;
    // (RST1 with paging: the physical address of the PTE of a linear page, from the model's tables)
    auto rst_pte = [&](uint32_t cr3, uint32_t pg) {
        uint32_t pa = ((cr3 & ~0xFFFu) + (pg >> 10) * 4) & 0xFFFFFF, pde;
        memcpy(&pde, rram + pa, 4);
        return ((pde & ~0xFFFu) + (pg & 0x3FF) * 4) & 0xFFFFFF;
    };            // PTE bytes written by one side only so far (see RefWr)
    long ins = 0, nmis = 0, hist[256] = {0};
    bool trap_pending = false, ss_pending = false, done = false;
    uint32_t um_hold = 0;          // undefined flags of an instruction after MOV / POP SS stepped later (a trap)
    bool ustop = false;            // stopped at an undefined 16-bit SHLD / SHRD (see below)
    bool nwstop = false;           // stopped at paging with CR0.NW = 1 (see below)
    bool smcstop = false;          // stopped at code written since the last transfer (see below)
    std::vector<std::pair<uint32_t, uint32_t>> smc_w;   // (bytes the model wrote since the last transfer, writer's EIP)
    uint32_t smc_pcs = ~0u, smc_peip = 0;
    bool a20stop = false;          // stopped at A20 masked in protected mode (see below)
    bool shut_done = false;
    long shut_ins = -1;                        // instructions retired at the last shutdown
    uint32_t dip_last = 0;
    // a delivery the DUT follows with a debug trap (data breakpoint / T bit): the model ran
    // both in one step; the DUT's #DB retire is then compared without stepping
    bool model_ahead = false;
    uint32_t prev_dip = eip0;
    char first[600]; first[0] = 0;
    const long maxcyc = getenv("LOCKMAXCYC") ? atol(getenv("LOCKMAXCYC")) : 400000000;
    static const char *GN[8] = {"eax", "ecx", "edx", "ebx", "esp", "ebp", "esi", "edi"};
    static const char *SN[6] = {"es", "cs", "ss", "ds", "fs", "gs"};
    int idle = 0;
    long last_ret = 0;
#if HAS_FPU
    bool fp_pend = false, fp_tr = false;          // x87 compare deferred while the unit runs
    static const bool fpser = Verilated::commandArgsPlusMatch("fpser")[0] != 0;
    ref_fpu_t fp_m;
    long fp_ins = 0;
    uint8_t fp_ib[8];
#endif
    while (S.cyc < maxcyc && !done) {
        // (an NMI taken at the end of the instruction retired in the same cycle (an INT n
        // delivery's, say): its own delivery is the next injected retire)
        if (S.nmi_new) { S.nmi_seen = true; S.nmi_new = false; }
        S.tick();
#if HAS_FPU
        // (a deferred x87 compare once halted; else at the first retire with the unit idle, see there:
        //  the unit may finish a buffered instruction in the cycle it retires.  A transcendental's: in
        //  the unit's second idle cycle (registers and FERR# final; +fpser, the -k default: no x87
        //  instruction issued after it until then), so its result goes into the model before an
        //  instruction uses it, which could magnify the 1 ulp)
        if (fp_pend && !S.fpu_busy() && ((fp_tr && fpser) || S.top->halted)) {
            fp_pend = false;
            ref_fpu_t df;
            char xb[600]; xb[0] = 0;
            dut_fpu(S.top, df); df.ferr_n = S.fe_n;
            if (x87_diff(df, fp_m, fp_tr, xb, 0, sizeof(xb))) {
                nmis++;
                if (!first[0])
                    snprintf(first, sizeof(first), "insn %ld [%02x %02x %02x %02x %02x %02x %02x %02x] (x87 state once the unit was idle)%.400s",
                             fp_ins, fp_ib[0], fp_ib[1], fp_ib[2], fp_ib[3], fp_ib[4], fp_ib[5], fp_ib[6], fp_ib[7], xb);
            }
        }
#endif
        // a hang: nothing retired for 200k cycles (not halted); a REP string instruction's
        // progress (ECX / ESI / EDI changing) counts too: with CR0.CD = 1 and slow bus cycles a
        // long one takes longer than that
        static uint32_t prog_q = 0;
        const uint32_t prog = (uint32_t)S.top->dbg_gpr[1] ^ (uint32_t)S.top->dbg_gpr[6] * 3 ^ (uint32_t)S.top->dbg_gpr[7] * 5;
        if (S.top->retire || prog != prog_q) last_ret = S.cyc;
        prog_q = prog;
        if (S.top->retire) {}
        else if (!S.top->halted && S.cyc - last_ret > 200000) {
            printf("%-12s HANG at cycle %ld after %ld instructions: ip=%08x cs=%04x ecx=%08x esi=%08x edi=%08x\n", name.c_str(), S.cyc, ins,
                   (uint32_t)S.top->dbg_ip, (unsigned)(S.top->dbg_seg[0] >> 16), (uint32_t)S.top->dbg_gpr[1], (uint32_t)S.top->dbg_gpr[6], (uint32_t)S.top->dbg_gpr[7]);
            break;
        }
        if (S.top->retire) {
            bool inj = S.top->dbg_ret_inj;
            dip_last = S.top->dbg_ip;
            // DUT state (gpr and segment order as in the model)
            uint32_t dg[8], dip = S.top->dbg_ip, dfl = S.top->dbg_flags;
            uint16_t dsg[6];
            for (int k = 0; k < 8; k++) dg[k] = S.top->dbg_gpr[k];
            for (int k = 0; k < 6; k++) dsg[k] = (S.top->dbg_seg[k / 2] >> (16 * (k & 1))) & 0xFFFF;
            ref_state_t pre;
            ref_get(&pre);
            uint32_t lin0 = (pre.seg[REF_CS].base + pre.eip) & 0xFFFFF;
            uint8_t ib[16], dib[16];
            (void)lin0;
            for (int k = 0; k < 16; k++) ib[k] = rram[ref_phys(pre.seg[REF_CS].base + pre.eip + k) & 0xFFFFFF];
            uint32_t dlin = (pre.seg[REF_CS].base + (ss_pending ? prev_dip : pre.eip)) & 0xFFFFF;
            (void)dlin;
            for (int k = 0; k < 16; k++) dib[k] = rram[ref_phys(pre.seg[REF_CS].base + (ss_pending ? prev_dip : pre.eip) + k) & 0xFFFFFF];
            uint8_t sib[16];               // (the bytes at the DUT's previous next IP)
            for (int k = 0; k < 16; k++) sib[k] = rram[ref_phys(pre.seg[REF_CS].base + prev_dip + k) & 0xFFFFFF];
            const uint32_t odip = prev_dip;     // (the DUT next IP of the previous retire: a trap-deferred instruction ends there)
            prev_dip = dip;
            uint32_t um = 0;
            int r = 0;
            bool skip = false;
            bool ins_stepped = !inj;       // (the model steps the instruction at ib now: also a trap after it)
            static const bool ltrace = getenv("LOCKTRACE") != nullptr;
            if (ltrace)
                printf("  %ld %04x:%04x [%02x %02x %02x %02x %02x %02x]%s c=%ld\n", ins + 1, pre.seg[REF_CS].sel, pre.eip,
                       ib[0], ib[1], ib[2], ib[3], ib[4], ib[5], inj ? " inj" : "", S.cyc);
            if (ltrace && getenv("LOCKTRACE")[0] == '2')
                printf("     eax=%08x ecx=%08x edx=%08x ebx=%08x esi=%08x edi=%08x ebp=%08x esp=%08x ds=%04x es=%04x ss=%04x"
                       " ds.lim=%08x\n", pre.gpr[0], pre.gpr[1], pre.gpr[2], pre.gpr[3], pre.gpr[6], pre.gpr[7], pre.gpr[5],
                       pre.gpr[4], pre.seg[REF_DS].sel, pre.seg[REF_ES].sel, pre.seg[REF_SS].sel, pre.seg[REF_DS].limit);
            if (inj && model_ahead) {
                model_ahead = false;                   // (the #DB delivery: done by the model)
            } else if (inj && S.nmi_seen) {
                // NMI (possibly inside a REP string instruction); the model must have it unblocked
                S.nmi_seen = false;
                ref_step_rep_partial(S.nmi_ecx);
                if (!ref_nmi() && !nmis) {
                    snprintf(first, sizeof first, "NMI taken at %08x while blocked (no IRET since the last NMI)", dip);
                    nmis++;
                }
                if (S.top->dbg_ret_dbt) { model_ahead = true; skip = true; }
            } else if (inj && S.inta_seen) {
                // external interrupt (possibly inside a REP string instruction: CX left = DUT's)
                S.inta_seen = false;
                ref_step_rep_partial(S.inta_ecx);
                ref_interrupt(S.inta_v);
                if (S.top->dbg_ret_dbt) { model_ahead = true; skip = true; }
            } else if (!inj && ((pre.eflags & 0x100) || S.top->dbg_ret_dbt)) {
                // (single step, a data breakpoint)
                // (the instruction after MOV / POP SS: the model steps it with them and the trap;
                //  its bytes are only known here: a second retire with a trap pending, or one
                //  after an MOV / POP SS without a trap)
                if (trap_pending) um_hold |= undef_flags(sib);
                if (ss_pending) { um_hold |= undef_flags(dib); ss_pending = false; }
                trap_pending = true; skip = true;      // the model steps instruction + trap together
            } else if (!inj && ss_shadow(dib)) {
                // the model steps MOV / POP SS and the next instruction together (a chain of
                // them: the DUT's instruction is at its previous next IP)
                skip = true;
                // (a trap held since the MOV / POP SS (TF, a data breakpoint): this retire is the
                //  instruction after it, which the model steps with them at the trap)
                if (trap_pending) um_hold |= undef_flags(sib);
                else ss_pending = true;
            } else {
                const bool was_trap = trap_pending && inj;     // (a trap after an instruction the model steps now)
                if (was_trap) { trap_pending = false; ins_stepped = true; }
                // (after MOV / POP SS the model steps the next instruction too: its undefined flags)
                const uint32_t um_ss = (ss_pending ? undef_flags(dib) : 0) | um_hold;
                ss_pending = false; um_hold = 0;
                um = inj && !was_trap && !(pre.eflags & 0x100) ? 0 : undef_flags(ib);
                if (!inj) um = undef_flags(ib);
                um |= um_ss;
                r = ref_step();
                if (inj && S.top->dbg_ret_dbt) { model_ahead = true; skip = true; }
            }
            ins++;
            static const bool ldbg = getenv("LOCKDBG") != nullptr;      // (the retire branch taken)
            if (ldbg) printf("     dbg: inj=%d skip=%d tf=%d dbt=%d trap_p=%d ss_p=%d um=%05x um_hold=%05x sib=%02x dib=%02x\n", (int)inj, (int)skip,
                                          !!(pre.eflags & 0x100), (int)S.top->dbg_ret_dbt, (int)trap_pending, (int)ss_pending, um, um_hold, sib[0], dib[0]);
            if (!skip) {
                int nw; const ref_wr_t *wl = ref_wlog(&nw);
                std::vector<uint32_t> wq_smc;
                for (int k = 0; k < nw; k++) wq_smc.push_back(wl[k].addr & 0xFFFFFF);
                if (ltrace && getenv("LOCKTRACE")[0] == '2')
                    for (int k = 0; k < nw; k++) printf("     ref wr [%06x]=%02x\n", wl[k].addr, wl[k].val);
                long npg = -1;
                {
                    uint32_t ia = pre.seg[REF_CS].base + pre.eip;
                    if (((ia + 15) >> 12) != (ia >> 12)) npg = (ia + 15) >> 12;
                }
                for (int k = 0; k < nw; k++) {
                    uint32_t a = wl[k].addr & 0xFFFFFF;
                    if (rpg && npg >= 0 && a >= 0x8E000 && a < 0x8F000 && (long)((a - 0x8E000) >> 2) == npg) loose[a] = wl[k].val;
                    else if (rst && (rst_fl & 1) && npg >= 0 && (a & ~3u) == rst_pte(pre.creg3, (uint32_t)npg)) loose[a] = wl[k].val;
                    else rq.push_back({a, wl[k].val, ins, npg});
                }
                ref_wlog_clear();
                ref_state_t post;
                ref_get(&post);
                // self-modifying code without a jump: the 486 runs the bytes it has prefetched
                // (up to 32 ahead; the SDM asks for a jump after the store), the model the new
                // ones; an instruction written since the last control transfer is noted here
                bool smc_hit = false;
                {
                    const bool seq = !inj && pre.seg[REF_CS].sel == smc_pcs && pre.eip - smc_peip - 1 < 15u;
                    if (!seq) smc_w.clear();
                    if (rprog && !inj && !smc_w.empty()) {
                        uint32_t L = post.eip - pre.eip;
                        if (L - 1 >= 15u) L = 15;
                        for (uint32_t k = 0; k < L && !smc_hit; k++) {
                            const uint32_t pa = ref_phys(pre.seg[REF_CS].base + pre.eip + k) & 0xFFFFFF;
                            for (const auto &w : smc_w)                // (within the 486's 32-byte queue)
                                if (w.first == pa && pre.eip - w.second <= 32u) { smc_hit = true; break; }
                        }
                    }
                    for (const auto &w : wq_smc) smc_w.push_back({w, pre.eip});
                    if (smc_w.size() > 512) smc_w.erase(smc_w.begin(), smc_w.begin() + (smc_w.size() - 512));
                    smc_pcs = pre.seg[REF_CS].sel; smc_peip = pre.eip;
                }
                if (r & REF_STEP_HALT) post.eip++;         // the model stays on the HLT
                char buf[600]; int bl = 0; buf[0] = 0;
                // registers
                for (int k = 0; k < 8; k++)
                    if (post.gpr[k] != dg[k])
                        bl += snprintf(buf + bl, sizeof(buf) - bl, " %s=%08x/%08x", GN[k], dg[k], post.gpr[k]);
                for (int k = 0; k < 6; k++)
                    if (post.seg[k].sel != dsg[k])
                        bl += snprintf(buf + bl, sizeof(buf) - bl, " %s=%04x/%04x", SN[k], dsg[k], post.seg[k].sel);
                if (post.eip != dip)
                    bl += snprintf(buf + bl, sizeof(buf) - bl, " eip=%08x/%08x", dip, post.eip);
                // protected mode: descriptor caches (non-null selectors), CR0, CPL, LDTR, TR
                if (post.creg0 & 1) {
                    for (int k = 0; k < 6; k++) {
                        // a data segment register's null state (any selector: also one loaded in
                        // real mode stays usable), 86Box: base FFFFFFFF; not in V86
                        if (k != 1 && !(post.eflags & 0x20000)) {
                            uint32_t dn = (uint32_t)(((uint64_t)S.top->dbg_sattr >> (k * 10 + 9)) & 1);
                            uint32_t mn = (post.seg[k].base == 0xFFFFFFFFu);
                            if (dn != mn) bl += snprintf(buf + bl, sizeof(buf) - bl, " %s.null=%u/%u", SN[k], dn, mn);
                        }
                        if (!(post.seg[k].sel & 0xFFFC) && k != 1) continue;
                        // (a selector loaded without its descriptor, both null: e.g. a task switch
                        // that faults on an earlier segment, SDM "Interrupt 10")
                        if (k != 1 && !(post.eflags & 0x20000) && post.seg[k].base == 0xFFFFFFFFu &&
                            (((uint64_t)S.top->dbg_sattr >> (k * 10 + 9)) & 1)) continue;
                        uint32_t db = S.top->dbg_sbase[k], dl = S.top->dbg_slim[k];
                        uint32_t da = (uint32_t)(((uint64_t)S.top->dbg_sattr >> (k * 10)) & 0x3FF);
                        uint32_t dacc = da & 0xFF, ddb = (da >> 8) & 1;
                        uint32_t macc = post.seg[k].attr & 0xFF, mdb = (post.seg[k].attr >> 10) & 1;
                        if (db != post.seg[k].base || dl != post.seg[k].limit || dacc != macc || ddb != mdb)
                            bl += snprintf(buf + bl, sizeof(buf) - bl, " %s.desc=%08x/%08x,%02x%s/%08x/%08x,%02x%s", SN[k],
                                           db, dl, dacc, ddb ? "B" : "", post.seg[k].base, post.seg[k].limit, macc, mdb ? "B" : "");
                    }
                    uint32_t mcpl = (post.seg[1].attr >> 5) & 3;
                    if ((post.eflags & 0x20000) == 0 && S.top->dbg_cpl != mcpl)
                        bl += snprintf(buf + bl, sizeof(buf) - bl, " cpl=%d/%d", (int)S.top->dbg_cpl, (int)mcpl);
                    if ((S.top->dbg_sys & 0xFFFF) != post.ldtr.sel || (S.top->dbg_sys >> 16) != post.tr.sel)
                        bl += snprintf(buf + bl, sizeof(buf) - bl, " ldtr,tr=%04x,%04x/%04x,%04x", S.top->dbg_sys & 0xFFFF,
                                       S.top->dbg_sys >> 16, post.ldtr.sel, post.tr.sel);
                }
                if ((S.top->dbg_cr0 ^ post.creg0) & 0xE005002F)
                    bl += snprintf(buf + bl, sizeof(buf) - bl, " cr0=%08x/%08x", (uint32_t)S.top->dbg_cr0, post.creg0);
#if HAS_FPU
                {   // x87: final at a retire unless the unit still runs an instruction (early
                    // completion, the buffer): then compared at the first retire with the unit idle
                    // (or once halted), against the reference after that retire
                    ref_fpu_t df;
                    ref_get_fpu(&fp_m);
                    fp_tr = (fp_pend && fp_tr) || (!inj && x87_trans(ib));   // (any transcendental since the last compare)
                    if (S.fpu_busy()) {
                        fp_pend = true; fp_ins = ins;
                        memcpy(fp_ib, ib, 8);
                    } else {
                        fp_pend = false;
                        dut_fpu(S.top, df); df.ferr_n = S.fe_n;
                        bl = x87_diff(df, fp_m, fp_tr, buf, bl, sizeof(buf));
                    }
                }
#endif
                // (with AC, ID, RF)
                uint32_t fm = 0x257FD5 & ~um;
                uint32_t mdr[8];
                ref_get_dr(mdr);
                if (S.top->dbg_dr6 != mdr[6] || S.top->dbg_dr7 != mdr[7])
                    bl += snprintf(buf + bl, sizeof(buf) - bl, " dr6,7=%08x,%08x/%08x,%08x", (uint32_t)S.top->dbg_dr6,
                                   (uint32_t)S.top->dbg_dr7, mdr[6], mdr[7]);
                if ((post.eflags & fm) != (dfl & fm))
                    bl += snprintf(buf + bl, sizeof(buf) - bl, " fl=%06x/%06x", dfl & fm, post.eflags & fm);
                if (um) ref_set_flags(um, dfl);
                // stores: every DUT byte must be in the oldest unmatched model group
                while (!S.dq.empty() && !rq.empty()) {
                    auto d = S.dq.front();
                    long g = rq.front().grp;
                    auto it = rq.begin();
                    for (; it != rq.end() && it->grp == g; ++it) if (it->addr == d.first) break;
                    if (it == rq.end() || it->grp != g) {
                        auto lt = loose.find(d.first);
                        if (lt != loose.end() && lt->second == d.second) { loose.erase(lt); S.dq.pop_front(); continue; }
                        // the DUT's prefetch set the accessed bit of a code page (10-1F, or 20 just
                        // after the code) the model has not fetched from yet (an interrupt came first,
                        // or the prefetch ran past the instruction's page): the PTE as the model has it
                        // with A set; the model takes it over (it would set A itself later)
                        // (any page tables: the PTE of the page of the instruction or the next one)
                        auto cpte = [&](uint32_t a) {
                            if (!(pre.creg0 >> 31)) return false;
                            const uint32_t l[2] = {pre.seg[REF_CS].base + pre.eip, post.seg[REF_CS].base + post.eip};
                            for (uint32_t x : l)
                                for (uint32_t pg = x >> 12; pg <= (x >> 12) + 1; pg++)
                                    if ((a & ~3u) == rst_pte(pre.creg3, pg & 0xFFFFF)) return true;
                            return false;
                        };
                        if (((rpg && d.first >= 0x8E000 + 0x10 * 4 && d.first < 0x8E000 + 0x21 * 4) ||
                             (rst && d.first >= cpte_lo && d.first < cpte_hi) || cpte(d.first)) &&
                            d.second == (rram[d.first] | ((d.first & 3) ? 0 : 0x20))) {
                            rram[d.first] = d.second; S.dq.pop_front(); continue;
                        }
                        bl += snprintf(buf + bl, sizeof(buf) - bl, " st[%05x]=%02x/none", d.first, d.second);
                        S.dq.pop_front();
                        if (bl > 400) break;
                        continue;
                    }
                    // the FLAGS image of a trap (TF) taken after the instruction: its undefined flags
                    if (um && inj && it->val != d.second) {
                        // (at ESP + 8, or ESP + 12 after an error code: 32-bit frames; through the
                        //  handler's SS base, a 16-bit stack's wrap and the page tables)
                        const bool ssb = (post.seg[REF_SS].attr >> 10) & 1;
                        auto fr = [&](uint32_t o) {
                            const uint32_t e = ssb ? post.gpr[4] + o : (post.gpr[4] + o) & 0xFFFF;
                            return ref_phys(post.seg[REF_SS].base + e) & 0xFFFFFF;
                        };
                        uint32_t k = (d.first - fr(8)) & 0xFFFFFF;
                        if (k >= 2) { k = (d.first - fr(12)) & 0xFFFFFF; }
                        if (k < 2 && !((it->val ^ d.second) & ~(um >> (8 * k)) & 0xFF)) { it->val = d.second; rram[it->addr] = d.second; }
                    }
                    if (it->val != d.second && bl < 400)
                        bl += snprintf(buf + bl, sizeof(buf) - bl, " st[%05x]=%02x/%02x", d.first, d.second, it->val);
                    rq.erase(it);
                    S.dq.pop_front();
                }
                // stores of instructions older than the previous one must all have left W
                while (!rq.empty() && rq.front().grp < ins - 1) {
                    if (bl < 400) bl += snprintf(buf + bl, sizeof(buf) - bl, " st[%05x]=none/%02x", rq.front().addr, rq.front().val);
                    rq.pop_front();
                }
                while (!dut_o.empty() && !ref_o.empty()) {
                    if (dut_o.front() != ref_o.front() && bl < 400)
                        bl += snprintf(buf + bl, sizeof(buf) - bl, " out[%03x]=%02x/[%03x]=%02x", dut_o.front().first,
                                       dut_o.front().second, ref_o.front().first, ref_o.front().second);
                    dut_o.pop_front(); ref_o.pop_front();
                }
                static bool shx_u_prev = false;
                // a 16-bit SHLD / SHRD by 17-31 (in a random program reached mid-instruction, e.g. through
                // a return address the program overwrote): the result is undefined (Tetrium gives the
                // Pentium pattern, 86Box another); the run stops there and counts as passed
                // (its store is compared at the next retire: also right after one, e.g. an interrupt)
                bool shx_u = false;
                if (rprog && ins_stepped) {
                    int o = 0, p66 = 0;
                    while (o < 13 && (ib[o] == 0x26 || ib[o] == 0x2E || ib[o] == 0x36 || ib[o] == 0x3E || ib[o] == 0xF2 ||
                                      ib[o] == 0xF3 || ib[o] == 0xF0 || (ib[o] >= 0x64 && ib[o] <= 0x67))) { p66 ^= (ib[o] == 0x66); o++; }
                    const int csd = (pre.seg[REF_CS].attr >> 10) & 1;
                    if (!(csd ^ p66) && ib[o] == 0x0F && (ib[o + 1] & 0xF6) == 0xA4) {
                        const uint32_t nip = inj ? odip : dip;   // (injected: a trap after it, dip = the handler)
                        const int cnt = (ib[o + 1] & 1) ? (pre.gpr[1] & 31) : (ib[(nip - pre.eip - 1) & 15] & 31);
                        shx_u = cnt > 16;
                    }
                }
                if (bl && rprog && (shx_u || shx_u_prev)) { ustop = true; done = true; bl = 0; }
                if (bl && smc_hit) { smcstop = true; done = true; bl = 0; dut_o.clear(); ref_o.clear(); }
                // paging with CR0.NW = 1 (random code wrote CR0): write hits stay in the cache and
                // the walker reads memory, a known difference (README); the run stops there, passed
                if (rprog && !bl && ((post.creg0 & 0xA0000000u) == 0xA0000000u)) { nwstop = true; done = true; }
                // A20 masked (port 92h) in protected mode: undefined on the 486 (datasheet, A20M#:
                // "should be asserted only when the processor is in real mode"; an asynchronous
                // input), e.g. a REP OUTSB to 92h that the model runs one iteration at a time
                // and fetches again through the new mask: the run stops there, passed
                if (rprog && !ref_a20 && ((pre.creg0 | post.creg0) & 1)) { a20stop = true; done = true; bl = 0; dut_o.clear(); ref_o.clear(); }
                shx_u_prev = shx_u;
                if (bl) {
                    nmis++;
                    int oi = 0;
                    while (oi < 14 && (ib[oi] == 0x26 || ib[oi] == 0x2E || ib[oi] == 0x36 || ib[oi] == 0x3E || ib[oi] == 0xF2 || ib[oi] == 0xF3 ||
                                       ib[oi] == 0xF0 || (ib[oi] >= 0x64 && ib[oi] <= 0x67))) oi++;
                    hist[ib[oi]]++;
                    if (!first[0])
                        snprintf(first, sizeof(first), "insn %ld at %04x:%04x [%02x %02x %02x %02x %02x %02x %02x %02x]%s%.400s", ins,
                                 pre.seg[REF_CS].sel, pre.eip & 0xFFFF, ib[0], ib[1], ib[2], ib[3], ib[4], ib[5], ib[6], ib[7],
                                 inj ? " (injected)" : "", buf);
                    if (getenv("LOCKPRE")) {
                        printf("  pre:");
                        for (int k = 0; k < 8; k++) printf(" %s=%08x", GN[k], pre.gpr[k]);
                        for (int k = 0; k < 6; k++) printf(" %s=%04x", SN[k], pre.seg[k].sel);
                        printf(" fl=%04x cs.base=%08x cr2 after=%08x\n", pre.eflags & 0xFFFF, pre.seg[REF_CS].base, post.creg2);
                    }
                    if (getenv("LOCKDBG")) {
                        printf("  pre: ax=%04x cx=%04x dx=%04x bx=%04x sp=%04x bp=%04x si=%04x di=%04x ds=%04x es=%04x ss=%04x fl=%04x\n",
                               pre.gpr[0] & 0xFFFF, pre.gpr[1] & 0xFFFF, pre.gpr[2] & 0xFFFF, pre.gpr[3] & 0xFFFF, pre.gpr[4] & 0xFFFF,
                               pre.gpr[5] & 0xFFFF, pre.gpr[6] & 0xFFFF, pre.gpr[7] & 0xFFFF, pre.seg[REF_DS].sel, pre.seg[REF_ES].sel,
                               pre.seg[REF_SS].sel, pre.eflags & 0xFFFF);
                        uint32_t wa = strtoul(getenv("LOCKDBG"), nullptr, 16);
                        printf("  mem[%05x]: dut=%02x ref=%02x  cyc=%ld\n", wa, mem[wa & 0xFFFFF], rram[wa & 0xFFFFF], S.cyc);
                    }
                    if (!lock_resync) break;
                    // resynchronise the model to the DUT
                    for (int k = 0; k < 8; k++) post.gpr[k] = dg[k];
                    for (int k = 0; k < 6; k++) post.seg[k].sel = dsg[k];
                    post.eip = dip; post.eflags = dfl;
                    ref_set(&post, 1);
                    // (memory: the model's copy of the bytes the DUT stored)
                    for (auto &w : rq) rram[w.addr] = mem[w.addr];
                    rq.clear();
                    ref_wlog_clear();
                }
            }
        }
        if (S.top->halted && S.top->idle && S.bus.pend.empty()) {
            // shutdown (a fault while delivering #DF): the faulting instruction never retires;
            // the model steps it once (its fault and delivery attempts end in a reset), the
            // stores of the delivery attempts are checked by the final memory image
            if (S.top->shutdown && !shut_done) {
                shut_done = true;
                // (an NMI / INTR taken and not yet given to the model: the shutdown is its
                //  delivery's; else the faulting instruction's)
                int r;
                if (S.nmi_seen)       { S.nmi_seen = false;  ref_step_rep_partial(S.nmi_ecx);  r = ref_deliver_step(1); }
                else if (S.inta_seen) { S.inta_seen = false; ref_step_rep_partial(S.inta_ecx); r = ref_deliver_step(0); }
                else                  r = ref_step();
                ref_wlog_clear();
                S.dq.clear();
                rq.clear();
                if (!(r & REF_STEP_RESET)) {
                    if (!nmis) snprintf(first, sizeof first, "shutdown at %08x: the model did not shut down", dip_last);
                    nmis++;
                } else if (ins == shut_ins) {
                    done = true;       // (an NMI / INTR left it and its delivery shut down again: in both, for good)
                }
                shut_ins = ins;
            }
            // (with LOCKNMI an NMI wakes a HLT, with -i INTR (IF set): done once halted for two
            //  NMI / INTR periods)
            if (++idle > std::max(2L, 2 * std::max((long)S.nmi_per, (long)S.irq_per))) done = true;
        } else if (S.nmi_per || S.irq_per) { idle = 0; shut_done = false; }
        // (not between an instruction and its held trap / MOV / POP SS pair: the model steps them together)
        if (rprog && ins >= (long)nret && !trap_pending && !ss_pending) done = true;
    }
    // final memory image (a random program is stopped mid-flight: its stores were compared above)
    long md = 0; uint32_t ma = 0;
    // LOCKMEMIGN=addr:len (hex): bytes the model cannot know (CR0.NW write hits kept in the cache)
    uint32_t iga = 0, ign = 0;
    if (const char *ig = getenv("LOCKMEMIGN")) sscanf(ig, "%x:%x", &iga, &ign);
    if (done && !rprog && (lock_resync || !nmis))
        for (uint32_t a = 0; a < (1u << 20); a++)
            if (mem[a] != rram[a] && !(a >= iga && a < iga + ign)) {
                if (!md) ma = a;
                md++;
                static const bool lmd = getenv("LOCKMEMDIFF") != nullptr;   // list them
                if (lmd && md <= 200) printf("  mem[%05x] dut=%02x ref=%02x\n", a, mem[a], rram[a]);
            }
    S.lock = false; S.irq_per = 0;
    if (lock_rom) {
        io_rec = false;
        std::string posts, txt;
        int last = -1;
        for (auto &w : io_log) {
            if (w.first == 0x190 && w.second != last) {
                char b[8]; snprintf(b, sizeof b, " %02X", w.second); posts += b; last = w.second;
            }
            if (w.first == 0xE9) txt += (char)w.second;
        }
        if (FILE *o = fopen((fn + ".out").c_str(), "wb")) { fwrite(txt.data(), 1, txt.size(), o); fclose(o); }
        printf("%-12s POST%s (last %02X)\n", name.c_str(), posts.c_str(), last & 0xFF);
    }
    if (const char *dp = getenv("LOCKDUMP")) {           // LOCKDUMP=addr:len (hex): DUT dwords at the end
        uint32_t da = 0, dn = 0;
        if (sscanf(dp, "%x:%x", &da, &dn) == 2)
            for (uint32_t k = 0; k < dn; k += 4)
                printf("%s  [%06x] %08x%s", k % 32 ? "" : "\n", da + k,
                       mem[da + k] | mem[da + k + 1] << 8 | mem[da + k + 2] << 16 | (uint32_t)mem[da + k + 3] << 24, "");
        printf("\n");
    }
    if (done && (dut_o.size() != ref_o.size())) {       // OUT bytes left over on one side
        if (!first[0]) snprintf(first, sizeof(first), "OUT bytes: dut %zu more, ref %zu more (first dut [%03x]=%02x, ref [%03x]=%02x)",
                                dut_o.size(), ref_o.size(), dut_o.empty() ? 0 : dut_o.front().first, dut_o.empty() ? 0 : dut_o.front().second,
                                ref_o.empty() ? 0 : ref_o.front().first, ref_o.empty() ? 0 : ref_o.front().second);
        nmis++;
    }
    if (!nmis && done && !md)
        printf("%-12s LOCK OK insns=%ld cycles=%ld ipc=%.3f ref486=%llu%s\n", name.c_str(), ins, S.cyc, (double)ins / S.cyc,
               (unsigned long long)(ref_cycles() - ref_cyc0), (std::string(irq ? " irqs=" + std::to_string(S.n_inta) : "") + (S.nmi_per ? " nmis=" + std::to_string(S.n_nmi) : "") +
               (ustop ? " (stopped at an undefined 16-bit SHLD / SHRD)" : nwstop ? " (stopped at paging with CR0.NW = 1)" : smcstop ? " (stopped at code written since the last jump)" : a20stop ? " (stopped at A20 masked in protected mode)" : "")).c_str());
    else {
        printf("%-12s LOCK MISMATCH n=%ld%s first: %s", name.c_str(), nmis, done ? "" : (nmis ? "" : " TIMEOUT"), first);
    if (!done && !nmis) printf(" (insns=%ld cycles=%ld)\n", ins, S.cyc);
        if (md) printf(" mem: %ld bytes differ, first [%05x]=%02x/%02x", md, ma, mem[ma], rram[ma]);
        printf("\n");
        if (lock_resync) {
            printf("             by opcode:");
            for (int k = 0; k < 256; k++) if (hist[k]) printf(" %02X:%ld", k, hist[k]);
            printf("\n");
        }
    }
    fflush(stdout);
}

int main(int argc, char **argv) {
    // (lockstep: +fpser unless +nofpser, see tetrium_exec fp_trq)
    std::vector<char *> av(argv, argv + argc);
    static char fpser_arg[] = "+fpser";
    bool lk = false, nofs = false;
    for (int i = 1; i < argc; i++) {
        lk |= !strcmp(argv[i], "-k") || !strcmp(argv[i], "-kr") || !strcmp(argv[i], "-ks") || !strcmp(argv[i], "-rom");
        nofs |= !strcmp(argv[i], "+nofpser");
    }
    if (lk && !nofs) av.push_back(fpser_arg);
    Verilated::commandArgs((int)av.size(), av.data());
#ifdef UCOV
    atexit(ucov_dump);                   // (also $fatal / exit paths)
    signal(SIGTERM, ucov_sig); signal(SIGINT, ucov_sig);
#endif
#if VM_COVERAGE
    atexit(vcov_dump);                   // (exit paths; the model is never freed before them)
#endif
    std::vector<std::string> files;
    long irq = 0;
    int verbose = 0, maxn = 1 << 30, lat = 1, showf = 3, trace = 0, bmode = 0, check = 1, kmode = 0, rndbus = 0;
    long nover = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-v")) verbose = 1;
        else if (!strcmp(argv[i], "-b")) bmode = 1;
        else if (!strcmp(argv[i], "-k")) kmode = 1;
        else if (!strcmp(argv[i], "-kr")) { kmode = 1; lock_resync = 1; }
        else if (!strcmp(argv[i], "-ks")) { kmode = 1; lock_step = 1; }
        else if (!strcmp(argv[i], "-rom")) { kmode = 1; lock_rom = 1; }
        else if (!strcmp(argv[i], "-rb")) rndbus = 1;
        else if (!strcmp(argv[i], "-nocheck")) check = 0;
        else if (!strcmp(argv[i], "-n")) { maxn = atoi(argv[++i]); nover = maxn; }
        else if (!strcmp(argv[i], "-l")) lat = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-i")) irq = atol(argv[++i]);
        else if (!strcmp(argv[i], "-ipt")) ipt = fopen(argv[++i], "w");
        else if (!strcmp(argv[i], "-iptcs")) { ipt = fopen(argv[++i], "w"); ipt_cs = true; }
        else if (!strcmp(argv[i], "-s")) skipn = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-con")) showcon = 1;
        else if (!strcmp(argv[i], "-f")) showf = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-t")) trace = 1;
        else if (argv[i][0] != '+') files.push_back(argv[i]);
    }
    Sim S;
    S.top = new Vtetrium_core;
#ifdef TRACE
    if (getenv("WAVE")) {
        Verilated::traceEverOn(true);
        tfp = new VerilatedFstC;
        S.top->trace(tfp, 99);
        tfp->open(getenv("WAVE"));
        tstart = getenv("WSTART") ? atol(getenv("WSTART")) : 0;
        tlen = getenv("WLEN") ? atol(getenv("WLEN")) : 100000;
    }
#endif
    S.bus.lat = lat;
    S.trace = trace;
    long tp = 0, tt = 0;
    for (auto &fn : files) {
        if (kmode) { lock_nret = nover; run_lock(S, fn, lat, rndbus, irq); }
        else if (bmode) run_bench(S, fn, lat, check, irq, rndbus);
        else {
            // SingleStepTests/80386 files (tests/conv386.py)
            char mg[4] = {0}; FILE *tf = fopen(fn.c_str(), "rb");
            if (tf) { if (fread(mg, 1, 4, tf) != 4) mg[0] = 0; fclose(tf); }
            if (!memcmp(mg, "T386", 4)) run_t386(S, fn, verbose, maxn, showf, tp, tt);
            else printf("%s LOADERR\n", fn.c_str());
        }
    }
    if (!bmode && !kmode && files.size() > 1) printf("TOTAL %ld/%ld\n", tp, tt);
#ifdef TRACE
    if (tfp) tfp->close();
#endif
#if VM_COVERAGE
    vcov_dump();                         // (the counters live in the model: before delete)
#endif
    delete S.top;
    return 0;
}
