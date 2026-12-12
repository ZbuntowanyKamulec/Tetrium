// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
// Unit test of rtl/tetrium_fpu.sv against x87vec vectors (86Box i486DX, softfloat x87).
// usage: Vtetrium_fpu vectors.txt [-v] [-c] [-b | -a]     (-c: cycles per instruction form, no stream delays;
// -b: an FNOP first, the command offered while it runs: taken in its last word's cycle; -a: an FNOP
// offered in the cycle after the command (buffered, or taken in the command's last word's cycle; not
// after stores and FLDENV / FRSTOR, as the integration))
// FSTENV / FSAVE / FLDENV / FRSTOR: the items streamed as the integration would (random st_ack /
// in_v delays), the memory image built from them (ucode/fpmodel.py env_layout).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include "Vtetrium_fpu.h"
#include "verilated.h"

static Vtetrium_fpu *t;
static long cyc = 0;
static void tick() {
    t->clk = 0; t->eval();
    t->clk = 1; t->eval();
    cyc++;
}
// bytes stored by an instruction (FSTSW AX: AX, in the vector's memory bytes)
static int store_bytes(uint8_t op, uint8_t modrm) {
    const int reg = (modrm >> 3) & 7;
    if (modrm >= 0xC0) return 2;                            // FSTSW AX
    if (op == 0xD9) return reg == 7 ? 2 : 4;
    if (op == 0xDD) return reg == 7 ? 2 : 8;
    if (op == 0xDF) return reg == 7 ? 8 : reg == 6 ? 10 : 2;   // FIST(P) m16, FISTP m64, FBSTP
    if (op == 0xDB) return reg == 7 ? 10 : 4;               // FIST(P) m32, FSTP m80
    return 10;
}
// the instruction stores (FST(P), FIST(P), FBSTP, FNSTCW / FNSTSW, FNSTENV / FNSAVE)
static bool is_store(uint8_t op, uint8_t modrm) {
    const int reg = (modrm >> 3) & 7;
    if (modrm >= 0xC0) return op == 0xDF && modrm == 0xE0;
    if (op == 0xD9) return reg == 2 || reg == 3 || reg >= 6;
    if (op == 0xDB || op == 0xDD || op == 0xDF) return (reg >= 1 && reg <= 3) || reg >= 6;
    return false;
}
// transcendentals: results within 1 ulp of 86Box's, C1 (rounded up) not compared (ucode/fpmodel.py check())
static bool is_trans(const char *n) {
    static const char *tn[] = {"f2xm1", "fyl2x", "fptan", "fpatan", "fyl2xp1", "fsincos", "fsin", "fcos"};
    for (const char *x : tn) if (!strcmp(n, x)) return true;
    return false;
}
static bool ulp1(uint32_t se, uint64_t sig, uint32_t se1, uint64_t sig1) {
    if ((se >> 15) != (se1 >> 15) || (se & 0x7FFF) == 0x7FFF || (se1 & 0x7FFF) == 0x7FFF) return false;
    auto o = [](uint32_t e, uint64_t s) -> __int128 {
        e &= 0x7FFF;
        return e == 0 ? (__int128)s : (__int128)(e - 1) * ((__int128)1 << 63) + s;
    };
    __int128 d = o(se, sig) - o(se1, sig1);
    return d == 1 || d == -1;
}
static void set80(VlWide<3> &w, uint16_t se, uint64_t sig) {
    w[0] = (uint32_t)sig; w[1] = (uint32_t)(sig >> 32); w[2] = se;
}
// FSTENV / FLDENV / FSAVE / FRSTOR: fields CW, SW, TW, ST(0) .. ST(7) (offset, bytes); returns the count
static int env_layout(uint8_t op, uint8_t modrm, bool op32, int *off, int *nb, bool *store) {
    const int reg = (modrm >> 3) & 7;
    if (modrm >= 0xC0 || (op != 0xD9 && op != 0xDD) || (reg != 4 && reg != 6)) return 0;
    const int w = op32 ? 4 : 2, rb = op32 ? 28 : 14;
    int n = 0;
    for (int k = 0; k < 3; k++) off[n] = k * w, nb[n++] = 2;
    if (op == 0xDD)
        for (int k = 0; k < 8; k++) off[n] = rb + 10 * k, nb[n++] = 10;
    *store = reg == 6;
    return n;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    const char *fn = nullptr;
    bool verbose = false, cycles = false, shownear = false, bufm = false, aftm = false;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-v")) verbose = true;
        else if (!strcmp(argv[i], "-c")) cycles = true;
        else if (!strcmp(argv[i], "-u")) shownear = true;      // (print the vectors 1 ulp from 86Box)
        else if (!strcmp(argv[i], "-b")) bufm = true;          // (an FNOP first)
        else if (!strcmp(argv[i], "-a")) aftm = true;          // (an FNOP after)
        else if (argv[i][0] != '+') fn = argv[i];
    }
    FILE *f = fn ? fopen(fn, "r") : nullptr;
    if (!f) { fprintf(stderr, "usage: Vtetrium_fpu vectors.txt\n"); return 2; }
    t = new Vtetrium_fpu;
    t->rst = 1; tick(); tick(); t->rst = 0;
    char line[2048];
    long n = 0, bad = 0;
    std::map<std::string, long> fails, near;
    std::map<std::string, std::vector<long>> cyl;
    while (fgets(line, sizeof line, f)) {
        if (strlen(line) < 10) continue;
        n++;
        char insn[24], mem0[256], mem1[256], name[64] = "";
        unsigned cw, sw0, e0, cw1, sw1, e1;
        unsigned se0[8], se1[8];
        unsigned long long sg0[8], sg1[8];
        char *p = line;
        int k;
        sscanf(p, "%23s %x %x %x%n", insn, &cw, &sw0, &e0, &k); p += k;
        for (int i = 0; i < 8; i++) { sscanf(p, " %x:%llx%n", &se0[i], &sg0[i], &k); p += k; }
        sscanf(p, " %255s | %x %x %x%n", mem0, &cw1, &sw1, &e1, &k); p += k;
        for (int i = 0; i < 8; i++) { sscanf(p, " %x:%llx%n", &se1[i], &sg1[i], &k); p += k; }
        sscanf(p, " %255s", mem1);
        if (char *h = strchr(line, '#')) { snprintf(name, sizeof name, "%s", h + 2); name[strcspn(name, "\n")] = 0; }
        uint8_t ib[12], m0[128] = {}, m1[128] = {};
        int il = (int)strlen(insn) / 2, ml = (int)strlen(mem0) / 2;
        for (int i = 0; i < il && i < 12; i++) sscanf(insn + 2 * i, "%2hhx", &ib[i]);
        if (ml > 128 || (int)strlen(mem1) / 2 != ml) { printf("bad line: %s", line); bad++; continue; }
        for (int i = 0; i < ml; i++) { sscanf(mem0 + 2 * i, "%2hhx", &m0[i]); sscanf(mem1 + 2 * i, "%2hhx", &m1[i]); }
        const bool op32 = ib[0] == 0x66;
        if (op32) memmove(ib, ib + 1, 11);
        int eoff[11], enb[11]; bool est = false;
        const int en = env_layout(ib[0], ib[1], op32, eoff, enb, &est);
        // FLDENV / FRSTOR items: SW, CW, ST(0) .. ST(7), TW
        std::vector<std::pair<uint64_t, uint16_t>> items;
        if (en && !est) {
            auto fld = [&](int k) {
                uint64_t lo = 0; uint16_t hi = 0;
                for (int i = 0; i < enb[k] && i < 8; i++) lo |= (uint64_t)m0[eoff[k] + i] << (8 * i);
                if (enb[k] == 10) hi = m0[eoff[k] + 8] | (m0[eoff[k] + 9] << 8);
                items.push_back({lo, hi});
            };
            fld(1); fld(0);
            for (int k = 3; k < en; k++) fld(k);
            fld(2);
        }
        // state (one idle cycle first: the last vector's RNDW writes its register a cycle after done)
        tick();
        for (int r = 0; r < 8; r++) {
            t->ld_rv = 1; t->ld_ri = r; set80(t->ld_rd, se0[r], sg0[r]); tick();
        }
        t->ld_rv = 0;
        t->nx_op = bufm ? 1 : ib[0] & 7; t->nx_modrm = bufm ? 0xD0 : ib[1]; t->nx_adv = 1;     // (the dispatch ROM is read ahead)
        t->ld_sv = 1; t->ld_cw = cw; t->ld_sw = sw0; t->ld_empty = e0; tick();
        t->ld_sv = 0;
        int dones = 0;
        if (bufm) {                     // -b: FNOP, the command offered while it runs (into the buffer)
            t->cmd_op = 1; t->cmd_modrm = 0xD0; set80(t->cmd_mem, 0, 0);
            t->nx_op = ib[0] & 7; t->nx_modrm = ib[1];
            t->cmd_v = 1; tick(); t->cmd_v = 0;
            if (!t->busy || t->full) { printf("FAIL -b: FNOP not running\n"); bad++; }
            dones -= 1;
            t->cmd_op = ib[0] & 7; t->cmd_modrm = ib[1];
            t->eval();
            if (!t->last) { printf("FAIL -b: FNOP not in its last word\n"); bad++; }
        }
        // command
        uint64_t lo = 0; uint16_t hi = 0;
        for (int i = 0; i < 8; i++) lo |= (uint64_t)m0[i] << (8 * i);
        hi = m0[8] | (m0[9] << 8);
        // (the integration's layout: m16 / m32 integers sign-extended to 32 bits in the high dword)
        {
            const int reg = (ib[1] >> 3) & 7, mr = ib[1] < 0xC0;
            if (mr && (ib[0] == 0xDE || (ib[0] == 0xDF && reg == 0)))
                lo = (uint64_t) (uint32_t) (int32_t) (int16_t) lo << 32, hi = 0;
            else if (mr && (ib[0] == 0xDA || (ib[0] == 0xDB && reg == 0)))
                lo = lo << 32, hi = 0;
            else if (mr && ib[0] == 0xDF && reg == 5)
                hi = 0;
        }
        size_t ix = 0;
        int idly = 0;
        if (!items.empty()) lo = items[0].first, hi = items[0].second;
        t->cmd_op = ib[0] & 7; t->cmd_modrm = ib[1]; set80(t->cmd_mem, hi, lo);
        t->in_v = 0; t->st_ack = 0;
        const bool aft = aftm && items.empty() && !is_store(ib[0], ib[1]);
        if (aft) { t->nx_op = 1; t->nx_modrm = 0xD0; }      // (the FNOP's dispatch, read ahead)
        t->cmd_v = 1; tick(); t->cmd_v = 0;
        if (bufm && t->full) { printf("FAIL -b: buffered, not taken in the FNOP's last word\n"); bad++; }
        dones += t->done;
        if (aft) {                      // -a: FNOP offered now (buffered while the command runs)
            t->cmd_op = 1; t->cmd_modrm = 0xD0;
            t->cmd_v = 1; tick(); t->cmd_v = 0;
            t->cmd_op = ib[0] & 7; t->cmd_modrm = ib[1];
            dones += t->done;
        }
        long c0 = cyc, lim = cyc + 5000;
        std::vector<std::vector<uint8_t>> outs;
        // one cycle of the integration: an item while in_v (the next after in_ack), stores taken at st_ack
        auto cycle = [&]() {
            if (t->in_ack) {
                ix++;
                idly = cycles ? 0 : (rand() & 1) ? rand() % 6 : 0;
            }
            if (idly > 0) idly--;
            t->in_v = ix < items.size() && idly == 0;
            if (ix < items.size()) set80(t->cmd_mem, items[ix].second, items[ix].first);
            t->st_ack = t->st_v && (cycles || rand() % 3 == 0);
            if (t->st_ack) {
                std::vector<uint8_t> v(10);
                for (int i = 0; i < 10; i++) v[i] = (uint8_t)(t->st_d[i / 4] >> (8 * (i % 4)));
                outs.push_back(v);
            }
            tick();
            dones += t->done;
        };
        while (dones < 1 && cyc < lim) cycle();
        long c = cyc - c0 + 1;
        if (aft) while (dones < 2 && cyc < lim) cycle();
        while (t->st_v && cyc < lim) cycle();
        t->st_ack = 0; t->in_v = 0;
        // compare
        uint8_t mo[128]; memcpy(mo, m0, 128);
        bool bad_items = false;
        if (en && est) {                // FSTENV / FSAVE items: TW, CW, SW, ST(0) .. ST(7)
            memcpy(mo, m1, 128);
            for (int k = 0; k < en; k++) memset(mo + eoff[k], 0xA5, enb[k]);
            if ((int)outs.size() != en) bad_items = true;
            else
                for (int q = 0; q < en; q++) {
                    const int k = q == 0 ? 2 : q == 1 ? 0 : q == 2 ? 1 : q;
                    memcpy(mo + eoff[k], outs[q].data(), enb[k]);
                }
        } else if (en) {
            if (ix != items.size()) bad_items = true;
            if (!outs.empty()) bad_items = true;
        } else if (outs.size() > 1) bad_items = true;
        else if (!outs.empty())
            memcpy(mo, outs[0].data(), store_bytes(ib[0], ib[1]));
        char buf[1024]; int bl = 0; buf[0] = 0;
        if (cyc >= lim) bl += snprintf(buf + bl, sizeof buf - bl, " TIMEOUT");
        if (t->o_cw != cw1) bl += snprintf(buf + bl, sizeof buf - bl, " cw=%04x/%04x", t->o_cw, cw1);
        const bool tr = is_trans(name);
        const unsigned swm = tr ? 0xFDFF : 0xFFFF;
        if ((t->o_sw & swm) != (sw1 & swm)) bl += snprintf(buf + bl, sizeof buf - bl, " sw=%04x/%04x", t->o_sw, sw1);
        if (t->o_empty != e1) bl += snprintf(buf + bl, sizeof buf - bl, " empty=%02x/%02x", t->o_empty, e1);
        for (int r = 0; r < 8; r++) {
            if ((e1 >> r) & 1) continue;
            const int b = r * 80;
            uint64_t sig = 0; uint32_t se = 0;
            for (int q = 0; q < 64; q++) sig |= (uint64_t)((t->dbg_rf[(b + q) >> 5] >> ((b + q) & 31)) & 1) << q;
            for (int q = 0; q < 16; q++) se |= ((t->dbg_rf[(b + 64 + q) >> 5] >> ((b + 64 + q) & 31)) & 1) << q;
            if ((se != se1[r] || sig != sg1[r]) && tr && ulp1(se, sig, se1[r], sg1[r])) {
                near[name]++;
                if (shownear) printf("NEAR %s", line);
                continue;
            }
            if (se != se1[r] || sig != sg1[r])
                bl += snprintf(buf + bl, sizeof buf - bl, " R%d=%04x:%016llx/%04x:%016llx", r, se,
                               (unsigned long long)sig, se1[r], sg1[r]);
        }
        if (memcmp(mo, m1, ml)) bl += snprintf(buf + bl, sizeof buf - bl, " mem differs");
        if (bad_items) bl += snprintf(buf + bl, sizeof buf - bl, " items in %zu/%zu out %zu", ix, items.size(), outs.size());
        cyl[name].push_back(c);
        if (bl) {
            bad++; fails[name]++;
            if (verbose || bad <= 20) printf("FAIL %-16s%s\n     %s", name, buf, line);
            if (cyc >= lim) { t->rst = 1; tick(); t->rst = 0; }
        }
    }
    printf("%ld vectors, %ld failed\n", n, bad);
    if (!near.empty()) {
        printf("  (results 1 ulp from 86Box:");
        for (auto &e : near) printf(" %s %ld", e.first.c_str(), e.second);
        printf(")\n");
    }
    for (auto &e : fails) printf("  %-16s %ld\n", e.first.c_str(), e.second);
    if (cycles)
        for (auto &e : cyl) {
            long mn = 1 << 30, mx = 0, s = 0;
            for (long v : e.second) { mn = v < mn ? v : mn; mx = v > mx ? v : mx; s += v; }
            printf("  %-16s cycles min %ld max %ld avg %.1f\n", e.first.c_str(), mn, mx, (double)s / e.second.size());
        }
    delete t;
    return bad ? 1 : 0;
}
