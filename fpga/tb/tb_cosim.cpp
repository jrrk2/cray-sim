// Lock-step co-simulation of the RTL CPU (SIM_COMPAT=1) against the C++ simulator's SoftCpu_c.
//
// Each test builds a memory image with two random programs (contexts A and B) that exchange
// with each other whenever one exits, faults or is interrupted. Both models then run slot by
// slot (one instruction, exchange or idle tick each) and the complete architectural state is
// compared after every slot: P, A, S, B, T, V, VL, VM, XA, IBA/ILA/DBA/DLA, mode, flags,
// cluster, programmable clock, the cluster's shared registers, the RTC and (periodically)
// all of memory.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <sstream>
#include <string>
#include <deque>
#include <iostream>
#include "rtl_driver.h"
#include "golden.h"
#include "xmp_asm.h"

using xmp::Program;

struct Rng {
    std::mt19937_64 g;
    explicit Rng(uint64_t s) : g(s) {}
    uint64_t u() { return g(); }
    uint32_t below(uint32_t n) { return uint32_t(g() % n); }
    bool chance(double p) { return std::uniform_real_distribution<double>(0, 1)(g) < p; }
    uint64_t fp(int spread = 40) {     // normalised Cray float near 1.0
        uint64_t sign = (u() & 1) << 63;
        uint64_t e = uint64_t(040001 + int(below(2 * spread + 1)) - spread);
        return sign | (e << 48) | (u() & 0xFFFFFFFFFFFFull) | (1ull << 47);
    }
};

// memory map (words)
constexpr uint32_t kEpA      = 0;        // deadstart exchange packet (context A)
constexpr uint32_t kEpB      = 16;       // XA = 1: context B, then the swap area
constexpr uint32_t kCodeA    = 0x0400;   // instruction base of A
constexpr uint32_t kCodeB    = 0x1000;   // instruction base of B
constexpr uint32_t kCodeLen  = 0x0800;   // words reserved per program
constexpr uint32_t kDataA    = 0x4000;
constexpr uint32_t kDataB    = 0x6000;
constexpr uint32_t kDataLen  = 0x1000;

// ------------------------------------------------------------------------------------------
// random program generator
// ------------------------------------------------------------------------------------------
struct GenCfg { bool monitor; uint32_t data_len; uint32_t code_parcels; uint32_t data_limit; };

static void gen_program(Program &pr, Rng &r, const GenCfg &c) {
    auto areg = [&]() { return r.below(8); };
    auto addr = [&]() {
        if (r.chance(0.05)) return uint32_t(c.data_limit - 4 + r.below(8));   // straddle the data limit
        return r.chance(0.9) ? r.below(c.data_len) : r.below(0x400000);
    };
    auto target = [&]() { return r.below(c.code_parcels); };
    // A monitor-mode program usually starts the programmable clock, so that its interrupt
    // fires once the user context runs (it is masked in monitor mode).
    if (c.monitor && r.chance(0.7)) {
        pr.S_imm(1, 1 + r.below(60));
        pr.op(001, 4, 1, 4);                     // PCI S1
        pr.op(001, 4, 0, 6);                     // ECI
    }
    while (pr.pc() + 4 < c.code_parcels) {
        unsigned i = r.below(8), j = r.below(8), k = r.below(8), jk = r.below(64);
        switch (r.below(40)) {
        // ---- address registers
        case 0: pr.A_imm(i, r.chance(0.7) ? addr() : uint32_t(r.u())); break;
        case 1: pr.opjkm(021, i, uint32_t(r.u())); break;
        case 2: pr.opjk(022, i, jk); break;
        case 3: pr.op(023, i, j, r.below(2)); break;
        case 4: pr.opjk(024 + r.below(2), i, jk); break;
        case 5: { static const unsigned ks[] = {0, 1, 7}; pr.op(026, i, j, ks[r.below(3)]); } break;
        case 6: pr.op(027, i, j, r.chance(0.5) ? 0 : 7); break;
        case 7: pr.op(030 + r.below(3), i, j, k); break;
        // ---- scalar registers
        case 8: pr.opjkm(040 + r.below(2), i, uint32_t(r.u())); break;
        case 9: pr.opjk(042 + r.below(2), i, jk); break;
        case 10: pr.op(044 + r.below(6), i, j, k); break;
        case 11: pr.opjk(052 + r.below(4), i, jk); break;
        case 12: pr.op(056 + r.below(2), i, j, k); break;
        case 13: pr.op(060 + r.below(2), i, j, k); break;
        case 14: pr.op(071, i, r.below(8), k); break;
        case 15: pr.opjk(074 + r.below(2), i, jk); break;
        case 16: { static const unsigned ks[] = {0, 2, 3}; pr.op(072, i, j, ks[r.below(3)]); } break;
        case 17: { unsigned kk = r.below(4);                          // 073: VM, SR/perf, SM, ST
                   static const unsigned js[] = {0, 1, 2, 3, 5, 6};
                   pr.op(073, i, kk == 1 ? js[r.below(6)] : j, kk); } break;
        // ---- floating point (operands from FP constants, memory or earlier results)
        case 18: case 19: pr.op(062 + r.below(6), i, j, k); break;
        case 20: pr.op(070, i, j, r.chance(0.9) ? 0 : k); break;
        // ---- scalar memory
        case 21: case 22: {
            unsigned h = r.below(8);
            if (h && r.chance(0.7)) pr.A_imm(h, addr());
            uint32_t ofs = r.chance(0.8) ? r.below(64) : uint32_t(r.u());
            pr.opjkm(0100 + 010 * r.below(4) + h, i, ofs & 0x3FFFFF);
        } break;
        // ---- block transfers
        case 23: {
            if (r.chance(0.8)) pr.A_imm(0, addr());
            if (i && r.chance(0.8)) pr.opjk(022, i, r.below(64));
            pr.opjk(034 + r.below(4), i, jk);
        } break;
        // ---- branches
        case 24: pr.opijkm(010 + r.below(8), r.chance(0.85) ? target() : uint32_t(r.u() & 0x1FFFFFF)); break;
        case 25: if (r.chance(0.3)) pr.opijkm(006, target()); else pr.opijkm(007, target()); break;
        case 26: if (r.chance(0.5)) { pr.A_imm(i, target()); pr.opjk(025, i, jk); } pr.opjk(005, 0, jk); break;
        // ---- vector length / mask
        case 27: { unsigned kk = r.below(8); if (kk && r.chance(0.6)) pr.A_imm(kk, r.below(70)); pr.VL_A(kk); } break;
        case 28: pr.op(003, 0, j, 0); break;
        // ---- vector register operations
        case 29: case 30: pr.op(0140 + r.below(16), i, j, k); break;
        case 31: case 32: pr.op(0160 + r.below(14), i, j, k); break;
        case 33: pr.op(0174 + r.below(2), i, j, k); break;
        case 34: { unsigned kk = r.below(8); if (kk && r.chance(0.6)) pr.A_imm(kk, r.below(80)); pr.op(076 + r.below(2), i, j, kk); } break;
        // ---- vector memory
        case 35: {
            if (r.chance(0.8)) pr.A_imm(0, addr());
            if (k && r.chance(0.8)) pr.A_imm(k, r.chance(0.8) ? r.below(8) : uint32_t(r.u()));
            if (r.chance(0.5)) pr.op(0176, i, r.below(3), k);
            else               pr.op(0177, r.below(3), j, k);
        } break;
        // ---- mode control, semaphores, exits
        case 36: { unsigned ii = 1 + r.below(7); pr.opjk(002, ii, r.chance(0.9) ? 0 : jk); } break;
        case 37: { static const unsigned is[] = {4, 6, 7}; pr.opjk(003, is[r.below(3)], r.below(32)); } break;
        case 38: if (r.chance(0.6)) pr.exit_normal(); else pr.op(000, 0, 0, 0); break;
        // ---- monitor operations (no-ops in user mode)
        case 39: {
            switch (r.below(c.monitor ? 5 : 6)) {
                case 0: pr.op(001, 2, j, r.below(2)); break;                        // CI / MC
                case 1: { static const unsigned ks[] = {0, 2, 5, 5, 6, 7}; pr.op(001, 4, j, ks[r.below(6)]); } break;
                case 2: pr.S_imm(j ? j : 1, r.below(40)); pr.op(001, 4, j ? j : 1, 4); break; // PCI Sj
                case 3: pr.op(001, 4, r.below(2), 3); break;                        // CLN 0/1
                case 4: pr.op(001, 5, r.below(4), r.below(2)); break;               // SPM / maintenance
                default: pr.op(033, i, 0, k); break;                                 // Ai CI
            }
        } break;
        }
    }
    pr.exit_normal();
    while (pr.pc() < c.code_parcels) pr.jump(0);
}

// ------------------------------------------------------------------------------------------
// state comparison
// ------------------------------------------------------------------------------------------
static std::string compare(Rtl &r, GoldenCpu &g, GoldenMainframe &gm) {
    std::ostringstream o;
    const auto &s = g.State();
    auto chk = [&](const char *name, int idx, uint64_t rtl, uint64_t gold) {
        if (rtl != gold) {
            o << "  " << name;
            if (idx >= 0) o << idx;
            o << ": rtl=" << std::hex << rtl << " golden=" << gold << std::dec << "\n";
        }
    };
    chk("P", -1, r.P(), s.ProgramAddress & 0xFFFFFF);
    for (int n = 0; n < 8; ++n) chk("A", n, r.A(n), s.A[n] & 0xFFFFFF);
    for (int n = 0; n < 8; ++n) chk("S", n, r.S(n), s.S[n]);
    for (int n = 0; n < 64; ++n) chk("B", n, r.B(n), s.B[n] & 0xFFFFFF);
    for (int n = 0; n < 64; ++n) chk("T", n, r.T(n), s.T[n]);
    for (int v = 0; v < 8; ++v) for (int e = 0; e < 64; ++e) {
        if (r.V(v, e) != s.V[v][e]) { chk("V", v * 100 + e, r.V(v, e), s.V[v][e]); }
    }
    chk("VL", -1, r.VL(), s.VL);
    chk("VM", -1, r.VM(), s.VM);
    chk("XA", -1, r.XA(), s.ExchangePacketAddress);
    chk("IBA", -1, r.IBA(), s.InstBaseAddr);
    chk("ILA", -1, r.ILA(), s.InstLimitAddr);
    chk("DBA", -1, r.DBA(), s.DataBaseAddr);
    chk("DLA", -1, r.DLA(), s.DataLimitAddr);
    chk("MODE", -1, r.Mode(), s.Mode.GetRawValue());
    chk("FLAGS", -1, r.Flags(), s.Flags.Get());
    chk("CLUSTER", -1, r.Cluster(), s.Cluster);
    chk("PS", -1, r.PS(), s.XmpProgramState);
    chk("EAM", -1, r.EAM(), s.XmpEnhancedAddressingMode);
    chk("VNU", -1, r.VNU(), s.VectorNotUsed);
    chk("ESVL", -1, r.ESVL(), s.EnableSecondVectorLogical);
    chk("PCI_LIMIT", -1, r.PciLimit(), s.PeriodicInterruptLimit);
    chk("PCI_COUNT", -1, r.PciCount(), s.PeriodicInterruptCountDown);
    chk("PCI_EN", -1, r.PciEn(), s.PeriodicInterruptEnabled);
    chk("IN_RESET", -1, r.InReset(), g.InReset());
    chk("TS_BLOCKED", -1, r.TsBlocked(), s.TestAndSetBlocked);
    chk("RTC", -1, r.rtc, gm.GetRealTimeClock());
    auto &cl = gm.GetCluster(0);
    for (int n = 0; n < 8; ++n) chk("SB", n, r.SB(1, n), cl.SB[n] & 0xFFFFFF);
    for (int n = 0; n < 8; ++n) chk("ST", n, r.ST(1, n), cl.ST[n]);
    uint32_t sm = 0;
    for (int n = 0; n < 32; ++n) if (cl.SM[n].load()) sm |= 1u << n;
    chk("SM", -1, r.SM(1), sm);
    return o.str();
}

static std::string compare_mem(Rtl &r, GoldenMainframe &gm) {
    std::ostringstream o;
    int shown = 0;
    for (size_t w = 0; w < kMemWords; ++w) {
        uint64_t gv = gm.ReadWord(w);
        if (r.mem[w] != gv) {
            if (shown++ < 8) o << "  MEM[" << std::hex << w << "]: rtl=" << r.mem[w] << " golden=" << gv << std::dec << "\n";
        }
    }
    if (shown > 8) o << "  ... " << shown << " memory words differ\n";
    return o.str();
}

// ------------------------------------------------------------------------------------------
// one test
// ------------------------------------------------------------------------------------------
struct Stats { uint64_t slots = 0, insts = 0, xchg = 0, cycles = 0, golden_aborts = 0; uint64_t op_hist[128] = {0}; };

static bool run_test(uint64_t seed, unsigned n_slots, Stats &st, bool verbose) {
    Rng r(seed);
    Rtl rtl;
    GoldenMainframe gm(kMemWords);
    GoldenCpu gc(gm);
    std::vector<uint64_t> &m = rtl.mem;

    // data areas: a mix of floats, small integers (addresses, counts) and random words
    for (uint32_t base : {kDataA, kDataB})
        for (uint32_t w = 0; w < kDataLen; ++w) {
            switch (r.below(4)) {
                case 0: case 1: m[base + w] = r.fp(r.chance(0.1) ? 0x2000 : 40); break;
                case 2: m[base + w] = r.below(kDataLen); break;
                default: m[base + w] = r.u(); break;
            }
        }

    // two contexts
    for (int ctx = 0; ctx < 2; ++ctx) {
        EP ep;
        uint32_t code = ctx ? kCodeB : kCodeA, data = ctx ? kDataB : kDataA;
        bool monitor = ctx == 1 && r.chance(0.4);
        ep.iba = code;
        ep.ila = r.chance(0.8) ? code + kCodeLen : code + 32 * (1 + r.below(kCodeLen / 32));  // sometimes short: program range errors
        ep.dba = data;
        ep.dla = r.chance(0.8) ? data + kDataLen : data + 32 * r.below(kDataLen / 32);
        GenCfg cfg{monitor, kDataLen, 4 * kCodeLen - 64, ep.dla - ep.dba};
        Program pr;
        gen_program(pr, r, cfg);
        load_program(m, code, pr.parcels);
        // usually start at the top; sometimes just below the instruction limit (program range error)
        ep.p = r.chance(0.15) ? (4 * (ep.ila - ep.iba) - 1 - r.below(12)) : 0;
        ep.mode = (monitor ? MD_MM : 0) | (r.chance(0.3) ? MD_ORE : 0) | (r.chance(0.3) ? MD_FPE : 0) |
                  (r.chance(0.2) ? MD_IMM : 0) | (r.chance(0.2) ? MD_BDM : 0) | (r.chance(0.2) ? MD_CME : 0) |
                  (r.chance(0.1) ? MD_SEI : 0);
        ep.xa = 1;
        ep.vl = r.below(65);
        ep.cluster = r.chance(0.7) ? 1 : 0;
        ep.ps = r.chance(0.5); ep.eam = r.chance(0.5); ep.esvl = r.chance(0.5);
        ep.flags = r.below(2048);                                // ignored on load
        for (int n = 0; n < 8; ++n) { ep.a[n] = r.chance(0.7) ? r.below(kDataLen) : uint32_t(r.u()); ep.s[n] = r.chance(0.5) ? r.fp() : r.u(); }
        ep.write(m, ctx ? kEpB : kEpA);
    }
    for (size_t w = 0; w < kMemWords; ++w) gm.WriteWord(w, m[w]);

    // deadstart both
    rtl.top->deadstart = 1;
    gc.Start();
    std::streambuf *cout_buf = std::cout.rdbuf();
    std::ostringstream sink;

    std::deque<std::string> trace;
    for (unsigned n = 0; n < n_slots; ++n) {
        // occasionally raise an external interrupt in both models before the slot
        if (r.chance(0.004)) { rtl.top->io_int_in = 1; gc.SetIoInterrupt(); }
        if (r.chance(0.002)) { rtl.top->ipi_in = 1; gc.SetInterProcessorInterrupt(); }
        if (r.chance(0.001)) { rtl.top->deadlock_ext = 1; gc.SetDeadLockInterrupt(); }

        uint32_t p_before = rtl.P();
        int kind = rtl.slot();
        std::cout.rdbuf(sink.rdbuf());                            // the simulator prints to stdout
        std::string gerr;
        try { gc.Tick(); } catch (std::exception &e) { gerr = e.what(); }
        std::cout.rdbuf(cout_buf);
        sink.str("");

        char line[160];
        snprintf(line, sizeof line, "slot %u: kind %d P %06o -> %06o  parcels %06o %06o", n, kind, p_before, rtl.P(),
                 rtl.Ip1(), rtl.Ip2());
        trace.push_back(line);
        if (trace.size() > 12) trace.pop_front();

        ++st.slots;
        if (kind == 1) ++st.xchg;
        if (kind == 2) { ++st.insts; ++st.op_hist[rtl.Ip1() >> 9]; }

        if (!gerr.empty()) {
            // The reference model throws on some malformed instructions (e.g. a semaphore index
            // > 31, reachable by jumping into the middle of a two-parcel instruction) and its
            // state is then undefined. End this test there.
            ++st.golden_aborts;
            if (verbose) printf("seed %llu: golden model exception after %u slots: %s\n", (unsigned long long)seed, n, gerr.c_str());
            st.cycles += rtl.cycles;
            return true;
        }
        std::string diff;
        if (kind < 0) diff = "  RTL slot timed out\n";
        diff += compare(rtl, gc, gm);
        if ((n % 64) == 63 || n + 1 == n_slots) diff += compare_mem(rtl, gm);
        if (!diff.empty()) {
            printf("MISMATCH seed %llu after slot %u (%s instruction %06o %06o):\n%s", (unsigned long long)seed, n,
                   kind == 1 ? "exchange" : kind == 2 ? "executing" : "idle", rtl.Ip1(), rtl.Ip2(), diff.c_str());
            printf("recent slots:\n");
            for (auto &t : trace) printf("  %s\n", t.c_str());
            return false;
        }
    }
    st.cycles += rtl.cycles;
    if (verbose) printf("seed %llu: %u slots OK\n", (unsigned long long)seed, n_slots);
    return true;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    unsigned seeds = 50, insts = 2000;
    uint64_t first = 1;
    bool verbose = false;
    for (int a = 1; a < argc; ++a) {
        if (!strcmp(argv[a], "--seeds") && a + 1 < argc) seeds = unsigned(atoi(argv[++a]));
        else if (!strcmp(argv[a], "--insts") && a + 1 < argc) insts = unsigned(atoi(argv[++a]));
        else if (!strcmp(argv[a], "--seed") && a + 1 < argc) { first = strtoull(argv[++a], nullptr, 0); seeds = 1; }
        else if (!strcmp(argv[a], "-v")) verbose = true;
    }
    Stats st;
    unsigned failed = 0;
    for (unsigned s = 0; s < seeds; ++s) {
        if (!run_test(first + s, insts, st, verbose)) { ++failed; if (failed >= 3) break; }
    }
    unsigned covered = 0;
    for (int n = 0; n < 128; ++n) if (st.op_hist[n]) ++covered;
    printf("co-simulation: %u tests, %llu slots (%llu instructions, %llu exchanges), %llu RTL cycles, %u/128 opcodes exercised\n",
           seeds, (unsigned long long)st.slots, (unsigned long long)st.insts, (unsigned long long)st.xchg,
           (unsigned long long)st.cycles, covered);
    if (st.golden_aborts)
        printf("%llu test(s) ended early on a reference-model exception (simulator InstExecError_x)\n",
               (unsigned long long)st.golden_aborts);
    printf("%s\n", failed ? "FAIL" : "PASS");
    return failed ? 1 : 0;
}
