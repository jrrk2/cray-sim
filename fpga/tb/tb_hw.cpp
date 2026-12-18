// Directed, self-checking tests of the RTL in hardware mode (SIM_COMPAT=0): the behaviour that
// deliberately differs from the simulator, plus the external interfaces (channels, RTC, IPI,
// clusters, master clear) the lock-step co-simulation cannot reach.
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>
#include "rtl_driver.h"
#include "xmp_asm.h"
#include "cray_types.h"

using xmp::Program;

static int g_fail = 0, g_pass = 0;
static std::string g_test;
#define CHECK(cond) do { if (!(cond)) { printf("  FAIL %s: %s (line %d)\n", g_test.c_str(), #cond, __LINE__); ++g_fail; return; } } while (0)
#define CHECK_EQ(a, b) do { auto _a = (a); auto _b = (b); if (_a != _b) { \
    printf("  FAIL %s: %s = %llx, expected %llx (line %d)\n", g_test.c_str(), #a, (unsigned long long)_a, (unsigned long long)_b, __LINE__); \
    ++g_fail; return; } } while (0)

constexpr uint32_t kCode = 0x400, kData = 0x2000, kDataLen = 0x1000, kEp2 = 16;

// Standard setup: context at EP 0 (deadstart) running `pr` at IBA kCode, data window at kData.
static EP base_ep(uint32_t mode = MD_MM) {
    EP ep;
    ep.iba = kCode; ep.ila = kCode + 0x400; ep.dba = kData; ep.dla = kData + kDataLen;
    ep.mode = mode; ep.xa = 1; ep.vl = 64; ep.cluster = 1;
    return ep;
}

// Boot the CPU and run until the terminate marker (or max_slots); returns slots used, -1 on timeout
static int run(Rtl &r, unsigned max_slots = 100000) {
    r.top->deadstart = 1;
    for (unsigned n = 0; n < max_slots; ++n) {
        if (r.slot() < 0) return -1;
        if (r.terminated) return int(n);
    }
    return -1;
}

static void test(const char *name, std::function<void()> fn) {
    g_test = name;
    int before = g_fail;
    fn();
    if (g_fail == before) { ++g_pass; printf("  pass %s\n", name); }
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    printf("hardware-mode directed tests (SIM_COMPAT=0)\n");

    test("vector half-precision multiply matches scalar Sj*HSk", [] {
        Rtl r; Program pr;
        for (int e = 0; e < 64; ++e) {
            CFloat_t x{CInt_t(0x4001C00000000000ull + uint64_t(e) * 0x0000012345678901ull)};
            r.mem[kData + e] = x.Value;
        }
        r.mem[kData + 100] = 0x40008ABCDEF12345ull;        // the scalar
        pr.A_imm(0, 0); pr.A_imm(1, 1); pr.op(0176, 1, 0, 1);          // V1 <- data[0..63]
        pr.A_imm(2, 100); pr.opjkm(0120 + 2, 2, 0);                      // S2 <- data[100]
        pr.op(0162, 3, 2, 1);                                            // V3 <- S2 *H V1
        pr.op(0163, 4, 1, 1);                                            // V4 <- V1 *H V1
        pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        CHECK(run(r) >= 0);
        for (int e = 0; e < 64; ++e) {
            CFloat_t v{CInt_t(r.mem[kData + e])}, s{CInt_t(r.mem[kData + 100])};
            CHECK_EQ(r.V(3, e), HalfPrecisionMult(s, v).Value);
            CHECK_EQ(r.V(4, e), HalfPrecisionMult(v, v).Value);
        }
    });

    test("Vi Vj,Vj>Ak with i == j uses the original elements", [] {
        Rtl r; Program pr;
        for (int e = 0; e < 64; ++e) r.mem[kData + e] = 0x0123456789ABCDEFull * uint64_t(e + 1);
        pr.A_imm(0, 0); pr.A_imm(1, 1); pr.op(0176, 2, 0, 1);            // V2 <- data
        pr.A_imm(3, 12); pr.op(0153, 2, 2, 3);                           // V2 <- V2,V2 > 12
        pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        CHECK(run(r) >= 0);
        for (int e = 0; e < 64; ++e) {
            uint64_t prev = e ? r.mem[kData + e - 1] : 0, cur = r.mem[kData + e];
            CHECK_EQ(r.V(2, e), (cur >> 12) | (prev << 52));
        }
    });

    test("floating-point range error sets FPS and, when enabled, the FPE interrupt", [] {
        Rtl r; Program pr;
        r.mem[kData] = 0x5FF0800000000000ull;                            // huge
        pr.A_imm(1, 0); pr.opjkm(0120 + 1, 1, 0);                        // S1 <- huge
        pr.op(064, 2, 1, 1);                                             // S2 <- S1*S1: overflow
        pr.terminate();                                                  // not reached: interrupt
        load_program(r.mem, kCode, pr.parcels);
        base_ep(MD_FPE).write(r.mem, 0);                                 // user mode, FP interrupts on
        EP mon = base_ep(MD_MM); mon.iba = kCode + 0x400; mon.ila = mon.iba + 0x100;
        load_program(r.mem, mon.iba, {xmp::P1(073, 0, 1, 5)});           // monitor: terminate at once
        mon.write(r.mem, kEp2);
        CHECK(run(r) >= 0);
        // the user packet was saved at XA=1: flags must show the FP error, P at the next instruction
        uint64_t w3 = r.mem[kEp2 + 3];
        uint32_t flags = uint32_t((w3 >> 24) & 0x1FF) | uint32_t((w3 >> 48) & 3) << 9;
        CHECK(flags & FL_FPE);
        uint32_t mode = uint32_t((r.mem[kEp2 + 1] >> 24) & 0x1F) | uint32_t((r.mem[kEp2 + 2] >> 24) & 0x1F) << 5;
        CHECK(mode & MD_FPS);
    });

    test("deadlock: a blocked test-and-set raises the deadlock interrupt", [] {
        Rtl r; Program pr;
        r.top->deadlock_en = 1;
        pr.opjk(003, 7, 5);                                              // SM5 1
        pr.opjk(003, 4, 5);                                              // SM5 1,TS: blocks
        pr.terminate();
        load_program(r.mem, kCode, pr.parcels);
        base_ep(0).write(r.mem, 0);
        EP mon = base_ep(MD_MM); mon.iba = kCode + 0x400; mon.ila = mon.iba + 0x100;
        load_program(r.mem, mon.iba, {xmp::P1(073, 0, 1, 5)});
        mon.write(r.mem, kEp2);
        CHECK(run(r, 1000) >= 0);
        uint64_t w3 = r.mem[kEp2 + 3];
        uint32_t flags = uint32_t((w3 >> 24) & 0x1FF) | uint32_t((w3 >> 48) & 3) << 9;
        CHECK(flags & FL_DL);
        CHECK_EQ(uint32_t((r.mem[kEp2] >> 24) & 0xFFFFFF), 1u);       // P still at the TS (retried later)
    });

    test("channel instructions and channel reads", [] {
        Rtl r; Program pr;
        r.top->ch_addr_rdata = 0x123456; r.top->ch_err_rdata = 1; r.top->ch_int_id = 012;
        pr.A_imm(1, 012); pr.A_imm(2, 0x777);
        pr.op(001, 0, 1, 2);                                             // CA,A1 A2
        pr.op(033, 3, 0, 0);                                             // A3 CI
        pr.op(033, 4, 1, 0);                                             // A4 CA,A1
        pr.op(033, 5, 1, 1);                                             // A5 CE,A1
        pr.op(001, 2, 1, 1);                                             // MC,A1
        pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        CHECK(run(r) >= 0);
        CHECK_EQ(r.ch_ops, 2u);
        CHECK_EQ(r.last_ch_op, 3u);                                      // MC
        CHECK_EQ(r.last_ch_num, 012u);
        CHECK_EQ(r.A(3), 012u);
        CHECK_EQ(r.A(4), 0x123456u);
        CHECK_EQ(r.A(5), 1u);
    });

    test("channel instructions are ignored in user mode", [] {
        Rtl r; Program pr;
        pr.A_imm(1, 012); pr.op(001, 0, 1, 0); pr.op(001, 2, 1, 1); pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep(0).write(r.mem, 0);
        CHECK(run(r) >= 0);
        CHECK_EQ(r.ch_ops, 0u);
    });

    test("RT write and read, inter-processor interrupt out", [] {
        Rtl r; Program pr;
        pr.S_imm(1, 0x12345); pr.op(001, 4, 1, 0);                       // RT S1
        pr.op(072, 2, 0, 0);                                             // S2 RT
        pr.op(001, 4, 2, 1);                                             // IP 2
        pr.op(001, 4, 0, 1);                                             // IP 0 (self: ignored)
        pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        CHECK(run(r) >= 0);
        CHECK_EQ(r.rtc, 0x12345ull);
        CHECK_EQ(r.S(2), 0x12345ull);
        CHECK_EQ(r.ipi_sent, 4u);
    });

    test("shared registers in cluster 3", [] {
        Rtl r; Program pr;
        pr.op(001, 4, 3, 3);                                             // CLN 3
        pr.A_imm(1, 0x2468); pr.op(027, 1, 4, 7);                        // SB4 A1
        pr.op(026, 2, 4, 7);                                             // A2 SB4
        pr.S_imm(3, 0x1357); pr.op(073, 3, 6, 3);                        // ST6 S3
        pr.op(072, 4, 6, 3);                                             // S4 ST6
        pr.opjk(003, 7, 3);                                              // SM3 1
        pr.opjk(003, 4, 9);                                              // SM9 1,TS (free: succeeds)
        pr.op(072, 5, 0, 2);                                             // S5 SM
        pr.op(073, 0, 0, 2);                                             // SM S0 (= 0... set below)
        pr.op(072, 6, 0, 2);                                             // S6 SM
        pr.op(073, 0, 0, 1);                                             // S0 SR0
        pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        CHECK(run(r) >= 0);
        CHECK_EQ(r.Cluster(), 3u);
        CHECK_EQ(r.SB(3, 4), 0x2468u);
        CHECK_EQ(r.A(2), 0x2468u);
        CHECK_EQ(r.S(4), 0x1357ull);
        CHECK_EQ(r.S(5), (1ull << (63 - 3)) | (1ull << (63 - 9)));
        CHECK_EQ(r.S(6), 0ull);
        CHECK_EQ(r.S(0) >> 63, 1ull);                                    // SR0: cluster != 0
        CHECK_EQ((r.S(0) >> 32) & 077, 3ull);                            // SR0: cluster number
        CHECK_EQ(r.SB(1, 4), 0u);                                        // other clusters untouched
    });

    test("XA instruction redirects the next exchange", [] {
        Rtl r; Program pr;
        pr.A_imm(1, 3 << 4); pr.op(001, 3, 1, 0);                        // XA A1 -> 3 (word 48)
        pr.exit_normal();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        EP next = base_ep(); next.iba = kCode + 0x400; next.ila = next.iba + 0x100; next.a[7] = 0x777;
        load_program(r.mem, next.iba, {xmp::P1(073, 0, 1, 5)});
        next.write(r.mem, 48);
        CHECK(run(r, 1000) >= 0);
        CHECK_EQ(r.A(7), 0x777u);
        CHECK_EQ(r.IBA(), kCode + 0x400);
    });

    test("programmable clock interrupt in user mode", [] {
        Rtl r; Program pr, user;
        // monitor: PCI 20, ECI, exit to user; user: spin
        pr.S_imm(1, 20); pr.op(001, 4, 1, 4); pr.op(001, 4, 0, 6); pr.exit_normal(); pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        user.jump(0);
        EP u = base_ep(0); u.iba = kCode + 0x400; u.ila = u.iba + 0x100;
        load_program(r.mem, u.iba, user.parcels); u.write(r.mem, kEp2);
        CHECK(run(r, 200) >= 0);                                         // monitor resumes after the interrupt
        uint64_t w3 = r.mem[kEp2 + 3];                                   // user packet saved by the interrupt
        uint32_t flags = uint32_t((w3 >> 24) & 0x1FF) | uint32_t((w3 >> 48) & 3) << 9;
        CHECK(flags & FL_PCI);
        CHECK(r.Flags() & FL_PCI);                                       // stays set until CCI
    });

    test("master clear returns to reset; deadstart restarts", [] {
        Rtl r; Program pr;
        pr.A_imm(1, 0x55); pr.terminate();
        load_program(r.mem, kCode, pr.parcels); base_ep().write(r.mem, 0);
        CHECK(run(r) >= 0);
        CHECK(!r.InReset());
        r.top->master_clear = 1;
        CHECK(r.slot() == 0);
        CHECK(r.InReset());
        for (int n = 0; n < 10; ++n) CHECK(r.slot() == 0);              // idle while in reset
        base_ep().write(r.mem, 0);
        r.terminated = false;
        CHECK(run(r) >= 0);
        CHECK_EQ(r.A(1), 0x55u);
    });

    test("I/O interrupt is held while in monitor mode and taken in user mode", [] {
        Rtl r; Program mon, user;
        mon.op(001, 2, 0, 1);                                            // MC (A0=0): clears IOI
        mon.exit_normal(); mon.terminate();
        load_program(r.mem, kCode, mon.parcels); base_ep().write(r.mem, 0);
        user.jump(0);
        EP u = base_ep(0); u.iba = kCode + 0x400; u.ila = u.iba + 0x100;
        load_program(r.mem, u.iba, user.parcels); u.write(r.mem, kEp2);
        r.top->deadstart = 1;
        CHECK(r.slot() == 1);                                            // exchange into monitor
        r.top->io_int_in = 1;
        CHECK(r.slot() == 2);                                            // MC clears the flag again
        CHECK(!(r.Flags() & FL_IOI));
        r.top->io_int_in = 1;
        CHECK(r.slot() == 2);                                            // EX: held in monitor mode
        CHECK(r.Flags() & FL_IOI);
        CHECK(r.slot() == 1);                                            // normal exit -> user
        CHECK(r.slot() == 1);                                            // I/O interrupt -> monitor
        CHECK(r.slot() == 2);
        CHECK(r.terminated);
    });

    printf("hardware-mode tests: %d passed, %d failed\n", g_pass, g_fail);
    printf("%s\n", g_fail ? "FAIL" : "PASS");
    return g_fail ? 1 : 0;
}
