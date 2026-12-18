// Builds the VC707 demo program (board/vc707/demo.hex) and runs it on the complete system top
// (cray_xmp_top: CPU, cluster, block-RAM main memory with its request/acknowledge logic,
// RTC and programmable-clock prescalers), exactly as configured on the board.
//
// The demo is self-checking: a vector SAXPY (y = a*x + y) whose results are compared against
// values computed with the simulator's floating-point code, plus a scalar integer sum loop,
// repeated ITER times. Success ends at the terminate marker (LED1 on the board); a mismatch
// issues a channel instruction and stops (LED2).
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <vector>
#include "Vcray_xmp_top.h"
#include "verilated.h"
#include "cray_types.h"
#include "xmp_asm.h"
#include "xmp_image.h"

using xmp::Program;

constexpr uint32_t kCode = 0x400, kData = 0x2000, kIter = 50;

static std::vector<uint64_t> build_demo(bool corrupt) {
    std::vector<uint64_t> m(size_t(1) << 18, 0);
    std::mt19937_64 rng(2026);
    auto fp = [&]() {
        uint64_t e = 040001 + rng() % 9 - 4;
        return (rng() & 1) << 63 | e << 48 | (rng() & 0xFFFFFFFFFFFFull) | 1ull << 47;
    };
    // data: x[0..63], y[64..127], expected[128..191], a at 192, integer sum of x at 193
    CFloat_t a{CInt_t(fp())};
    uint64_t sum = 0;
    for (int e = 0; e < 64; ++e) {
        CFloat_t x{CInt_t(fp())}, y{CInt_t(fp())};
        m[kData + e] = x.Value;
        m[kData + 64 + e] = y.Value;
        m[kData + 128 + e] = (a * x + y).Value;
        sum += x.Value;
    }
    m[kData + 192] = a.Value;
    m[kData + 193] = sum + (corrupt ? 1 : 0);

    Program p;
    p.A_imm(1, 1); p.A_imm(7, 0); p.A_imm(6, kIter);
    size_t outer = p.pc();
    p.A_imm(0, 0);   p.op(0176, 1, 0, 1);              // V1 <- x
    p.A_imm(0, 64);  p.op(0176, 2, 0, 1);              // V2 <- y
    p.A_imm(2, 192); p.opjkm(0122, 1, 0);              // S1 <- a
    p.op(0160, 3, 1, 1);                               // V3 <- S1 *F V1
    p.op(0171, 4, 3, 2);                               // V4 <- V3 +F V2
    p.A_imm(0, 128); p.op(0176, 5, 0, 1);              // V5 <- expected
    p.op(0157, 6, 4, 5);                               // V6 <- V4 - V5
    p.op(0175, 0, 6, 1);                               // VM <- V6,N
    p.op(073, 2, 0, 0);                                // S2 <- VM
    p.op(044, 0, 2, 2);                                // S0 <- S2
    size_t j1 = p.pc(); p.opijkm(015, 0);              // JSN fail
    p.A_imm(3, 64); p.S_imm(3, 0);
    size_t inner = p.pc();
    p.opjkm(0123, 4, 0x3FFFFF);                        // S4 <- x[A3 - 1]
    p.op(060, 3, 3, 4);                                // S3 <- S3 + S4
    p.op(031, 3, 3, 0);                                // A3 <- A3 - 1
    p.op(030, 0, 3, 7);                                // A0 <- A3
    p.opijkm(011, uint32_t(inner));                    // JAN inner
    p.A_imm(2, 193); p.opjkm(0122, 5, 0);              // S5 <- expected sum
    p.op(061, 0, 3, 5);                                // S0 <- S3 - S5
    size_t j2 = p.pc(); p.opijkm(015, 0);              // JSN fail
    p.op(031, 6, 6, 0);                                // A6 <- A6 - 1
    p.op(030, 0, 6, 7);                                // A0 <- A6
    p.opijkm(011, uint32_t(outer));                    // JAN outer
    p.terminate();
    size_t self = p.pc(); p.jump(uint32_t(self));
    size_t fail = p.pc();
    p.A_imm(1, 8); p.op(001, 0, 1, 1);                 // CA,A1 A1: the failure signal
    size_t self2 = p.pc(); p.jump(uint32_t(self2));
    for (size_t j : {j1, j2}) { p.parcels[j] = uint16_t((p.parcels[j] & 0xFE00) | (fail >> 16)); p.parcels[j + 1] = uint16_t(fail); }
    load_program(m, kCode, p.parcels);

    EP ep;
    ep.iba = kCode; ep.ila = kCode + 0x400; ep.dba = kData; ep.dla = kData + 0x1000;
    ep.mode = MD_MM; ep.vl = 64;
    ep.xa = 0;    // master clear keeps XA: with 0, every deadstart exchanges with this packet
    ep.write(m, 0);
    return m;
}

static void write_hex(const char *path, const std::vector<uint64_t> &m) {
    FILE *f = fopen(path, "w");
    if (!f) { perror(path); exit(2); }
    for (uint64_t w : m) fprintf(f, "%016llx\n", (unsigned long long)w);
    fclose(f);
}

// returns 1 = terminated (pass), 2 = channel op (fail signal), 0 = timeout
static int run(const char *hex, uint64_t &cycles) {
    auto top = std::make_unique<Vcray_xmp_top>();   // $readmemh(MEM_INIT) runs at the first eval
    (void)hex;
    top->clk = 0; top->rst_n = 0; top->master_clear = 0; top->deadstart = 0; top->io_int = 0;
    top->ld_en = 0; top->ld_we = 0; top->ld_addr = 0; top->ld_wdata = 0;
    top->dma_req = 0; top->dma_we = 0; top->dma_addr = 0; top->dma_wdata = 0;
    top->ch_addr_rdata = 0; top->ch_err_rdata = 0; top->ch_int_id = 0;
    auto tick = [&]() { top->clk = 0; top->eval(); top->clk = 1; top->eval(); };
    tick(); tick(); top->rst_n = 1; tick();
    top->deadstart = 1; tick(); top->deadstart = 0;
    for (cycles = 0; cycles < 20000000; ++cycles) {
        tick();
        if (top->ch_valid) return 2;
        if (top->terminated) return 1;
    }
    return 0;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    const char *out = argc > 1 ? argv[1] : "board/vc707/demo.hex";
    const char *sim = argc > 2 ? argv[2] : "obj_board/demo_sim.hex";   // file the model was built to load

    // 1) a deliberately corrupted expected value must be caught by the program's self-check
    write_hex(sim, build_demo(true));
    uint64_t cycles = 0;
    int bad = run(sim, cycles);
    printf("corrupted demo:  %s after %llu cycles\n", bad == 2 ? "self-check failed as intended" : "NOT DETECTED",
           (unsigned long long)cycles);

    // 2) the real demo
    std::vector<uint64_t> m = build_demo(false);
    write_hex(sim, m);
    write_hex(out, m);
    int good = run(sim, cycles);
    printf("demo program:    %s after %llu cycles (%.2f ms at 100 MHz)\n",
           good == 1 ? "terminated, self-check passed" : good == 2 ? "SELF-CHECK FAILED" : "TIMEOUT",
           (unsigned long long)cycles, cycles / 1e5);
    printf("wrote %s\n", out);
    bool ok = bad == 2 && good == 1;
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
