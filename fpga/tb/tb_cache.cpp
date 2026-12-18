// mem_cache + ddr_bridge (tb/cache_tb_top.sv) against a reference memory: three clients make random
// reads and writes (each held until its ack, as the system's clients do) over a memory 256 times
// the cache, with a hot region so that hits, misses, dirty evictions and the ROM all happen; every
// read is checked.  The memory starts as garbage: the zero fill and the ROM load are checked too.
//   Vcache_tb_top ROM.hex [accesses]
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <memory>
#include "Vcache_tb_top.h"
#include "axi_mem_model.h"
#include "verilated.h"
double sc_time_stamp() { return 0; }

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    const int AW = 12, ROM_WORDS = 64, ROM_BASE = 0x800;
    uint64_t want = argc > 2 ? std::strtoull(argv[2], nullptr, 0) : 200000;
    std::vector<uint64_t> ref(1u << AW, 0);
    {   FILE *f = std::fopen(argv[1], "r");
        if (!f) { std::fprintf(stderr, "no ROM image %s\n", argv[1]); return 2; }
        unsigned long long v; for (int i = 0; i < ROM_WORDS && std::fscanf(f, "%llx", &v) == 1; i++) ref[ROM_BASE + i] = v;
        std::fclose(f); }
    std::unique_ptr<Vcache_tb_top> M(new Vcache_tb_top);
    AxiMemModel ddr(8u << AW, 7);
    M->clk = 0; M->ui_clk = 0; M->rst_n = 0; M->ui_rst_n = 0; M->ui_calib = 0; M->c_req = 0; M->eval();
    M->rst_n = 1; M->ui_rst_n = 1; M->eval();
    uint64_t rng = 12345;
    auto rnd = [&]() { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng; };
    struct Req { bool on = false, we = false; uint32_t addr = 0; uint64_t wdata = 0; int wait = 0; } C[3];
    uint64_t done = 0, reads = 0, cyc;
    for (cyc = 0; cyc < 200000000 && done < want; ++cyc) {
        M->ui_calib = cyc > 50;
        // the clients: a new request after a random pause
        if (M->ready) for (int c = 0; c < 3; c++) if (!C[c].on && C[c].wait-- <= 0) {
            C[c].on = true; C[c].we = rnd() % 3 == 0;
            uint32_t a = (rnd() % 4) ? (rnd() % 256) : (rnd() % (1u << AW));   // a hot region, and anywhere
            if (rnd() % 8 == 0) a = ROM_BASE + rnd() % ROM_WORDS;
            C[c].addr = a; C[c].wdata = rnd();
        }
        uint32_t req = 0, we = 0;
        for (int c = 0; c < 3; c++) {
            if (C[c].on) req |= 1u << c;
            if (C[c].we) we |= 1u << c;
        }
        // c_addr is 3 x 12 bits packed: build it
        uint64_t ap = 0;
        for (int c = 0; c < 3; c++) ap |= uint64_t(C[c].addr) << (AW * c);
        M->c_addr = ap;
        for (int c = 0; c < 3; c++) { M->c_wdata[2 * c] = uint32_t(C[c].wdata); M->c_wdata[2 * c + 1] = uint32_t(C[c].wdata >> 32); }
        M->c_req = req; M->c_we = we;
        M->eval();
        // an ack: the access happens now, in ack order
        for (int c = 0; c < 3; c++) if (M->c_ack >> c & 1) {
            if (!C[c].on) { std::printf("FAIL: an ack to client %d with no request\n", c); return 1; }
            if (C[c].we) ref[C[c].addr] = C[c].wdata;
            else {
                ++reads;
                if (M->c_rdata != ref[C[c].addr]) {
                    std::printf("FAIL cycle %llu: client %d read %03x: %016llx, want %016llx\n", (unsigned long long)cyc, c, C[c].addr,
                                (unsigned long long)M->c_rdata, (unsigned long long)ref[C[c].addr]);
                    return 1;
                }
            }
            C[c].on = false; C[c].wait = rnd() % 4; ++done;
        }
        ddr.pre(*M); M->clk = 1; M->ui_clk = 1; M->eval(); ddr.post(*M);
        M->ui_clk = 0; M->eval();
        ddr.pre(*M); M->ui_clk = 1; M->eval(); ddr.post(*M);
        M->clk = 0; M->ui_clk = 0; M->eval();
        if (M->mem_err) { std::printf("FAIL: an AXI error\n"); return 1; }
    }
    std::printf("%llu cycles, %llu accesses (%llu reads checked), cache %u hits %u misses, DDR %llu reads %llu writes\n",
                (unsigned long long)cyc, (unsigned long long)done, (unsigned long long)reads, M->n_access, M->n_miss,
                (unsigned long long)ddr.reads, (unsigned long long)ddr.writes);
    bool pass = done >= want;
    std::printf("%s\n", pass ? "PASS" : "FAIL: too few accesses (a client stuck?)");
    return pass ? 0 : 1;
}
