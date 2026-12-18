// Differential test of the pipelined FP units (cray_fpu_pipe.sv) against the simulator's
// floating-point model (cray_float.cpp): operands are streamed one pair per clock, in bursts with
// random bubbles; every result must match bit for bit and arrive exactly at its unit's latency
// (add 6, multiply 7, reciprocal approximation 14), with range_err set for exponents >= 060000.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <map>
#include <memory>
#include <random>
#include "Vcray_fpu_pipe.h"
#include "verilated.h"
#include "cray_types.h"

static CFloat_t Ref(int op, uint64_t a, uint64_t b) {
    CFloat_t A{CInt_t(a)}, B{CInt_t(b)};
    switch (op) {
        case 0: return A + B;
        case 1: return A - B;
        case 2: return A * B;
        case 3: return RoundedMult(A, B);
        case 4: return HalfPrecisionMult(A, B);
        case 5: return ReciprocIterate(A, B);
        case 6: return ReciprocApprox(A);
    }
    abort();
}
static const char *OpName[] = {"FADD", "FSUB", "FMUL", "FMULR", "FMULH", "FRECI", "FRECA"};
static int unit_of(int op) { return op <= 1 ? 0 : op == 6 ? 2 : 1; }
static const int kLat[3] = {6, 7, 14};

struct Gen {
    std::mt19937_64 rng;
    explicit Gen(uint64_t seed) : rng(seed) {}
    uint64_t u() { return rng(); }
    uint64_t norm(int spread) {
        uint64_t sign = (u() & 1) << 63;
        int64_t e = 040001 + int64_t(u() % (2 * spread + 1)) - spread;
        uint64_t f = (u() & 0xFFFFFFFFFFFFull) | (1ull << 47);
        return sign | (uint64_t(e & 0x7FFF) << 48) | f;
    }
    uint64_t operand() {
        switch (u() % 12) {
            case 0: return 0;
            case 1: return 0x8000000000000000ull;
            case 2: return u() & 0xFFFFFFFFFFFFull;
            case 3: return u();
            case 4: return norm(0x1FFF);
            case 5: { uint64_t v = norm(40); return v & ~(u() & 0xFFFFFFFFFFFFull); }
            case 6: { uint64_t e = (u() & 1) ? 020000 : 057777;
                      return (u() & 0x8000FFFFFFFFFFFFull) | (e << 48); }
            default: return norm(60);
        }
    }
};

struct Expect { int op; uint64_t a, b, value; };

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    long iters = argc > 1 ? atol(argv[1]) : 200000;
    uint64_t seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    auto dut = std::make_unique<Vcray_fpu_pipe>();
    uint64_t cycle = 0;
    std::map<uint64_t, Expect> due;            // cycle at which out_valid must carry the result
    long errors = 0, per_op[7] = {0}, issued = 0;

    auto report = [&](const char *what, const Expect &e, uint64_t got) {
        if (errors < 20)
            printf("%s %-5s a=%016llx b=%016llx expected=%016llx got=%016llx (cycle %llu)\n", what, OpName[e.op],
                   (unsigned long long)e.a, (unsigned long long)e.b, (unsigned long long)e.value,
                   (unsigned long long)got, (unsigned long long)cycle);
        ++errors;
    };
    // one clock: apply inputs, clock, then check the registered outputs against what is due now
    auto tick = [&]() {
        dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval();
        ++cycle;
        auto it = due.find(cycle);
        if (it != due.end()) {
            uint64_t got = dut->result;
            bool rerr = ((it->second.value >> 48) & 0x7FFF) >= 060000;
            if (!dut->out_valid) report("MISSING ", it->second, got);
            else if (got != it->second.value) report("MISMATCH", it->second, got);
            else if (bool(dut->range_err) != rerr) report("RANGEERR", it->second, got);
            due.erase(it);
        } else if (dut->out_valid) {
            if (errors < 20) printf("SPURIOUS out_valid at cycle %llu\n", (unsigned long long)cycle);
            ++errors;
        }
    };

    dut->rst_n = 0; dut->in_valid = 0; tick(); tick(); dut->rst_n = 1; tick();

    Gen g(seed);
    while (issued < iters) {
        // a burst for one unit, then drain so that units of different latency never collide
        int unit = int(g.u() % 3);
        int burst = 1 + int(g.u() % 80);
        for (int n = 0; n < burst && issued < iters; ++n) {
            if (g.u() % 8 == 0) { dut->in_valid = 0; tick(); }        // bubble
            int op = unit == 0 ? int(g.u() % 2) : unit == 2 ? 6 : 2 + int(g.u() % 4);
            uint64_t a = g.operand(), b = g.operand();
            if (unit == 0 && g.u() % 3 == 0) b = (b & 0x8000FFFFFFFFFFFFull) | (a & 0x7FFF000000000000ull);
            dut->in_valid = 1; dut->op = op; dut->a = a; dut->b = b;
            due[cycle + kLat[unit]] = Expect{op, a, b, Ref(op, a, b).Value};
            ++per_op[op]; ++issued;
            tick();
        }
        dut->in_valid = 0;
        for (int n = 0; n < 16; ++n) tick();
    }
    if (!due.empty()) { printf("%zu results never arrived\n", due.size()); errors += long(due.size()); }
    for (int i = 0; i < 7; ++i) printf("  %-5s %ld vectors\n", OpName[i], per_op[i]);
    printf("%s: %ld vectors streamed, %ld mismatches (seed %llu)\n", errors ? "FAIL" : "PASS", iters, errors,
           (unsigned long long)seed);
    return errors ? 1 : 0;
}
