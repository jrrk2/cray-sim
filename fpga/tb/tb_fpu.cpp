// Differential test of cray_fpu.sv against the C++ simulator's floating-point model
// (simulator/sim_lib/cray_float.cpp). Every result must match bit for bit.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <random>
#include <memory>
#include "Vcray_fpu.h"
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

struct Gen {
    std::mt19937_64 rng;
    explicit Gen(uint64_t seed) : rng(seed) {}
    uint64_t u() { return rng(); }
    // A normalized float with exponent near 040001 +/- spread
    uint64_t norm(int spread) {
        uint64_t sign = (u() & 1) << 63;
        int64_t e = 040001 + int64_t(u() % (2 * spread + 1)) - spread;
        uint64_t f = (u() & 0xFFFFFFFFFFFFull) | (1ull << 47);
        return sign | (uint64_t(e & 0x7FFF) << 48) | f;
    }
    uint64_t operand() {
        switch (u() % 12) {
            case 0: return 0;
            case 1: return 0x8000000000000000ull;                        // negative zero
            case 2: return u() & 0xFFFFFFFFFFFFull;                       // integer (exp 0)
            case 3: return u();                                           // anything
            case 4: return norm(0x1FFF);                                  // wide range, incl. under/overflow edges
            case 5: { uint64_t v = norm(40); return v & ~(u() & 0xFFFFFFFFFFFFull); } // possibly unnormalized
            case 6: { uint64_t e = (u() & 1) ? 020000 : 057777;           // edge exponents
                      return (u() & 0x8000FFFFFFFFFFFFull) | (e << 48); }
            default: return norm(60);
        }
    }
};

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    long iters = argc > 1 ? atol(argv[1]) : 200000;
    uint64_t seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : 1;
    auto dut = std::make_unique<Vcray_fpu>();
    auto tick = [&]() { dut->clk = 0; dut->eval(); dut->clk = 1; dut->eval(); };
    dut->rst_n = 0; dut->start = 0; tick(); tick(); dut->rst_n = 1; tick();

    Gen g(seed);
    long errors = 0;
    long per_op[7] = {0};
    for (long n = 0; n < iters; ++n) {
        int op = int(g.u() % 7);
        uint64_t a = g.operand(), b = g.operand();
        // operand pairs with close exponents exercise cancellation in add/sub
        if ((op == 0 || op == 1) && (g.u() % 3 == 0)) b = (b & 0x8000FFFFFFFFFFFFull) | (a & 0x7FFF000000000000ull);
        dut->op = op; dut->a = a; dut->b = b; dut->start = 1;
        tick();
        dut->start = 0;
        int cycles = 0;
        while (!dut->done) { tick(); if (++cycles > 1000) { printf("TIMEOUT op %s\n", OpName[op]); return 2; } }
        uint64_t exp = Ref(op, a, b).Value;
        uint64_t got = dut->result;
        ++per_op[op];
        if (exp != got) {
            if (errors < 20) printf("MISMATCH %-5s a=%016llx b=%016llx expected=%016llx got=%016llx\n", OpName[op],
                                    (unsigned long long)a, (unsigned long long)b, (unsigned long long)exp, (unsigned long long)got);
            ++errors;
        }
        tick();
    }
    for (int i = 0; i < 7; ++i) printf("  %-5s %ld vectors\n", OpName[i], per_op[i]);
    printf("%s: %ld vectors, %ld mismatches (seed %llu)\n", errors ? "FAIL" : "PASS", iters, errors, (unsigned long long)seed);
    return errors ? 1 : 0;
}
