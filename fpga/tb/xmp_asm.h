// Minimal X-MP instruction encoder for the test benches (X mode: 1- and 2-parcel instructions).
#pragma once
#include <cstdint>
#include <vector>
#include <cstdio>

namespace xmp {

// one-parcel instruction: g h | i | j | k   (gh is the 7-bit opcode, written in octal)
inline uint16_t P1(unsigned gh, unsigned i, unsigned j, unsigned k) {
    return uint16_t(((gh & 0177) << 9) | ((i & 7) << 6) | ((j & 7) << 3) | (k & 7));
}
inline uint16_t P1jk(unsigned gh, unsigned i, unsigned jk) {
    return uint16_t(((gh & 0177) << 9) | ((i & 7) << 6) | (jk & 077));
}

struct Program {
    std::vector<uint16_t> parcels;
    size_t pc() const { return parcels.size(); }
    void op(unsigned gh, unsigned i, unsigned j, unsigned k) { parcels.push_back(P1(gh, i, j, k)); }
    void opjk(unsigned gh, unsigned i, unsigned jk) { parcels.push_back(P1jk(gh, i, jk)); }
    // two-parcel with a 22-bit jkm field
    void opjkm(unsigned gh, unsigned i, uint32_t jkm) {
        parcels.push_back(uint16_t(((gh & 0177) << 9) | ((i & 7) << 6) | ((jkm >> 16) & 077)));
        parcels.push_back(uint16_t(jkm & 0xFFFF));
    }
    // two-parcel with a 25-bit ijkm field
    void opijkm(unsigned gh, uint32_t ijkm) {
        parcels.push_back(uint16_t(((gh & 0177) << 9) | ((ijkm >> 16) & 0777)));
        parcels.push_back(uint16_t(ijkm & 0xFFFF));
    }
    // a few named helpers
    void A_imm(unsigned i, uint32_t v)       { opjkm(020, i, v & 0x3FFFFF); }     // Ai exp
    void S_imm(unsigned i, uint32_t v)       { opjkm(040, i, v & 0x3FFFFF); }     // Si exp
    void S_A(unsigned i, unsigned k)         { op(071, i, 0, k); }                // Si Ak
    void A_S(unsigned i, unsigned j)         { op(023, i, j, 0); }                // Ai Sj
    void VL_A(unsigned k)                    { op(002, 0, 0, k); }                // VL Ak
    void jump(uint32_t target)               { opijkm(006, target); }             // J exp
    void exit_normal()                       { op(004, 0, 0, 0); }                // EX
    void terminate()                         { op(073, 0, 1, 5); }                // simulator terminate marker
};

} // namespace xmp
