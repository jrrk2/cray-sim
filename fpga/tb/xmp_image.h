// Memory-image helpers: exchange packets, program loading, flag/mode bit names.
#pragma once
#include <cstdint>
#include <vector>

// X-MP flag and mode bit names (exchange packet encoding)
enum : uint32_t {
    FL_NEX = 1u << 0, FL_EEX = 1u << 1, FL_IOI = 1u << 2, FL_MEM = 1u << 3, FL_PRE = 1u << 4, FL_ORE = 1u << 5,
    FL_FPE = 1u << 6, FL_MCU = 1u << 7, FL_PCI = 1u << 8, FL_DL = 1u << 9, FL_IPI = 1u << 10,
};
enum : uint32_t {
    MD_IMM = 1u << 0, MD_SEI = 1u << 1, MD_BDM = 1u << 2, MD_FPS = 1u << 3, MD_WS = 1u << 4, MD_MM = 1u << 5,
    MD_UME = 1u << 6, MD_FPE = 1u << 7, MD_CME = 1u << 8, MD_ORE = 1u << 9,
};

// Exchange-packet builder (X-MP layout, XMP1 protection fields: 19 bits << 5)
struct EP {
    uint32_t p = 0, iba = 0, ila = 0, dba = 0, dla = 0, mode = 0, flags = 0, xa = 0, vl = 0, cluster = 0;
    bool ps = false, eam = false, esvl = false, vnu = false;
    uint32_t a[8] = {0};
    uint64_t s[8] = {0};
    void write(std::vector<uint64_t> &m, size_t at) const {
        uint64_t w[16] = {0};
        for (int n = 0; n < 8; ++n) w[n] = a[n] & 0xFFFFFF;
        w[0] |= uint64_t(p & 0xFFFFFF) << 24;
        w[1] |= uint64_t((iba >> 5) & 0x7FFFF) << 29 | uint64_t(mode & 0x1F) << 24;
        w[2] |= uint64_t(vnu) << 63 | uint64_t((ila >> 5) & 0x7FFFF) << 29 | uint64_t((mode >> 5) & 0x1F) << 24;
        w[3] |= uint64_t(esvl) << 63 | uint64_t((flags >> 9) & 3) << 48 | uint64_t(xa & 0xFF) << 40 |
                uint64_t(vl & 0x7F) << 33 | uint64_t(flags & 0x1FF) << 24;
        w[4] |= uint64_t(eam) << 63 | uint64_t((dba >> 5) & 0x7FFFF) << 29 | uint64_t(ps) << 28 | uint64_t(cluster & 7) << 24;
        w[5] |= uint64_t((dla >> 5) & 0x7FFFF) << 29;
        for (int n = 0; n < 8; ++n) w[8 + n] = s[n];
        for (int n = 0; n < 16; ++n) m[at + n] = w[n];
    }
};

inline void load_program(std::vector<uint64_t> &m, size_t word_base, const std::vector<uint16_t> &parcels) {
    for (size_t n = 0; n < parcels.size(); ++n) {
        size_t w = word_base + n / 4;
        int sh = 48 - 16 * int(n % 4);
        m[w] = (m[w] & ~(uint64_t(0xFFFF) << sh)) | (uint64_t(parcels[n]) << sh);
    }
}
