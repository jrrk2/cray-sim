// Reference model for the co-simulation: the simulator's own SoftCpu_c and Mainframe_c,
// subclassed only to expose state and to fill in what the light-weight constructors leave out.
#pragma once
#include <memory>
#include <cstring>
#include "cray_mainframe.h"
#include "cray_softcpu.h"
#include "exchange_packet.h"

class GoldenMainframe : public Mainframe_c {
public:
    GoldenMainframe(size_t aMemWords) : Mainframe_c(aMemWords, MachineTypes_e::XMP1xx) {
        // The light-weight constructor creates no clusters; add one, zero initialised
        // (InterCpuCluster_c leaves SB/ST/SM uninitialised).
        mClusters.push_back(std::make_unique<InterCpuCluster_c>());
        auto &C = *mClusters.back();
        for (auto &v : C.SB) v = 0;
        for (auto &v : C.ST) v = 0;
        for (auto &v : C.SM) v = false;
    }
    uint64_t ReadWord(size_t aIdx) const {
        uint64_t v = 0;
        for (int b = 0; b < 8; ++b) v = (v << 8) | GetMemory()[aIdx * 8 + b];
        return v;
    }
    void WriteWord(size_t aIdx, uint64_t aVal) {
        for (int b = 7; b >= 0; --b) { GetMemory()[aIdx * 8 + b] = uint8_t(aVal); aVal >>= 8; }
    }
};

class GoldenCpu : public SoftCpu_c {
public:
    explicit GoldenCpu(Mainframe_c &aMainframe) : SoftCpu_c(aMainframe) {
        // The light-weight constructor leaves these uninitialised.
        mThrowOnUnknown = false;
        mThrowOnUnimplemented = false;
        mTimerIncrement = 1;
        mInstructionBurstSize = 0;     // Tick() executes exactly one instruction (or one exchange)
        mState.Mode = Mode_c(0, MachineTypes_e::XMP1xx);
        mState.XMode = true;
        mState.AddrMask = 0xFFFFFF;
        // The light-weight constructor (written for the disassembler) opens the instruction
        // limit to the maximum; the regular constructor leaves it 0, as the hardware does.
        mState.InstLimitAddr = 0;
    }
    const auto &State() const { return mState; }
    bool InReset() const { return bool(mInReset); }
    void Start() { DeadStart(); }
};
