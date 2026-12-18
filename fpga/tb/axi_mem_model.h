// An AXI4 memory for the test benches (the MIG's AXI slave, behaviourally): 64-bit data, INCR
// bursts, random latency and random gaps in its ready / valid signals.  It starts full of garbage,
// as DDR does, so that a design relying on zeroed memory without zeroing it shows.  Anything it does
// not model (a burst type, a size, an address past the memory) stops the run: never ignored.
//
// Use, at each ui_clk rising edge:  pre(M) with the DUT's outputs as they are before the edge,
// then the edge, then post(M), which drives the DUT's inputs for the next cycle.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>

class AxiMemModel {
public:
    explicit AxiMemModel(uint64_t aBytes, uint32_t aSeed = 1) : mem(aBytes / 8), rng(aSeed) {
        uint64_t x = 0x9e3779b97f4a7c15ull;
        for (auto &w : mem) { x ^= x << 13; x ^= x >> 7; x ^= x << 17; w = x; }
    }
    uint64_t reads = 0, writes = 0;               // bursts
    uint64_t word(uint64_t aByteAddr) const { return mem.at(aByteAddr / 8); }

    // handshakes this edge (the DUT's outputs before it, our inputs to it)
    template <class M> void pre(const M &d) {
        aw_hs = d.m_awvalid && awready; w_hs = d.m_wvalid && wready; b_hs = bvalid && d.m_bready;
        ar_hs = d.m_arvalid && arready; r_hs = rvalid && d.m_rready;
        if (aw_hs) { check(d.m_awburst, d.m_awsize, d.m_awaddr, d.m_awlen); aw.push_back({d.m_awaddr, d.m_awlen + 1u, 0, 0}); }
        if (ar_hs) { check(d.m_arburst, d.m_arsize, d.m_araddr, d.m_arlen); ar.push_back({d.m_araddr, d.m_arlen + 1u, 0, t + lat()}); }
        if (w_hs) {
            if (aw.empty()) fail("a write beat with no write address");
            Burst &B = aw.front();
            if (d.m_wstrb != 0xff) fail("a write with byte strobes");
            mem[B.addr / 8 + B.beat] = d.m_wdata;
            bool last = ++B.beat == B.len;
            if (bool(d.m_wlast) != last) fail("wlast not on the burst's last beat");
            if (last) { aw.pop_front(); bq.push_back(t + lat()); ++writes; }
        }
        if (b_hs) bq.pop_front();
        if (r_hs) {
            Burst &B = ar.front();
            if (++B.beat == B.len) { ar.pop_front(); ++reads; }
        }
    }
    template <class M> void post(M &d) {
        ++t;
        awready = aw.size() < 2 && coin(80);
        wready  = !aw.empty() && coin(80);
        bvalid  = !bq.empty() && bq.front() <= t;
        arready = ar.size() < 4 && coin(80);
        rvalid  = !ar.empty() && ar.front().ready <= t && coin(85);
        if (rvalid) {
            const Burst &B = ar.front();
            rdata = mem[B.addr / 8 + B.beat];
            rlast = B.beat + 1 == B.len;
        }
        d.m_awready = awready; d.m_wready = wready;
        d.m_bvalid = bvalid; d.m_bresp = 0;
        d.m_arready = arready;
        d.m_rvalid = rvalid; d.m_rdata = rdata; d.m_rlast = rlast; d.m_rresp = 0;
    }

private:
    struct Burst { uint64_t addr; uint32_t len, beat; uint64_t ready; };
    std::vector<uint64_t> mem;
    uint64_t rng, t = 0;
    std::deque<Burst> aw, ar;
    std::deque<uint64_t> bq;
    bool awready = false, wready = false, bvalid = false, arready = false, rvalid = false, rlast = false;
    bool aw_hs = false, w_hs = false, b_hs = false, ar_hs = false, r_hs = false;
    uint64_t rdata = 0;

    uint64_t rnd() { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return rng; }
    bool coin(int aPercent) { return int(rnd() % 100) < aPercent; }
    uint64_t lat() { return 8 + rnd() % 24; }
    [[noreturn]] void fail(const char *aWhat) {
        std::fprintf(stderr, "\naxi_mem_model: %s\n", aWhat); std::exit(1);
    }
    void check(unsigned aBurst, unsigned aSize, uint64_t aAddr, unsigned aLen) {
        if (aBurst != 1) fail("a burst type other than INCR");
        if (aSize != 3) fail("a beat size other than 8 bytes");
        if (aAddr % 8) fail("an unaligned address");
        if (aAddr / 8 + aLen + 1 > mem.size()) fail("an address past the memory");
    }
};
