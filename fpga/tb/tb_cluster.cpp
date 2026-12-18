// The RTL IOP cluster (rtl/iop/iop_cluster.sv) deadstarting the IOS from a buffer memory image
// (tools/mkbuf.py: the simulator configuration's iop_kern.bin and buffer pokes).
//
// The consoles (TI/TO channel pairs) are modelled here, as IopConsole_c sees them from the IOP:
// output is printed per console, and input can be typed with --type "<text>" (sent to the MIOP's
// first console once it prompts).  No other device exists, so the IOS finds only consoles.
// Cray memory is a plain array behind the cluster's Cray memory port.
//
//   Vtb_cluster [--cycles N] [--expect TEXT]...   PASS when every TEXT has appeared on a console
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <deque>
#include <memory>
#include "Viop_cluster.h"
#include "Viop_cluster___024root.h"
#include "verilated.h"

double sc_time_stamp() { return 0; }

static const int NIOP = 3;
static const int IOP_ID[NIOP] = {0, 1, 3};

template <typename W> static void SetBit(W &w, int bit, bool v) {
    uint32_t m = 1u << (bit & 31);
    if (v) w[bit >> 5] |= m; else w[bit >> 5] &= ~m;
}

struct Console {
    int node, ti, to;
    bool to_done = false, to_busy = false, to_ie = true;
    bool ti_ie = true;
    std::deque<char> in;
    std::string line, all;
    void MasterClear() { to_done = to_busy = false; to_ie = ti_ie = true; }
};

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    uint64_t max_cycles = 200000000;
    std::vector<std::string> expect;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--cycles" && i + 1 < argc) max_cycles = std::strtoull(argv[++i], nullptr, 0);
        else if (a == "--expect" && i + 1 < argc) expect.push_back(argv[++i]);
    }
    // the consoles of cos_117.cfg: MIOP 040..047, BIOP 042/043, XIOP 042/043
    std::vector<Console> cons = {
        {0, 040, 041}, {0, 042, 043}, {0, 044, 045}, {0, 046, 047}, {1, 042, 043}, {2, 042, 043},
    };
    std::unique_ptr<Viop_cluster> M(new Viop_cluster);
    std::vector<uint64_t> cmem(1 << 18, 0);
    bool cm_ack_q = false;
    bool dev_ack_q[NIOP] = {};

    auto eval_status = [&] {
        for (int w = 0; w < 4; ++w) { M->dev_present[w] = 0; M->dev_done[w] = 0; M->dev_busy[w] = 0; M->dev_int[w] = 0; }
        for (auto &C : cons) {
            int b = C.node * 42;
            SetBit(M->dev_present, b + C.ti, 1); SetBit(M->dev_present, b + C.to, 1);
            SetBit(M->dev_done, b + C.ti, !C.in.empty()); SetBit(M->dev_int, b + C.ti, C.ti_ie && !C.in.empty());
            SetBit(M->dev_done, b + C.to, C.to_done); SetBit(M->dev_busy, b + C.to, C.to_busy);
            SetBit(M->dev_int, b + C.to, C.to_ie && C.to_done);
        }
    };
    M->clk = 0; M->rst_n = 1; M->deadstart = 0; M->cm_ack = 0; M->ch_valid = 0; M->dev_ack = 0;
    eval_status(); M->eval();
    M->rst_n = 0; M->eval(); M->rst_n = 1; M->eval();

    uint64_t cyc = 0;
    size_t found = 0;
    std::vector<bool> got(expect.size(), false);
    while (cyc < max_cycles) {
        M->deadstart = (cyc == 4);
        // device port: answer a request in the cycle it is seen
        uint32_t ack = 0;
        for (int n = 0; n < NIOP; ++n) {
            if (!((M->dev_req >> n) & 1) || dev_ack_q[n]) { dev_ack_q[n] = false; continue; }
            int ch = (M->dev_chan >> (6 * n)) & 077, fn = (M->dev_fn >> (4 * n)) & 017;
            uint16_t wd = uint16_t(M->dev_wdata >> (16 * n));
            uint16_t rd = 0;
            for (auto &C : cons) if (C.node == n) {
                if (ch == C.to) switch (fn) {
                    case 000: C.to_busy = C.to_done = false; break;
                    case 006: C.to_ie = false; break;
                    case 007: C.to_ie = true; break;
                    case 014: {
                        char c = wd & 0x7f;
                        if (c == '\n' || c == '\r') {
                            if (c == '\n' && !C.line.empty()) {
                                std::printf("[IOP%d %03o] %s\n", IOP_ID[n], C.ti, C.line.c_str());
                                if (C.line.find("HALT") != std::string::npos) {
                                    auto &R = *M->rootp;
#define CPU0(x) R.iop_cluster__DOT__g_iop__BRA__0__KET____DOT__u_cpu__DOT__##x
                                    std::printf("  MIOP P=%04x E=%d stack:", CPU0(p), CPU0(e));
                                    for (int i = 1; i <= CPU0(e); ++i) std::printf(" %04x", CPU0(stk)[i]);
                                    std::printf("  OR[49]=%04x OR[1]=%04x OR[3]=%04x\n", CPU0(orf)[49], CPU0(orf)[1], CPU0(orf)[3]);
                                }
                                std::fflush(stdout);
                            }
                            if (c == '\n') C.line.clear();
                        } else if (c >= 0x20) C.line += c;
                        C.all += c;
                        C.to_done = true; C.to_busy = false;
                    } break;
                    default: break;
                }
                if (ch == C.ti) switch (fn) {
                    case 000: break;
                    case 006: C.ti_ie = false; break;
                    case 007: C.ti_ie = true; break;
                    case 010: if (!C.in.empty()) { rd = uint16_t(C.in.front()); C.in.pop_front(); } break;
                    default: break;
                }
            }
            ack |= 1u << n;
            dev_ack_q[n] = true;
            M->dev_rdata = (M->dev_rdata & ~(0xffffull << (16 * n))) | (uint64_t(rd) << (16 * n));
        }
        M->dev_ack = ack;
        // device master clear
        for (auto &C : cons) if ((M->dev_mc >> C.node) & 1) C.MasterClear();
        eval_status();
        // Cray memory: acknowledge the cycle after a request
        M->cm_ack = cm_ack_q;
        if (cm_ack_q) M->cm_rdata = cmem[M->cm_addr];
        M->eval();
        bool do_write = M->cm_req && M->cm_we && !cm_ack_q;
        bool next_ack = M->cm_req && !cm_ack_q;
        if (do_write) cmem[M->cm_addr] = M->cm_wdata;
        M->clk = 1; M->eval(); M->clk = 0; M->eval();
        cm_ack_q = next_ack;
        ++cyc;
        if ((cyc & 0xffff) == 0) {
            for (size_t i = 0; i < expect.size(); ++i) if (!got[i])
                for (auto &C : cons) if (C.all.find(expect[i]) != std::string::npos) { got[i] = true; ++found; break; }
            if (!expect.empty() && found == expect.size()) break;
        }
    }
    std::printf("%llu cycles; IOPs in reset:", (unsigned long long)cyc);
    for (int n = 0; n < NIOP; ++n) std::printf(" %d", int((M->iop_in_reset >> n) & 1));
    std::printf("  P:");
    for (int n = 0; n < NIOP; ++n) std::printf(" %04x", unsigned((M->iop_p >> (16 * n)) & 0xffff));
    std::printf("\n");
    bool pass = true;
    for (size_t i = 0; i < expect.size(); ++i) {
        std::printf("  %-40s %s\n", expect[i].c_str(), got[i] ? "seen" : "NOT SEEN");
        pass &= got[i];
    }
    std::printf("%s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
