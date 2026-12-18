// Lock-step co-simulation of the RTL IOP (rtl/iop/iop_cpu.sv) against the simulator's IopCpu_c.
//
// The whole machine runs as cray_sim runs it (a COS configuration: CPU, IOP cluster, disks, tapes,
// consoles), with every IOP at an instruction burst of one.  Each selected IOP has an RTL copy:
// whenever the reference executes an instruction, the RTL executes it too, and afterwards every
// register, the operand registers, the exit stack and the built-in channels are compared.
//
//   - The reference runs first.  Its channel status (done, busy, interrupt of the channels that are
//     outside the RTL CPU: 4 RTC, 5 MOS, IOP links, Cray channels, devices) is sampled after the
//     channel ticks and before the interrupt check, as IopCpu_c::Tick does, and drives the RTL.
//   - An I/O instruction to an outside channel must appear on the RTL io_* port with the channel,
//     function and A the reference saw; the RTL gets the reference's result.
//   - The RTL's local memory is the reference's memory.  Before a store (034..037) the old parcel is
//     kept and shown to the RTL; the RTL's write must equal what the reference wrote.
//
// The consoles are driven over their TCP ports with the run_tmux cos_deadstart script, so the
// run goes through a real COS deadstart.
//
//   Vtb_iop <dir> <cfg> [--iops 0,1,3] [--max N] [--quiet]
//     dir: a COS run directory (disk images, boot tape, target/cos_117/iop_kern.bin)
//     N:   stop after N reference instructions on the first selected IOP (default: COS STARTUP COMPLETE)
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <memory>
#include <sstream>
#include <iostream>
#include <fstream>
#include <functional>
#include <chrono>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <boost/property_tree/ptree.hpp>
#include <boost/asio.hpp>
#include <boost/thread.hpp>
#include <boost/timer/timer.hpp>
#include <boost/variant.hpp>
#include <boost/filesystem.hpp>

#define protected public       // reach IopCpu_c's state; access specifiers do not change layout
#include "cray_mainframe.h"
#include "cray_cpu.h"
#include "iop_cluster.h"
#include "cray_iop.h"
#undef protected

#include "Viop_cpu.h"
#include "Viop_cpu___024root.h"
#include "verilated.h"

double sc_time_stamp() { return 0; }

// virtual time for the simulator (boost_timer_shim.cpp): 80 ns a loop, a loop being one
// instruction on every IOP, about the rate cray_sim runs the IOPs at
extern boost::timer::nanosecond_type (*g_timer_shim_now)();
static uint64_t gLoops = 0;

// ------------------------------------------------------------------------- consoles
struct Console {
    int port, fd = -1;
    std::string out;          // everything received (telnet negotiation removed)
    size_t mark = 0;          // matches are searched from here
};
static std::vector<Console> gCons;

static void ConsolePoll(bool aEcho) {
    for (auto &C : gCons) {
        if (C.fd < 0) {
            int fd = socket(AF_INET, SOCK_STREAM, 0);
            sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(C.port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            if (connect(fd, (sockaddr *)&a, sizeof(a)) == 0) {
                fcntl(fd, F_SETFL, O_NONBLOCK);
                C.fd = fd;
            } else close(fd);
            continue;
        }
        unsigned char buf[4096];
        ssize_t n = recv(C.fd, buf, sizeof(buf), 0);
        if (n <= 0) continue;
        for (ssize_t i = 0; i < n; ++i) {
            unsigned char ch = buf[i];
            if (ch == 0xff && i + 2 < n) { i += 2; continue; }   // IAC cmd opt
            if (ch == 0 || ch == '\r') continue;
            C.out += char(ch);
            if (aEcho) { std::printf("%c", ch >= 0x20 || ch == '\n' ? ch : '.'); }
        }
        if (aEcho) std::fflush(stdout);
    }
}
static void ConsoleSend(Console &C, const std::string &aStr) {
    std::string s = aStr + "\r";
    ::send(C.fd, s.data(), s.size(), 0);
}

struct Step { const char *match; const char *send; };
// run_tmux cos_deadstart
static const Step gScript[] = {
    { "AUTODMP",                "START COS_117 DEADSTART" },
    { "START COMPLETE",          "STATION" },
    { "CRAY STATION",           "LOGON" },
    { "COS 1.17",               "STMSG" },
    { "TO CONTINUE",            "REPLY,0,GO" },
    { "TO PROCEED",             "REPLY,9,CONTINUE" },
    { "END OF DATA",            "STMSG,INFO" },
    { "VALIDATED SUCCESSFULLY", "+" },
    { "STARTUP COMPLETE",       nullptr },
};

// ------------------------------------------------------------------------- one RTL IOP
struct RtlIop {
    IopCpu_c &G;
    std::unique_ptr<Viop_cpu> M;
    int idx;
    uint64_t steps = 0, cycles = 0, ios = 0, ints = 0;
    // memory port
    uint16_t lat_addr = 0;
    bool     ov = false;
    uint16_t ov_addr = 0, ov_old = 0;
    bool     wrote = false;
    uint16_t w_addr = 0, w_data = 0;

    RtlIop(IopCpu_c &aG, int aIdx) : G(aG), M(new Viop_cpu), idx(aIdx) {
        M->clk = 0; M->rst_n = 0; M->mc = 0; M->stall = 0; M->io_ack = 0;
        M->rst_n = 1; M->eval(); M->rst_n = 0; M->eval(); M->rst_n = 1; M->eval();
    }
    uint16_t Mem(uint16_t a) const {
        if (ov && a == ov_addr) return ov_old;
        return G.IoMemAccess<uint16_t>(a);
    }
    // one clock; the outside channel request is answered with aIoData
    void Clock(uint16_t aIoData, bool &aSawIo, uint8_t &aCh, uint8_t &aFn, uint16_t &aWdata) {
        M->mem_rdata = Mem(lat_addr);
        M->io_ack = 0;
        if (M->io_req) {
            aSawIo = true; aCh = M->io_chan; aFn = M->io_fn; aWdata = M->io_wdata;
            M->io_ack = 1; M->io_rdata = aIoData;
        }
        M->eval();
        // rising edge: memory port
        if (M->mem_we) { wrote = true; w_addr = M->mem_addr; w_data = M->mem_wdata; }
        lat_addr = M->mem_addr;
        M->clk = 1; M->eval();
        M->clk = 0; M->mem_rdata = Mem(lat_addr); M->eval();
        ++cycles;
    }
};

static bool gFail = false;
#define CHECK(cond, ...) do { if (!(cond)) { std::printf("\nIOP%d MISMATCH at step %llu P=%04x: ", R.idx, (unsigned long long)R.steps, P0); std::printf(__VA_ARGS__); std::printf("\n"); gFail = true; return false; } } while (0)

// IopCpu_c::Tick for one instruction, with the RTL alongside
static bool LockStep(RtlIop &R) {
    IopCpu_c &G = R.G;
    auto &S = G.mState;
    for (auto &Ch : G.mIoTickChannels) Ch->Tick();
    if (MultiThreadedSupport) {
        for (auto *Ch : G.mIoChannels) if (Ch != nullptr && Ch->StallIop()) return true;
    }
    // channel status, as the interrupt check is about to see it
    uint64_t present = 0, done = 0, busy = 0, intr = 0;
    for (int i = 4; i < 42; ++i) {
        IopChannel_i *Ch = G.mIoChannels[i];
        if (Ch == nullptr) continue;
        present |= 1ull << i;
        if (Ch->GetDone()) done |= 1ull << i;
        if (Ch->GetBusy()) busy |= 1ull << i;
        if (Ch->GetInterrupt()) intr |= 1ull << i;
    }
    R.M->ch_present = present; R.M->ch_done = done; R.M->ch_busy = busy; R.M->ch_int = intr;

    // reference: interrupt, then one instruction
    bool took_int = false;
    if (S.I != 0) {
        bool HaveInterrupt = false;
        for (auto *Ch : G.mIoChannels) if (Ch != nullptr && Ch->GetInterrupt() != 0) { HaveInterrupt = true; break; }
        if (HaveInterrupt) {
            if (S.InReset) G.mInstCnt = 0;
            S.InReset = false;
            S.I = 0;
            S.ChannelPXS.Push(S.P);
            S.P = S.ChannelPXS.GetAt(0);
            took_int = true;
        }
    }
    uint16_t P0 = S.P;
    if (S.InReset) {
        // nothing runs: the RTL must stay in reset too
        bool io = false; uint8_t ch, fn; uint16_t wd;
        R.Clock(0, io, ch, fn, wd);
        CHECK(R.M->in_reset && !R.M->retire, "RTL left reset, the reference did not");
        return true;
    }
    // the instruction about to run
    uint16_t ir = G.IoMemAccess<uint16_t>(P0);
    uint16_t f = ir >> 9, d = ir & 0x1ff;
    uint16_t Apre = S.A, Bpre = S.B;
    R.ov = false; R.wrote = false;
    bool is_store = (f >= 034 && f <= 037);
    if (is_store) { R.ov = true; R.ov_addr = S.OperandRegisters[d]; R.ov_old = G.IoMemAccess<uint16_t>(R.ov_addr); }
    uint16_t io_chan = (f >= 0160) ? Bpre : d;
    bool is_io = (f >= 0140);
    bool out_io = is_io && io_chan < 42 && G.mIoChannels[io_chan] != nullptr && io_chan >= 4;

    G.mInstCnt++;
    G.SingleStep();
    ++R.steps;
    if (took_int) ++R.ints;

    // RTL: until it retires
    bool saw_io = false; uint8_t ch = 0, fn = 0; uint16_t wd = 0;
    int n = 0;
    do {
        R.Clock(S.A, saw_io, ch, fn, wd);
        if (++n > 64) CHECK(false, "RTL did not retire (f=%03o)", f);
    } while (!R.M->retire);
    R.ov = false;

    // compare
    auto &T = *R.M->rootp;
    CHECK(saw_io == out_io, "outside I/O: RTL %d reference %d (f=%03o chan %d)", saw_io, out_io, f, io_chan);
    if (out_io) {
        ++R.ios;
        CHECK(ch == io_chan && fn == (f & 0xf) && wd == Apre, "I/O: RTL chan %d fn %o A %04x, reference chan %d fn %o A %04x", ch, fn, wd, io_chan, f & 0xf, Apre);
    }
    CHECK(R.wrote == is_store, "memory write: RTL %d, reference store %d (f=%03o)", R.wrote, is_store, f);
    if (is_store) CHECK(R.w_addr == R.ov_addr && R.w_data == G.IoMemAccess<uint16_t>(R.ov_addr),
                        "store: RTL (%04x)=%04x, reference (%04x)=%04x", R.w_addr, R.w_data, R.ov_addr, G.IoMemAccess<uint16_t>(R.ov_addr));
    CHECK(T.iop_cpu__DOT__p == S.P, "P: RTL %04x reference %04x (f=%03o)", T.iop_cpu__DOT__p, S.P, f);
    CHECK(T.iop_cpu__DOT__a == S.A, "A: RTL %04x reference %04x (f=%03o)", T.iop_cpu__DOT__a, S.A, f);
    CHECK(T.iop_cpu__DOT__c == S.Carry, "C: RTL %d reference %d (f=%03o)", T.iop_cpu__DOT__c, S.Carry, f);
    CHECK(T.iop_cpu__DOT__b == S.B, "B: RTL %03x reference %03x (f=%03o)", T.iop_cpu__DOT__b, S.B, f);
    CHECK(T.iop_cpu__DOT__i_en == S.I, "I: RTL %d reference %d (f=%03o)", T.iop_cpu__DOT__i_en, S.I, f);
    CHECK(T.iop_cpu__DOT__iset_wait == S.ISetIsWaiting, "I wait: RTL %d reference %d (f=%03o)", T.iop_cpu__DOT__iset_wait, S.ISetIsWaiting, f);
    CHECK(T.iop_cpu__DOT__e == S.ChannelPXS.mE, "E: RTL %d reference %d (f=%03o)", T.iop_cpu__DOT__e, S.ChannelPXS.mE, f);
    CHECK(T.iop_cpu__DOT__pxs_bf == S.ChannelPXS.mBundaryFlag && T.iop_cpu__DOT__pxs_ie == S.ChannelPXS.mInterruptEnabled,
          "PXS flags: RTL %d/%d reference %d/%d", T.iop_cpu__DOT__pxs_bf, T.iop_cpu__DOT__pxs_ie, S.ChannelPXS.mBundaryFlag, S.ChannelPXS.mInterruptEnabled);
    CHECK(T.iop_cpu__DOT__pfr_flag == S.ChannelPFR.mRequestFlag && T.iop_cpu__DOT__pfr_ie == S.ChannelPFR.mInterruptEnabled &&
          T.iop_cpu__DOT__pfr_idx == S.ChannelPFR.mRequestIdx, "PFR differs");
    for (int i = 0; i < 16; ++i)
        CHECK(T.iop_cpu__DOT__stk[i] == S.ChannelPXS.mProgramExitStack[i], "exit stack[%d]: RTL %04x reference %04x", i, T.iop_cpu__DOT__stk[i], S.ChannelPXS.mProgramExitStack[i]);
    if (f >= 024 && f <= 027) CHECK(T.iop_cpu__DOT__orf[d] == S.OperandRegisters[d], "OR[%d]: RTL %04x reference %04x", d, T.iop_cpu__DOT__orf[d], S.OperandRegisters[d]);
    if (f >= 064 && f <= 067) CHECK(T.iop_cpu__DOT__orf[Bpre] == S.OperandRegisters[Bpre], "OR[%d]: RTL %04x reference %04x", Bpre, T.iop_cpu__DOT__orf[Bpre], S.OperandRegisters[Bpre]);
    if ((R.steps & 0xffff) == 0)
        for (int i = 0; i < 512; ++i) CHECK(T.iop_cpu__DOT__orf[i] == S.OperandRegisters[i], "OR[%d]: RTL %04x reference %04x", i, T.iop_cpu__DOT__orf[i], S.OperandRegisters[i]);
    return true;
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 3) { std::fprintf(stderr, "usage: %s <dir> <cfg> [--iops 0,1,3] [--max N] [--quiet]\n", argv[0]); return 2; }
    std::string dir = argv[1], cfg = argv[2];
    std::vector<int> sel = {0, 1, 3};
    uint64_t max_steps = 0;
    bool echo = true;
    for (int i = 3; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--iops" && i + 1 < argc) {
            sel.clear(); std::stringstream ss(argv[++i]); std::string t;
            while (std::getline(ss, t, ',')) sel.push_back(std::atoi(t.c_str()));
        } else if (a == "--max" && i + 1 < argc) max_steps = std::strtoull(argv[++i], nullptr, 0);
        else if (a == "--quiet") echo = false;
    }
    if (chdir(dir.c_str()) != 0) { std::perror(dir.c_str()); return 2; }

    g_timer_shim_now = [] { return boost::timer::nanosecond_type(gLoops * 80); };
    Configuration_c Config;
    Config.Read(cfg.c_str());
    for (int p = 0; p < 8; ++p) gCons.push_back(Console{23000 + p});

    int rc = 0;
    try {
        Mainframe_c MF(Config, RootLogger, false, true);
        MF.DeadStart();
        auto &Cl = dynamic_cast<IopCluster_c &>(MF.GetIopCluster(0));
        std::vector<std::unique_ptr<RtlIop>> rtl(Cl.GetIopCnt());
        for (int i : sel) if (i < int(Cl.GetIopCnt())) rtl[i].reset(new RtlIop(Cl.GetIop(i), i));
        // the deadstart already happened in the reference (master clear and the MOS load): the RTL
        // is in the state of a master clear after reset, and the MOS done interrupt comes from outside

        size_t step = 0;
        uint64_t &loops = gLoops;
        auto t0 = std::chrono::steady_clock::now();
        RtlIop *lead = nullptr;
        for (auto &r : rtl) if (r && !lead) lead = r.get();
        while (!gFail) {
            for (size_t i = 0; i < Cl.GetIopCnt(); ++i) {
                if (rtl[i]) { if (!LockStep(*rtl[i])) break; }
                else Cl.GetIop(i).Tick();
            }
            if (gFail) break;
            for (auto &Cpu : MF.GetCpus()) Cpu.Tick();
            MF.UpdateRealTimeClock();
            MF.ChannelTick();
            if ((++loops & 0x3ff) == 0) {
                ConsolePoll(echo);
                if (step < sizeof(gScript) / sizeof(gScript[0])) {
                    for (auto &C : gCons) {
                        size_t at = C.out.find(gScript[step].match, C.mark);
                        if (at == std::string::npos) continue;
                        C.mark = at + std::strlen(gScript[step].match);
                        std::printf("\n[tb_iop: console %d matched \"%s\"%s%s%s]\n", C.port, gScript[step].match,
                                    gScript[step].send ? ", sending \"" : "", gScript[step].send ? gScript[step].send : "", gScript[step].send ? "\"" : "");
                        if (gScript[step].send) ConsoleSend(C, gScript[step].send);
                        ++step;
                        break;
                    }
                }
                if ((loops & 0xfffff) == 0) {
                    double s = double(std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count()) / 1e3;
                    std::printf("\n[tb_iop: %.0f s", s);
                    for (auto &r : rtl) if (r) std::printf("  IOP%d %llu inst %llu int %llu io", r->idx, (unsigned long long)r->steps, (unsigned long long)r->ints, (unsigned long long)r->ios);
                    std::printf("]\n");
                    std::fflush(stdout);
                }
            }
            if (step == sizeof(gScript) / sizeof(gScript[0])) break;
            if (max_steps && lead && lead->steps >= max_steps) break;
        }
        std::printf("\n");
        for (auto &r : rtl) if (r) std::printf("IOP%d: %llu instructions (%llu interrupts, %llu outside I/O) in lock step, %llu RTL clocks\n",
            r->idx, (unsigned long long)r->steps, (unsigned long long)r->ints, (unsigned long long)r->ios, (unsigned long long)r->cycles);
        if (gFail) { std::printf("FAIL\n"); rc = 1; }
        else std::printf("PASS%s\n", step == sizeof(gScript) / sizeof(gScript[0]) ? " (COS STARTUP COMPLETE)" : "");
    } catch (std::exception &Ex) {
        std::printf("\nexception: %s\n", Ex.what());
        rc = 1;
    }
    std::fflush(stdout);
    _exit(rc);     // the simulator's threads and sockets: no orderly teardown needed
}
