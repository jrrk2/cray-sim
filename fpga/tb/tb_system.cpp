// xmp_system (Cray CPU + IOP cluster + MIOP console byte stream + the device processor running
// fw/ios_fw) deadstarting the IOS from the buffer memory image, as the VC707 build does; console
// output (with the firmware's messages) is printed.  With --sd, the SD card is that image
// (tools/mksd.py), behind a model of the SD host (sd_host_model.h); without it there is no card.
// The UART stream tags each console's output ("\r\n[k] " when the speaker changes); --send MATCH TEXT
// types TEXT and a carriage return into the console that printed MATCH, once it has (in order).
//   Vxmp_system [--cycles N] [--sd IMAGE] [--expect TEXT]... [--send MATCH TEXT]...
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include <memory>
#include "Vxmp_system.h"
#include "Vxmp_system___024root.h"
#include <map>
#include <algorithm>
#include "sd_host_model.h"
#ifdef DDR_MODEL
#include "axi_mem_model.h"
#endif
#include "verilated.h"
double sc_time_stamp() { return 0; }
// bits [lsb +: n] of a wide signal
template <class W> static uint32_t field(const W &w, int lsb, int n) {
    uint32_t v = 0;
    for (int b = 0; b < n; b++) if (w[(lsb + b) / 32] >> ((lsb + b) % 32) & 1) v |= 1u << b;
    return v;
}
int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    uint64_t max_cycles = 60000000;
    uint64_t progress = 0;
    std::map<int, int> phist[3];          // --progress N: a status line on stderr every N cycles
    std::vector<std::string> expect;
    std::string sd_image;
    std::vector<std::pair<std::string, std::string>> sends;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--cycles" && i + 1 < argc) max_cycles = std::strtoull(argv[++i], nullptr, 0);
        else if (a == "--expect" && i + 1 < argc) expect.push_back(argv[++i]);
        else if (a == "--progress" && i + 1 < argc) progress = std::strtoull(argv[++i], nullptr, 0);
        else if (a == "--sd" && i + 1 < argc) sd_image = argv[++i];
        else if (a == "--send" && i + 2 < argc) { sends.push_back({argv[i + 1], argv[i + 2]}); i += 2; }
        else { std::fprintf(stderr, "unknown argument %s\n", a.c_str()); return 2; }
    }
    SdHostModel sd(sd_image);
    bool sd_ack = false;
    uint64_t sd_rdata = 0;
    std::unique_ptr<Vxmp_system> M(new Vxmp_system);
    M->clk = 0; M->rst_n = 1; M->deadstart = 0; M->con_rx_valid = 0; M->con_tx_busy = 0; M->eval();
    M->ui_clk = 0; M->ui_rst_n = 0; M->ui_calib = 0;
    M->rst_n = 0; M->eval(); M->rst_n = 1; M->ui_rst_n = 1; M->eval();
#ifdef DDR_MODEL
    // the MIG's AXI side: 64 MiB (central and buffer memory, 4M words each), ui_clk twice clk
    AxiMemModel ddr(64ull << 20);
#endif
    std::string out, who;                    // the stream, and the console each byte came from
    int cur = -1;                            // the speaker, from the tags
    size_t send_i = 0, send_from = 0;
    std::string typing;                      // bytes still to type
    uint64_t next_key = 0;
    int tx_busy = 0;                         // a byte takes 20 clocks here
    uint64_t cyc;
    for (cyc = 0; cyc < max_cycles; ++cyc) {
        M->deadstart = (cyc == 4);
        M->con_tx_busy = tx_busy > 0;
        M->sd_ack = sd_ack; M->sd_rdata = sd_rdata;
        M->eval();
        sd.clock(M->sd_req, M->sd_we, M->sd_addr, M->sd_be, M->sd_wdata, sd_ack, sd_rdata);
        M->con_rx_valid = 0;
        if (M->con_tx_start) {
            char c = M->con_tx_data;
            std::putchar(c == '\r' ? '\n' : c); std::fflush(stdout);
            out += c; who += char(cur); tx_busy = 20;
            size_t n = out.size();
            if (n >= 6 && out.compare(n - 6, 3, "\r\n[") == 0 && out[n - 2] == ']' && out[n - 1] == ' ')
                cur = out[n - 3] == 'F' ? -1 : out[n - 3] - '0';
            if (send_i < sends.size()) {
                size_t at = out.find(sends[send_i].first, send_from);
                if (at != std::string::npos) {
                    int k = who[at];
                    std::printf("\n[tb: \"%s\" on console %d: typing \"%s\"]\n", sends[send_i].first.c_str(), k, sends[send_i].second.c_str());
                    typing += "\x1b"; typing += char('0' + (k < 0 ? 0 : k));
                    typing += sends[send_i].second + "\r";
                    send_from = out.size(); ++send_i;
                    next_key = cyc + 20000;
                }
            }
        } else if (tx_busy) --tx_busy;
        if (!typing.empty() && cyc >= next_key) {
            M->con_rx_valid = 1; M->con_rx_data = typing[0]; typing.erase(0, 1); next_key = cyc + 2000;
        }
#ifdef DDR_MODEL
        M->ui_calib = cyc >= 100;               // calibration done
        ddr.pre(*M); M->clk = 1; M->ui_clk = 1; M->eval(); ddr.post(*M);
        M->ui_clk = 0; M->eval();
        ddr.pre(*M); M->ui_clk = 1; M->eval(); ddr.post(*M);
        M->clk = 0; M->ui_clk = 0; M->eval();
        if (M->mem_err) { std::printf("\nthe external memory answered with an error\n"); break; }
        if (cyc && cyc % 10000000 == 0 && !M->mem_ready) std::fprintf(stderr, "[tb: %lluM cycles, initialising the memory: %llu bursts written]\n",
                                                                    (unsigned long long)(cyc / 1000000), (unsigned long long)ddr.writes);
#else
        M->clk = 1; M->eval(); M->clk = 0; M->eval();
#endif
        if (M->fw_trap) { std::printf("\nfirmware trapped\n"); break; }
        if (M->buf_oor) {
            for (int n = 0; n < 3; n++) if (M->buf_oor >> n & 1)
                std::printf("\nIOP node %d: buffer memory address %06x is beyond the buffer memory built\n", n, field(M->buf_oor_addr, 24 * n, 24));
            break;
        }
        if (M->cpu_mem_wrap) { std::printf("\nCray CPU: address %06x is beyond the central memory built\n", M->cpu_mem_wrap_addr); break; }
        if (M->cm_oor) { std::printf("\nIOP DMA: central memory address %06x is beyond the central memory built\n", M->cm_oor_addr); break; }
        // where the IOPs spend their time: P sampled every 997 clocks, the most frequent per interval
        if (progress && cyc % 997 == 0) {
            auto &R = *M->rootp;
            phist[0][R.xmp_system__DOT__u_ios__DOT__g_iop__BRA__0__KET____DOT__u_cpu__DOT__p]++;
            phist[1][R.xmp_system__DOT__u_ios__DOT__g_iop__BRA__1__KET____DOT__u_cpu__DOT__p]++;
            phist[2][R.xmp_system__DOT__u_ios__DOT__g_iop__BRA__2__KET____DOT__u_cpu__DOT__p]++;
        }
        if (progress && cyc && cyc % progress == 0) {
            for (int n = 0; n < 3; n++) {
                std::vector<std::pair<int, int>> v;
                for (auto &kv : phist[n]) v.push_back({kv.second, kv.first});
                std::sort(v.rbegin(), v.rend());
                std::fprintf(stderr, "[tb:   IOP node %d P:", n);
                for (size_t i = 0; i < v.size() && i < 8; i++) std::fprintf(stderr, " %04x(%d)", v[i].second, v[i].first);
                std::fprintf(stderr, "]\n");
                phist[n].clear();
            }
        }
        if (progress && cyc && cyc % progress == 0)
            std::fprintf(stderr, "[tb: %lluM cycles, IOPs running %d%d%d, Cray CPU running %d, firmware status %08x, SD %llu reads %llu writes]\n",
                         (unsigned long long)(cyc / 1000000), M->iop_running & 1, (M->iop_running >> 1) & 1, (M->iop_running >> 2) & 1,
                         M->cpu_running, M->fw_status, (unsigned long long)sd.reads, (unsigned long long)sd.writes);
        if ((cyc & 0xfffff) == 0 && !expect.empty()) {
            bool all = true;
            for (auto &e : expect) all &= out.find(e) != std::string::npos;
            if (all) break;
        }
    }
    std::printf("\n%llu cycles, IOPs running %d%d%d, Cray CPU running %d, firmware status %08x, SD %llu commands %llu reads %llu writes\n",
                (unsigned long long)cyc, M->iop_running & 1, (M->iop_running >> 1) & 1, (M->iop_running >> 2) & 1, M->cpu_running,
                M->fw_status, (unsigned long long)sd.cmds, (unsigned long long)sd.reads, (unsigned long long)sd.writes);
#ifdef DDR_MODEL
    std::printf("memory: %s, cache %u accesses %u misses, DDR %llu burst reads %llu burst writes\n",
                M->mem_ready ? "ready" : "NOT READY", M->cache_access, M->cache_miss,
                (unsigned long long)ddr.reads, (unsigned long long)ddr.writes);
#endif
    bool fw_stop = (M->fw_status >> 28) & 1;
    if (fw_stop || M->fw_trap) std::printf("  firmware stopped on an error\n");
    bool pass = true;
    for (auto &e : expect) { bool s = out.find(e) != std::string::npos; std::printf("  %-30s %s\n", e.c_str(), s ? "seen" : "NOT SEEN"); pass &= s; }
    pass &= !fw_stop && !M->fw_trap && !M->buf_oor && !M->cpu_mem_wrap && !M->cm_oor && !M->mem_err && M->mem_ready;
    std::printf("%s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
