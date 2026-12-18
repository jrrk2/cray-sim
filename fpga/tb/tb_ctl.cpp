// Tests the VC707 controller (board/vc707/vc707_ctl.sv: Cray system + UART console + run
// sequencer) through its UART, with a short bit time: banner, the automatic first run, a
// repeated run started with 'd' (the exchange packet must be restored), 'm', and 'd' again.
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include "Vvc707_ctl.h"
#include "verilated.h"

constexpr int kDiv = 8;               // UART_DIV of this build

struct Bench {
    std::unique_ptr<Vvc707_ctl> top{new Vvc707_ctl};
    std::string out;
    // UART receive state (decoding the controller's transmit line)
    int rx_state = -1, rx_cnt = 0, rx_bit = 0, rx_byte = 0;
    // UART transmit state (driving the controller's receive line)
    std::string tx_queue;
    int tx_cnt = 0, tx_bit = -1;
    uint16_t tx_frame = 0;
    uint64_t cycle = 0;

    void tick() {
        // drive rx
        if (tx_bit < 0 && !tx_queue.empty()) {
            tx_frame = uint16_t(0x200 | (uint8_t(tx_queue[0]) << 1));
            tx_queue.erase(0, 1);
            tx_bit = 0; tx_cnt = 0;
        }
        top->uart_rx = tx_bit < 0 ? 1 : (tx_frame >> tx_bit) & 1;
        if (tx_bit >= 0 && ++tx_cnt == kDiv) { tx_cnt = 0; if (++tx_bit == 10) tx_bit = -1; }
        top->clk = 0; top->eval(); top->clk = 1; top->eval();
        ++cycle;
        // decode tx (sample mid-bit)
        int line = top->uart_tx;
        if (rx_state < 0) { if (!line) { rx_state = 0; rx_cnt = 0; } }
        else if (++rx_cnt == (rx_state == 0 ? kDiv / 2 : kDiv)) {
            rx_cnt = 0;
            if (rx_state >= 1 && rx_state <= 8) rx_byte |= line << (rx_state - 1);
            if (rx_state == 9) { out += char(rx_byte); rx_byte = 0; rx_state = -1; }
            else ++rx_state;
        }
    }
    // run until `want` appears in the output after position `from`; returns position or -1
    long wait_for(const std::string &want, size_t from, uint64_t max_cycles) {
        for (uint64_t n = 0; n < max_cycles; ++n) {
            tick();
            size_t p = out.find(want, from);
            if (p != std::string::npos && out.find("\n", p) != std::string::npos) return long(p);
        }
        return -1;
    }
};

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    Bench b;
    b.top->rst_n = 0; b.top->btn_deadstart = 0; b.top->btn_master_clear = 0; b.top->uart_rx = 1;
    b.tick(); b.tick(); b.top->rst_n = 1;
    int fails = 0;
    auto check = [&](bool ok, const char *what) { printf("  %s %s\n", ok ? "pass" : "FAIL", what); if (!ok) ++fails; };

    long p = b.wait_for("PASS ", 0, 2000000);
    check(b.out.find("Cray X-MP on VC707") != std::string::npos, "banner");
    check(p >= 0 && b.top->passed && !b.top->failed, "automatic first run passes");
    std::string first = p >= 0 ? b.out.substr(size_t(p), 13) : "";

    size_t mark = b.out.size();
    b.tx_queue = "d";
    p = b.wait_for("PASS ", mark, 2000000);
    check(p >= 0, "second run after 'd' passes (exchange packet restored)");
    std::string second = p >= 0 ? b.out.substr(size_t(p), 13) : "";
    check(!first.empty() && first == second, "both runs take the same number of cycles");

    mark = b.out.size();
    b.tx_queue = "m";
    check(b.wait_for("MC", mark, 200000) >= 0 && !b.top->passed, "'m' master clears");

    mark = b.out.size();
    b.tx_queue = "D";
    check(b.wait_for("PASS ", mark, 2000000) >= 0, "run after master clear passes");

    printf("UART transcript:\n%s", b.out.c_str());
    printf("%s\n", fails ? "FAIL" : "PASS");
    return fails ? 1 : 0;
}
