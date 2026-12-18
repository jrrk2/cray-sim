// Drives the Verilated tb_top: memory model, RTC, interrupts, one-slot stepping and access to
// the CPU's architectural state.
#pragma once
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>
#include "Vtb_top.h"
#include "Vtb_top___024root.h"
#include "verilated.h"
#include "xmp_image.h"

constexpr int    kMemAw    = 16;
constexpr size_t kMemWords = size_t(1) << kMemAw;

#define CPU(x)     (top->rootp->tb_top__DOT__u_cpu__DOT__##x)
#define CLUSTER(x) (top->rootp->tb_top__DOT__u_cluster__DOT__##x)

struct Rtl {
    std::unique_ptr<Vtb_top> top;
    std::vector<uint64_t>    mem;
    uint64_t rtc = 0;
    uint64_t cycles = 0;
    bool     ack_prev = false;
    bool     terminated = false;
    unsigned ipi_sent = 0;              // OR of ipi_out pulses seen
    unsigned ch_ops = 0;                // number of channel operations seen
    uint32_t last_ch_num = 0, last_ch_wdata = 0;
    unsigned last_ch_op = 0;

    Rtl() : top(std::make_unique<Vtb_top>()), mem(kMemWords, 0) {
        top->clk = 0; top->rst_n = 0; top->step_en = 1; top->pci_tick = 1;
        top->master_clear = 0; top->deadstart = 0; top->ipi_in = 0; top->io_int_in = 0;
        top->deadlock_en = 0; top->deadlock_ext = 0;
        top->ch_addr_rdata = 0; top->ch_err_rdata = 0; top->ch_int_id = 0;
        top->mem_ack = 0; top->mem_rdata = 0; top->rtc = 0;
        top->eval();
        cycle(); cycle();
        top->rst_n = 1;
        top->eval();
    }
    ~Rtl() { top->final(); }

    void cycle() {
        bool ack = false;
        if (top->mem_req && !ack_prev) {
            size_t a = size_t(top->mem_addr) & (kMemWords - 1);
            if (top->mem_we) mem[a] = top->mem_wdata;
            else             top->mem_rdata = mem[a];
            ack = true;
        }
        top->mem_ack = ack;
        top->rtc = rtc;
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        ack_prev = ack;
        ++cycles;
        if (top->rtc_we)        rtc = top->rtc_wdata;
        if (top->ipi_out)       ipi_sent |= top->ipi_out;
        if (top->sim_terminate) terminated = true;
        if (top->ch_valid) { ++ch_ops; last_ch_op = top->ch_op; last_ch_num = top->ch_num; last_ch_wdata = top->ch_wdata; }
    }

    // Run one slot (exchange, instruction or idle tick). Returns the slot kind or -1 on timeout.
    int slot(unsigned long max_cycles = 1000000) {
        for (unsigned long n = 0; n < max_cycles; ++n) {
            cycle();
            // one-shot inputs are applied for exactly one clock edge
            top->deadstart = 0; top->ipi_in = 0; top->io_int_in = 0; top->deadlock_ext = 0; top->master_clear = 0;
            if (top->slot_done) return top->slot_kind;
        }
        return -1;
    }

    // architectural state
    uint32_t P()             { return CPU(p); }
    uint32_t A(int n)        { return CPU(areg)[n]; }
    uint64_t S(int n)        { return CPU(sreg)[n]; }
    uint32_t B(int n)        { return CPU(breg)[n]; }
    uint64_t T(int n)        { return CPU(treg)[n]; }
    uint64_t V(int r, int e) { return CPU(vreg)[r * 64 + e]; }
    uint32_t VL()            { return CPU(vl); }
    uint64_t VM()            { return CPU(vm); }
    uint32_t XA()            { return CPU(xa); }
    uint32_t IBA()           { return CPU(iba); }
    uint32_t ILA()           { return CPU(ila); }
    uint32_t DBA()           { return CPU(dba); }
    uint32_t DLA()           { return CPU(dla); }
    uint32_t Mode()          { return CPU(mode); }
    uint32_t Flags()         { return CPU(flags); }
    uint32_t Cluster()       { return CPU(cluster); }
    bool     PS()            { return CPU(ps); }
    bool     EAM()           { return CPU(eam); }
    bool     VNU()           { return CPU(vnu); }
    bool     ESVL()          { return CPU(esvl); }
    uint32_t PciLimit()      { return CPU(pci_limit); }
    uint32_t PciCount()      { return CPU(pci_count); }
    bool     PciEn()         { return CPU(pci_en); }
    bool     InReset()       { return CPU(in_reset); }
    bool     TsBlocked()     { return top->rootp->tb_top__DOT__ts_blocked; }
    uint32_t Ip1()           { return CPU(ip1); }
    uint32_t Ip2()           { return CPU(ip2); }
    uint32_t SB(int c, int n) { return CLUSTER(sb_mem)[8 * c + n]; }
    uint64_t ST(int c, int n) { return CLUSTER(st_mem)[8 * c + n]; }
    uint32_t SM(int c)        { return CLUSTER(sm_mem)[c]; }
};

