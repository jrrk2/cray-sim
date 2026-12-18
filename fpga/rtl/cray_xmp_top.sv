// Cray X-MP single-CPU system for an FPGA: CPU, shared registers, on-chip main memory,
// real-time clock and programmable-clock prescaler.
//
// Main memory is block RAM here (MEM_AW = 18: 256K words = 2 MB, 512 RAMB36; the VC707's
// XC7VX485T has 1030). MEM_INIT optionally preloads it ($readmemh, one 64-bit word per line).
// The CPU memory port is a simple request/acknowledge interface, so a DDR controller can
// replace the block RAM for a full-size (multi-megaword) memory without touching the CPU.
//
// The I/O subsystem (IOPs and channels) is not part of this design: the channel port is brought
// out for an external I/O implementation (rtl/iop/iop_cluster.sv), which reaches main memory
// through the DMA port.  Memory can also be preloaded through the load port (e.g. from a host
// link) before deadstart.  The memory is dual ported: the CPU on one port, the load port (when
// ld_en) or the DMA port on the other.
module cray_xmp_top #(
    parameter int MEM_AW      = 18,
    parameter     MEM_INIT    = "",
    parameter int PCI_DIVIDE  = 1,          // CPU clocks per programmable-clock decrement
    parameter int RTC_DIVIDE  = 1,          // CPU clocks per real-time clock increment
    // EXT_MEM: no block RAM here; the CPU's port (em_*) and the DMA port (ed_*) go outside, to a
    // memory with the same protocol (held until ack, read data with ack, any latency)
    parameter bit EXT_MEM     = 1'b0
) (
    input  logic               clk,
    input  logic               rst_n,

    // control
    input  logic               master_clear,
    input  logic               deadstart,
    input  logic               io_int,
    output logic               cpu_running,
    output logic               terminated,

    // memory load/inspect port (used while the CPU is in reset)
    input  logic               ld_en,
    input  logic               ld_we,
    input  logic [MEM_AW-1:0]  ld_addr,
    input  logic [63:0]        ld_wdata,
    output logic [63:0]        ld_rdata,

    // DMA port (I/O channels): held until dma_ack, read data with dma_ack
    input  logic               dma_req,
    input  logic               dma_we,
    input  logic [MEM_AW-1:0]  dma_addr,
    input  logic [63:0]        dma_wdata,
    output logic               dma_ack,
    output logic [63:0]        dma_rdata,

    // external memory (EXT_MEM): the CPU's port, the DMA port
    output logic               em_req,
    output logic               em_we,
    output logic [MEM_AW-1:0]  em_addr,
    output logic [63:0]        em_wdata,
    input  logic               em_ack,
    input  logic [63:0]        em_rdata,
    output logic               ed_req,
    output logic               ed_we,
    output logic [MEM_AW-1:0]  ed_addr,
    output logic [63:0]        ed_wdata,
    input  logic               ed_ack,
    input  logic [63:0]        ed_rdata,

    // I/O channel port
    output logic               ch_valid,
    output logic [1:0]         ch_op,
    output logic [23:0]        ch_num,
    output logic [23:0]        ch_wdata,
    input  logic [23:0]        ch_addr_rdata,
    input  logic               ch_err_rdata,
    input  logic [23:0]        ch_int_id,

    // an access past the memory built (sticky; see cray_cpu)
    output logic               mem_wrap,
    output logic [23:0]        mem_wrap_addr
);
    // ---------------------------------------------------------------- clocks
    logic [63:0] rtc;
    logic        rtc_we;
    logic [63:0] rtc_wdata;
    logic [$clog2(RTC_DIVIDE+1)-1:0] rtc_div;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rtc <= '0; rtc_div <= '0;
        end else if (rtc_we) begin
            rtc <= rtc_wdata; rtc_div <= '0;
        end else if (int'(rtc_div) == RTC_DIVIDE - 1) begin
            rtc <= rtc + 64'd1; rtc_div <= '0;
        end else begin
            rtc_div <= rtc_div + 1'b1;
        end
    end

    // programmable clock: decrement requests are held until the CPU starts its next slot
    logic pci_tick;
    logic [$clog2(PCI_DIVIDE+1)-1:0] pci_div;
    logic slot_done;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pci_tick <= 1'b0; pci_div <= '0;
        end else begin
            if (slot_done) pci_tick <= 1'b0;
            if (int'(pci_div) == PCI_DIVIDE - 1) begin
                pci_div <= '0; pci_tick <= 1'b1;
            end else begin
                pci_div <= pci_div + 1'b1;
            end
        end
    end

    // ---------------------------------------------------------------- CPU
    logic               mem_req, mem_we, mem_ack;
    logic [MEM_AW-1:0]  mem_addr;
    logic [63:0]        mem_wdata, mem_rdata;
    logic [1:0]         slot_kind;
    logic               sim_terminate;
    logic [3:0]         ipi_out;
    logic [2:0]         cl_num, cl_idx;
    logic [23:0]        cl_sb_rdata;
    logic [63:0]        cl_st_rdata, cl_wdata;
    logic [31:0]        cl_sm_rdata, cl_sm_wdata;
    logic               cl_sb_we, cl_st_we, cl_sm_we, cl_sm_set, cl_sm_clr, ts_blocked, deadlock;
    logic [4:0]         cl_sm_idx;

    cray_cpu #(.MEM_AW(MEM_AW), .CPU_ID(2'd0), .SIM_COMPAT(1'b0)) u_cpu (
        .clk, .rst_n, .step_en(1'b1), .slot_done, .slot_kind, .sim_terminate,
        .mem_req, .mem_we, .mem_addr, .mem_wdata, .mem_ack, .mem_rdata, .mem_wrap, .mem_wrap_addr,
        .master_clear, .deadstart, .ipi_in(1'b0), .deadlock_in(deadlock), .io_int_in(io_int), .ipi_out,
        .pci_tick,
        .rtc, .rtc_we, .rtc_wdata,
        .cl_num, .cl_idx, .cl_sb_rdata, .cl_st_rdata, .cl_sm_rdata,
        .cl_sb_we, .cl_st_we, .cl_sm_we, .cl_sm_set, .cl_sm_clr, .cl_sm_idx, .cl_wdata, .cl_sm_wdata,
        .ts_blocked,
        .ch_valid, .ch_op, .ch_num, .ch_wdata, .ch_addr_rdata, .ch_err_rdata, .ch_int_id
    );

    cray_cluster u_cluster (
        .clk, .rst_n, .cl_num, .cl_idx,
        .sb_rdata(cl_sb_rdata), .st_rdata(cl_st_rdata), .sm_rdata(cl_sm_rdata),
        .sb_we(cl_sb_we), .st_we(cl_st_we), .sm_we(cl_sm_we), .sm_set(cl_sm_set), .sm_clr(cl_sm_clr),
        .sm_idx(cl_sm_idx), .wdata(cl_wdata), .sm_wdata(cl_sm_wdata),
        .ts_blocked, .deadlock
    );

    // ---------------------------------------------------------------- main memory
    if (EXT_MEM) begin : g_ext
        assign em_req = mem_req;  assign em_we = mem_we;  assign em_addr = mem_addr;  assign em_wdata = mem_wdata;
        assign mem_ack = em_ack;  assign mem_rdata = em_rdata;
        assign ed_req = dma_req;  assign ed_we = dma_we;  assign ed_addr = dma_addr;  assign ed_wdata = dma_wdata;
        assign dma_ack = ed_ack;  assign dma_rdata = ed_rdata;
        assign ld_rdata = '0;
        // the loader port needs the block RAM
        initial if (MEM_INIT != "") $fatal(1, "cray_xmp_top: MEM_INIT with EXT_MEM");
    end else begin : g_bram
        assign em_req = 1'b0;  assign em_we = 1'b0;  assign em_addr = '0;  assign em_wdata = '0;
        assign ed_req = 1'b0;  assign ed_we = 1'b0;  assign ed_addr = '0;  assign ed_wdata = '0;
        // block RAM
        (* ram_style = "block" *) logic [63:0] ram [2**MEM_AW];
        initial if (MEM_INIT != "") $readmemh(MEM_INIT, ram);
        logic [MEM_AW-1:0] ram_addr, rb_addr;
        logic              ram_we, rb_we;
        logic [63:0]       ram_wdata, ram_q, rb_wdata, rb_q;
        logic              ack_q, dack_q;

        assign ram_addr  = mem_addr;
        assign ram_we    = mem_req & mem_we & ~ack_q;
        assign ram_wdata = mem_wdata;
        always_comb begin
            if (ld_en) begin
                rb_addr = ld_addr;   rb_we = ld_we;                      rb_wdata = ld_wdata;
            end else begin
                rb_addr = dma_addr;  rb_we = dma_req & dma_we & ~dack_q; rb_wdata = dma_wdata;
            end
        end
        always_ff @(posedge clk) begin
            if (ram_we) ram[ram_addr] <= ram_wdata;
            ram_q <= ram[ram_addr];
        end
        always_ff @(posedge clk) begin
            if (rb_we) ram[rb_addr] <= rb_wdata;
            rb_q <= ram[rb_addr];
        end
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin ack_q <= 1'b0; dack_q <= 1'b0; end
            else begin
                ack_q  <= mem_req & ~ack_q;
                dack_q <= dma_req & ~dack_q & ~ld_en;
            end
        end
        assign mem_ack   = ack_q;
        assign mem_rdata = ram_q;
        assign ld_rdata  = rb_q;
        assign dma_ack   = dack_q;
        assign dma_rdata = rb_q;

    end

    // ---------------------------------------------------------------- status
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cpu_running <= 1'b0; terminated <= 1'b0;
        end else begin
            if (slot_done) cpu_running <= (slot_kind != 2'd0);
            if (sim_terminate) terminated <= 1'b1;
            if (master_clear) terminated <= 1'b0;
        end
    end
endmodule
