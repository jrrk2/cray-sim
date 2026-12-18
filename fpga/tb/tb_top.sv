// Test-bench top: one CPU plus its cluster registers. Memory, RTC, channels and interrupts are
// driven by the C++ test bench.
module tb_top #(
    parameter int MEM_AW     = 16,
    parameter bit SIM_COMPAT = 1'b1
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               step_en,
    output logic               slot_done,
    output logic [1:0]         slot_kind,
    output logic               sim_terminate,
    output logic               mem_req,
    output logic               mem_we,
    output logic [MEM_AW-1:0]  mem_addr,
    output logic [63:0]        mem_wdata,
    input  logic               mem_ack,
    input  logic [63:0]        mem_rdata,
    input  logic               master_clear,
    input  logic               deadstart,
    input  logic               ipi_in,
    input  logic               io_int_in,
    input  logic               deadlock_en,     // route cluster deadlock detection to the CPU
    input  logic               deadlock_ext,    // external deadlock interrupt (pulse)
    output logic [3:0]         ipi_out,
    input  logic               pci_tick,
    input  logic [63:0]        rtc,
    output logic               rtc_we,
    output logic [63:0]        rtc_wdata,
    output logic               ch_valid,
    output logic [1:0]         ch_op,
    output logic [23:0]        ch_num,
    output logic [23:0]        ch_wdata,
    input  logic [23:0]        ch_addr_rdata,
    input  logic               ch_err_rdata,
    input  logic [23:0]        ch_int_id
);
    logic [2:0]  cl_num, cl_idx;
    logic [23:0] cl_sb_rdata;
    logic [63:0] cl_st_rdata, cl_wdata;
    logic [31:0] cl_sm_rdata, cl_sm_wdata;
    logic        cl_sb_we, cl_st_we, cl_sm_we, cl_sm_set, cl_sm_clr, ts_blocked, deadlock;
    logic [4:0]  cl_sm_idx;

    logic        mem_wrap_nc;          // the testbench's memory is the size the test asks for
    logic [23:0] mem_wrap_addr_nc;
    cray_cpu #(.MEM_AW(MEM_AW), .CPU_ID(2'd0), .SIM_COMPAT(SIM_COMPAT)) u_cpu (
        .clk, .rst_n, .step_en, .slot_done, .slot_kind, .sim_terminate,
        .mem_req, .mem_we, .mem_addr, .mem_wdata, .mem_ack, .mem_rdata, .mem_wrap(mem_wrap_nc), .mem_wrap_addr(mem_wrap_addr_nc),
        .master_clear, .deadstart, .ipi_in, .deadlock_in((deadlock & deadlock_en) | deadlock_ext), .io_int_in, .ipi_out, .pci_tick,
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
endmodule
