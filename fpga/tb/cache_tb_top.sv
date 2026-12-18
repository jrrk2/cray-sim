// mem_cache + ddr_bridge for tb/tb_cache.cpp: a small cache in front of a small AXI memory
module cache_tb_top #(
    parameter int AW = 12,
    parameter int LINES_LOG2 = 4,
    parameter     ROM_INIT = "",
    parameter int ROM_WORDS = 64,
    parameter logic [AW-1:0] ROM_BASE = 12'h800
) (
    input  logic               clk, rst_n, ui_clk, ui_rst_n, ui_calib,
    output logic               ready, mem_err,
    input  logic [2:0]         c_req, c_we,
    input  logic [2:0][AW-1:0] c_addr,
    input  logic [2:0][63:0]   c_wdata,
    output logic [2:0]         c_ack,
    output logic [63:0]        c_rdata,
    output logic [31:0]        n_access, n_miss,
    output logic [4:0]  m_awid,  output logic [29:0] m_awaddr, output logic [7:0] m_awlen, output logic [2:0] m_awsize,
    output logic [1:0]  m_awburst, output logic m_awvalid, input logic m_awready,
    output logic [63:0] m_wdata, output logic [7:0] m_wstrb, output logic m_wlast, output logic m_wvalid, input logic m_wready,
    input  logic [1:0]  m_bresp, input logic m_bvalid, output logic m_bready,
    output logic [4:0]  m_arid,  output logic [29:0] m_araddr, output logic [7:0] m_arlen, output logic [2:0] m_arsize,
    output logic [1:0]  m_arburst, output logic m_arvalid, input logic m_arready,
    input  logic [63:0] m_rdata, input logic [1:0] m_rresp, input logic m_rlast, input logic m_rvalid, output logic m_rready
);
    logic l_req, l_we, l_ack, mem_ok, ui_err;
    logic [AW-4:0] l_addr;
    logic [511:0] l_wdata, l_rdata;
    mem_cache #(.NC(3), .AW(AW), .LINES_LOG2(LINES_LOG2), .ROM_INIT(ROM_INIT), .ROM_WORDS(ROM_WORDS), .ROM_BASE(ROM_BASE)) u_cache (
        .clk, .rst_n, .mem_ok, .ready, .c_req, .c_we, .c_addr, .c_wdata, .c_ack, .c_rdata,
        .l_req, .l_we, .l_addr, .l_wdata, .l_ack, .l_rdata, .n_access, .n_miss);
    ddr_bridge #(.LW(AW - 3)) u_bridge (
        .clk, .rst_n, .l_req, .l_we, .l_addr, .l_wdata, .l_ack, .l_rdata, .mem_ok, .err_c(mem_err),
        .ui_clk, .ui_rst_n, .ui_calib,
        .awid(m_awid), .awaddr(m_awaddr), .awlen(m_awlen), .awsize(m_awsize), .awburst(m_awburst), .awvalid(m_awvalid), .awready(m_awready),
        .wdata(m_wdata), .wstrb(m_wstrb), .wlast(m_wlast), .wvalid(m_wvalid), .wready(m_wready),
        .bresp(m_bresp), .bvalid(m_bvalid), .bready(m_bready),
        .arid(m_arid), .araddr(m_araddr), .arlen(m_arlen), .arsize(m_arsize), .arburst(m_arburst), .arvalid(m_arvalid), .arready(m_arready),
        .rdata(m_rdata), .rresp(m_rresp), .rlast(m_rlast), .rvalid(m_rvalid), .rready(m_rready), .err(ui_err));
endmodule
