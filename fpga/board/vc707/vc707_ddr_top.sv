// Cray X-MP with its RTL I/O subsystem on the VC707, central and buffer memory (4M words each) in
// the DDR3 SODIMM: xmp_system with EXT_MEM, its block RAM cache and AXI bridge in front of the MIG
// (cva6's xlnx_mig_7_ddr3: 64-bit AXI, 200 MHz ui_clk).  Otherwise as vc707_iop_top: the consoles on
// the USB UART (115200 8N1), the IOS's devices on the SD card (tools/mksd.py) through the firmware.
//
// Clocks: the MIG takes the 200 MHz board clock (E19/E18); the system's 100 MHz comes from an MMCM
// on the MIG's ui_clk.  The two meet only in rtl/ddr_bridge.sv (toggle handshakes).
// Reset: CPU_RESET resets the MIG (and all else).  The firmware and the consoles start with the
// system clock; the IOPs and the CPU once the cache has zeroed the memory and loaded the buffer
// memory image (a fraction of a second).  init_calib_complete is not waited for (cva6 does not use
// it either): the MIG's AXI side holds off until it can serve.
//   LEDs: 0..2 MIOP / BIOP / XIOP out of reset, 3 Cray CPU running, 4 memory ready (zeroed and
//         loaded), 5 the MIG's init_calib_complete (not waited for), 6 an error: the firmware stopped (its message is on the
//         UART), a memory address beyond what is built, or a DDR error response; 7 heartbeat
module vc707_ddr_top #(
    parameter BUF_INIT  = "buf.hex",
    parameter int BUF_INIT_WORDS = 8192,
    parameter FW_HEX    = "ios_fw.hex",
    parameter int CACHE_LINES_LOG2 = 13
) (
    input  wire        sys_clk_p,
    input  wire        sys_clk_n,
    input  wire        cpu_reset,
    input  wire        btn_c,
    input  wire        btn_n,
    input  wire        uart_rx,
    output wire        uart_tx,
    output wire [7:0]  led,
    // SD card slot
    output wire        sdio_clk,
    inout  wire        sdio_cmd,
    inout  wire  [3:0] sdio_dat,
    // DDR3 SODIMM
    inout  wire [63:0] ddr3_dq,
    inout  wire [7:0]  ddr3_dqs_n,
    inout  wire [7:0]  ddr3_dqs_p,
    output wire [13:0] ddr3_addr,
    output wire [2:0]  ddr3_ba,
    output wire        ddr3_ras_n,
    output wire        ddr3_cas_n,
    output wire        ddr3_we_n,
    output wire        ddr3_reset_n,
    output wire [0:0]  ddr3_ck_p,
    output wire [0:0]  ddr3_ck_n,
    output wire [0:0]  ddr3_cke,
    output wire [0:0]  ddr3_cs_n,
    output wire [7:0]  ddr3_dm,
    output wire [0:0]  ddr3_odt
);
    // ---------------------------------------------------------------- the MIG
    logic        ui_clk, ui_clk_sync_rst, calib;
    logic        ui_rst_n;
    logic [4:0]  awid, arid, bid, rid;
    logic [29:0] awaddr, araddr;
    logic [7:0]  awlen, arlen, wstrb;
    logic [2:0]  awsize, arsize;
    logic [1:0]  awburst, arburst, bresp, rresp;
    logic        awvalid, awready, wlast, wvalid, wready, bvalid, bready, arvalid, arready, rlast, rvalid, rready;
    logic [63:0] wdata, rdata;
    always_ff @(posedge ui_clk) ui_rst_n <= !ui_clk_sync_rst;
    /* verilator lint_off PINCONNECTEMPTY */
    xlnx_mig_7_ddr3 u_ddr (
        .sys_clk_p, .sys_clk_n, .sys_rst(!cpu_reset),
        .ddr3_dq, .ddr3_dqs_n, .ddr3_dqs_p, .ddr3_addr, .ddr3_ba, .ddr3_ras_n, .ddr3_cas_n, .ddr3_we_n,
        .ddr3_reset_n, .ddr3_ck_p, .ddr3_ck_n, .ddr3_cke, .ddr3_cs_n, .ddr3_dm, .ddr3_odt,
        .ui_clk, .ui_clk_sync_rst, .mmcm_locked(), .aresetn(ui_rst_n),
        .app_sr_req(1'b0), .app_ref_req(1'b0), .app_zq_req(1'b0), .app_sr_active(), .app_ref_ack(), .app_zq_ack(),
        .s_axi_awid(awid), .s_axi_awaddr(awaddr), .s_axi_awlen(awlen), .s_axi_awsize(awsize), .s_axi_awburst(awburst),
        .s_axi_awlock(1'b0), .s_axi_awcache(4'b0011), .s_axi_awprot(3'b000), .s_axi_awqos(4'd0),
        .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bready(bready), .s_axi_bid(bid), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid),
        .s_axi_arid(arid), .s_axi_araddr(araddr), .s_axi_arlen(arlen), .s_axi_arsize(arsize), .s_axi_arburst(arburst),
        .s_axi_arlock(1'b0), .s_axi_arcache(4'b0011), .s_axi_arprot(3'b000), .s_axi_arqos(4'd0),
        .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rready(rready), .s_axi_rid(rid), .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rlast(rlast),
        .s_axi_rvalid(rvalid),
        .init_calib_complete(calib), .device_temp()
    );
    /* verilator lint_on PINCONNECTEMPTY */

    // ---------------------------------------------------------------- the system clock: 100 MHz from ui_clk
    logic clk_fb, clk_unbuf, clk, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD   (5.0),
        .DIVCLK_DIVIDE   (1),
        .CLKFBOUT_MULT_F (5.0),     // VCO 1000 MHz
        .CLKOUT0_DIVIDE_F(10.0)     // 100 MHz
    ) u_mmcm (
        .CLKIN1(ui_clk), .CLKFBIN(clk_fb), .CLKFBOUT(clk_fb), .CLKFBOUTB(),
        .CLKOUT0(clk_unbuf), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(locked), .PWRDWN(1'b0), .RST(ui_clk_sync_rst)
    );
    BUFG u_bufg (.I(clk_unbuf), .O(clk));

    logic [3:0] rst_sync;
    always_ff @(posedge clk or negedge locked) begin
        if (!locked) rst_sync <= '0;
        else         rst_sync <= {rst_sync[2:0], 1'b1};
    end
    wire rst_n = rst_sync[3];

    // deadstart: once after reset, then on the centre button (xmp_system holds it until the memory
    // and the firmware are ready)
    logic [2:0]  c_sync;
    logic [19:0] deb_cnt;
    logic        c_stable, c_prev, deadstart, por;
    logic [7:0]  por_cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c_sync <= '0; deb_cnt <= '0; c_stable <= 1'b0; c_prev <= 1'b0; deadstart <= 1'b0;
            por <= 1'b1; por_cnt <= '0;
        end else begin
            c_sync <= {c_sync[1:0], btn_c};
            deb_cnt <= deb_cnt + 20'd1;
            if (deb_cnt == '0) c_stable <= c_sync[2];
            c_prev <= c_stable;
            por_cnt <= por_cnt + {7'd0, por};
            if (por_cnt == 8'hff) por <= 1'b0;
            deadstart <= (c_stable & ~c_prev) | (por && por_cnt == 8'hfe);
        end
    end

    logic       rx_valid, tx_start, tx_busy;
    logic [7:0] rx_data, tx_data;
    uart_rx u_rx (.clk, .rst_n, .rx(uart_rx), .valid(rx_valid), .data(rx_data));
    uart_tx u_tx (.clk, .rst_n, .start(tx_start), .data(tx_data), .busy(tx_busy), .tx(uart_tx));

    logic [2:0]       iop_running, buf_oor;
    logic             cpu_running, fw_trap, cpu_mem_wrap, cm_oor, mem_ready, mem_err;
    logic [31:0]      fw_status, cache_access, cache_miss;
    logic [2:0][23:0] buf_oor_addr;
    logic [23:0]      cpu_mem_wrap_addr, cm_oor_addr;
    logic             sd_req, sd_we, sd_ack;
    logic [11:0]      sd_addr;
    logic [7:0]       sd_be;
    logic [63:0]      sd_wdata, sd_rdata;
    xmp_system #(.MEM_AW(22), .BUF_AW(22), .BUF_INIT(BUF_INIT), .FW_HEX(FW_HEX), .CLK_HZ(100_000_000),
                 .EXT_MEM(1'b1), .CACHE_LINES_LOG2(CACHE_LINES_LOG2), .BUF_INIT_WORDS(BUF_INIT_WORDS)) u_sys (
        .clk, .rst_n, .deadstart,
        .con_rx_valid(rx_valid), .con_rx_data(rx_data),
        .con_tx_start(tx_start), .con_tx_data(tx_data), .con_tx_busy(tx_busy),
        .sd_req, .sd_we, .sd_addr, .sd_be, .sd_wdata, .sd_ack, .sd_rdata,
        .fw_status, .fw_trap, .buf_oor, .buf_oor_addr, .cpu_mem_wrap, .cpu_mem_wrap_addr, .cm_oor, .cm_oor_addr,
        .ui_clk, .ui_rst_n, .ui_calib(ui_rst_n),    // not init_calib_complete (as cva6): the MIG holds
                                                    // off AXI until it is ready
        .m_awid(awid), .m_awaddr(awaddr), .m_awlen(awlen), .m_awsize(awsize), .m_awburst(awburst),
        .m_awvalid(awvalid), .m_awready(awready),
        .m_wdata(wdata), .m_wstrb(wstrb), .m_wlast(wlast), .m_wvalid(wvalid), .m_wready(wready),
        .m_bresp(bresp), .m_bvalid(bvalid), .m_bready(bready),
        .m_arid(arid), .m_araddr(araddr), .m_arlen(arlen), .m_arsize(arsize), .m_arburst(arburst),
        .m_arvalid(arvalid), .m_arready(arready),
        .m_rdata(rdata), .m_rresp(rresp), .m_rlast(rlast), .m_rvalid(rvalid), .m_rready(rready),
        .mem_ready, .mem_err, .cache_access, .cache_miss,
        .iop_running, .cpu_running
    );
    wire error = fw_status[28] | fw_trap | (|buf_oor) | cpu_mem_wrap | cm_oor | mem_err;

    // the SD card: lowRISC's SD host (z86_pc's and legend64's), its pads' buffers here
    wire [3:0] sd_dat_o, sd_dat_i;
    wire       sd_clk_o, sd_clk_oe, sd_cmd_o, sd_cmd_oe, sd_cmd_i, sd_dat_oe;
    /* verilator lint_off PINCONNECTEMPTY */
    sd_periph u_sd (
        .clk, .rst(!rst_n), .req(sd_req), .we(sd_we), .addr(sd_addr), .be(sd_be), .wdata(sd_wdata),
        .ack(sd_ack), .rdata(sd_rdata), .irq(), .to_led(),
        .x_req(), .x_we(), .x_addr(), .x_wdata(), .x_be(), .x_gnt(1'b0), .x_rvalid(1'b0), .x_rdata(64'h0),
        .sd_clk_o, .sd_clk_oe, .sd_cmd_o, .sd_cmd_oe, .sd_cmd_i, .sd_dat_o, .sd_dat_oe, .sd_dat_i,
        .sd_detect(1'b0)
    );
    /* verilator lint_on PINCONNECTEMPTY */
    OBUFT u_obuf_sdclk  (.O(sdio_clk), .I(sd_clk_o), .T(!sd_clk_oe));
    IOBUF u_iobuf_sdcmd (.IO(sdio_cmd), .I(sd_cmd_o), .T(!sd_cmd_oe), .O(sd_cmd_i));
    for (genvar si = 0; si < 4; si++) begin : g_sddat
        IOBUF u_iobuf (.IO(sdio_dat[si]), .I(sd_dat_o[si]), .T(!sd_dat_oe), .O(sd_dat_i[si]));
    end

    // activity stretch and heartbeat
    logic [26:0] hb;
    logic [22:0] tx_act;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin hb <= '0; tx_act <= '0; end
        else begin
            hb <= hb + 27'd1;
            tx_act <= tx_start ? '1 : (tx_act != 0 ? tx_act - 1'b1 : tx_act);
        end
    end
    (* ASYNC_REG = "TRUE" *) logic [1:0] calib_s;
    always_ff @(posedge clk) calib_s <= {calib_s[0], calib};
    assign led = {hb[26], error, calib_s[1], mem_ready, cpu_running, iop_running};
    wire unused = btn_n | (|bid) | (|rid) | (|cache_access) | (|cache_miss);
endmodule
