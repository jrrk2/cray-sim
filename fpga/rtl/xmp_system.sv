// Cray X-MP with its I/O subsystem: one CPU (cray_xmp_top) and a cluster of IOPs (iop_cluster),
// joined as in the simulator's Mainframe_c:
//   - the IOP DMA engines (CI/CO, HIA/HOA) reach central memory through the CPU's DMA port
//   - the CPU's channel instructions (CA, CL, CI, MC) go to the cluster's Cray channels 8 and 9
//   - the MIOP's CO channel master clears and deadstarts the CPU; channel interrupts reach it
//   - deadstart: master clear of everything, then the MIOP deadstarts from buffer memory
// The consoles (TI/TO channel pairs, CON_TI/CON_NODE) share one byte stream for a UART, tagged
// by console when the speaker changes; typed input goes to the console that spoke last.  The channels in FW_CH (the MIOP's Peripheral Expander, 017) are served by
// firmware on a small processor (ios_ctl, fw/ios_fw) through a mailbox (iop_fwdev); its devices'
// media are on an SD card, reached through the SD host register port (sd_*).  The firmware's own
// messages share the UART with the consoles.  Other device channels are not present.
module xmp_system #(
    parameter int         MEM_AW    = 18,
    parameter             BUF_INIT  = "",
    parameter int         BUF_AW    = 16,
    parameter int         RTC_MUL   = 4,       // IOP RTC: RTC_MUL / RTC_DIV of the clock (80 MHz at 100)
    parameter int         RTC_DIV   = 5,
    // consoles: TI channel (TO is the next) and IOP node of each (cos_117.cfg's: the MIOP's four, the
    // BIOP's and the XIOP's), and the one typed input goes to at first
    parameter int         NCON      = 6,
    parameter logic [5:0] CON_TI [NCON] = '{6'o40, 6'o42, 6'o44, 6'o46, 6'o42, 6'o42},
    parameter logic [1:0] CON_NODE [NCON] = '{2'd0, 2'd0, 2'd0, 2'd0, 2'd1, 2'd2},
    parameter int         CON_DEFAULT = 3,
    // channels the firmware may serve (it says which are present): the MIOP's expander, the BIOP's
    // DD-29 disks
    parameter logic [2:0][41:0] FW_CH = {42'd0,
                                         (42'd1 << 6'o20) | (42'd1 << 6'o21) | (42'd1 << 6'o22) | (42'd1 << 6'o24) |
                                         (42'd1 << 6'o25) | (42'd1 << 6'o26) | (42'd1 << 6'o30) | (42'd1 << 6'o31) |
                                         (42'd1 << 6'o32),
                                         42'd1 << 6'o17},
    parameter             FW_HEX    = "ios_fw.hex",
    parameter int unsigned CLK_HZ   = 100_000_000,
    parameter bit         SIM       = 1'b0,
    // EXT_MEM: central and buffer memory in an AXI memory (DDR, through the MIG) behind a block RAM
    // cache (rtl/mem_cache.sv, rtl/ddr_bridge.sv): central at 0, buffer memory above it.  The cache
    // zeroes the memory and loads BUF_INIT (BUF_INIT_WORDS words) into buffer memory at start.
    parameter bit         EXT_MEM   = 1'b0,
    parameter int         CACHE_LINES_LOG2 = 12,
    parameter int         BUF_INIT_WORDS = 8192,
    parameter bit         ZERO_FILL = 1'b1
) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic       deadstart,              // pulse; held over until the firmware is ready
    // console
    input  logic       con_rx_valid,           // a byte typed
    input  logic [7:0] con_rx_data,
    output logic       con_tx_start,           // a byte to send (when !con_tx_busy)
    output logic [7:0] con_tx_data,
    input  logic       con_tx_busy,
    // SD host register port (sd_periph)
    output logic        sd_req,
    output logic        sd_we,
    output logic [11:0] sd_addr,
    output logic [7:0]  sd_be,
    output logic [63:0] sd_wdata,
    input  logic        sd_ack,
    input  logic [63:0] sd_rdata,
    output logic [31:0] fw_status,
    output logic [2:0]  buf_oor,               // an IOP went beyond buffer memory (sticky)
    output logic [2:0][23:0] buf_oor_addr,
    output logic        cpu_mem_wrap,          // the Cray CPU went past central memory (sticky)
    output logic [23:0] cpu_mem_wrap_addr,
    output logic        cm_oor,                // an IOP's DMA went past central memory (sticky)
    output logic [23:0] cm_oor_addr,
    output logic        fw_trap,
    // the external memory (EXT_MEM): AXI4 on ui_clk
    input  logic        ui_clk,
    input  logic        ui_rst_n,
    input  logic        ui_calib,
    output logic [4:0]  m_awid,
    output logic [29:0] m_awaddr,
    output logic [7:0]  m_awlen,
    output logic [2:0]  m_awsize,
    output logic [1:0]  m_awburst,
    output logic        m_awvalid,
    input  logic        m_awready,
    output logic [63:0] m_wdata,
    output logic [7:0]  m_wstrb,
    output logic        m_wlast,
    output logic        m_wvalid,
    input  logic        m_wready,
    input  logic [1:0]  m_bresp,
    input  logic        m_bvalid,
    output logic        m_bready,
    output logic [4:0]  m_arid,
    output logic [29:0] m_araddr,
    output logic [7:0]  m_arlen,
    output logic [2:0]  m_arsize,
    output logic [1:0]  m_arburst,
    output logic        m_arvalid,
    input  logic        m_arready,
    input  logic [63:0] m_rdata,
    input  logic [1:0]  m_rresp,
    input  logic        m_rlast,
    input  logic        m_rvalid,
    output logic        m_rready,
    output logic        mem_ready,             // the memory is initialised: the system runs
    output logic        mem_err,               // an AXI error response (sticky)
    output logic [31:0] cache_access,          // cache statistics (wrapping)
    output logic [31:0] cache_miss,
    // status
    output logic [2:0] iop_running,
    output logic       cpu_running
);
    // ---------------------------------------------------------------- memory
    logic               em_req, em_we, em_ack, ed_req, ed_we, ed_ack, bx_req, bx_we, bx_ack;
    logic [MEM_AW-1:0]  em_addr, ed_addr;
    logic [BUF_AW-1:0]  bx_addr;
    logic [63:0]        em_wdata, em_rdata, ed_wdata, ed_rdata, bx_wdata, bx_rdata;
    logic               srst_n;                // the IOPs' and the CPU's reset: until the memory is ready
                                               // (the firmware, consoles and UART run from rst_n)
    if (EXT_MEM) begin : g_ext
        localparam int AW = ((MEM_AW > BUF_AW) ? MEM_AW : BUF_AW) + 1;   // the top bit: buffer memory
        logic [2:0]          c_ack;
        logic [63:0]         c_rdata;
        logic                l_req, l_we, l_ack, mem_ok, ui_err;
        logic [AW-4:0]       l_addr;
        logic [511:0]        l_wdata, l_rdata;
        // clients: 0 the CPU, 1 the IOPs' DMA to central memory, 2 the IOPs' buffer memory
        mem_cache #(.NC(3), .AW(AW), .LINES_LOG2(CACHE_LINES_LOG2), .ZERO_FILL(ZERO_FILL),
                    .ROM_INIT(BUF_INIT), .ROM_WORDS(BUF_INIT_WORDS), .ROM_BASE(AW'(1) << (AW - 1))) u_cache (
            .clk, .rst_n, .mem_ok, .ready(mem_ready),
            .c_req({bx_req, ed_req, em_req}), .c_we({bx_we, ed_we, em_we}),
            .c_addr({{1'b1, (AW-1)'(bx_addr)}, {1'b0, (AW-1)'(ed_addr)}, {1'b0, (AW-1)'(em_addr)}}),
            .c_wdata({bx_wdata, ed_wdata, em_wdata}), .c_ack, .c_rdata,
            .l_req, .l_we, .l_addr, .l_wdata, .l_ack, .l_rdata,
            .n_access(cache_access), .n_miss(cache_miss)
        );
        assign {bx_ack, ed_ack, em_ack} = c_ack;
        assign em_rdata = c_rdata;  assign ed_rdata = c_rdata;  assign bx_rdata = c_rdata;
        ddr_bridge #(.LW(AW - 3)) u_bridge (
            .clk, .rst_n, .l_req, .l_we, .l_addr, .l_wdata, .l_ack, .l_rdata, .mem_ok, .err_c(mem_err),
            .ui_clk, .ui_rst_n, .ui_calib,
            .awid(m_awid), .awaddr(m_awaddr), .awlen(m_awlen), .awsize(m_awsize), .awburst(m_awburst),
            .awvalid(m_awvalid), .awready(m_awready),
            .wdata(m_wdata), .wstrb(m_wstrb), .wlast(m_wlast), .wvalid(m_wvalid), .wready(m_wready),
            .bresp(m_bresp), .bvalid(m_bvalid), .bready(m_bready),
            .arid(m_arid), .araddr(m_araddr), .arlen(m_arlen), .arsize(m_arsize), .arburst(m_arburst),
            .arvalid(m_arvalid), .arready(m_arready),
            .rdata(m_rdata), .rresp(m_rresp), .rlast(m_rlast), .rvalid(m_rvalid), .rready(m_rready),
            .err(ui_err)
        );
        assign srst_n = rst_n & mem_ready;
    end else begin : g_bram
        assign {em_ack, ed_ack, bx_ack} = '0;
        assign {em_rdata, ed_rdata, bx_rdata} = '0;
        assign {m_awid, m_awaddr, m_awlen, m_awsize, m_awburst, m_awvalid} = '0;
        assign {m_wdata, m_wstrb, m_wlast, m_wvalid, m_bready} = '0;
        assign {m_arid, m_araddr, m_arlen, m_arsize, m_arburst, m_arvalid, m_rready} = '0;
        assign mem_ready = 1'b1;  assign mem_err = 1'b0;
        assign cache_access = '0;  assign cache_miss = '0;
        assign srst_n = rst_n;
    end

    localparam int NIOP = 3;
    // a deadstart waits for the device processor's firmware to have said which channels it serves
    // (fw_status bit 27), so that the IOS finds them, and for the memory
    logic ds_pend, ds_go;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin ds_pend <= 1'b0; ds_go <= 1'b0; end
        else begin
            ds_go <= ds_pend && fw_status[27] && mem_ready;
            if (deadstart) ds_pend <= 1'b1;
            else if (ds_pend && fw_status[27] && mem_ready) ds_pend <= 1'b0;
        end
    // ---------------------------------------------------------------- Cray CPU and memory
    logic               dma_req, dma_we, dma_ack;
    logic [MEM_AW-1:0]  dma_addr;
    logic [63:0]        dma_wdata, dma_rdata, ld_rdata;
    logic               ch_valid, ch_err_rdata, cray_io_int, cray_mc, cray_ds, terminated;
    logic [1:0]         ch_op;
    logic [23:0]        ch_num, ch_wdata, ch_addr_rdata, ch_int_id;

    cray_xmp_top #(.MEM_AW(MEM_AW), .PCI_DIVIDE(100), .RTC_DIVIDE(1), .EXT_MEM(EXT_MEM)) u_cray (
        .clk, .rst_n(srst_n),
        .master_clear(cray_mc | ds_go), .deadstart(cray_ds), .io_int(cray_io_int),
        .cpu_running, .terminated,
        .ld_en(1'b0), .ld_we(1'b0), .ld_addr('0), .ld_wdata('0), .ld_rdata,
        .dma_req, .dma_we, .dma_addr, .dma_wdata, .dma_ack, .dma_rdata,
        .em_req, .em_we, .em_addr, .em_wdata, .em_ack, .em_rdata,
        .ed_req, .ed_we, .ed_addr, .ed_wdata, .ed_ack, .ed_rdata,
        .ch_valid, .ch_op, .ch_num, .ch_wdata, .ch_addr_rdata, .ch_err_rdata, .ch_int_id,
        .mem_wrap(cpu_mem_wrap), .mem_wrap_addr(cpu_mem_wrap_addr)
    );

    // ---------------------------------------------------------------- IOP cluster
    logic [NIOP-1:0]        dev_req, dev_ack, dev_mc, in_reset;
    logic [NIOP-1:0][5:0]   dev_chan;
    logic [NIOP-1:0][3:0]   dev_fn;
    logic [NIOP-1:0][15:0]  dev_wdata, dev_rdata, iop_p;
    logic [NIOP-1:0][41:0]  dev_present, dev_done, dev_busy, dev_int;
    logic [NIOP-1:0]        dd_req, dd_we, dd_gnt;
    logic [NIOP-1:0][15:0]  dd_addr, dd_wdata, dd_rdata;

    iop_cluster #(.NIOP(NIOP), .BUF_AW(BUF_AW), .BUF_INIT(EXT_MEM ? "" : BUF_INIT), .CRAY_AW(MEM_AW),
                  .RTC_MUL(RTC_MUL), .RTC_DIV(RTC_DIV), .EXT_BUF(EXT_MEM)) u_ios (
        .clk, .rst_n(srst_n), .deadstart(ds_go),
        .cm_req(dma_req), .cm_we(dma_we), .cm_addr(dma_addr), .cm_wdata(dma_wdata), .cm_ack(dma_ack), .cm_rdata(dma_rdata),
        .bx_req, .bx_we, .bx_addr, .bx_wdata, .bx_ack, .bx_rdata,
        .ch_valid, .ch_op, .ch_num, .ch_wdata, .ch_addr_rdata, .ch_err_rdata, .ch_int_id,
        .cray_io_int, .cray_mc, .cray_ds,
        .dev_req, .dev_chan, .dev_fn, .dev_wdata, .dev_ack, .dev_rdata,
        .dev_present, .dev_done, .dev_busy, .dev_int, .dev_mc,
        .dd_req, .dd_we, .dd_addr, .dd_wdata, .dd_gnt, .dd_rdata,
        .iop_in_reset(in_reset), .iop_p, .buf_oor, .buf_oor_addr, .cm_oor, .cm_oor_addr
    );
    assign iop_running = ~in_reset;

    // ---------------------------------------------------------------- firmware devices
    logic [NIOP-1:0]        fw_ack;
    logic [NIOP-1:0][15:0]  fw_rdata;
    logic [NIOP-1:0][41:0]  fw_present, fw_done, fw_busy, fw_int;
    logic        mb_req, mb_we, mb_ack, dbg_valid, dbg_ready;
    logic [2:0]  mb_addr;
    logic [31:0] mb_wdata, mb_rdata;
    logic [7:0]  dbg_byte;
    iop_fwdev #(.NIOP(NIOP), .FW_CH(FW_CH)) u_fwdev (
        .clk, .rst_n(rst_n),
        .dev_req, .dev_chan, .dev_fn, .dev_wdata, .dev_ack(fw_ack), .dev_rdata(fw_rdata),
        .dev_present(fw_present), .dev_done(fw_done), .dev_busy(fw_busy), .dev_int(fw_int), .dev_mc,
        .dd_req, .dd_we, .dd_addr, .dd_wdata, .dd_gnt, .dd_rdata,
        .bus_req(mb_req), .bus_we(mb_we), .bus_addr(mb_addr), .bus_wdata(mb_wdata), .bus_ack(mb_ack), .bus_rdata(mb_rdata)
    );
    ios_ctl #(.CLK_HZ(CLK_HZ), .FW_HEX(FW_HEX), .SIM(SIM)) u_ctl (
        .clk, .rst_n(rst_n),
        .sd_req, .sd_we, .sd_addr, .sd_be, .sd_wdata, .sd_ack, .sd_rdata,
        .mb_req, .mb_we, .mb_addr, .mb_wdata, .mb_ack, .mb_rdata,
        .dbg_valid, .dbg_byte, .dbg_ready, .status(fw_status), .trap(fw_trap)
    );

    // ---------------------------------------------------------------- consoles (IopConsole_c)
    logic [NCON-1:0]              c_ack, c_tx_req, c_take, c_sent, c_rx;
    logic [NCON-1:0][15:0]        c_rdata;
    logic [NCON-1:0][7:0]         c_tx_data;
    logic [NCON-1:0][41:0]        c_present, c_done, c_busy, c_int;
    logic [7:0]                   rx_byte;
    for (genvar k = 0; k < NCON; k++) begin : g_con
        localparam int N = int'(CON_NODE[k]);
        iop_console #(.TI(CON_TI[k]), .TO(CON_TI[k] + 6'd1)) u_con (
            .clk, .rst_n(rst_n), .mc(dev_mc[N]),
            .req(dev_req[N]), .chan(dev_chan[N]), .fn(dev_fn[N]), .wdata(dev_wdata[N]),
            .ack(c_ack[k]), .rdata(c_rdata[k]),
            .present(c_present[k]), .done(c_done[k]), .busy(c_busy[k]), .intr(c_int[k]),
            .rx_valid(c_rx[k]), .rx_data(rx_byte),
            .tx_req(c_tx_req[k]), .tx_data(c_tx_data[k]), .tx_take(c_take[k]), .tx_sent(c_sent[k])
        );
    end
    always_comb begin
        dev_ack = fw_ack; dev_rdata = fw_rdata;
        dev_present = fw_present; dev_done = fw_done; dev_busy = fw_busy; dev_int = fw_int;
        for (int k = 0; k < NCON; k++) begin
            dev_present[CON_NODE[k]] |= c_present[k];
            dev_done[CON_NODE[k]]    |= c_done[k];
            dev_busy[CON_NODE[k]]    |= c_busy[k];
            dev_int[CON_NODE[k]]     |= c_int[k];
            if (c_ack[k]) begin dev_ack[CON_NODE[k]] = 1'b1; dev_rdata[CON_NODE[k]] = c_rdata[k]; end
        end
    end

    // ---------------------------------------------------------------- the UART
    // Output: the consoles' and the firmware's bytes, a line at a time from one source (another
    // source is taken after a line feed, or when the source has had nothing to send for 2**16
    // clocks); when the source changes, a tag first: CR LF "[k] " (k: the console's number, 0..NCON-1, or F for the firmware).
    // Input: to the console that printed last, or, after ESC and a digit k, to console k; once a line
    // is begun (a character typed, or a console chosen) it all goes to that console, up to its CR.
    localparam int NSRC = NCON + 1;               // the firmware is source NCON
    localparam int CW   = $clog2(NCON);
    logic [3:0]  src, last_src, in_sel;
    logic [2:0]  tag_i;
    logic        tx_busy_seen, tx_on, tx_from_src, esc, in_lock;
    logic        dbg_pend;
    logic [7:0]  dbg_hold;
    typedef enum logic [1:0] {T_IDLE, T_TAG, T_BYTE, T_WAIT} tst_e;
    tst_e        ts;
    logic [NSRC-1:0] want;
    logic [3:0]  pick;
    logic        hold;                        // last_src is mid-line
    logic [15:0] idle;
    always_comb begin
        want = {dbg_pend, c_tx_req};
        pick = 4'd0;
        for (int k = NSRC - 1; k >= 0; k--) if (want[k]) pick = 4'(k);
    end
    function automatic logic [7:0] tag_byte(input logic [2:0] i, input logic [3:0] k);
        case (i)
            3'd0: return 8'h0d;
            3'd1: return 8'h0a;
            3'd2: return "[";
            3'd3: return (k == 4'(NCON)) ? "F" : 8'("0") + 8'(k);
            3'd4: return "]";
            default: return " ";
        endcase
    endfunction
    assign dbg_ready = !dbg_pend;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ts <= T_IDLE; src <= '0; last_src <= 4'hf; tag_i <= '0; tx_busy_seen <= 1'b0; tx_on <= 1'b0;
            tx_from_src <= 1'b0; dbg_pend <= 1'b0; dbg_hold <= '0; con_tx_start <= 1'b0; con_tx_data <= '0;
            hold <= 1'b0; idle <= '0;
            c_take <= '0; c_sent <= '0;
        end else begin
            con_tx_start <= 1'b0; c_take <= '0; c_sent <= '0;
            if (dbg_valid && !dbg_pend) begin dbg_pend <= 1'b1; dbg_hold <= dbg_byte; end
            // a byte on the line: wait for the UART to take it (busy rises) and finish it (busy falls)
            if (tx_on && !con_tx_start) begin
                if (con_tx_busy) tx_busy_seen <= 1'b1;
                else if (tx_busy_seen) begin
                    tx_on <= 1'b0; tx_busy_seen <= 1'b0;
                    if (tx_from_src && src < 4'(NCON)) c_sent[CW'(src)] <= 1'b1;
                end
            end
            unique case (ts)
                T_IDLE: begin
                    idle <= idle + 16'd1;
                    if (idle == 16'hffff) hold <= 1'b0;
                    if (hold && last_src < 4'(NSRC) && want[$clog2(NSRC)'(last_src)]) begin
                        src <= last_src; ts <= T_BYTE;
                    end else if (!hold && |want) begin
                        src <= pick;
                        tag_i <= '0;
                        ts <= (pick == last_src) ? T_BYTE : T_TAG;
                    end
                end
                T_TAG: if (!tx_on && !con_tx_busy) begin
                    con_tx_data <= tag_byte(tag_i, src); con_tx_start <= 1'b1; tx_on <= 1'b1; tx_from_src <= 1'b0;
                    tag_i <= tag_i + 3'd1;
                    if (tag_i == 3'd5) begin last_src <= src; ts <= T_BYTE; end
                end
                T_BYTE: if (!tx_on && !con_tx_busy) begin
                    con_tx_start <= 1'b1; tx_on <= 1'b1; tx_from_src <= 1'b1;
                    if (src == 4'(NCON)) begin con_tx_data <= dbg_hold; dbg_pend <= 1'b0; hold <= dbg_hold != 8'h0a; end
                    else begin
                        con_tx_data <= c_tx_data[CW'(src)]; c_take[CW'(src)] <= 1'b1;
                        hold <= c_tx_data[CW'(src)] != 8'h0a;
                    end
                    idle <= '0;
                    ts <= T_WAIT;
                end
                default: if (!tx_on) ts <= T_IDLE;  // T_WAIT: the byte is out before the next is picked
            endcase
        end
    end
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin in_sel <= 4'(CON_DEFAULT); esc <= 1'b0; in_lock <= 1'b0; end
        else begin
            if (ts == T_TAG && tag_i == 3'd5 && src < 4'(NCON) && !in_lock) in_sel <= src;
            if (con_rx_valid) begin
                if (esc) begin
                    esc <= 1'b0;
                    if (con_rx_data >= "0" && con_rx_data < 8'("0") + 8'(NCON)) begin
                        in_sel <= 4'(con_rx_data - "0"); in_lock <= 1'b1;
                    end
                end else if (con_rx_data == 8'h1b) esc <= 1'b1;
                else in_lock <= con_rx_data != 8'h0d;
            end
        end
    end
    assign rx_byte = con_rx_data;
    always_comb begin
        c_rx = '0;
        if (con_rx_valid && !esc && con_rx_data != 8'h1b) c_rx[CW'(in_sel)] = 1'b1;
    end
endmodule
