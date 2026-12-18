// Cray X-MP I/O subsystem: a cluster of IOPs (IopCluster_c) around a shared buffer memory.
//
//   per IOP   iop_cpu, 64K-parcel local memory (iop_lmem), MOS (channel 5, buffer memory DMA and the
//             deadstart load); the I/O subsystem's IOP-to-IOP links on channels 6 and up
//   node CRAYCH_N (the MIOP)  CI / CO, the low-speed channel pair to the Cray CPU (Cray channels 9/8),
//             which also master clears and deadstarts the Cray CPU
//   node HOST_N (the BIOP)    HIA / HOA, the high-speed channels into Cray central memory
//   devices   every other channel (consoles, disks, tapes, the expander, ...) is brought out on a
//             per-IOP device port, to be served by real or emulated devices
//
// IOP-to-IOP links (IopIopChannel_c): IOP x sends to IOP y through its AO channel 7 + 2q and IOP y
// receives through AI channel 6 + 2q', q being the peer's position among the other IOPs by
// number.  The link holds one word.  AO function 001 with master clear and deadstart both
// dropping deadstarts the peer; the sender then stalls until the peer is out of reset.
//
// A deadstart (the deadstart input for the startup IOP, node 0) is a master clear followed by a
// MOS load of 16K words from buffer address 0; the MOS done interrupt starts the IOP.
module iop_cluster #(
    parameter int              NIOP      = 3,
    parameter logic [2*NIOP-1:0] IOP_IDS = 6'b11_01_00,  // IOP numbers: 0 MIOP, 1 BIOP, 3 XIOP
    parameter int              CRAYCH_N  = 0,
    parameter int              HOST_N    = 1,
    parameter int              BUF_AW    = 16,
    parameter                  BUF_INIT  = "",
    parameter int              CRAY_AW   = 18,
    parameter int              RTC_MUL   = 4,         // the IOPs' RTC: RTC_MUL / RTC_DIV of the clock
    parameter int              RTC_DIV   = 5,
    parameter int              RTC_LIMIT = 79999,
    // EXT_BUF: buffer memory outside (bx_*: held until bx_ack, read data with bx_ack, any latency)
    parameter bit              EXT_BUF   = 1'b0
) (
    input  logic                    clk,
    input  logic                    rst_n,
    input  logic                    deadstart,        // pulse: master clear everything, deadstart IOP node 0
    // Cray central memory (held until cm_ack; read data with cm_ack)
    output logic                    cm_req,
    output logic                    cm_we,
    output logic [CRAY_AW-1:0]      cm_addr,
    output logic [63:0]             cm_wdata,
    input  logic                    cm_ack,
    input  logic [63:0]             cm_rdata,
    // buffer memory outside (EXT_BUF)
    output logic                    bx_req,
    output logic                    bx_we,
    output logic [BUF_AW-1:0]       bx_addr,
    output logic [63:0]             bx_wdata,
    input  logic                    bx_ack,
    input  logic [63:0]             bx_rdata,
    // Cray CPU channel port
    input  logic                    ch_valid,
    input  logic [1:0]              ch_op,
    input  logic [23:0]             ch_num,
    input  logic [23:0]             ch_wdata,
    output logic [23:0]             ch_addr_rdata,
    output logic                    ch_err_rdata,
    output logic [23:0]             ch_int_id,
    output logic                    cray_io_int,
    output logic                    cray_mc,
    output logic                    cray_ds,
    // device port, per IOP
    output logic [NIOP-1:0]         dev_req,
    output logic [NIOP-1:0][5:0]    dev_chan,
    output logic [NIOP-1:0][3:0]    dev_fn,
    output logic [NIOP-1:0][15:0]   dev_wdata,
    input  logic [NIOP-1:0]         dev_ack,
    input  logic [NIOP-1:0][15:0]   dev_rdata,
    input  logic [NIOP-1:0][41:0]   dev_present,
    input  logic [NIOP-1:0][41:0]   dev_done,
    input  logic [NIOP-1:0][41:0]   dev_busy,
    input  logic [NIOP-1:0][41:0]   dev_int,
    output logic [NIOP-1:0]         dev_mc,
    // device DMA into local memory, per IOP: one parcel; held until dd_gnt, read data the clock after
    input  logic [NIOP-1:0]         dd_req,
    input  logic [NIOP-1:0]         dd_we,
    input  logic [NIOP-1:0][15:0]   dd_addr,
    input  logic [NIOP-1:0][15:0]   dd_wdata,
    output logic [NIOP-1:0]         dd_gnt,
    output logic [NIOP-1:0][15:0]   dd_rdata,
    // status
    output logic [NIOP-1:0]         iop_in_reset,
    output logic [NIOP-1:0][15:0]   iop_p,
    // an IOP's MOS went beyond the buffer memory there is (sticky), and where
    output logic [NIOP-1:0]         buf_oor,
    output logic [NIOP-1:0][23:0]   buf_oor_addr,
    // an IOP's DMA went beyond the Cray memory there is (sticky), and where
    output logic                    cm_oor,
    output logic [23:0]             cm_oor_addr
);
    function automatic int id_of(int n);
        return int'(IOP_IDS[2*n +: 2]);
    endfunction
    // channel of node x that talks to node y: AI (role 0) or AO (role 1)
    function automatic int link_ch(int x, int y, int role);
        int q;
        q = (id_of(y) < id_of(x)) ? id_of(y) : id_of(y) - 1;
        return 6 + 2 * q + role;
    endfunction

    // ---------------------------------------------------------------- per-node control
    logic [NIOP-1:0] ds_req, mc_q, ds_q, ds_q2, in_reset, stall;
    logic [NIOP-1:0] lk_ds;                     // deadstart requests from the links
    assign ds_req = lk_ds | (deadstart ? NIOP'(1) : '0);
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin mc_q <= '0; ds_q <= '0; ds_q2 <= '0; end
        else begin
            mc_q  <= ds_req | (deadstart ? '1 : '0);
            ds_q  <= ds_req;
            ds_q2 <= ds_q;
        end
    end
    wire [NIOP-1:0] ds_busy = ds_req | mc_q | ds_q | ds_q2;
    assign iop_in_reset = in_reset;
    assign dev_mc = mc_q;

    // ---------------------------------------------------------------- IOP-to-IOP links
    // lk_*[s][d]: the link from node s to node d (AO side on s, AI side on d)
    logic [15:0] lk_data [NIOP][NIOP];
    logic        lk_valid [NIOP][NIOP], lk_done [NIOP][NIOP], lk_ieo [NIOP][NIOP], lk_iei [NIOP][NIOP], lk_rst [NIOP][NIOP];
    logic [2:0]  lk_ctrl [NIOP][NIOP];
    logic [NIOP-1:0]       io_req, lk_ack;
    logic [NIOP-1:0][5:0]  io_chan;
    logic [NIOP-1:0][3:0]  io_fn;
    logic [NIOP-1:0][15:0] io_wdata, lk_rdata;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int s = 0; s < NIOP; s++) for (int d = 0; d < NIOP; d++) begin
                lk_data[s][d] <= '0; lk_valid[s][d] <= 1'b0; lk_done[s][d] <= 1'b0;
                lk_ieo[s][d] <= 1'b1; lk_iei[s][d] <= 1'b1; lk_rst[s][d] <= 1'b0; lk_ctrl[s][d] <= '0;
            end
            lk_ack <= '0; lk_rdata <= '0; lk_ds <= '0;
        end else begin
            lk_ack <= '0; lk_ds <= '0;
            for (int x = 0; x < NIOP; x++) for (int y = 0; y < NIOP; y++) if (x != y) begin
                // AO of x towards y
                if (io_req[x] && !lk_ack[x] && int'(io_chan[x]) == link_ch(x, y, 1)) begin
                    lk_ack[x] <= 1'b1; lk_rdata[x] <= '0;
                    case (io_fn[x])
                        4'o00: begin lk_valid[x][y] <= 1'b0; lk_done[x][y] <= 1'b0; end
                        4'o01: begin
                            if (io_wdata[x][1:0] == 2'd0 && lk_ctrl[x][y][1:0] == 2'd3) begin
                                lk_ds[y] <= 1'b1; lk_rst[x][y] <= 1'b1;
                            end
                            lk_ctrl[x][y] <= io_wdata[x][2:0];
                        end
                        4'o06: lk_ieo[x][y] <= 1'b0;
                        4'o07: lk_ieo[x][y] <= 1'b1;
                        4'o14: begin lk_data[x][y] <= io_wdata[x]; lk_valid[x][y] <= 1'b1; lk_done[x][y] <= 1'b0; end
                        default: ;
                    endcase
                end
                // AI of x, from y
                if (io_req[x] && !lk_ack[x] && int'(io_chan[x]) == link_ch(x, y, 0)) begin
                    lk_ack[x] <= 1'b1; lk_rdata[x] <= '0;
                    case (io_fn[x])
                        4'o00: lk_valid[y][x] <= 1'b0;
                        4'o06: lk_iei[y][x] <= 1'b0;
                        4'o07: lk_iei[y][x] <= 1'b1;
                        4'o10: begin lk_rdata[x] <= lk_data[y][x]; lk_valid[y][x] <= 1'b0; lk_done[y][x] <= 1'b1; end
                        default: ;
                    endcase
                end
                // the reset stall ends when the peer runs
                if (lk_rst[x][y] && !in_reset[y] && !ds_busy[y]) lk_rst[x][y] <= 1'b0;
            end
            // master clears: the AO sides on the cleared IOP, the AI sides towards it
            for (int x = 0; x < NIOP; x++) if (mc_q[x]) for (int y = 0; y < NIOP; y++) if (x != y) begin
                lk_done[x][y] <= 1'b0; lk_valid[x][y] <= 1'b0; lk_ieo[x][y] <= 1'b1; lk_ctrl[x][y] <= '0; lk_rst[x][y] <= 1'b0;
                lk_iei[y][x] <= 1'b1; lk_valid[y][x] <= 1'b0;
            end
        end
    end
    always_comb for (int x = 0; x < NIOP; x++) begin
        stall[x] = 1'b0;
        for (int y = 0; y < NIOP; y++) if (x != y && lk_rst[x][y] && (in_reset[y] || ds_busy[y])) stall[x] = 1'b1;
    end

    // ---------------------------------------------------------------- buffer memory
    logic [NIOP-1:0]              bm_req, bm_we, bm_ack;
    logic [NIOP-1:0][BUF_AW-1:0]  bm_addr;
    logic [NIOP-1:0][63:0]        bm_wdata;
    logic [63:0]                  bm_q;
    logic              bm_go;
    logic [$clog2(NIOP+1)-1:0] bm_sel;
    always_comb begin
        bm_go = 1'b0; bm_sel = '0;
        for (int i = NIOP - 1; i >= 0; i--) if (bm_req[i] && !bm_ack[i]) begin bm_go = 1'b1; bm_sel = ($bits(bm_sel))'(i); end
    end
    if (EXT_BUF) begin : g_bx
        // one request at a time, held until bx_ack
        logic bx_busy;
        logic [$clog2(NIOP+1)-1:0] bx_cur;
        always_ff @(posedge clk or negedge rst_n)
            if (!rst_n) begin bx_busy <= 1'b0; bx_cur <= '0; end
            else if (!bx_busy) begin if (bm_go) begin bx_busy <= 1'b1; bx_cur <= bm_sel; end end
            else if (bx_ack) bx_busy <= 1'b0;
        assign bx_req = bx_busy;
        assign bx_we = bm_we[bx_cur];  assign bx_addr = bm_addr[bx_cur];  assign bx_wdata = bm_wdata[bx_cur];
        always_comb for (int i = 0; i < NIOP; i++) bm_ack[i] = bx_busy && bx_ack && int'(bx_cur) == i;
        assign bm_q = bx_rdata;
        initial if (BUF_INIT != "") $fatal(1, "iop_cluster: BUF_INIT with EXT_BUF (the external memory loads it)");
    end else begin : g_bram
        assign bx_req = 1'b0;  assign bx_we = 1'b0;  assign bx_addr = '0;  assign bx_wdata = '0;
        (* ram_style = "block" *) logic [63:0] bmem [2**BUF_AW];
        initial if (BUF_INIT != "") $readmemh(BUF_INIT, bmem);
        always_ff @(posedge clk) begin
            if (bm_go && bm_we[bm_sel]) bmem[bm_addr[bm_sel]] <= bm_wdata[bm_sel];
            bm_q <= bmem[bm_addr[bm_sel]];
        end
        always_ff @(posedge clk or negedge rst_n) begin
            if (!rst_n) bm_ack <= '0;
            else for (int i = 0; i < NIOP; i++) bm_ack[i] <= bm_go && int'(bm_sel) == i;
        end
    end

    // ---------------------------------------------------------------- Cray memory arbiter
    localparam int NCM = 2;                     // 0: CI/CO   1: HIA/HOA
    logic [NCM-1:0]              cx_req, cx_we, cx_ack;
    logic [NCM-1:0][23:0]        cx_addr;
    logic [NCM-1:0][63:0]        cx_wdata;
    logic cm_busy, cm_cur;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin cm_busy <= 1'b0; cm_cur <= 1'b0; end
        else if (!cm_busy) begin
            if (cx_req[0])      begin cm_busy <= 1'b1; cm_cur <= 1'b0; end
            else if (cx_req[1]) begin cm_busy <= 1'b1; cm_cur <= 1'b1; end
        end else if (cm_ack) cm_busy <= 1'b0;
    end
    assign cm_req   = cm_busy;
    assign cm_we    = cx_we[cm_cur];
    assign cm_addr  = cx_addr[cm_cur][CRAY_AW-1:0];
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin cm_oor <= 1'b0; cm_oor_addr <= '0; end
        else if (cm_busy && !cm_oor && (cx_addr[cm_cur] >> CRAY_AW) != 0) begin cm_oor <= 1'b1; cm_oor_addr <= cx_addr[cm_cur]; end
    assign cm_wdata = cx_wdata[cm_cur];
    assign cx_ack   = {cm_busy && cm_ack && cm_cur, cm_busy && cm_ack && !cm_cur};

    // ---------------------------------------------------------------- nodes
    logic [23:0] cc_addr_rdata, cc_int_id;
    logic        cc_err_rdata, cc_io_int, cc_mc, cc_ds;
    assign ch_addr_rdata = cc_addr_rdata;
    assign ch_err_rdata  = cc_err_rdata;
    assign ch_int_id     = cc_int_id;
    assign cray_io_int   = cc_io_int;
    assign cray_mc       = cc_mc;
    assign cray_ds       = cc_ds;

    for (genvar n = 0; n < NIOP; n++) begin : g_iop
        logic [15:0] m_addr, m_wdata, m_rdata;
        logic        m_we;
        logic        io_ack;
        logic [15:0] io_rdata;
        logic [41:0] present, done, busy, intr;
        logic        retire;
        // local memory port B: MOS while it moves, else the node's other DMA channel
        logic        mos_ack, mos_done, mos_busy, mos_int, mos_lreq, mos_lwe;
        logic [13:0] mos_laddr;
        logic [63:0] mos_lwdata;
        logic        x_lreq, x_lwe, x_lgnt;
        logic [13:0] x_laddr;
        logic [63:0] x_lwdata;
        logic [13:0] b_addr;
        logic        b_we;
        logic [3:0]  b_be;
        logic [1:0]  dd_lane_q;
        logic [63:0] b_wdata, b_rdata;
        logic        x_ack;
        logic [15:0] x_rdata;
        logic [1:0]  x_done, x_busy, x_int;
        logic [5:0]  x_ch0, x_ch1;
        logic        x_has;

        iop_cpu #(.RTC_MUL(RTC_MUL), .RTC_DIV(RTC_DIV), .RTC_LIMIT(RTC_LIMIT)) u_cpu (
            .clk, .rst_n, .mc(mc_q[n]), .stall(stall[n]),
            .mem_addr(m_addr), .mem_we(m_we), .mem_wdata(m_wdata), .mem_rdata(m_rdata),
            .io_req(io_req[n]), .io_chan(io_chan[n]), .io_fn(io_fn[n]), .io_wdata(io_wdata[n]),
            .io_ack, .io_rdata,
            .ch_present(present), .ch_done(done), .ch_busy(busy), .ch_int(intr),
            .retire, .in_reset(in_reset[n]), .dbg_p(iop_p[n])
        );

        // port B: MOS, else the node's Cray/host channel mover, else the device DMA port
        assign x_lgnt     = x_lreq && !mos_busy;
        assign dd_gnt[n]  = dd_req[n] && !mos_busy && !x_lreq;
        always_comb begin
            if (mos_busy) begin
                b_addr = mos_laddr; b_we = mos_lwe; b_be = 4'hf; b_wdata = mos_lwdata;
            end else if (x_lreq) begin
                b_addr = x_laddr; b_we = x_lwe; b_be = 4'hf; b_wdata = x_lwdata;
            end else begin
                b_addr = dd_addr[n][15:2]; b_we = dd_req[n] && dd_we[n]; b_be = 4'b0001 << dd_addr[n][1:0];
                b_wdata = {4{dd_wdata[n]}};
            end
        end
        always_ff @(posedge clk) dd_lane_q <= dd_addr[n][1:0];
        assign dd_rdata[n] = b_rdata[63 - 16 * dd_lane_q -: 16];
        iop_lmem u_lmem (
            .clk, .a_addr(m_addr), .a_we(m_we), .a_wdata(m_wdata), .a_rdata(m_rdata),
            .b_addr, .b_we, .b_be, .b_wdata, .b_rdata
        );

        iop_mos #(.BUF_AW(BUF_AW)) u_mos (
            .clk, .rst_n, .mc(mc_q[n]), .ds(ds_q2[n]),
            .sel(io_req[n] && io_chan[n] == 6'd5), .fn(io_fn[n]), .wdata(io_wdata[n]),
            .ack(mos_ack), .done(mos_done), .busy(mos_busy), .intr(mos_int),
            .lm_req(mos_lreq), .lm_we(mos_lwe), .lm_addr(mos_laddr), .lm_wdata(mos_lwdata), .lm_rdata(b_rdata),
            .bm_req(bm_req[n]), .bm_we(bm_we[n]), .bm_addr(bm_addr[n]), .bm_wdata(bm_wdata[n]),
            .bm_ack(bm_ack[n]), .bm_rdata(bm_q),
            .bm_oor(buf_oor[n]), .bm_oor_addr(buf_oor_addr[n])
        );

        if (n == CRAYCH_N) begin : g_cc
            assign x_has = 1'b1; assign x_ch0 = 6'o20; assign x_ch1 = 6'o21;
            iop_craych u_cc (
                .clk, .rst_n, .mc(mc_q[n]), .sys_mc(deadstart),
                .io_req(io_req[n]), .io_chan(io_chan[n]), .io_fn(io_fn[n]), .io_wdata(io_wdata[n]),
                .ack(x_ack), .rdata(x_rdata), .st_done(x_done), .st_busy(x_busy), .st_int(x_int),
                .lm_req(x_lreq), .lm_we(x_lwe), .lm_addr(x_laddr), .lm_wdata(x_lwdata), .lm_gnt(x_lgnt), .lm_rdata(b_rdata),
                .cm_req(cx_req[0]), .cm_we(cx_we[0]), .cm_addr(cx_addr[0]), .cm_wdata(cx_wdata[0]),
                .cm_ack(cx_ack[0]), .cm_rdata,
                .ch_valid, .ch_op, .ch_num, .ch_wdata,
                .ch_addr_rdata(cc_addr_rdata), .ch_err_rdata(cc_err_rdata), .ch_int_id(cc_int_id),
                .cray_io_int(cc_io_int), .cray_mc(cc_mc), .cray_ds(cc_ds)
            );
        end else if (n == HOST_N) begin : g_hm
            assign x_has = 1'b1; assign x_ch0 = 6'o14; assign x_ch1 = 6'o15;
            iop_hostmem u_hm (
                .clk, .rst_n, .mc(mc_q[n]),
                .io_req(io_req[n]), .io_chan(io_chan[n]), .io_fn(io_fn[n]), .io_wdata(io_wdata[n]),
                .ack(x_ack), .rdata(x_rdata), .st_done(x_done), .st_busy(x_busy), .st_int(x_int),
                .lm_req(x_lreq), .lm_we(x_lwe), .lm_addr(x_laddr), .lm_wdata(x_lwdata), .lm_gnt(x_lgnt), .lm_rdata(b_rdata),
                .cm_req(cx_req[1]), .cm_we(cx_we[1]), .cm_addr(cx_addr[1]), .cm_wdata(cx_wdata[1]),
                .cm_ack(cx_ack[1]), .cm_rdata
            );
        end else begin : g_none
            assign x_has = 1'b0; assign x_ch0 = '0; assign x_ch1 = '0;
            assign x_ack = 1'b0; assign x_rdata = '0; assign x_done = '0; assign x_busy = '0; assign x_int = '0;
            assign x_lreq = 1'b0; assign x_lwe = 1'b0; assign x_laddr = '0; assign x_lwdata = '0;
        end

        // channel map and status
        logic [41:0] own;                       // channels this cluster implements
        always_comb begin
            own = '0;
            own[5] = 1'b1;
            for (int y = 0; y < NIOP; y++) if (y != n) begin own[link_ch(n, y, 0)] = 1'b1; own[link_ch(n, y, 1)] = 1'b1; end
            if (x_has) begin own[x_ch0] = 1'b1; own[x_ch1] = 1'b1; end
            present = own | (dev_present[n] & ~own);
            done    = dev_done[n] & ~own;
            busy    = dev_busy[n] & ~own;
            intr    = dev_int[n]  & ~own;
            done[5] = mos_done; busy[5] = mos_busy; intr[5] = mos_int;
            for (int y = 0; y < NIOP; y++) if (y != n) begin
                done[link_ch(n, y, 1)] = lk_done[n][y];
                busy[link_ch(n, y, 1)] = !lk_valid[n][y];
                intr[link_ch(n, y, 1)] = lk_ieo[n][y] && lk_done[n][y];
                done[link_ch(n, y, 0)] = lk_valid[y][n];
                busy[link_ch(n, y, 0)] = 1'b0;
                intr[link_ch(n, y, 0)] = lk_iei[y][n] && lk_valid[y][n];
            end
            if (x_has) begin
                done[x_ch0] = x_done[0]; busy[x_ch0] = x_busy[0]; intr[x_ch0] = x_int[0];
                done[x_ch1] = x_done[1]; busy[x_ch1] = x_busy[1]; intr[x_ch1] = x_int[1];
            end
        end
        // I/O dispatch
        assign dev_req[n]   = io_req[n] && !own[io_chan[n]];
        assign dev_chan[n]  = io_chan[n];
        assign dev_fn[n]    = io_fn[n];
        assign dev_wdata[n] = io_wdata[n];
        assign io_ack   = mos_ack | lk_ack[n] | x_ack | dev_ack[n];
        assign io_rdata = lk_ack[n] ? lk_rdata[n] : x_ack ? x_rdata : dev_ack[n] ? dev_rdata[n] : 16'd0;
    end
endmodule
