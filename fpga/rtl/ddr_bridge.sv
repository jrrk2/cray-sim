// Lines of 8 words between mem_cache (clk) and an AXI4 memory (ui_clk: the MIG's user clock), each
// line one burst of 8 64-bit beats at BASE + line * 64.
//
// The crossing: a request toggles req_t (clk); ui_clk sees the toggle through two flops and takes
// l_we / l_addr / l_wdata, which the cache holds steady until l_ack; when the burst is done ui_clk
// toggles ack_t, and clk sees it through two flops and takes the read line (steady since).  The
// data buses are not synchronised: the toggles order them (constraints: max delay, data path only).
//
// An AXI error response sets err (sticky, ui_clk; err_c is it synchronised): never dropped silently.
module ddr_bridge #(
    parameter int          LW   = 20,                // line address bits
    parameter logic [29:0] BASE = '0
) (
    // the cache's side
    input  logic          clk,
    input  logic          rst_n,
    input  logic          l_req,
    input  logic          l_we,
    input  logic [LW-1:0] l_addr,
    input  logic [511:0]  l_wdata,
    output logic          l_ack,
    output logic [511:0]  l_rdata,
    output logic          mem_ok,                    // calibrated (synchronised)
    output logic          err_c,

    // the memory's side
    input  logic          ui_clk,
    input  logic          ui_rst_n,
    input  logic          ui_calib,                  // init_calib_complete
    output logic [4:0]    awid,
    output logic [29:0]   awaddr,
    output logic [7:0]    awlen,
    output logic [2:0]    awsize,
    output logic [1:0]    awburst,
    output logic          awvalid,
    input  logic          awready,
    output logic [63:0]   wdata,
    output logic [7:0]    wstrb,
    output logic          wlast,
    output logic          wvalid,
    input  logic          wready,
    input  logic [1:0]    bresp,
    input  logic          bvalid,
    output logic          bready,
    output logic [4:0]    arid,
    output logic [29:0]   araddr,
    output logic [7:0]    arlen,
    output logic [2:0]    arsize,
    output logic [1:0]    arburst,
    output logic          arvalid,
    input  logic          arready,
    input  logic [63:0]   rdata,
    input  logic [1:0]    rresp,
    input  logic          rlast,
    input  logic          rvalid,
    output logic          rready,
    output logic          err
);
    // ---------------------------------------------------------------- clk
    logic busy_c, req_t;
    (* ASYNC_REG = "TRUE" *) logic [1:0] ack_s;
    (* ASYNC_REG = "TRUE" *) logic [1:0] ok_s;
    (* ASYNC_REG = "TRUE" *) logic [1:0] err_s;
    logic ack_p;
    logic         ack_t;                             // ui_clk
    logic [511:0] u_rline;                           // ui_clk
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            busy_c <= 1'b0; req_t <= 1'b0; ack_s <= '0; ack_p <= 1'b0; l_ack <= 1'b0; l_rdata <= '0;
            ok_s <= '0; err_s <= '0;
        end else begin
            ok_s  <= {ok_s[0], ui_calib};
            err_s <= {err_s[0], err};
            ack_s <= {ack_s[0], ack_t};
            ack_p <= ack_s[1];
            l_ack <= 1'b0;
            if (!busy_c && l_req) begin busy_c <= 1'b1; req_t <= ~req_t; end
            if (busy_c && ack_s[1] != ack_p) begin l_ack <= 1'b1; l_rdata <= u_rline; end
            if (l_ack) busy_c <= 1'b0;              // after the ack clock: l_req is the next request
        end
    end
    assign mem_ok = ok_s[1];
    assign err_c  = err_s[1];

    // ---------------------------------------------------------------- ui_clk
    (* ASYNC_REG = "TRUE" *) logic [1:0] req_s;
    logic         req_p;
    logic         u_we;
    logic [LW-1:0] u_addr;
    logic [511:0] u_wline;
    logic [2:0]   beat;
    logic         aw_done;
    typedef enum logic [1:0] { U_IDLE, U_WR, U_B, U_RD } ust_t;
    ust_t us;
    wire [29:0] line_a = BASE + 30'({u_addr, 6'd0});
    assign awid = '0, arid = '0;
    assign awlen = 8'd7, arlen = 8'd7;
    assign awsize = 3'd3, arsize = 3'd3;
    assign awburst = 2'b01, arburst = 2'b01;
    assign awaddr = line_a, araddr = line_a;
    assign wstrb = '1;
    assign wdata = u_wline[64 * int'(beat) +: 64];
    assign wlast = beat == 3'd7;
    assign bready = us == U_B;
    assign rready = us == U_RD;
    always_ff @(posedge ui_clk or negedge ui_rst_n) begin
        if (!ui_rst_n) begin
            req_s <= '0; req_p <= 1'b0; ack_t <= 1'b0; us <= U_IDLE; u_we <= 1'b0; u_addr <= '0; u_wline <= '0;
            u_rline <= '0; beat <= '0; aw_done <= 1'b0; awvalid <= 1'b0; wvalid <= 1'b0; arvalid <= 1'b0; err <= 1'b0;
        end else begin
            req_s <= {req_s[0], req_t};
            case (us)
                U_IDLE: if (req_s[1] != req_p) begin
                    req_p <= req_s[1];
                    u_we <= l_we; u_addr <= l_addr; u_wline <= l_wdata; beat <= '0;
                    if (l_we) begin us <= U_WR; awvalid <= 1'b1; wvalid <= 1'b1; aw_done <= 1'b0; end
                    else begin us <= U_RD; arvalid <= 1'b1; end
                end
                U_WR: begin
                    if (awvalid && awready) begin awvalid <= 1'b0; aw_done <= 1'b1; end
                    if (wvalid && wready) begin
                        beat <= beat + 1'b1;
                        if (wlast) wvalid <= 1'b0;
                    end
                    if ((aw_done || (awvalid && awready)) && !wvalid) us <= U_B;
                end
                U_B: if (bvalid) begin
                    if (bresp != 2'b00) err <= 1'b1;
                    us <= U_IDLE; ack_t <= ~ack_t;
                end
                U_RD: begin
                    if (arvalid && arready) arvalid <= 1'b0;
                    if (rvalid) begin
                        u_rline[64 * int'(beat) +: 64] <= rdata;
                        beat <= beat + 1'b1;
                        if (rresp != 2'b00) err <= 1'b1;
                        if (rlast) begin
                            if (beat != 3'd7) err <= 1'b1;   // a short burst
                            us <= U_IDLE; ack_t <= ~ack_t;
                        end
                    end
                end
                default: us <= U_IDLE;
            endcase
        end
    end
endmodule
