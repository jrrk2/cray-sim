// Everything on the VC707 except clocking: the Cray system, a UART console for control and
// results, and the run sequencer. Kept free of Xilinx primitives so Verilator can test it.
//
// UART (115200 8N1):  d = deadstart (master clear, restore the deadstart exchange packet,
//                     deadstart), m = master clear.
// Reports:  "PASS cccccccc" when the program reaches the terminate marker, "FAIL cccccccc" on a
//           channel instruction (the demo's failure signal); c = CPU clocks since deadstart, hex.
// The sequence also runs once by itself after reset, and on the centre button.
module vc707_ctl #(
    parameter     MEM_INIT = "demo.hex",
    parameter int MEM_AW   = 18,
    parameter int UART_DIV = 868,
    parameter int MC_WAIT  = 1024          // clocks between master clear and the memory restore
) (
    input  logic       clk, rst_n,
    input  logic       btn_deadstart,      // one-cycle pulses (debounced)
    input  logic       btn_master_clear,
    input  logic       uart_rx,
    output logic       uart_tx,
    output logic       running, passed, failed
);
    // ---------------------------------------------------------------- Cray
    logic               master_clear, deadstart, cpu_running, terminated, ch_valid;
    logic               ld_en, ld_we;
    logic [MEM_AW-1:0]  ld_addr;
    logic [63:0]        ld_wdata, ld_rdata;
    logic [1:0]         ch_op;
    logic [23:0]        ch_num, ch_wdata;
    logic               dma_ack_nc;
    logic [63:0]        dma_rdata_nc;
    logic               mem_wrap_nc;      // the demo programs stay inside memory
    logic [23:0]        mem_wrap_addr_nc;

    /* verilator lint_off PINCONNECTEMPTY */
    cray_xmp_top #(.MEM_AW(MEM_AW), .MEM_INIT(MEM_INIT), .PCI_DIVIDE(100), .RTC_DIVIDE(1)) u_xmp (
        .clk, .rst_n,
        .master_clear, .deadstart, .io_int(1'b0),
        .cpu_running, .terminated,
        .ld_en, .ld_we, .ld_addr, .ld_wdata, .ld_rdata,
        .dma_req(1'b0), .dma_we(1'b0), .dma_addr('0), .dma_wdata('0), .dma_ack(dma_ack_nc), .dma_rdata(dma_rdata_nc),
        .em_req(), .em_we(), .em_addr(), .em_wdata(), .em_ack(1'b0), .em_rdata('0),
        .ed_req(), .ed_we(), .ed_addr(), .ed_wdata(), .ed_ack(1'b0), .ed_rdata('0),
        .ch_valid, .ch_op, .ch_num, .ch_wdata,
        .ch_addr_rdata(24'd0), .ch_err_rdata(1'b0), .ch_int_id(24'd0),
        .mem_wrap(mem_wrap_nc), .mem_wrap_addr(mem_wrap_addr_nc)
    );
    /* verilator lint_on PINCONNECTEMPTY */

    // the deadstart exchange packet as configured, copied out of memory before the first run
    // (a deadstart exchange overwrites it)
    logic [63:0] ep_save [16];

    // ---------------------------------------------------------------- UART
    logic       rx_valid, tx_start, tx_busy;
    logic [7:0] rx_data, tx_data;
    uart_rx #(.DIV(UART_DIV)) u_rx (.clk, .rst_n, .rx(uart_rx), .valid(rx_valid), .data(rx_data));
    uart_tx #(.DIV(UART_DIV)) u_tx (.clk, .rst_n, .start(tx_start), .data(tx_data), .busy(tx_busy), .tx(uart_tx));

    wire cmd_ds = btn_deadstart    | (rx_valid && (rx_data == "d" || rx_data == "D"));
    wire cmd_mc = btn_master_clear | (rx_valid && (rx_data == "m" || rx_data == "M"));

    // ---------------------------------------------------------------- run sequencer
    typedef enum logic [2:0] {Q_SAVE, Q_IDLE, Q_MC, Q_WAIT, Q_LOAD, Q_DS, Q_RUN} q_t;
    q_t          q;
    logic [15:0] wait_cnt;
    logic [4:0]  ld_n;
    logic [31:0] cycles;
    logic [1:0]  report;               // 0 none, 1 pass, 2 fail, 3 master clear
    logic        report_req;
    logic        term_prev;

    assign ld_en    = (q == Q_LOAD) || (q == Q_SAVE);
    assign ld_we    = (q == Q_LOAD);
    assign ld_addr  = MEM_AW'(ld_n[3:0]);
    assign ld_wdata = ep_save[ld_n[3:0]];

    // the memory's read data is one clock behind its address
    always_ff @(posedge clk)
        if (q == Q_SAVE && ld_n != 5'd0) ep_save[4'(ld_n - 5'd1)] <= ld_rdata;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q <= Q_SAVE; wait_cnt <= '0; ld_n <= '0; cycles <= '0;
            master_clear <= 1'b0; deadstart <= 1'b0;
            report <= '0; report_req <= 1'b0; term_prev <= 1'b0;
            passed <= 1'b0; failed <= 1'b0; running <= 1'b0;
        end else begin
            master_clear <= 1'b0;
            deadstart    <= 1'b0;
            report_req   <= 1'b0;
            term_prev    <= terminated;
            case (q)
                Q_SAVE:  begin                                    // then run once after reset
                    ld_n <= ld_n + 5'd1;
                    if (ld_n == 5'd16) q <= Q_MC;
                end
                Q_IDLE:  if (cmd_ds) q <= Q_MC;
                Q_MC:    begin master_clear <= 1'b1; wait_cnt <= '0; passed <= 1'b0; failed <= 1'b0; running <= 1'b0; q <= Q_WAIT; end
                Q_WAIT:  begin
                    wait_cnt <= wait_cnt + 16'd1;
                    if (int'(wait_cnt) == MC_WAIT) begin ld_n <= '0; q <= Q_LOAD; end
                end
                Q_LOAD:  begin
                    ld_n <= ld_n + 5'd1;
                    if (ld_n == 5'd15) q <= Q_DS;
                end
                Q_DS:    begin deadstart <= 1'b1; cycles <= '0; running <= 1'b1; q <= Q_RUN; end
                Q_RUN:   begin
                    cycles <= cycles + 32'd1;
                    if (terminated && !term_prev) begin passed <= 1'b1; running <= 1'b0; report <= 2'd1; report_req <= 1'b1; q <= Q_IDLE; end
                    else if (ch_valid)            begin failed <= 1'b1; running <= 1'b0; report <= 2'd2; report_req <= 1'b1; q <= Q_IDLE; end
                    else if (cmd_ds)              q <= Q_MC;
                end
                default: q <= Q_IDLE;
            endcase
            if (cmd_mc && q != Q_LOAD && q != Q_WAIT) begin
                master_clear <= 1'b1; running <= 1'b0; passed <= 1'b0; failed <= 1'b0;
                report <= 2'd3; report_req <= 1'b1;
                if (q == Q_RUN) q <= Q_IDLE;
            end
        end
    end

    // ---------------------------------------------------------------- reporter
    // the banner at reset, then "PASS xxxxxxxx", "FAIL xxxxxxxx" or "MC", each with CR LF
    localparam int BLEN = 55;
    localparam logic [8*BLEN-1:0] BANNER = "\r\nCray X-MP on VC707: d = deadstart, m = master clear\r\n";
    logic [6:0]  t_idx, t_len;
    logic        t_busy, t_banner, t_pend;
    logic [1:0]  t_kind;
    logic [31:0] t_val;

    function automatic logic [7:0] hexd(input logic [3:0] v);
        return v < 4'd10 ? 8'("0") + 8'(v) : 8'("a") + 8'(v) - 8'd10;
    endfunction

    logic [7:0] t_char;
    always_comb begin
        t_char = " ";
        if (t_banner) t_char = BANNER[8 * (BLEN - 1 - int'(t_idx)) +: 8];
        else begin
            case (t_idx)
                7'd0: t_char = t_kind == 2'd1 ? "P" : t_kind == 2'd2 ? "F" : "M";
                7'd1: t_char = t_kind == 2'd1 ? "A" : t_kind == 2'd2 ? "A" : "C";
                7'd2: t_char = t_kind == 2'd1 ? "S" : t_kind == 2'd2 ? "I" : "\r";
                7'd3: t_char = t_kind == 2'd1 ? "S" : t_kind == 2'd2 ? "L" : "\n";
                7'd4: t_char = " ";
                7'd13: t_char = "\r";
                7'd14: t_char = "\n";
                default: t_char = hexd(t_val[4 * (12 - int'(t_idx)) +: 4]);
            endcase
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            t_idx <= '0; t_len <= 7'(BLEN); t_busy <= 1'b1; t_banner <= 1'b1; t_pend <= 1'b0;
            t_kind <= '0; t_val <= '0; tx_start <= 1'b0; tx_data <= '0;
        end else begin
            tx_start <= 1'b0;
            if (report_req) t_pend <= 1'b1;
            if (!t_busy && (t_pend || report_req)) begin
                t_pend <= 1'b0; t_busy <= 1'b1; t_banner <= 1'b0; t_idx <= '0;
                t_kind <= report; t_val <= cycles;
                t_len  <= report == 2'd3 ? 7'd4 : 7'd15;
            end else if (t_busy && !tx_busy && !tx_start) begin
                if (t_idx == t_len) t_busy <= 1'b0;
                else begin
                    tx_data <= t_char; tx_start <= 1'b1; t_idx <= t_idx + 7'd1;
                end
            end
        end
    end
endmodule
