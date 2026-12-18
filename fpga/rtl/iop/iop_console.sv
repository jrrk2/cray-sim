// An IOP console (IopConsole_c): a TI/TO channel pair, as a byte stream.  TO's characters go out
// through tx_* (tx_req until tx_take; TO is busy until tx_sent); typed characters come in through
// rx_* into a 16-byte FIFO.  As in the simulator (Console_c::Tick), TI is done while a character
// waits, re-armed REARM clocks after function 000 cleared it; 010 takes the character.  The
// simulator's translation of the IOS's terminal escapes to ANSI is
// not done here: the stream carries the IOS's own codes.
module iop_console #(
    parameter logic [5:0] TI = 6'o40,
    parameter logic [5:0] TO = 6'o41,
    parameter int         REARM = 4096
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        mc,                  // the IOP's master clear
    // the IOP's device port
    input  logic        req,
    input  logic [5:0]  chan,
    input  logic [3:0]  fn,
    input  logic [15:0] wdata,
    output logic        ack,
    output logic [15:0] rdata,
    output logic [41:0] present,
    output logic [41:0] done,
    output logic [41:0] busy,
    output logic [41:0] intr,
    // the line
    input  logic        rx_valid,
    input  logic [7:0]  rx_data,
    output logic        tx_req,
    output logic [7:0]  tx_data,
    input  logic        tx_take,             // the byte is taken (pulse)
    input  logic        tx_sent              // ... and sent (pulse)
);
    logic [7:0] rx_buf [16];
    logic [3:0] rx_wp, rx_rp;
    logic [4:0] rx_n;
    logic       ti_ie, to_ie, to_busy, to_done, ti_done;
    logic [$clog2(REARM+1)-1:0] rearm;
    wire        sel = req && (chan == TI || chan == TO) && !ack;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_wp <= '0; rx_rp <= '0; rx_n <= '0; ti_ie <= 1'b1; to_ie <= 1'b1;
            to_busy <= 1'b0; to_done <= 1'b0; ack <= 1'b0; rdata <= '0; tx_req <= 1'b0; tx_data <= '0;
            ti_done <= 1'b0; rearm <= '0;
        end else begin
            logic pop;
            pop = 1'b0;
            ack <= 1'b0;
            if (tx_take) tx_req <= 1'b0;
            if (mc) begin ti_ie <= 1'b1; to_ie <= 1'b1; to_busy <= 1'b0; to_done <= 1'b0; end
            else if (sel) begin
                ack <= 1'b1; rdata <= '0;
                if (chan == TO) case (fn)
                    4'o00: begin to_busy <= 1'b0; to_done <= 1'b0; end
                    4'o06: to_ie <= 1'b0;
                    4'o07: to_ie <= 1'b1;
                    4'o14: if (!to_busy) begin
                        tx_data <= {1'b0, wdata[6:0]}; tx_req <= 1'b1;
                        to_busy <= 1'b1; to_done <= 1'b0;
                    end
                    default: ;
                endcase
                else case (fn)
                    4'o00: begin ti_done <= 1'b0; rearm <= '0; end
                    4'o06: ti_ie <= 1'b0;
                    4'o07: ti_ie <= 1'b1;
                    4'o10: if (ti_done) begin rdata <= {9'd0, rx_buf[rx_rp][6:0]}; pop = 1'b1; ti_done <= 1'b0; rearm <= '0; end
                    default: ;
                endcase
            end
            if (tx_sent && to_busy) begin to_busy <= 1'b0; to_done <= 1'b1; end
            // a character waiting and TI not done: done again after REARM clocks
            if (!ti_done && rx_n != 5'd0 && !sel) begin
                if (rearm == ($clog2(REARM+1))'(REARM)) ti_done <= 1'b1; else rearm <= rearm + 1'b1;
            end
            if (pop) rx_rp <= rx_rp + 4'd1;
            if (rx_valid && rx_n != 5'd16) begin rx_buf[rx_wp] <= rx_data; rx_wp <= rx_wp + 4'd1; end
            rx_n <= rx_n + 5'(rx_valid && rx_n != 5'd16) - 5'(pop);
        end
    end
    always_comb begin
        present = '0; done = '0; busy = '0; intr = '0;
        present[TI] = 1'b1; present[TO] = 1'b1;
        done[TI] = ti_done; intr[TI] = ti_ie & ti_done;
        done[TO] = to_done; busy[TO] = to_busy; intr[TO] = to_ie & to_done;
    end
endmodule
