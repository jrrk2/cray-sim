// 8N1 UART transmitter and receiver.
module uart_tx #(parameter int DIV = 868) (     // clocks per bit (100 MHz / 115200)
    input  logic       clk, rst_n,
    input  logic       start,
    input  logic [7:0] data,
    output logic       busy,
    output logic       tx
);
    logic [9:0]  sh;
    logic [3:0]  n;
    logic [$clog2(DIV)-1:0] cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sh <= '1; n <= '0; cnt <= '0; busy <= 1'b0;
        end else if (!busy) begin
            if (start) begin sh <= {1'b1, data, 1'b0}; n <= 4'd10; cnt <= '0; busy <= 1'b1; end
        end else if (int'(cnt) == DIV - 1) begin
            cnt <= '0;
            sh  <= {1'b1, sh[9:1]};
            n   <= n - 4'd1;
            if (n == 4'd1) busy <= 1'b0;
        end else begin
            cnt <= cnt + 1'b1;
        end
    end
    assign tx = busy ? sh[0] : 1'b1;
endmodule

module uart_rx #(parameter int DIV = 868) (
    input  logic       clk, rst_n,
    input  logic       rx,
    output logic       valid,          // one-cycle pulse
    output logic [7:0] data
);
    logic [2:0] sync;
    logic       active;
    logic [3:0] n;
    logic [$clog2(DIV)-1:0] cnt;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync <= '1; active <= 1'b0; n <= '0; cnt <= '0; valid <= 1'b0; data <= '0;
        end else begin
            sync  <= {sync[1:0], rx};
            valid <= 1'b0;
            if (!active) begin
                if (!sync[2]) begin active <= 1'b1; cnt <= '0; n <= '0; end
            end else if (int'(cnt) == (n == 4'd0 ? DIV / 2 : DIV) - 1) begin
                cnt <= '0;
                n   <= n + 4'd1;
                if (n == 4'd0) begin
                    if (sync[2]) active <= 1'b0;                  // glitch, not a start bit
                end else if (n == 4'd9) begin
                    active <= 1'b0;
                    valid  <= sync[2];                            // stop bit must be 1
                end else begin
                    data <= {sync[2], data[7:1]};
                end
            end else begin
                cnt <= cnt + 1'b1;
            end
        end
    end
endmodule
