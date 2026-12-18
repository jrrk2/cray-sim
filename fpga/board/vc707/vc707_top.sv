// Xilinx VC707 (XC7VX485T-2FFG1761) board top for the Cray X-MP CPU.
//
//   SYSCLK 200 MHz (LVDS)  -> MMCM -> CPU clock (CPU_MHZ, default 100 MHz)
//   CPU_RESET button       -> FPGA reset
//   GPIO_SW_C (centre)     -> deadstart: run the program preloaded into block RAM
//   GPIO_SW_N (north)      -> master clear
//   USB-UART, 115200 8N1   -> the same as d / m commands; results with cycle counts (vc707_ctl.sv)
//   The program also runs once by itself after configuration.
//   LED0  program running
//   LED1  program reached the terminate marker (self-test passed)
//   LED2  channel operation seen (the demo's self-test failure signal)
//   LED3  MMCM locked
//   LED7  heartbeat
//
// Main memory: 256K words (2 MB) of block RAM, preloaded from MEM_INIT at configuration.
module vc707_top #(
    parameter MEM_INIT = "demo.hex"
) (
    input  logic       sysclk_p,
    input  logic       sysclk_n,
    input  logic       cpu_reset,     // active high
    input  logic       btn_c,
    input  logic       btn_n,
    input  logic       uart_rx,
    output logic       uart_tx,
    output logic [7:0] led
);
    // ---------------------------------------------------------------- clocking
    logic clk200, clk_fb, clk_cpu_unbuf, clk, locked;
    IBUFDS u_ibufds (.I(sysclk_p), .IB(sysclk_n), .O(clk200));
    MMCME2_BASE #(
        .CLKIN1_PERIOD   (5.0),
        .DIVCLK_DIVIDE   (1),
        .CLKFBOUT_MULT_F (5.0),     // VCO 1000 MHz
        .CLKOUT0_DIVIDE_F(10.0)     // 100 MHz
    ) u_mmcm (
        .CLKIN1(clk200), .CLKFBIN(clk_fb), .CLKFBOUT(clk_fb), .CLKFBOUTB(),
        .CLKOUT0(clk_cpu_unbuf), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(locked), .PWRDWN(1'b0), .RST(cpu_reset)
    );
    BUFG u_bufg (.I(clk_cpu_unbuf), .O(clk));

    // ---------------------------------------------------------------- reset and buttons
    logic [3:0] rst_sync;
    always_ff @(posedge clk or negedge locked) begin
        if (!locked) rst_sync <= '0;
        else         rst_sync <= {rst_sync[2:0], 1'b1};
    end
    logic rst_n;
    assign rst_n = rst_sync[3];

    // synchronise, debounce (~5 ms at 100 MHz) and turn each press into a one-cycle pulse
    logic [2:0]  c_sync, n_sync;
    logic [19:0] deb_cnt;
    logic        c_stable, n_stable, c_prev, n_prev;
    logic        deadstart, master_clear;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            c_sync <= '0; n_sync <= '0; deb_cnt <= '0;
            c_stable <= 1'b0; n_stable <= 1'b0; c_prev <= 1'b0; n_prev <= 1'b0;
            deadstart <= 1'b0; master_clear <= 1'b0;
        end else begin
            c_sync <= {c_sync[1:0], btn_c};
            n_sync <= {n_sync[1:0], btn_n};
            deb_cnt <= deb_cnt + 20'd1;
            if (deb_cnt == '0) begin
                c_stable <= c_sync[2];
                n_stable <= n_sync[2];
            end
            c_prev       <= c_stable;
            n_prev       <= n_stable;
            deadstart    <= c_stable & ~c_prev;
            master_clear <= n_stable & ~n_prev;
        end
    end

    // ---------------------------------------------------------------- Cray, UART console, run sequencer
    logic running, passed, failed;
    vc707_ctl #(.MEM_INIT(MEM_INIT)) u_ctl (
        .clk, .rst_n,
        .btn_deadstart(deadstart), .btn_master_clear(master_clear),
        .uart_rx, .uart_tx,
        .running, .passed, .failed
    );

    logic [26:0] hb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) hb <= '0;
        else        hb <= hb + 27'd1;
    end

    assign led = {hb[26], 3'b000, locked, failed, passed, running};
endmodule
