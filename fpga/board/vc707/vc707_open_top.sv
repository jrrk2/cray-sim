// VC707 top for the open flow (synthgui: Verilator synthesis, nextpnr, Project X-Ray).
//
// The same system as vc707_top.sv (vc707_ctl: Cray CPU, block-RAM memory, UART console), with
// the open flow's conventions (cf. synthgui's clkgen_vc707.sv): MMCME2_ADV, reset from MMCM lock
// only (the CPU_RESET input is unreliable on the open flow), and no push buttons: the program
// runs once after configuration and again on 'd' over the UART.
//
//   SYS_DIV  MMCM output divider from the 1 GHz VCO (10 = 100 MHz, 20 = 50 MHz)
//   CLK_HZ   the resulting clock, for the UART divider
//   LED[0] running  LED[1] passed  LED[2] failed  LED[3] MMCM locked  LED[7] heartbeat
`ifndef SYS_DIV
`define SYS_DIV 20.000
`endif
`ifndef CLK_HZ
`define CLK_HZ 50000000
`endif
module vc707_open_top #(
    parameter MEM_INIT = "demo.hex"
) (
    input  logic       IO_CLK_P,
    input  logic       IO_CLK_N,
    input  logic       UART_RX,
    output logic       UART_TX,
    output logic [7:0] LED
);
    logic io_clk, clk_fb, clk_unbuf, clk, locked;
    IBUFDS u_ibufds (.I(IO_CLK_P), .IB(IO_CLK_N), .O(io_clk));
    MMCME2_ADV #(
        .BANDWIDTH          ("OPTIMIZED"),
        .COMPENSATION       ("ZHOLD"),
        .STARTUP_WAIT       ("FALSE"),
        .DIVCLK_DIVIDE      (1),
        .CLKFBOUT_MULT_F    (5.000),
        .CLKFBOUT_PHASE     (0.000),
        .CLKOUT0_DIVIDE_F   (`SYS_DIV),
        .CLKOUT0_PHASE      (0.000),
        .CLKOUT0_DUTY_CYCLE (0.500),
        .CLKIN1_PERIOD      (5.000)
    ) u_mmcm (
        .CLKFBOUT (clk_fb), .CLKFBOUTB(),
        .CLKOUT0  (clk_unbuf),
        .CLKOUT0B (), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3  (), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .CLKFBIN  (clk_fb),
        .CLKIN1   (io_clk), .CLKIN2(1'b0), .CLKINSEL(1'b1),
        .DADDR    (7'h0), .DCLK(1'b0), .DEN(1'b0), .DI(16'h0), .DO(), .DRDY(), .DWE(1'b0),
        .PSCLK    (1'b0), .PSEN(1'b0), .PSINCDEC(1'b0), .PSDONE(),
        .CLKINSTOPPED(), .CLKFBSTOPPED(),
        .LOCKED   (locked),
        .PWRDWN   (1'b0),
        .RST      (1'b0)
    );
    BUFG u_bufg (.I(clk_unbuf), .O(clk));

    logic [3:0] rst_sync;
    always_ff @(posedge clk or negedge locked) begin
        if (!locked) rst_sync <= '0;
        else         rst_sync <= {rst_sync[2:0], 1'b1};
    end

    logic rst_n;
    assign rst_n = rst_sync[3];

    logic running, passed, failed;
    vc707_ctl #(.MEM_INIT(MEM_INIT), .UART_DIV(`CLK_HZ / 115200)) u_ctl (
        .clk, .rst_n,
        .btn_deadstart(1'b0), .btn_master_clear(1'b0),
        .uart_rx(UART_RX), .uart_tx(UART_TX),
        .running, .passed, .failed
    );

    logic [26:0] hb;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) hb <= '0;
        else        hb <= hb + 27'd1;
    end
    assign LED = {hb[26], 3'b000, locked, failed, passed, running};
endmodule
