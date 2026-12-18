// Cray X-MP with its RTL I/O subsystem on the VC707: xmp_system (one Cray CPU, three IOPs,
// buffer memory preloaded with the IOS) at 100 MHz, the MIOP console on the USB UART
// (115200 8N1), the Peripheral Expander's tape and disk on the SD card (J28, tools/mksd.py) through
// lowRISC's SD host and the device processor's firmware (fw/ios_fw.c).  Deadstart: at
// configuration and on the centre button.
//   LEDs: 0..2 MIOP / BIOP / XIOP out of reset, 3 Cray CPU running, 4 MMCM locked,
//         5 console output, 6 an error: the firmware stopped (its message is on the UART), or a
//         memory address beyond what is built; 7 heartbeat
module vc707_iop_top #(
    parameter BUF_INIT = "buf.hex",
    parameter FW_HEX   = "ios_fw.hex"
) (
    input  logic       sysclk_p,
    input  logic       sysclk_n,
    input  logic       cpu_reset,
    input  logic       btn_c,
    input  logic       btn_n,
    input  logic       uart_rx,
    output logic       uart_tx,
    output logic [7:0] led,
    // SD card slot
    output wire        sdio_clk,
    inout  wire        sdio_cmd,
    inout  wire  [3:0] sdio_dat
);
    logic clk200, clk_fb, clk_unbuf, clk, locked;
    IBUFDS u_ibufds (.I(sysclk_p), .IB(sysclk_n), .O(clk200));
    MMCME2_BASE #(
        .CLKIN1_PERIOD   (5.0),
        .DIVCLK_DIVIDE   (1),
        .CLKFBOUT_MULT_F (5.0),     // VCO 1000 MHz
        .CLKOUT0_DIVIDE_F(10.0)     // 100 MHz
    ) u_mmcm (
        .CLKIN1(clk200), .CLKFBIN(clk_fb), .CLKFBOUT(clk_fb), .CLKFBOUTB(),
        .CLKOUT0(clk_unbuf), .CLKOUT0B(), .CLKOUT1(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(),
        .LOCKED(locked), .PWRDWN(1'b0), .RST(cpu_reset)
    );
    BUFG u_bufg (.I(clk_unbuf), .O(clk));

    logic [3:0] rst_sync;
    always_ff @(posedge clk or negedge locked) begin
        if (!locked) rst_sync <= '0;
        else         rst_sync <= {rst_sync[2:0], 1'b1};
    end
    wire rst_n = rst_sync[3];

    // deadstart: once after reset, then on the centre button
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
    logic             cpu_running, fw_trap, cpu_mem_wrap, cm_oor;
    logic [31:0]      fw_status;
    logic [2:0][23:0] buf_oor_addr;
    logic [23:0]      cpu_mem_wrap_addr, cm_oor_addr;
    logic             sd_req, sd_we, sd_ack;
    logic [11:0]      sd_addr;
    logic [7:0]       sd_be;
    logic [63:0]      sd_wdata, sd_rdata;
    xmp_system #(.BUF_INIT(BUF_INIT), .FW_HEX(FW_HEX), .CLK_HZ(100_000_000)) u_sys (
        .clk, .rst_n, .deadstart,
        .con_rx_valid(rx_valid), .con_rx_data(rx_data),
        .con_tx_start(tx_start), .con_tx_data(tx_data), .con_tx_busy(tx_busy),
        .sd_req, .sd_we, .sd_addr, .sd_be, .sd_wdata, .sd_ack, .sd_rdata,
        .fw_status, .fw_trap, .buf_oor, .buf_oor_addr, .cpu_mem_wrap, .cpu_mem_wrap_addr, .cm_oor, .cm_oor_addr,
        .iop_running, .cpu_running
    );
    wire error = fw_status[28] | fw_trap | (|buf_oor) | cpu_mem_wrap | cm_oor;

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
    logic [22:0] tx_act, rx_act;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin hb <= '0; tx_act <= '0; rx_act <= '0; end
        else begin
            hb <= hb + 27'd1;
            tx_act <= tx_start ? '1 : (tx_act != 0 ? tx_act - 1'b1 : tx_act);
            rx_act <= rx_valid ? '1 : (rx_act != 0 ? rx_act - 1'b1 : rx_act);
        end
    end
    assign led = {hb[26], error, tx_act != 0, locked, cpu_running, iop_running};
    wire unused = btn_n;
endmodule
