// ios_ctl: the processor that serves the IOPs' emulated devices (fw/ios_fw: the Peripheral
// Expander and its tape, disk, clock and printer), with the SD card as their medium.  It is
// z86_pc's VC707 board controller (boards/vc707/rtl/z86_vc707_bmc.sv) with the PC's management bus
// replaced by the IOP device mailbox (iop_fwdev).
//
// A PicoRV32 (RV32IM) with RAM_WORDS x 32 bits of block RAM for program, data and stack, and:
//   0x2000_0000   lowRISC's SD host (sd_periph): its registers at +8n, its buffer at +0x4000, the
//                 low or high half of a doubleword by address bit 2
//   0x3000_0000   +0  status word (written by the firmware, for the LEDs and the testbench)
//                 +4  clocks since reset    +8  CLK_HZ    +16 (write) a debug character
//                 +20 1 in simulation
//   0x4000_0000   the IOP device mailbox (iop_fwdev), +4n for its register n
module ios_ctl #(
    parameter int unsigned CLK_HZ    = 100_000_000,
    parameter              FW_HEX    = "ios_fw.hex",
    parameter int unsigned RAM_WORDS = 16384,
    parameter bit          SIM       = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,
    // SD host register port (sd_periph)
    output logic        sd_req,
    output logic        sd_we,
    output logic [11:0] sd_addr,
    output logic [7:0]  sd_be,
    output logic [63:0] sd_wdata,
    input  logic        sd_ack,
    input  logic [63:0] sd_rdata,
    // mailbox (iop_fwdev bus)
    output logic        mb_req,
    output logic        mb_we,
    output logic [2:0]  mb_addr,
    output logic [31:0] mb_wdata,
    input  logic        mb_ack,
    input  logic [31:0] mb_rdata,
    // debug characters: dbg_valid held until dbg_ready
    output logic        dbg_valid,
    output logic [7:0]  dbg_byte,
    input  logic        dbg_ready,
    output logic [31:0] status,
    output logic        trap
);
    localparam int AW = $clog2(RAM_WORDS);
    // PicoRV32's reset is synchronous: held for 16 clocks after rst_n rises
    logic [4:0] rst_cnt;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) rst_cnt <= '0;
        else if (!rst_cnt[4]) rst_cnt <= rst_cnt + 5'd1;
    wire cpu_resetn = rst_cnt[4];
    logic        mem_valid, mem_ready;
    logic [31:0] mem_addr, mem_wdata, mem_rdata;
    logic [3:0]  mem_wstrb;
    // the processor's unused outputs are left open
    /* verilator lint_off PINCONNECTEMPTY */
    picorv32 #(
        .ENABLE_COUNTERS(0), .ENABLE_COUNTERS64(0), .CATCH_MISALIGN(0), .CATCH_ILLINSN(0),
        .ENABLE_MUL(1), .ENABLE_DIV(1), .BARREL_SHIFTER(1), .PROGADDR_RESET(32'h0),
        .STACKADDR(32'(RAM_WORDS * 4))
    ) u_cpu (
        .clk, .resetn(cpu_resetn), .trap,
        .mem_valid, .mem_instr(), .mem_ready, .mem_addr, .mem_wdata, .mem_wstrb, .mem_rdata,
        .mem_la_read(), .mem_la_write(), .mem_la_addr(), .mem_la_wdata(), .mem_la_wstrb(),
        .pcpi_valid(), .pcpi_insn(), .pcpi_rs1(), .pcpi_rs2(), .pcpi_wr(1'b0), .pcpi_rd(32'h0),
        .pcpi_wait(1'b0), .pcpi_ready(1'b0), .irq(32'h0), .eoi(), .trace_valid(), .trace_data()
    );
    /* verilator lint_on PINCONNECTEMPTY */

    // ---------------------------------------------------------------- program and data
    (* ram_style = "block" *) logic [31:0] ram [RAM_WORDS];
    logic [31:0] ram_q;
    logic        ram_sel, ram_ack;
    initial $readmemh(FW_HEX, ram);
    assign ram_sel = mem_valid && mem_addr[31:28] == 4'h0;
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++)
            if (ram_sel && !ram_ack && mem_wstrb[i]) ram[mem_addr[AW+1:2]][8*i +: 8] <= mem_wdata[8*i +: 8];
        ram_q <= ram[mem_addr[AW+1:2]];
    end

    // ---------------------------------------------------------------- the rest
    typedef enum logic [2:0] {P_IDLE, P_SD, P_SD_END, P_MB, P_DBG, P_DONE} pst_e;
    pst_e        ps;
    logic [31:0] per_q, cycles;
    logic        per_ack;
    assign sd_we    = |mem_wstrb;
    assign sd_addr  = mem_addr[14:3];
    assign sd_be    = mem_addr[2] ? {mem_wstrb, 4'h0} : {4'h0, mem_wstrb};
    assign sd_wdata = {2{mem_wdata}};
    assign mb_we    = |mem_wstrb;
    assign mb_addr  = mem_addr[4:2];
    assign mb_wdata = mem_wdata;
    assign mem_ready = ram_ack || per_ack;
    assign mem_rdata = ram_ack ? ram_q : per_q;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ps <= P_IDLE; sd_req <= 1'b0; mb_req <= 1'b0; status <= '0; cycles <= '0; per_q <= '0;
            per_ack <= 1'b0; ram_ack <= 1'b0; dbg_valid <= 1'b0; dbg_byte <= '0;
        end else begin
            cycles  <= cycles + 1'b1;
            ram_ack <= ram_sel && !ram_ack;
            per_ack <= 1'b0;
            unique case (ps)
                P_IDLE: if (mem_valid && !per_ack) begin
                    unique case (mem_addr[31:28])
                        4'h2: begin sd_req <= 1'b1; ps <= P_SD; end
                        4'h3: begin
                            unique case (mem_addr[4:2])
                                3'd0: begin per_q <= status; if (mem_wstrb != 4'h0) status <= mem_wdata; end
                                3'd1: per_q <= cycles;
                                3'd2: per_q <= CLK_HZ;
                                3'd5: per_q <= {31'b0, SIM};
                                default: per_q <= '0;
                            endcase
                            if (mem_addr[4:2] == 3'd4 && mem_wstrb != 4'h0) begin
                                dbg_valid <= 1'b1; dbg_byte <= mem_wdata[7:0]; ps <= P_DBG;
                            end else begin
                                per_ack <= 1'b1; ps <= P_DONE;
                            end
                        end
                        4'h4: begin mb_req <= 1'b1; ps <= P_MB; end
                        4'h0: ;                     // the block RAM answers for itself
                        default: begin per_q <= 32'hdead_beef; per_ack <= 1'b1; ps <= P_DONE; end
                    endcase
                end
                P_SD: if (sd_ack) begin
                    sd_req <= 1'b0;
                    per_q  <= mem_addr[2] ? sd_rdata[63:32] : sd_rdata[31:0];
                    ps     <= P_SD_END;
                end
                P_SD_END: if (!sd_ack) begin per_ack <= 1'b1; ps <= P_DONE; end
                P_MB: if (mb_ack) begin mb_req <= 1'b0; per_q <= mb_rdata; per_ack <= 1'b1; ps <= P_DONE; end
                P_DBG: if (dbg_ready) begin dbg_valid <= 1'b0; per_ack <= 1'b1; ps <= P_DONE; end
                default: ps <= P_IDLE;          // P_DONE: the processor takes the answer
            endcase
        end
    end
endmodule
