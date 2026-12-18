// IOP local memory: 64K parcels as four 16K x 16 banks (bank = parcel address bits 1:0), so the
// CPU sees parcels and the DMA engines see 64-bit words {p0, p1, p2, p3}, p0 at the lowest address
// (the simulator's byte order: SwapBytesInWords between I/O memory and 64-bit buffer/Cray words).
// Port A: CPU, one parcel.  Port B: DMA, one word, with a write enable per parcel (b_be[k]: parcel k).
// Both ports have one clock of read latency.
module iop_lmem (
    input  logic        clk,
    input  logic [15:0] a_addr,
    input  logic        a_we,
    input  logic [15:0] a_wdata,
    output logic [15:0] a_rdata,
    input  logic [13:0] b_addr,
    input  logic        b_we,
    input  logic [3:0]  b_be,
    input  logic [63:0] b_wdata,
    output logic [63:0] b_rdata
);
    logic [1:0] a_bank_q;
    logic [15:0] a_q [4];
    always_ff @(posedge clk) a_bank_q <= a_addr[1:0];
    assign a_rdata = a_q[a_bank_q];
    for (genvar k = 0; k < 4; k++) begin : g_bank
        (* ram_style = "block" *) logic [15:0] mem [16384];
        always_ff @(posedge clk) begin
            if (a_we && a_addr[1:0] == 2'(k)) mem[a_addr[15:2]] <= a_wdata;
            a_q[k] <= mem[a_addr[15:2]];
        end
        always_ff @(posedge clk) begin
            if (b_we && b_be[k]) mem[b_addr] <= b_wdata[63-16*k -: 16];
            b_rdata[63-16*k -: 16] <= mem[b_addr];
        end
    end
endmodule
