// IOP channel 5, MOS: block transfers between local memory and the buffer memory shared by the
// IOPs (ChannelMOS_c).  A transfer runs to completion before the I/O instruction that started it
// is acknowledged, as in the simulator, where DoIo does the whole transfer.  A deadstart load
// (ds) moves 16K words from buffer address 0 to local address 0 and ends done, which interrupts
// and brings the IOP out of reset.
module iop_mos #(
    parameter int BUF_AW = 16
) (
    input  logic              clk,
    input  logic              rst_n,
    input  logic              mc,
    input  logic              ds,
    // I/O function (held until ack)
    input  logic              sel,
    input  logic [3:0]        fn,
    input  logic [15:0]       wdata,
    output logic              ack,
    output logic              done,
    output logic              busy,
    output logic              intr,
    // local memory, port B (exclusive while busy)
    output logic              lm_req,
    output logic              lm_we,
    output logic [13:0]       lm_addr,
    output logic [63:0]       lm_wdata,
    input  logic [63:0]       lm_rdata,
    // buffer memory (held until bm_ack; read data with bm_ack)
    output logic              bm_req,
    output logic              bm_we,
    output logic [BUF_AW-1:0] bm_addr,
    output logic [63:0]       bm_wdata,
    input  logic              bm_ack,
    input  logic [63:0]       bm_rdata,
    // an access beyond the 2**BUF_AW words there are (sticky; the simulator has up to 2**24)
    output logic              bm_oor,
    output logic [23:0]       bm_oor_addr
);
    logic [13:0] io_q, size;
    logic [31:0] buf_a;
    logic        btoi, itob, ie, from_io;
    typedef enum logic [2:0] { M_IDLE, M_BRD, M_LWR, M_LRD, M_LRD2, M_BWR, M_NEXT } st_t;
    st_t st;
    logic [63:0] w;

    assign busy = btoi | itob;
    assign intr = ie & done;
    assign lm_req = (st == M_LWR) || (st == M_LRD);
    assign lm_we  = (st == M_LWR);
    assign lm_addr = io_q;
    assign lm_wdata = w;
    assign bm_req = (st == M_BRD) || (st == M_BWR);
    assign bm_we  = (st == M_BWR);
    assign bm_addr = buf_a[BUF_AW-1:0];
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin bm_oor <= 1'b0; bm_oor_addr <= '0; end
        else if (bm_req && !bm_oor && (buf_a >> BUF_AW) != 0) begin bm_oor <= 1'b1; bm_oor_addr <= buf_a[23:0]; end
    assign bm_wdata = w;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            io_q <= '0; size <= '0; buf_a <= '0; btoi <= 1'b0; itob <= 1'b0; ie <= 1'b1; done <= 1'b0;
            from_io <= 1'b0; st <= M_IDLE; ack <= 1'b0; w <= '0;
        end else begin
            ack <= 1'b0;
            if (mc) begin
                io_q <= '0; size <= '0; buf_a <= '0; btoi <= 1'b0; itob <= 1'b0; ie <= 1'b1; done <= 1'b0;
                st <= M_IDLE;
            end else if (ds) begin
                btoi <= 1'b1; done <= 1'b0; from_io <= 1'b0; st <= M_BRD;      // size 0: 16K words
            end else case (st)
            M_IDLE: if (sel && !ack) begin
                case (fn)
                    4'o00: begin btoi <= 1'b0; itob <= 1'b0; done <= 1'b0; ack <= 1'b1; end
                    4'o01: begin io_q <= wdata[15:2]; ack <= 1'b1; end
                    4'o02: begin buf_a <= {8'd0, wdata[14:0], buf_a[8:0]}; ack <= 1'b1; end
                    4'o03: begin buf_a <= {buf_a[31:9], wdata[8:0]}; ack <= 1'b1; end
                    4'o04: begin size <= wdata[13:0]; btoi <= 1'b1; done <= 1'b0; from_io <= 1'b1; st <= M_BRD; end
                    4'o05: begin size <= wdata[13:0]; itob <= 1'b1; done <= 1'b0; from_io <= 1'b1; st <= M_LRD; end
                    4'o06: begin ie <= 1'b0; ack <= 1'b1; end
                    4'o07: begin ie <= 1'b1; ack <= 1'b1; end
                    default: ack <= 1'b1;
                endcase
            end
            M_BRD:  if (bm_ack) begin w <= bm_rdata; st <= M_LWR; end
            M_LWR:  st <= M_NEXT;
            M_LRD:  st <= M_LRD2;
            M_LRD2: begin w <= lm_rdata; st <= M_BWR; end
            M_BWR:  if (bm_ack) st <= M_NEXT;
            M_NEXT: begin
                io_q <= io_q + 14'd1;                  // wraps at 0x3fff, as in the simulator
                buf_a <= buf_a + 32'd1;
                size <= size - 14'd1;
                if (size == 14'd1) begin
                    btoi <= 1'b0; itob <= 1'b0; done <= 1'b1; st <= M_IDLE;
                    if (from_io) ack <= 1'b1;
                end else st <= btoi ? M_BRD : M_LRD;
            end
            default: st <= M_IDLE;
            endcase
        end
    end
endmodule
