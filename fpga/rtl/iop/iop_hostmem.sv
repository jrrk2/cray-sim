// The high-speed channels between an IOP and Cray central memory (ChannelHostMemory_c):
// HIA (CH_IN, Cray memory to IOP) and HOA (CH_OUT, IOP to Cray memory).  The IOP gives the local
// address (001), the Cray word address (002 high 15 bits, 003 low 9 bits) and starts a transfer
// of n words with 004 (HIA) or 005 (HOA); n = 0 moves 16K words.  The instruction is acknowledged
// at once; done (and its interrupt) comes when the last word has moved.
module iop_hostmem #(
    parameter logic [5:0] CH_IN   = 6'o14,
    parameter logic [5:0] CH_OUT  = 6'o15
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               mc,
    input  logic               io_req,
    input  logic [5:0]         io_chan,
    input  logic [3:0]         io_fn,
    input  logic [15:0]        io_wdata,
    output logic               ack,
    output logic [15:0]        rdata,
    output logic [1:0]         st_done,        // [0] HIA  [1] HOA
    output logic [1:0]         st_busy,
    output logic [1:0]         st_int,
    output logic               lm_req,
    output logic               lm_we,
    output logic [13:0]        lm_addr,
    output logic [63:0]        lm_wdata,
    input  logic               lm_gnt,
    input  logic [63:0]        lm_rdata,
    output logic               cm_req,
    output logic               cm_we,
    output logic [23:0]        cm_addr,      // the full address; iop_cluster takes CRAY_AW bits
    output logic [63:0]        cm_wdata,
    input  logic               cm_ack,
    input  logic [63:0]        cm_rdata
);
    logic [13:0] q [2], n [2];
    logic [23:0] ca [2];
    logic [1:0]  act, dn, ie;
    assign st_done = dn;
    assign st_busy = act;
    assign st_int  = ie & dn;
    assign rdata   = '0;

    typedef enum logic [2:0] { X_IDLE, X_CRD, X_LWR, X_LRD, X_LRD2, X_CWR } xs_t;
    xs_t xs;
    logic [63:0] w;
    wire  s = (xs == X_LRD || xs == X_LRD2 || xs == X_CWR);   // the slot being moved: 1 = HOA
    assign lm_req   = (xs == X_LWR) || (xs == X_LRD);
    assign lm_we    = (xs == X_LWR);
    assign lm_addr  = q[s];
    assign lm_wdata = w;
    assign cm_req   = (xs == X_CRD) || (xs == X_CWR);
    assign cm_we    = (xs == X_CWR);
    assign cm_addr  = ca[s];
    assign cm_wdata = w;

    wire hit  = io_req && !ack && (io_chan == CH_IN || io_chan == CH_OUT);
    wire t    = (io_chan == CH_OUT);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < 2; i++) begin q[i] <= '0; n[i] <= '0; ca[i] <= '0; end
            act <= '0; dn <= '0; ie <= '1; ack <= 1'b0; xs <= X_IDLE; w <= '0;
        end else begin
            ack <= 1'b0;
            if (mc) begin
                for (int i = 0; i < 2; i++) begin q[i] <= '0; n[i] <= '0; ca[i] <= '0; end
                act <= '0; dn <= '0; ie <= '1; xs <= X_IDLE;
            end else begin
                if (hit) begin
                    ack <= 1'b1;
                    case (io_fn)
                        4'o00: begin act[t] <= 1'b0; dn[t] <= 1'b0; end
                        4'o01: q[t] <= io_wdata[15:2];
                        4'o02: ca[t] <= {io_wdata[14:0], ca[t][8:0]};
                        4'o03: ca[t][8:0] <= io_wdata[8:0];
                        4'o04: if (!t) begin n[0] <= io_wdata[13:0]; act[0] <= 1'b1; dn[0] <= 1'b0; end
                        4'o05: if (t)  begin n[1] <= io_wdata[13:0]; act[1] <= 1'b1; dn[1] <= 1'b0; end
                        4'o06: ie[t] <= 1'b0;
                        4'o07: ie[t] <= 1'b1;
                        default: ;
                    endcase
                end
                case (xs)
                    X_IDLE: if (act[0]) xs <= X_CRD; else if (act[1]) xs <= X_LRD;
                    X_CRD:  if (cm_ack) begin w <= cm_rdata; xs <= X_LWR; end
                    X_LWR:  if (lm_gnt) begin
                        q[0] <= q[0] + 14'd1; ca[0] <= ca[0] + 24'd1; n[0] <= n[0] - 14'd1;
                        if (n[0] == 14'd1) begin act[0] <= 1'b0; dn[0] <= 1'b1; end
                        xs <= X_IDLE;
                    end
                    X_LRD:  if (lm_gnt) xs <= X_LRD2;
                    X_LRD2: begin w <= lm_rdata; xs <= X_CWR; end
                    X_CWR:  if (cm_ack) begin
                        q[1] <= q[1] + 14'd1; ca[1] <= ca[1] + 24'd1; n[1] <= n[1] - 14'd1;
                        if (n[1] == 14'd1) begin act[1] <= 1'b0; dn[1] <= 1'b1; end
                        xs <= X_IDLE;
                    end
                    default: xs <= X_IDLE;
                endcase
            end
        end
    end
endmodule
