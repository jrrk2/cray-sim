// The low-speed channel pair between an IOP and the Cray CPU (IopCrayChannel_c), with the Cray
// side of the two channels (Channel_i: address, limit, active, interrupt, error).
//   IOP channel CH_CI (Cray to IOP) <-> Cray channel CRAY_CI (the CPU's output, CA/CL set it up)
//   IOP channel CH_CO (IOP to Cray) <-> Cray channel CRAY_CO (the CPU's input)
// A word moves when both sides are active.  The simulator moves everything inside DoIo or the CA
// instruction; here the I/O instruction is acknowledged at once and the words move behind it,
// one at a time, ending in done (IOP side) and the Cray channel interrupt.
// CO function 004 also carries the I/O master clear (bit 14) and the CPU master clear (bit 15):
// the falling edge of the CPU master clear deadstarts the Cray CPU.
module iop_craych #(
    parameter logic [5:0]  CH_CI   = 6'o20,
    parameter logic [5:0]  CH_CO   = 6'o21,
    parameter logic [23:0] CRAY_CI = 24'd9,
    parameter logic [23:0] CRAY_CO = 24'd8
) (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               mc,             // IOP master clear (IOP side only)
    input  logic               sys_mc,         // system deadstart: Cray side master clear too
    // I/O function
    input  logic               io_req,
    input  logic [5:0]         io_chan,
    input  logic [3:0]         io_fn,
    input  logic [15:0]        io_wdata,
    output logic               ack,
    output logic [15:0]        rdata,
    output logic [1:0]         st_done,        // [0] CI  [1] CO
    output logic [1:0]         st_busy,
    output logic [1:0]         st_int,
    // local memory, port B
    output logic               lm_req,
    output logic               lm_we,
    output logic [13:0]        lm_addr,
    output logic [63:0]        lm_wdata,
    input  logic               lm_gnt,
    input  logic [63:0]        lm_rdata,
    // Cray memory (held until cm_ack; read data with cm_ack)
    output logic               cm_req,
    output logic               cm_we,
    output logic [23:0]        cm_addr,      // the full address; iop_cluster takes CRAY_AW bits
    output logic [63:0]        cm_wdata,
    input  logic               cm_ack,
    input  logic [63:0]        cm_rdata,
    // Cray CPU channel port
    input  logic               ch_valid,
    input  logic [1:0]         ch_op,          // 0 CA  1 CL  2 CI  3 MC
    input  logic [23:0]        ch_num,
    input  logic [23:0]        ch_wdata,
    output logic [23:0]        ch_addr_rdata,
    output logic               ch_err_rdata,
    output logic [23:0]        ch_int_id,
    output logic               cray_io_int,    // pulse: a channel interrupt became pending
    output logic               cray_mc,        // pulse: CPU master clear
    output logic               cray_ds         // pulse: CPU deadstart
);
    // ------------------------------------------------ Cray side: [0] CRAY_CO, [1] CRAY_CI
    logic [23:0] c_addr [2], c_lim [2];
    logic [1:0]  c_act, c_int, c_err;
    // ------------------------------------------------ IOP side
    logic [13:0] q_ci, q_co, n_ci, n_co;
    logic        ctoi, itoc, d_ci, d_co, ie_ci, ie_co, rw, hold, iomc, cpumc;

    assign st_done = {d_co, d_ci};
    assign st_busy = {itoc, ctoi};
    assign st_int  = {ie_co & d_co, ie_ci & d_ci};

    wire [1:0] k_hit = {ch_num == CRAY_CI, ch_num == CRAY_CO};
    wire       k     = k_hit[1];
    always_comb begin
        ch_addr_rdata = '0; ch_err_rdata = 1'b0;
        if (|k_hit) begin ch_addr_rdata = c_addr[k]; ch_err_rdata = c_err[k]; end
        ch_int_id = c_int[0] ? CRAY_CO : c_int[1] ? CRAY_CI : 24'd0;
    end

    // mover: one word at a time, CI before CO
    typedef enum logic [2:0] { X_IDLE, X_CRD, X_LWR, X_LRD, X_LRD2, X_CWR } xs_t;
    xs_t xs;
    logic [63:0] w;
    assign lm_req   = (xs == X_LWR) || (xs == X_LRD);
    assign lm_we    = (xs == X_LWR);
    assign lm_addr  = (xs == X_LWR) ? q_ci : q_co;
    assign lm_wdata = w;
    assign cm_req   = (xs == X_CRD) || (xs == X_CWR);
    assign cm_we    = (xs == X_CWR);
    assign cm_addr  = (xs == X_CRD) ? c_addr[1] : c_addr[0];
    assign cm_wdata = w;

    wire io_ci = io_req && io_chan == CH_CI && !ack;
    wire io_co = io_req && io_chan == CH_CO && !ack;

    logic [1:0] int_set;          // interrupt pending rises
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < 2; i++) begin c_addr[i] <= '0; c_lim[i] <= '0; end
            c_act <= '0; c_int <= '0; c_err <= '0;
            q_ci <= '0; q_co <= '0; n_ci <= '0; n_co <= '0; ctoi <= 1'b0; itoc <= 1'b0;
            d_ci <= 1'b0; d_co <= 1'b0; ie_ci <= 1'b1; ie_co <= 1'b1; rw <= 1'b0; hold <= 1'b0;
            iomc <= 1'b0; cpumc <= 1'b0;
            ack <= 1'b0; rdata <= '0; xs <= X_IDLE; w <= '0;
            cray_io_int <= 1'b0; cray_mc <= 1'b0; cray_ds <= 1'b0;
        end else begin
            logic [1:0] ci_n;
            ci_n = c_int;
            ack <= 1'b0; cray_mc <= 1'b0; cray_ds <= 1'b0;
            // ---------------- Cray CPU channel instructions
            if (ch_valid && |k_hit) case (ch_op)
                2'd0: begin                                    // CA: Channel_i::SetAddress
                    c_addr[k] <= ch_wdata; c_err[k] <= 1'b0;
                    c_act[k] <= (ch_wdata != c_lim[k]);
                    if (k && !c_act[1] && ch_wdata != c_lim[1] && !ctoi) rw <= 1'b1;   // CI HandleActivation
                end
                2'd1: c_lim[k] <= ch_wdata;                    // CL
                2'd2: begin ci_n[k] = 1'b0; c_err[k] <= 1'b0; end
                default: begin                                 // MC
                    ci_n[k] = 1'b0; c_err[k] <= 1'b0; c_addr[k] <= '0; c_lim[k] <= '0; c_act[k] <= 1'b0;
                end
            endcase
            if (sys_mc) begin                                  // Mainframe_c::DeadStart
                for (int i = 0; i < 2; i++) begin c_addr[i] <= '0; c_lim[i] <= '0; end
                c_act <= '0; ci_n = '0; c_err <= '0;
            end
            // ---------------- IOP master clear (IopCrayChannel_c::MasterClear)
            if (mc) begin
                q_ci <= '0; q_co <= '0; n_ci <= '0; n_co <= '0; ctoi <= 1'b0; itoc <= 1'b0;
                d_ci <= 1'b0; d_co <= 1'b0; ie_ci <= 1'b1; ie_co <= 1'b1; rw <= 1'b0; hold <= 1'b0;
                xs <= X_IDLE;
            end else begin
                // ---------------- I/O functions
                if (io_ci) begin
                    ack <= 1'b1; rdata <= '0;
                    case (io_fn)
                        4'o00: begin ctoi <= 1'b0; d_ci <= 1'b0; end
                        4'o01: begin q_ci <= io_wdata[15:2]; ctoi <= 1'b1; d_ci <= 1'b0; end
                        4'o02: n_ci <= io_wdata[15:2];
                        4'o04: rw <= 1'b0;
                        4'o06: ie_ci <= 1'b0;
                        4'o07: ie_ci <= 1'b1;
                        4'o10: rdata <= {q_ci, 2'b00};
                        4'o11: rdata <= {rw, 15'd0};
                        default: ;
                    endcase
                end
                if (io_co) begin
                    ack <= 1'b1; rdata <= '0;
                    case (io_fn)
                        4'o00: begin itoc <= 1'b0; d_co <= 1'b0; end
                        4'o01: begin q_co <= io_wdata[15:2]; itoc <= 1'b1; d_co <= 1'b0; end
                        4'o02: n_co <= io_wdata[15:2];
                        4'o04: begin
                            if (io_wdata[8]) begin c_act[0] <= 1'b0; ci_n[0] = 1'b1; end   // Disconnect
                            hold <= io_wdata[9];
                            if (iomc && !io_wdata[14]) begin                               // I/O master clear released
                                for (int i = 0; i < 2; i++) begin c_addr[i] <= '0; c_lim[i] <= '0; end
                                c_act <= '0; ci_n = '0; c_err <= '0;
                            end
                            iomc <= io_wdata[14];
                            if (io_wdata[15] != cpumc) begin
                                if (io_wdata[15]) cray_mc <= 1'b1; else cray_ds <= 1'b1;
                            end
                            cpumc <= io_wdata[15];
                        end
                        4'o06: ie_co <= 1'b0;
                        4'o07: ie_co <= 1'b1;
                        4'o10: rdata <= {q_co, 2'b00};
                        default: ;
                    endcase
                end
                // ---------------- mover
                case (xs)
                    X_IDLE: if (ctoi && c_act[1]) xs <= X_CRD;
                            else if (itoc && c_act[0]) xs <= X_LRD;
                    X_CRD: if (cm_ack) begin                    // Channel_i::GetData
                        w <= cm_rdata;
                        c_addr[1] <= c_addr[1] + 24'd1;
                        if (c_addr[1] + 24'd1 == c_lim[1]) begin c_act[1] <= 1'b0; ci_n[1] = 1'b1; end
                        xs <= X_LWR;
                    end
                    X_LWR: if (lm_gnt) begin
                        q_ci <= q_ci + 14'd1; n_ci <= n_ci - 14'd1;
                        if (n_ci == 14'd1) begin ctoi <= 1'b0; d_ci <= 1'b1; end
                        xs <= X_IDLE;
                    end
                    X_LRD: if (lm_gnt) xs <= X_LRD2;
                    X_LRD2: begin w <= lm_rdata; xs <= X_CWR; end
                    X_CWR: if (cm_ack) begin                    // Channel_i::SetData
                        c_addr[0] <= c_addr[0] + 24'd1;
                        q_co <= q_co + 14'd1; n_co <= n_co - 14'd1;
                        if (n_co == 14'd1) begin
                            if (!hold) begin c_act[0] <= 1'b0; ci_n[0] = 1'b1; end
                            itoc <= 1'b0; d_co <= 1'b1;
                        end
                        xs <= X_IDLE;
                    end
                    default: xs <= X_IDLE;
                endcase
            end
            c_int <= ci_n;
            cray_io_int <= |(ci_n & ~c_int);
        end
    end
endmodule
