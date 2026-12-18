// Cray X-MP I/O processor (IOP): the 16-bit CPU and its built-in channels.
//
// Instruction set and side effects follow the simulator's IopCpu_c (sim_lib/cray_iop.cpp), the
// reference the co-simulation (tb/tb_iop.cpp) checks this against instruction by instruction.
//
//   registers   A (16 bits) with carry C, B (9 bits), P (16 bits), operand registers OR[0..511],
//               I (interrupt enable; I = 1 takes effect after the next instruction that is not a
//               branch, an EXIT, a channel test or an I/O instruction)
//   built-in    0 IOR  number of the lowest interrupting channel
//   channels    1 PFR  program fetch request: set when a jump goes through an OR that holds 0
//               2 PXS  program exit stack, 16 entries, E points at the top
//               3 LME  no effect
//               4 RTC  real-time clock and its interrupt (outside when RTC_EXT, for the
//                      co-simulation: the simulator's clock is wall time)
//   Channels 5..41 (MOS, IOP links, Cray channels, devices) are outside, on the io_* port: the
//   request is held until io_ack, so a channel that works inside DoIo in the simulator (a MOS
//   block transfer) holds the CPU until it is done, as the simulator does.
//
// Interrupts are taken before an instruction is fetched.  The IOP leaves reset by taking its first
// interrupt (a deadstart is a master clear plus a MOS load whose completion interrupts).
//
// Timing: four clocks an instruction (F0 interrupt / issue P, F1 parcel 1 and OR read,
// F2 parcel 2 and memory-operand address, EX), plus the wait for an outside channel.
// Local memory (64K parcels) is outside, with one clock of read latency.
module iop_cpu #(
    // the RTC ticks at RTC_MUL / RTC_DIV of the clock (RTC_MUL <= RTC_DIV): 4/5 of 100 MHz is the
    // IOP's 80 MHz (the simulator's ClockFrequency), and an interrupt every 80000 ticks is 1 ms
    parameter int RTC_MUL   = 4,
    parameter int RTC_DIV   = 5,
    parameter int RTC_LIMIT = 79999,   // RTC ticks between RTC interrupts
    parameter bit RTC_EXT   = 1'b0     // channel 4 is outside too (co-simulation)
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        mc,            // master clear: P = 0, I = 1, built-in channels cleared
    input  logic        stall,         // hold before the next instruction (IOP link reset stall)
    // local memory
    output logic [15:0] mem_addr,
    output logic        mem_we,
    output logic [15:0] mem_wdata,
    input  logic [15:0] mem_rdata,
    // outside channels
    output logic        io_req,
    output logic [5:0]  io_chan,
    output logic [3:0]  io_fn,
    output logic [15:0] io_wdata,
    input  logic        io_ack,
    input  logic [15:0] io_rdata,
    input  logic [41:0] ch_present,    // bits 0..3 ignored, 4 too unless RTC_EXT
    input  logic [41:0] ch_done,
    input  logic [41:0] ch_busy,
    input  logic [41:0] ch_int,        // gated by each channel's own interrupt enable
    // status
    output logic        retire,        // pulse: one instruction completed
    output logic        in_reset,
    output logic [15:0] dbg_p
);
    // ---------------------------------------------------------------- state
    logic [15:0] a /*verilator public_flat_rd*/, p /*verilator public_flat_rd*/;
    logic        c /*verilator public_flat_rd*/, i_en /*verilator public_flat_rd*/;
    logic        iset_wait /*verilator public_flat_rd*/, inres;
    logic [8:0]  b /*verilator public_flat_rd*/;
    logic [15:0] orf [512] /*verilator public_flat_rd*/;
    logic [15:0] stk [16]  /*verilator public_flat_rd*/;
    logic [3:0]  e /*verilator public_flat_rd*/;
    logic        pxs_bf /*verilator public_flat_rd*/, pxs_ie /*verilator public_flat_rd*/;
    logic        pfr_flag /*verilator public_flat_rd*/, pfr_ie /*verilator public_flat_rd*/;
    logic [8:0]  pfr_idx /*verilator public_flat_rd*/;
    logic        rtc_int, rtc_ie;
    logic [31:0] rtc_ticks, rtc_last;
    logic [$clog2(RTC_DIV+RTC_MUL+1)-1:0] rtc_pre;    // the phase accumulator

    assign in_reset = inres;
    assign dbg_p    = p;

    // ---------------------------------------------------------------- channel status
    logic [41:0] done_v, busy_v, int_v, present;
    always_comb begin
        present = ch_present; done_v = ch_done; busy_v = ch_busy; int_v = ch_int;
        for (int k = 0; k < 42; k++) if (!ch_present[k]) begin done_v[k] = 1'b0; busy_v[k] = 1'b0; int_v[k] = 1'b0; end
        present[3:0] = 4'hf;
        done_v[0] = 1'b1;     busy_v[0] = 1'b0; int_v[0] = 1'b0;               // IOR
        done_v[1] = pfr_flag; busy_v[1] = 1'b0; int_v[1] = pfr_ie & pfr_flag;  // PFR
        done_v[2] = pxs_bf;   busy_v[2] = 1'b0; int_v[2] = pxs_ie & pxs_bf;    // PXS
        done_v[3] = 1'b0;     busy_v[3] = 1'b0; int_v[3] = 1'b0;               // LME
        if (!RTC_EXT) begin
            present[4] = 1'b1;
            done_v[4] = rtc_int; busy_v[4] = 1'b0; int_v[4] = rtc_ie & rtc_int;
        end
    end
    logic [5:0] ior_num;
    always_comb begin
        ior_num = '0;
        for (int k = 41; k >= 0; k--) if (int_v[k]) ior_num = 6'(k);
    end
    wire any_int = |int_v;

    // ---------------------------------------------------------------- arithmetic (IopCpu_c helpers)
    function automatic logic [16:0] add17(input logic [16:0] ca, input logic [15:0] x);  // Increment
        return ca + {1'b0, x};
    endfunction
    function automatic logic [16:0] sub17(input logic [16:0] ca, input logic [15:0] x);  // Decrement
        return ca + ({1'b0, ~x} + 17'd1);
    endfunction
    function automatic logic [16:0] shift_op(input logic [1:0] op, input logic [16:0] ca, input logic [8:0] n);
        logic [50:0] t3;
        logic [81:0] tl;
        t3 = {ca, ca, ca};
        tl = {31'd0, ca, ca, ca} << n[4:0];
        case (op)
            2'd0:    return (n > 9'd16) ? 17'd0 : 17'(ca >> n[4:0]);            // A > n
            2'd1:    return (n > 9'd17) ? 17'd0 : 17'({15'd0, ca} << n[4:0]);   // A < n
            2'd2:    return 17'(t3 >> n[4:0]);                                  // A >> n
            default: return tl[33:17];                                          // A << n
        endcase
    endfunction
    // 0 A = x   1 A = A & x   2 A = A + x   3 A = A - x
    function automatic logic [16:0] a_op(input logic [1:0] op, input logic [16:0] ca, input logic [15:0] x);
        case (op)
            2'd0:    return {1'b0, x};
            2'd1:    return {1'b0, ca[15:0] & x};
            2'd2:    return add17(ca, x);
            default: return sub17(ca, x);
        endcase
    endfunction
    // 4 x' = A   5 x' = A + x   6 x' = x + 1   7 x' = x - 1  (C:A take the result, except 4)
    function automatic logic [16:0] s_op(input logic [1:0] op, input logic [16:0] ca, input logic [15:0] x);
        case (op)
            2'd0:    return ca;
            2'd1:    return add17(ca, x);
            2'd2:    return add17(17'h00001, x);
            default: return add17(17'h0ffff, x);
        endcase
    endfunction

    // ---------------------------------------------------------------- sequencer
    typedef enum logic [2:0] { S_F0, S_F1, S_F2, S_IO, S_EX } st_t;
    st_t st;

    logic [15:0] ir1, ir2, orv, iov;
    wire  [6:0]  f       = ir1[15:9];
    wire  [8:0]  d       = ir1[8:0];
    wire         is_io   = (f[6:5] == 2'b11);                   // 140..177
    wire         is_jump = (f[6:3] == 4'b0111) || (f[6:5] == 2'b10);   // 070..137
    wire  [8:0]  chn     = f[4] ? b : d;                        // 14x by d, 16x by B
    wire         chn_ok  = (chn < 9'd42) && present[chn[5:0]];
    wire         chn_out = is_io && chn_ok && (chn >= 9'd5 || (RTC_EXT && chn == 9'd4));

    // operand register file: synchronous read, written in EX
    logic [8:0]  or_raddr, or_waddr;
    logic        or_we;
    logic [15:0] or_wdata, or_q;
    always_ff @(posedge clk) begin
        or_q <= orf[or_raddr];
        if (or_we) orf[or_waddr] <= or_wdata;
    end
    // read in F1, addressed by the parcel arriving on mem_rdata (060..067 use B)
    assign or_raddr = (mem_rdata[15:12] == 4'b0110) ? b : mem_rdata[8:0];

    // EX: results
    logic [16:0] ca, r;
    logic [15:0] np, or_res, mem_res, bi_rd;
    logic        wr_ca, wr_c, wr_b, or_wr, mem_wr, dly, cond;
    logic [2:0]  ic;
    always_comb begin
        ca = {c, a};
        r = ca; np = p + 16'd1;
        wr_ca = 1'b0; wr_c = 1'b0; wr_b = 1'b0; dly = 1'b0;
        or_wr = 1'b0; or_res = a; mem_wr = 1'b0; mem_res = a;
        ic = '0; cond = 1'b0; bi_rd = '0;
        casez (f)
            7'o001: begin np = stk[e]; dly = 1'b1; end                         // EXIT
            7'o003: dly = 1'b1;                                                 // I = 1
            7'o004, 7'o005, 7'o006, 7'o007: begin r = shift_op(f[1:0], ca, d); wr_ca = 1'b1; end
            7'o044, 7'o045, 7'o046, 7'o047: begin r = shift_op(f[1:0], ca, b); wr_ca = 1'b1; end
            7'o01?: begin
                r = a_op(f[1:0], ca, f[2] ? ir2 : {7'd0, d}); wr_ca = 1'b1;
                if (f[2]) np = p + 16'd2;
            end
            7'o02?, 7'o06?: begin                                               // OR[d], OR[B]
                if (!f[2]) begin r = a_op(f[1:0], ca, orv); wr_ca = 1'b1; end
                else begin
                    r = s_op(f[1:0], ca, orv); wr_ca = (f[1:0] != 2'd0);
                    or_wr = 1'b1; or_res = r[15:0];
                end
            end
            7'o03?: begin                                                       // memory at OR[d]
                if (!f[2]) begin r = a_op(f[1:0], ca, mem_rdata); wr_ca = 1'b1; end
                else begin
                    r = s_op(f[1:0], ca, mem_rdata); wr_ca = (f[1:0] != 2'd0);
                    mem_wr = 1'b1; mem_res = r[15:0];
                end
            end
            7'o040: begin r[16] = (d < 9'd42) ? done_v[d[5:0]] : 1'b0; wr_c = 1'b1; dly = 1'b1; end
            7'o041: begin r[16] = (d < 9'd42) ? busy_v[d[5:0]] : 1'b0; wr_c = 1'b1; dly = 1'b1; end
            7'o042: begin r[16] = (b < 9'd42) ? done_v[b[5:0]] : 1'b0; wr_c = 1'b1; dly = 1'b1; end
            7'o043: begin r[16] = (b < 9'd42) ? busy_v[b[5:0]] : 1'b0; wr_c = 1'b1; dly = 1'b1; end
            7'o050, 7'o051, 7'o052, 7'o053: begin r = a_op(f[1:0], ca, {7'd0, b}); wr_ca = 1'b1; end
            7'o054, 7'o055, 7'o056, 7'o057: begin
                r = s_op(f[1:0], ca, {7'd0, b}); wr_ca = (f[1:0] != 2'd0); wr_b = 1'b1;
            end
            default: ;
        endcase
        if (is_jump) begin
            if (f[6:3] == 4'b0111) begin ic = f[2:0]; cond = 1'b1; end
            else begin
                ic = f[4:2];
                case (f[1:0])
                    2'd0:    cond = !c;
                    2'd1:    cond = c;
                    2'd2:    cond = (a == 16'd0);
                    default: cond = (a != 16'd0);
                endcase
            end
            dly = 1'b1;
            if (ic == 3'd5 || ic == 3'd7) np = p + 16'd2;
            if (cond) case (ic)
                3'd0, 3'd2: np = p + {7'd0, d};
                3'd1, 3'd3: np = p - {7'd0, d};
                3'd4, 3'd6: np = orv;
                default:    np = orv + ir2;
            endcase
        end
        if (is_io && chn_ok) begin
            dly = 1'b1;
            case (chn[2:0])
                3'd0: if (f[3:0] == 4'o10) bi_rd = {10'd0, ior_num};
                3'd1: if (f[3:0] == 4'o10) bi_rd = {7'd0, pfr_idx};
                3'd2: if (f[3:0] == 4'o10) bi_rd = {12'd0, e};
                      else if (f[3:0] == 4'o11) bi_rd = stk[e];
                3'd4: if (f[3:0] == 4'o10) bi_rd = 16'(rtc_ticks >> 1);
                default: ;
            endcase
            if (f[3:2] == 2'b10) begin r = {1'b0, chn_out ? iov : bi_rd}; wr_ca = 1'b1; end
        end
    end
    wire        is_call  = is_jump && cond && ic[1];
    wire [15:0] call_ret = (ic == 3'd7) ? p + 16'd2 : p + 16'd1;
    wire [3:0]  push_e   = e + 4'd1;

    // memory and operand register ports
    always_comb begin
        mem_addr = p; mem_we = 1'b0; mem_wdata = mem_res;
        case (st)
            S_F1: mem_addr = p + 16'd1;
            S_F2: mem_addr = or_q;                     // memory operand of 03x
            S_EX: if (f[6:3] == 4'b0011) begin mem_addr = orv; mem_we = mem_wr; end
            default: ;
        endcase
        or_we    = (st == S_EX) && or_wr;
        or_waddr = (f[6:3] == 4'b0110) ? b : d;
        or_wdata = or_res;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_F0;
            a <= '0; c <= 1'b0; b <= '0; p <= '0; i_en <= 1'b1; iset_wait <= 1'b0; inres <= 1'b1;
            e <= '0; pxs_bf <= 1'b0; pxs_ie <= 1'b0;
            for (int q = 0; q < 16; q++) stk[q] <= '0;
            pfr_flag <= 1'b0; pfr_ie <= 1'b0; pfr_idx <= '0;
            rtc_int <= 1'b0; rtc_ie <= 1'b0; rtc_ticks <= '0; rtc_last <= '0; rtc_pre <= '0;
            ir1 <= '0; ir2 <= '0; orv <= '0; iov <= '0;
            io_req <= 1'b0; io_chan <= '0; io_fn <= '0; io_wdata <= '0;
            retire <= 1'b0;
        end else begin
            retire <= 1'b0;
            if (!RTC_EXT) begin
                if (rtc_pre + ($bits(rtc_pre))'(RTC_MUL) >= ($bits(rtc_pre))'(RTC_DIV)) begin
                    rtc_pre <= rtc_pre + ($bits(rtc_pre))'(RTC_MUL) - ($bits(rtc_pre))'(RTC_DIV);
                    rtc_ticks <= rtc_ticks + 32'd1;
                    if (rtc_ticks + 32'd1 - rtc_last > 32'(RTC_LIMIT)) begin rtc_int <= 1'b1; rtc_last <= rtc_ticks + 32'd1; end
                end else rtc_pre <= rtc_pre + ($bits(rtc_pre))'(RTC_MUL);
            end
            if (mc) begin
                // IopCpu_c::MasterClear (E ends at 0: PXS's own master clear follows the E + 1).
                // The CPU waits in reset for an interrupt (the deadstart load's MOS done); the
                // simulator's MOS load is instantaneous, its IOP takes that interrupt at once.
                st <= S_F0; inres <= 1'b1; p <= '0; i_en <= 1'b1; iset_wait <= 1'b0;
                e <= '0; pxs_bf <= 1'b0; pxs_ie <= 1'b0;
                for (int q = 0; q < 16; q++) stk[q] <= '0;
                pfr_flag <= 1'b0; pfr_ie <= 1'b0;
                rtc_int <= 1'b0; rtc_ie <= 1'b0; rtc_last <= rtc_ticks;
                io_req <= 1'b0;
            end else case (st)
            S_F0: if (!stall) begin
                if (i_en && any_int) begin              // IopCpu_c::Tick
                    inres <= 1'b0; i_en <= 1'b0;
                    e <= push_e; stk[push_e] <= p;
                    if (!pxs_bf) pxs_bf <= (push_e >= 4'd14);
                    p <= stk[0];
                end else if (!inres) st <= S_F1;        // mem_addr = P now
            end
            S_F1: begin ir1 <= mem_rdata; st <= S_F2; end   // OR read now; mem_addr = P + 1
            S_F2: begin
                ir2 <= mem_rdata; orv <= or_q;          // mem_addr = OR[d] for 03x
                if (chn_out) begin
                    io_req <= 1'b1; io_chan <= chn[5:0]; io_fn <= f[3:0]; io_wdata <= a;
                    st <= S_IO;
                end else st <= S_EX;
            end
            S_IO: if (io_ack) begin io_req <= 1'b0; iov <= io_rdata; st <= S_EX; end
            S_EX: begin
                st <= S_F0;
                retire <= 1'b1;
                if (wr_ca) {c, a} <= r;
                if (wr_c) c <= r[16];
                if (wr_b) b <= r[8:0];
                p <= np;
                if (f == 7'o001) begin                  // ChannelPXS_c::Pop
                    if (!pxs_bf) pxs_bf <= (e == 4'd0);
                    e <= e - 4'd1;
                end
                if (is_call) begin                      // ChannelPXS_c::Push
                    e <= push_e; stk[push_e] <= call_ret;
                    if (!pxs_bf) pxs_bf <= (push_e >= 4'd14);
                end
                if (is_jump && cond && ic[2] && orv == 16'd0) begin pfr_idx <= d; pfr_flag <= 1'b1; end
                if (is_io && chn_ok && !chn_out) case (chn[2:0])
                    3'd1: case (f[3:0])
                        4'o00: pfr_flag <= 1'b0;
                        4'o06: pfr_ie <= 1'b0;
                        4'o07: pfr_ie <= 1'b1;
                        default: ;
                    endcase
                    3'd2: case (f[3:0])
                        4'o00: pxs_bf <= 1'b0;
                        4'o06: pxs_ie <= 1'b0;
                        4'o07: pxs_ie <= 1'b1;
                        4'o14: e <= a[3:0];
                        4'o15: stk[e] <= a;
                        default: ;
                    endcase
                    3'd4: case (f[3:0])
                        4'o00: rtc_int <= 1'b0;
                        4'o06: rtc_ie <= 1'b0;
                        4'o07: rtc_ie <= 1'b1;
                        default: ;
                    endcase
                    default: ;
                endcase
                // I, as SingleStep: a waiting I = 1 lands after an instruction that does not delay it
                if (f == 7'o002) begin i_en <= 1'b0; iset_wait <= 1'b0; end
                else if (f == 7'o003) iset_wait <= 1'b1;
                else if (!dly && iset_wait) begin i_en <= 1'b1; iset_wait <= 1'b0; end
            end
            default: st <= S_F0;
            endcase
        end
    end
endmodule
