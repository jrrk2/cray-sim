// Cray X-MP CPU (one processor) for FPGA.
//
// Architectural model: the X-MP mode of the C++ simulator's SoftCpu_c
// (simulator/sim_lib/cray_softcpu.* and cray_cpu_inst_*.h) -- 24-bit address registers,
// 1- and 2-parcel instructions, 8 A / 64 B / 8 S / 64 T / 8x64 V registers, VL, VM,
// exchange packets, interrupts, memory protection, shared (cluster) registers, channels.
//
// Micro-architecture: a multi-cycle, non-pipelined sequencer. Each "slot" is either an
// exchange, one instruction, or an idle tick while the CPU is in reset. A slot starts in
// S_SLOT (programmable clock, interrupt sampling) and ends in S_DONE, which pulses slot_done.
// Vector instructions iterate over the elements one per step through a single FP unit and a
// single memory port. This trades speed for a small, verifiable design; the instruction set
// behaviour matches the simulator, which the test bench checks in lock-step.
//
// SIM_COMPAT = 1 reproduces simulator quirks bit for bit (used for lock-step co-simulation):
//   * no floating-point range error detection
//   * Vi Sj*HVk / Vi Vj*HVk (0162/0163) multiply in full precision (the simulator calls the
//     full-precision operator because CHalfFloat_t is a typedef of CFloat_t)
//   * Vi Vj,Vj>Ak (0153) with i == j reads elements it has already overwritten
// SIM_COMPAT = 0 implements the hardware behaviour for those cases instead.
module cray_cpu #(
    parameter int          MEM_AW     = 22,      // memory word-address width (<= 24)
    parameter logic [1:0]  CPU_ID     = 2'd0,
    parameter bit          SIM_COMPAT = 1'b0
) (
    input  logic               clk,
    input  logic               rst_n,

    // slot sequencing
    input  logic               step_en,          // tie high for free running; a slot starts only when set
    output logic               slot_done,        // one-cycle pulse at the end of every slot
    output logic [1:0]         slot_kind,        // 0: idle (in reset), 1: exchange, 2: instruction
    output logic               sim_terminate,    // 0073015 ("terminate simulation") was executed

    // memory port (word addressed, one outstanding request, ack is a one-cycle pulse)
    output logic               mem_req,
    output logic               mem_we,
    output logic [MEM_AW-1:0]  mem_addr,
    output logic [63:0]        mem_wdata,
    input  logic               mem_ack,
    input  logic [63:0]        mem_rdata,
    // an access past the 2**MEM_AW words built, wrapped round (sticky, and the first such address):
    // a configuration with more memory would not have wrapped, so this is not the simulator's machine
    output logic               mem_wrap,
    output logic [23:0]        mem_wrap_addr,

    // reset / interrupts
    input  logic               master_clear,     // put CPU in reset (pulse)
    input  logic               deadstart,        // MCU interrupt: start the CPU (pulse)
    input  logic               ipi_in,           // inter-processor interrupt (pulse)
    input  logic               deadlock_in,      // deadlock interrupt (pulse)
    input  logic               io_int_in,        // I/O interrupt (pulse)
    output logic [3:0]         ipi_out,          // IP instruction: interrupt CPU n (pulse)
    input  logic               pci_tick,         // decrement the programmable clock at slot start

    // real-time clock (owned by the mainframe)
    input  logic [63:0]        rtc,
    output logic               rtc_we,
    output logic [63:0]        rtc_wdata,

    // shared registers of the selected cluster (combinational read)
    output logic [2:0]         cl_num,
    output logic [2:0]         cl_idx,
    input  logic [23:0]        cl_sb_rdata,
    input  logic [63:0]        cl_st_rdata,
    input  logic [31:0]        cl_sm_rdata,       // bit n = semaphore n
    output logic               cl_sb_we,
    output logic               cl_st_we,
    output logic               cl_sm_we,          // write all 32 semaphores
    output logic               cl_sm_set,
    output logic               cl_sm_clr,
    output logic [4:0]         cl_sm_idx,
    output logic [63:0]        cl_wdata,
    output logic [31:0]        cl_sm_wdata,
    output logic               ts_blocked,        // waiting on a test-and-set (deadlock detection)

    // I/O channels
    output logic               ch_valid,
    output logic [1:0]         ch_op,             // 0: CA (address)  1: CL (limit)  2: CI (clear)  3: MC (master clear)
    output logic [23:0]        ch_num,
    output logic [23:0]        ch_wdata,
    input  logic [23:0]        ch_addr_rdata,     // current address of channel ch_num
    input  logic               ch_err_rdata,      // error flag of channel ch_num
    input  logic [23:0]        ch_int_id          // lowest channel with an interrupt pending, 0 if none
);
    // ------------------------------------------------------------------------------------
    // constants
    // ------------------------------------------------------------------------------------
    // flag bits
    localparam int F_NEX = 0, F_EEX = 1, F_IOI = 2, F_MEM = 3, F_PRE = 4, F_ORE = 5,
                   F_FPE = 6, F_MCU = 7, F_PCI = 8, F_DL = 9, F_IPI = 10;
    // mode bits (X-MP exchange packet encoding)
    // bit 1: selected for external interrupts, bit 4: waiting for semaphore (carried, not interpreted)
    localparam int M_IMM = 0, M_BDM = 2, M_FPS = 3, M_MM = 5,
                   M_UME = 6, M_FPE = 7, M_CME = 8, M_ORE = 9;

    localparam logic [2:0] FOP_ADD = 3'd0, FOP_SUB = 3'd1, FOP_MUL = 3'd2, FOP_MULR = 3'd3,
                           FOP_MULH = 3'd4, FOP_RECI = 3'd5, FOP_RECA = 3'd6;

    typedef enum logic [4:0] {
        S_IDLE, S_SLOT,
        S_XRD, S_XRDW, S_XWR, S_XWRW, S_XLOAD,
        S_F0, S_F0W, S_F1W, S_EXEC,
        S_SFPW,
        S_ML, S_MLW,
        S_VEC, S_VFPW,
        S_DONE
    } state_t;

    typedef enum logic [3:0] {
        ML_LD_A, ML_ST_A, ML_LD_S, ML_ST_S, ML_LD_B, ML_ST_B, ML_LD_T, ML_ST_T, ML_LD_V, ML_ST_V
    } mlkind_t;

    // ------------------------------------------------------------------------------------
    // architectural state
    // ------------------------------------------------------------------------------------
    logic [23:0] areg [8]    /*verilator public_flat_rd*/;
    logic [63:0] sreg [8]    /*verilator public_flat_rd*/;
    // B, T and V are register files without reset (LUT-RAM on an FPGA); see the RAM section
    logic [23:0] breg [64]   /*verilator public_flat_rd*/;
    logic [63:0] treg [64]   /*verilator public_flat_rd*/;
    logic [63:0] vreg [512]  /*verilator public_flat_rd*/;   // {reg[2:0], element[5:0]}
    logic [6:0]  vl          /*verilator public_flat_rd*/;
    logic [63:0] vm          /*verilator public_flat_rd*/;
    logic [23:0] p           /*verilator public_flat_rd*/;   // parcel address
    logic [7:0]  xa          /*verilator public_flat_rd*/;
    logic [23:0] iba         /*verilator public_flat_rd*/;
    logic [23:0] ila         /*verilator public_flat_rd*/;
    logic [23:0] dba         /*verilator public_flat_rd*/;
    logic [23:0] dla         /*verilator public_flat_rd*/;
    logic [9:0]  mode        /*verilator public_flat_rd*/;
    logic [10:0] flags       /*verilator public_flat_rd*/;
    logic [2:0]  cluster     /*verilator public_flat_rd*/;
    logic        ps          /*verilator public_flat_rd*/;
    logic        eam         /*verilator public_flat_rd*/;
    logic        vnu         /*verilator public_flat_rd*/;
    logic        esvl        /*verilator public_flat_rd*/;
    logic [31:0] pci_limit   /*verilator public_flat_rd*/;
    logic [31:0] pci_count   /*verilator public_flat_rd*/;
    logic        pci_en      /*verilator public_flat_rd*/;
    logic        in_reset    /*verilator public_flat_rd*/;

    // pending external interrupts (mirrored into flags at the start of a slot)
    logic ipi_p, dl_p, mcu_p, io_p;

    // ------------------------------------------------------------------------------------
    // sequencer state
    // ------------------------------------------------------------------------------------
    state_t      st;
    logic [15:0] ip1 /*verilator public_flat_rd*/, ip2 /*verilator public_flat_rd*/;   // instruction parcels
    logic [MEM_AW+1:0] fetch_pa;    // physical parcel address of ip1
    logic [23:0] next_p;
    logic [4:0]  xw;                // exchange word counter
    logic [63:0] epn [16];          // incoming exchange packet
    logic [10:0] xflags;            // flags reported in the outgoing exchange packet

    // memory loop
    mlkind_t     ml_kind;
    logic [6:0]  ml_cnt, ml_idx;
    logic [23:0] ml_addr, ml_stride;
    logic        ml_gather;
    logic [5:0]  ml_reg;            // B/T register index for block transfers

    // vector loop
    logic [6:0]  v_cnt, v_idx, v_dst;
    logic [6:0]  v_widx;            // FP results written back (they stream in behind v_idx)
    logic [63:0] v_prev;            // previous Vj element (0153, hardware mode)
    logic [63:0] v_newvm;

    // FP functional units (pipelined: one operand pair per clock, results in issue order)
    logic        fpu_start, fpu_done, fpu_rerr;
    logic [2:0]  fpu_op;
    logic [63:0] fpu_a, fpu_b, fpu_res;

    cray_fpu_pipe u_fpu (
        .clk(clk), .rst_n(rst_n), .in_valid(fpu_start), .op(fpu_op), .a(fpu_a), .b(fpu_b),
        .out_valid(fpu_done), .result(fpu_res), .range_err(fpu_rerr)
    );

    // ------------------------------------------------------------------------------------
    // instruction fields
    // ------------------------------------------------------------------------------------
    logic [6:0]  gh;
    logic [2:0]  h, fi, fj, fk;
    logic [5:0]  jk;
    logic [21:0] jkm;
    logic [24:0] ijkm;
    assign gh   = ip1[15:9];
    assign h    = ip1[11:9];
    assign fi   = ip1[8:6];
    assign fj   = ip1[5:3];
    assign fk   = ip1[2:0];
    assign jk   = ip1[5:0];
    assign jkm  = {ip1[5:0], ip2};
    assign ijkm = {ip1[8:0], ip2};

    function automatic logic two_parcel(input logic [15:0] parcel);
        logic [6:0] o;
        o = parcel[15:9];
        return (o == 7'o006) || (o == 7'o007) || (o >= 7'o010 && o <= 7'o021) ||
               (o == 7'o040) || (o == 7'o041) || (o >= 7'o100 && o <= 7'o137);
    endfunction

    // operand values with the "register 0 means a constant" rules
    logic [23:0] ah_v, ai_v, aj_v, ak_v, a0_v;
    logic [63:0] si_v, sj_v, sk_v, s0_v;
    always_comb begin
        ah_v = (h  == 3'd0) ? 24'd0 : areg[h];
        ai_v = areg[fi];
        aj_v = (fj == 3'd0) ? 24'd0 : areg[fj];
        ak_v = (fk == 3'd0) ? 24'd1 : areg[fk];
        a0_v = areg[0];
        si_v = sreg[fi];
        sj_v = (fj == 3'd0) ? 64'd0 : sreg[fj];
        sk_v = (fk == 3'd0) ? 64'h8000_0000_0000_0000 : sreg[fk];
        s0_v = sreg[0];
    end

    // ------------------------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------------------------
    function automatic logic [6:0] popcnt64(input logic [63:0] v);
        logic [6:0] n;
        n = 7'd0;
        for (int b = 0; b < 64; b++) n = n + 7'(v[b]);
        return n;
    endfunction

    function automatic logic [6:0] lzc64(input logic [63:0] v);
        logic [6:0] n;
        n = 7'd64;
        for (int b = 0; b < 64; b++) if (v[b]) n = 7'(63 - b);
        return n;
    endfunction

    function automatic logic [63:0] shl(input logic [63:0] v, input logic [23:0] amt);
        return (amt >= 24'd64) ? 64'd0 : (v << amt[5:0]);
    endfunction
    function automatic logic [63:0] shr(input logic [63:0] v, input logic [23:0] amt);
        return (amt >= 24'd64) ? 64'd0 : (v >> amt[5:0]);
    endfunction
    // DoubleShiftLeft(first, second, amount): (first:second) << amount, upper word
    function automatic logic [63:0] dshl(input logic [63:0] first, input logic [63:0] second, input logic [23:0] amt);
        logic [127:0] w;
        w = {first, second};
        return (amt >= 24'd128) ? 64'd0 : 64'((w << amt[6:0]) >> 64);
    endfunction
    // DoubleShiftRight(first, second, amount): (first:second) >> amount, lower word
    function automatic logic [63:0] dshr(input logic [63:0] first, input logic [63:0] second, input logic [23:0] amt);
        logic [127:0] w;
        w = {first, second};
        return (amt >= 24'd128) ? 64'd0 : 64'(w >> amt[6:0]);
    endfunction

    // interrupt enable mask (SoftCpu_c::InterruptMaskFromState)
    function automatic logic [10:0] int_mask(input logic [9:0] m, input logic rst);
        logic [10:0] r;
        r = '0;
        if (m[M_MM]) begin
            if (m[M_IMM]) begin
                r[F_DL] = 1; r[F_MCU] = 1; r[F_FPE] = 1; r[F_ORE] = 1; r[F_PRE] = 1;
                r[F_MEM] = 1; r[F_EEX] = 1; r[F_NEX] = 1;
            end else begin
                r[F_IPI] = rst; r[F_MCU] = 1; r[F_MEM] = 1; r[F_EEX] = 1; r[F_NEX] = 1;
            end
        end else begin
            r[F_IPI] = 1; r[F_DL] = 1; r[F_PCI] = 1; r[F_MCU] = 1;
            r[F_FPE] = m[M_FPE]; r[F_ORE] = m[M_ORE]; r[F_PRE] = 1;
            r[F_MEM] = m[M_CME] | m[M_UME];
            r[F_IOI] = 1; r[F_EEX] = 1; r[F_NEX] = 1;
        end
        return r;
    endfunction

    // outgoing exchange packet word (ExchangePacket_c, X-MP layout, XMP1 protection fields)
    function automatic logic [63:0] ep_word(input logic [3:0] w);
        logic [63:0] d;
        d = 64'd0;
        case (w)
            4'd0: begin d[63:62] = CPU_ID; d[47:24] = p; d[23:0] = areg[0]; end
            4'd1: begin d[47:29] = iba[23:5]; d[28:24] = mode[4:0]; d[23:0] = areg[1]; end
            4'd2: begin d[63] = vnu; d[47:29] = ila[23:5]; d[28:24] = mode[9:5]; d[23:0] = areg[2]; end
            4'd3: begin d[63] = esvl; d[49:48] = xflags[10:9]; d[47:40] = xa; d[39:33] = vl;
                        d[32:24] = xflags[8:0]; d[23:0] = areg[3]; end
            4'd4: begin d[63] = eam; d[47:29] = dba[23:5]; d[28] = ps; d[26:24] = cluster; d[23:0] = areg[4]; end
            4'd5: begin d[47:29] = dla[23:5]; d[23:0] = areg[5]; end
            4'd6: d[23:0] = areg[6];
            4'd7: d[23:0] = areg[7];
            default: d = sreg[w[2:0]];
        endcase
        return d;
    endfunction

    // status register SR0
    logic [63:0] sr0;
    always_comb begin
        sr0 = 64'd0;
        sr0[63]    = (cluster != 3'd0);
        sr0[57]    = ps;
        sr0[51]    = mode[M_FPS];
        sr0[50]    = mode[M_FPE];
        sr0[49]    = mode[M_ORE];
        sr0[48]    = mode[M_BDM];
        sr0[44:40] = {3'b000, CPU_ID};
        sr0[37:32] = {3'b000, cluster};
    end

    // semaphores as an S value: semaphore n in bit 63-n
    logic [63:0] sm_as_s;
    always_comb begin
        sm_as_s = 64'd0;
        for (int n = 0; n < 32; n++) sm_as_s[63 - n] = cl_sm_rdata[n];
    end

    // ------------------------------------------------------------------------------------
    // memory address translation and protection
    // ------------------------------------------------------------------------------------
    // data: physical = (logical + DBA) mod memory size, out of range if >= DLA
    logic [23:0]       ml_laddr;
    logic [MEM_AW-1:0] d_phys;
    logic [24:0]       d_wide;
    logic [7:0]        mem_hi;      // the address bits above MEM_AW of the access in mem_addr
    logic              d_oob;
    always_comb begin
        ml_laddr = ml_gather ? (a0_v + v_rd_b[23:0]) : ml_addr;
        d_wide   = 25'(ml_laddr) + 25'(dba);
        d_phys   = MEM_AW'(d_wide);
        d_oob    = 24'(d_phys) >= dla;
    end

    // instruction fetch: physical parcel = (P + IBA*4) mod memory size in parcels
    logic [MEM_AW+1:0] f_pa;
    logic [26:0]       f_wide;
    logic              f_oob;
    always_comb begin
        f_wide = 27'({iba, 2'b00}) + 27'(p);
        f_pa  = (MEM_AW+2)'(f_wide);
        f_oob = 24'(f_pa[MEM_AW+1:2]) >= ila;
    end

    // ------------------------------------------------------------------------------------
    // vector element operand reads
    // ------------------------------------------------------------------------------------
    logic [5:0]  ve;            // current element
    logic [63:0] vj_e, vk_e, vj_next, vj_prev_arr;
    logic        vm_bit;
    assign ve          = v_idx[5:0];
    assign vj_e        = v_rd_a;
    assign vk_e        = v_rd_b;
    assign vj_next     = (v_idx + 7'd1 < v_cnt) ? v_rd_b : 64'd0;
    assign vj_prev_arr = (v_idx == 7'd0) ? 64'd0 : v_rd_b;
    assign vm_bit      = vm[63 - ve];

    // vector instruction classification
    logic       v_is_fp;        // element goes through the FP unit
    logic [2:0] v_fop;
    logic       v_fsel_s;       // first FP operand is Sj
    always_comb begin
        v_is_fp  = 1'b0;
        v_fop    = FOP_ADD;
        v_fsel_s = ~gh[0];
        case (gh)
            7'o160, 7'o161: begin v_is_fp = 1; v_fop = FOP_MUL;  end
            7'o162, 7'o163: begin v_is_fp = 1; v_fop = SIM_COMPAT ? FOP_MUL : FOP_MULH; end
            7'o164, 7'o165: begin v_is_fp = 1; v_fop = FOP_MULR; end
            7'o166, 7'o167: begin v_is_fp = 1; v_fop = FOP_RECI; end
            7'o170, 7'o171: begin v_is_fp = 1; v_fop = FOP_ADD;  end
            7'o172, 7'o173: begin v_is_fp = 1; v_fop = FOP_SUB;  end
            7'o174:         begin v_is_fp = (fk == 3'd0); v_fop = FOP_RECA; end
            default: ;
        endcase
    end

    // integer/logical vector element result
    logic [63:0] v_ires;
    logic        v_iwrite;       // write Vi[element]
    always_comb begin
        v_ires   = 64'd0;
        v_iwrite = 1'b1;
        case (gh)
            7'o140: v_ires = sj_v & vk_e;
            7'o141: v_ires = vj_e & vk_e;
            7'o142: v_ires = sj_v | vk_e;
            7'o143: v_ires = vj_e | vk_e;
            7'o144: v_ires = sj_v ^ vk_e;
            7'o145: v_ires = vj_e ^ vk_e;
            7'o146: v_ires = vm_bit ? sj_v : vk_e;
            7'o147: v_ires = vm_bit ? vj_e : vk_e;
            7'o150: v_ires = shl(vj_e, ak_v);
            7'o151: v_ires = shr(vj_e, ak_v);
            7'o152: v_ires = dshl(vj_e, vj_next, ak_v);
            7'o153: v_ires = dshr(SIM_COMPAT ? vj_prev_arr : v_prev, vj_e, ak_v);
            7'o154: v_ires = sj_v + vk_e;
            7'o155: v_ires = vj_e + vk_e;
            7'o156: v_ires = sj_v - vk_e;
            7'o157: v_ires = vj_e - vk_e;
            7'o174: v_ires = (fk == 3'd1) ? 64'(popcnt64(vj_e)) : 64'(popcnt64(vj_e) & 7'd1);
            default: v_iwrite = 1'b0;
        endcase
    end

    // 0175 vector mask tests
    logic v_test;
    always_comb begin
        case (fk[1:0])
            2'd0:    v_test = (vj_e == 64'd0);
            2'd1:    v_test = (vj_e != 64'd0);
            2'd2:    v_test = ~vj_e[63];
            default: v_test =  vj_e[63];
        endcase
    end

    // ------------------------------------------------------------------------------------
    // B, T, V register files: one write port each, asynchronous reads (LUT-RAM)
    // ------------------------------------------------------------------------------------
    logic        b_we, t_we, v_we;
    logic [5:0]  b_wa, t_wa, b_ra, t_ra;
    logic [8:0]  v_wa, v_ra_a, v_ra_b;
    logic [23:0] b_wd, b_rd;
    logic [63:0] t_wd, t_rd, v_wd, v_rd_a, v_rd_b;

    initial begin
        for (int n = 0; n < 64; n++) begin breg[n] = '0; treg[n] = '0; end
        for (int n = 0; n < 512; n++) vreg[n] = '0;
    end
    always_ff @(posedge clk) begin
        if (b_we) breg[b_wa] <= b_wd;
        if (t_we) treg[t_wa] <= t_wd;
        if (v_we) vreg[v_wa] <= v_wd;
    end
    assign b_rd   = breg[b_ra];
    assign t_rd   = treg[t_ra];
    assign v_rd_a = vreg[v_ra_a];
    assign v_rd_b = vreg[v_ra_b];

    // read addresses
    always_comb begin
        b_ra   = (st == S_ML) ? ml_reg : jk;
        t_ra   = (st == S_ML) ? ml_reg : jk;
        v_ra_a = {fj, (st == S_EXEC) ? ak_v[5:0] : (st == S_ML) ? ml_idx[5:0] : ve};
        if (st == S_ML || st == S_MLW)  v_ra_b = {fk, ml_idx[5:0]};          // gather/scatter index
        else if (gh == 7'o152)          v_ra_b = {fj, 6'(ve + 6'd1)};        // Vj element + 1
        else if (gh == 7'o153)          v_ra_b = {fj, 6'(ve - 6'd1)};        // Vj element - 1
        else                            v_ra_b = {fk, ve};
    end

    // write ports (the conditions mirror the sequencer below)
    logic ml_ld_oob;    // out-of-range load that returns zero
    assign ml_ld_oob = (st == S_ML) && (ml_idx != ml_cnt) && d_oob && !mode[M_ORE];
    always_comb begin
        b_we = 1'b0; b_wa = jk; b_wd = ai_v;
        t_we = 1'b0; t_wa = jk; t_wd = si_v;
        v_we = 1'b0; v_wa = {fi, ve}; v_wd = v_ires;
        case (st)
            S_EXEC: begin
                if (gh == 7'o025) b_we = 1'b1;
                if (gh == 7'o007) begin b_we = 1'b1; b_wa = 6'd0; b_wd = p + 24'd2; end
                if (gh == 7'o075) t_we = 1'b1;
                if (gh == 7'o077) begin v_we = 1'b1; v_wa = {fi, ak_v[5:0]}; v_wd = sj_v; end
            end
            S_ML: if (ml_ld_oob) begin
                b_wa = ml_reg; b_wd = 24'd0; b_we = (ml_kind == ML_LD_B);
                t_wa = ml_reg; t_wd = 64'd0; t_we = (ml_kind == ML_LD_T);
                v_wa = {fi, ml_idx[5:0]}; v_wd = 64'd0; v_we = (ml_kind == ML_LD_V);
            end
            S_MLW: if (mem_ack) begin
                b_wa = ml_reg; b_wd = mem_rdata[23:0]; b_we = (ml_kind == ML_LD_B);
                t_wa = ml_reg; t_wd = mem_rdata;       t_we = (ml_kind == ML_LD_T);
                v_wa = {fi, ml_idx[5:0]}; v_wd = mem_rdata; v_we = (ml_kind == ML_LD_V);
            end
            S_VEC: if (v_idx != v_cnt && !v_is_fp) begin
                if (gh == 7'o175) begin
                    v_we = v_test & fk[2];
                    v_wa = {fi, v_dst[5:0]};
                    v_wd = {57'd0, v_idx};
                end else begin
                    v_we = v_iwrite;
                end
            end
            S_VFPW: if (fpu_done) begin v_we = 1'b1; v_wa = {fi, v_widx[5:0]}; v_wd = fpu_res; end
            default: ;
        endcase
    end

    // ------------------------------------------------------------------------------------
    // main sequencer
    // ------------------------------------------------------------------------------------
    logic [10:0] slot_flags, slot_fire;
    logic [31:0] pci_count_n;
    logic        pci_fire;
    always_comb begin
        pci_fire    = 1'b0;
        pci_count_n = pci_count;
        if (pci_tick) begin
            if (pci_count == 32'd0) begin
                pci_fire    = pci_en;
                pci_count_n = pci_limit;
            end else begin
                pci_count_n = pci_count - 32'd1;
            end
        end
        slot_flags = flags;
        if (pci_fire) slot_flags[F_PCI] = 1'b1;
        if (ipi_p)    slot_flags[F_IPI] = 1'b1;
        if (dl_p)     slot_flags[F_DL]  = 1'b1;
        if (mcu_p)    slot_flags[F_MCU] = 1'b1;
        if (io_p)     slot_flags[F_IOI] = 1'b1;
        slot_fire = slot_flags & int_mask(mode, in_reset);
    end

    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) begin mem_wrap <= 1'b0; mem_wrap_addr <= '0; end
        else if (mem_req && mem_hi != 8'd0 && !mem_wrap) begin
            mem_wrap <= 1'b1; mem_wrap_addr <= 24'({mem_hi, mem_addr});
        end

    // flags captured into the outgoing exchange packet (mask with the reset state already cleared)
    logic [10:0] xchg_fire;
    assign xchg_fire = flags & int_mask(mode, 1'b0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // written out: loops in a reset branch are not accepted by every synthesizer
            areg[0] <= '0; areg[1] <= '0; areg[2] <= '0; areg[3] <= '0; areg[4] <= '0; areg[5] <= '0; areg[6] <= '0; areg[7] <= '0;
            sreg[0] <= '0; sreg[1] <= '0; sreg[2] <= '0; sreg[3] <= '0; sreg[4] <= '0; sreg[5] <= '0; sreg[6] <= '0; sreg[7] <= '0;
            epn[0] <= '0; epn[1] <= '0; epn[2] <= '0; epn[3] <= '0; epn[4] <= '0; epn[5] <= '0; epn[6] <= '0; epn[7] <= '0; epn[8] <= '0; epn[9] <= '0; epn[10] <= '0; epn[11] <= '0; epn[12] <= '0; epn[13] <= '0; epn[14] <= '0; epn[15] <= '0;
            vl <= '0; vm <= '0; p <= '0; xa <= '0;
            iba <= '0; ila <= '0; dba <= '0; dla <= '0;
            mode <= '0; flags <= '0; cluster <= '0;
            ps <= 1'b0; eam <= 1'b0; vnu <= 1'b1; esvl <= 1'b0;
            pci_limit <= '0; pci_count <= '0; pci_en <= 1'b0;
            in_reset <= 1'b1;
            ipi_p <= 1'b0; dl_p <= 1'b0; mcu_p <= 1'b0; io_p <= 1'b0;
            st <= S_IDLE;
            ip1 <= '0; ip2 <= '0; fetch_pa <= '0; next_p <= '0;
            xw <= '0; xflags <= '0;
            ml_kind <= ML_LD_A; ml_cnt <= '0; ml_idx <= '0; ml_addr <= '0; ml_stride <= '0;
            ml_gather <= 1'b0; ml_reg <= '0;
            v_cnt <= '0; v_idx <= '0; v_dst <= '0; v_prev <= '0; v_newvm <= '0; v_widx <= '0;
            fpu_start <= 1'b0; fpu_op <= '0; fpu_a <= '0; fpu_b <= '0;
            mem_req <= 1'b0; mem_we <= 1'b0; mem_addr <= '0; mem_wdata <= '0; mem_hi <= '0;
            slot_done <= 1'b0; slot_kind <= '0; sim_terminate <= 1'b0;
            ipi_out <= '0; rtc_we <= 1'b0; rtc_wdata <= '0;
            cl_sb_we <= 1'b0; cl_st_we <= 1'b0; cl_sm_we <= 1'b0; cl_sm_set <= 1'b0; cl_sm_clr <= 1'b0;
            cl_sm_idx <= '0; cl_wdata <= '0; cl_sm_wdata <= '0;
            ts_blocked <= 1'b0;
            ch_valid <= 1'b0; ch_op <= '0; ch_wdata <= '0;
        end else begin
            // single-cycle strobes
            slot_done     <= 1'b0;
            sim_terminate <= 1'b0;
            fpu_start     <= 1'b0;
            ipi_out       <= '0;
            rtc_we        <= 1'b0;
            cl_sb_we      <= 1'b0;
            cl_st_we      <= 1'b0;
            cl_sm_we      <= 1'b0;
            cl_sm_set     <= 1'b0;
            cl_sm_clr     <= 1'b0;
            ch_valid      <= 1'b0;

            // external interrupt requests are latched until the next slot
            if (ipi_in)      ipi_p <= 1'b1;
            if (deadlock_in) dl_p  <= 1'b1;
            if (deadstart)   mcu_p <= 1'b1;
            if (io_int_in)   io_p  <= 1'b1;

            case (st)
                // ---------------------------------------------------------------- slot start
                S_IDLE: if (step_en) st <= S_SLOT;

                S_SLOT: begin
                    pci_count <= pci_count_n;
                    flags     <= slot_flags;
                    ipi_p <= ipi_in; dl_p <= deadlock_in; mcu_p <= deadstart; io_p <= io_int_in;
                    if (slot_fire != 11'd0) begin
                        in_reset  <= 1'b0;
                        slot_kind <= 2'd1;
                        xw        <= '0;
                        st        <= S_XRD;
                    end else if (in_reset) begin
                        slot_kind <= 2'd0;
                        st        <= S_DONE;
                        next_p    <= p;
                    end else begin
                        slot_kind <= 2'd2;
                        st        <= S_F0;
                    end
                end

                // ---------------------------------------------------------------- exchange
                S_XRD: begin
                    mem_req  <= 1'b1;
                    mem_we   <= 1'b0;
                    mem_addr <= MEM_AW'({xa, xw[3:0]}); mem_hi <= '0;
                    st       <= S_XRDW;
                end
                S_XRDW: if (mem_ack) begin
                    mem_req       <= 1'b0;
                    epn[xw[3:0]]  <= mem_rdata;
                    if (xw == 5'd15) begin
                        xw     <= '0;
                        xflags <= xchg_fire;
                        st     <= S_XWR;
                    end else begin
                        xw <= xw + 5'd1;
                        st <= S_XRD;
                    end
                end
                S_XWR: begin
                    mem_req   <= 1'b1;
                    mem_we    <= 1'b1;
                    mem_addr  <= MEM_AW'({xa, xw[3:0]}); mem_hi <= '0;
                    mem_wdata <= ep_word(xw[3:0]);
                    st        <= S_XWRW;
                end
                S_XWRW: if (mem_ack) begin
                    mem_req <= 1'b0;
                    mem_we  <= 1'b0;
                    if (xw == 5'd15) st <= S_XLOAD;
                    else begin
                        xw <= xw + 5'd1;
                        st <= S_XWR;
                    end
                end
                S_XLOAD: begin
                    // reported interrupts are cleared, except the programmable clock interrupt
                    logic [10:0] clr;
                    clr        = xflags;
                    clr[F_PCI] = 1'b0;
                    flags      <= flags & ~clr;
                    p          <= epn[0][47:24];
                    iba        <= {epn[1][47:29], 5'd0};
                    ila        <= {epn[2][47:29], 5'd0};
                    vnu        <= 1'b1;
                    esvl       <= epn[3][63];
                    xa         <= epn[3][47:40];
                    vl         <= epn[3][39:33];
                    eam        <= epn[4][63];
                    dba        <= {epn[4][47:29], 5'd0};
                    ps         <= epn[4][28];
                    cluster    <= epn[4][26:24];
                    dla        <= {epn[5][47:29], 5'd0};
                    mode       <= {epn[2][28:24], epn[1][28:24]};
                    for (int n = 0; n < 8; n++) begin
                        areg[n] <= epn[n][23:0];
                        sreg[n] <= epn[8 + n];
                    end
                    next_p     <= epn[0][47:24];
                    st         <= S_DONE;
                end

                // ---------------------------------------------------------------- fetch
                S_F0: begin
                    next_p <= p;                     // P stays put if the slot faults
                    if (f_oob) begin
                        flags[F_PRE] <= 1'b1;
                        st <= S_DONE;
                    end else begin
                        fetch_pa <= f_pa;
                        mem_req  <= 1'b1;
                        mem_we   <= 1'b0;
                        mem_addr <= f_pa[MEM_AW+1:2];
                        mem_hi   <= 8'(f_wide[26:2] >> MEM_AW);
                        st       <= S_F0W;
                    end
                end
                S_F0W: if (mem_ack) begin
                    logic [15:0] par;
                    mem_req <= 1'b0;
                    case (fetch_pa[1:0])
                        2'd0: par = mem_rdata[63:48];
                        2'd1: par = mem_rdata[47:32];
                        2'd2: par = mem_rdata[31:16];
                        default: par = mem_rdata[15:0];
                    endcase
                    ip1 <= par;
                    case (fetch_pa[1:0])
                        2'd0: ip2 <= mem_rdata[47:32];
                        2'd1: ip2 <= mem_rdata[31:16];
                        2'd2: ip2 <= mem_rdata[15:0];
                        default: ip2 <= 16'd0;
                    endcase
                    if (two_parcel(par) && fetch_pa[1:0] == 2'd3) begin
                        mem_req  <= 1'b1;
                        mem_addr <= MEM_AW'(fetch_pa[MEM_AW+1:2] + 1'b1); mem_hi <= '0;
                        st       <= S_F1W;
                    end else begin
                        st <= S_EXEC;
                    end
                end
                S_F1W: if (mem_ack) begin
                    mem_req <= 1'b0;
                    ip2     <= mem_rdata[63:48];
                    st      <= S_EXEC;
                end

                // ---------------------------------------------------------------- execute
                S_EXEC: begin
                    logic [23:0] seq_p;
                    seq_p  = p + (two_parcel(ip1) ? 24'd2 : 24'd1);
                    next_p <= seq_p;
                    st     <= S_DONE;
                    case (gh)
                        // ---- 000 error exit / 004 normal exit
                        7'o000: flags[F_EEX] <= 1'b1;
                        7'o004: flags[F_NEX] <= 1'b1;

                        // ---- 001 monitor operations
                        7'o001: if (mode[M_MM]) begin
                            case (fi)
                                3'd0, 3'd1: begin  // CA,Aj Ak / CL,Aj Ak
                                    ch_valid <= 1'b1; ch_op <= {1'b0, fi[0]}; ch_wdata <= ak_v;
                                end
                                3'd2: if (fk == 3'd0) begin            // CI,Aj
                                    ch_valid <= 1'b1; ch_op <= 2'd2;
                                end else if (fk == 3'd1) begin         // MC,Aj
                                    ch_valid <= 1'b1; ch_op <= 2'd3;
                                    flags[F_IOI] <= 1'b0;
                                end
                                3'd3: xa <= aj_v[11:4];                // XA Aj
                                3'd4: case (fk)
                                    3'd0: begin rtc_we <= 1'b1; rtc_wdata <= sj_v; end          // RT Sj
                                    3'd1: if (fj[1:0] != CPU_ID && fj[2] == 1'b0) ipi_out[fj[1:0]] <= 1'b1; // IP j
                                    3'd2: flags[F_IPI] <= 1'b0;                                  // clear IP
                                    3'd3: cluster <= fj;                                         // CLN j
                                    3'd4: begin pci_limit <= sj_v[31:0]; pci_count <= sj_v[31:0]; end // PCI Sj
                                    3'd5: flags[F_PCI] <= 1'b0;                                  // CCI
                                    3'd6: pci_en <= 1'b1;                                        // ECI
                                    default: pci_en <= 1'b0;                                     // DCI
                                endcase
                                default: ;
                            endcase
                        end

                        // ---- 002 VL / mode control
                        7'o002: case (fi)
                            3'd0: vl <= (ak_v[5:0] == 6'd0) ? 7'd64 : {1'b0, ak_v[5:0]};
                            3'd1: begin mode[M_FPE] <= 1'b1; flags[F_FPE] <= 1'b0; end      // EFI
                            3'd2: if (jk == 6'd0) begin mode[M_FPE] <= 1'b0; flags[F_FPE] <= 1'b0; end // DFI
                            3'd3: mode[M_ORE] <= 1'b1;                                         // ERI
                            3'd4: mode[M_ORE] <= 1'b0;                                         // DRI
                            3'd5: mode[M_BDM] <= 1'b1;                                         // DBM (as simulator)
                            3'd6: mode[M_BDM] <= 1'b0;                                         // EBM (as simulator)
                            default: ;                                                         // CMR
                        endcase

                        // ---- 003 VM / semaphores
                        7'o003: case (fi)
                            3'd0: begin vm <= sj_v; vnu <= 1'b0; end
                            3'd4: if (cluster != 3'd0 && !jk[5]) begin                    // test and set
                                if (!cl_sm_rdata[jk[4:0]]) begin
                                    cl_sm_set  <= 1'b1;
                                    cl_sm_idx  <= jk[4:0];
                                    ts_blocked <= 1'b0;
                                end else begin
                                    ts_blocked <= 1'b1;
                                    next_p     <= p;                     // retry
                                end
                            end
                            3'd6: if (cluster != 3'd0 && !jk[5]) begin cl_sm_clr <= 1'b1; cl_sm_idx <= jk[4:0]; end
                            3'd7: if (cluster != 3'd0 && !jk[5]) begin cl_sm_set <= 1'b1; cl_sm_idx <= jk[4:0]; end
                            default: ;
                        endcase

                        // ---- branches
                        7'o005: if (fi == 3'd0) next_p <= b_rd;   // i != 0: not an instruction
                        7'o006: next_p <= ijkm[23:0];
                        7'o007: next_p <= ijkm[23:0];            // B0 <- P+2: see B RAM port
                        7'o010, 7'o011, 7'o012, 7'o013, 7'o014, 7'o015, 7'o016, 7'o017: begin
                            if (fi[2]) begin
                                areg[h] <= ijkm[23:0];
                            end else begin
                                logic take;
                                case (h)
                                    3'd0: take = (a0_v == 24'd0);
                                    3'd1: take = (a0_v != 24'd0);
                                    3'd2: take = ~a0_v[23];
                                    3'd3: take =  a0_v[23];
                                    3'd4: take = (s0_v == 64'd0);
                                    3'd5: take = (s0_v != 64'd0);
                                    3'd6: take = ~s0_v[63];
                                    default: take = s0_v[63];
                                endcase
                                if (take) next_p <= ijkm[23:0];
                            end
                        end

                        // ---- address register operations
                        7'o020: areg[fi] <= {2'b00, jkm};
                        7'o021: areg[fi] <= ~{2'b00, jkm};
                        7'o022: areg[fi] <= {18'd0, jk};
                        7'o023: if (fk == 3'd0) areg[fi] <= sj_v[23:0];
                                else if (fk == 3'd1) areg[fi] <= {17'd0, vl};
                        7'o024: areg[fi] <= b_rd;
                        7'o025: ;                                // see B RAM port
                        7'o026: case (fk)
                            3'd0: areg[fi] <= 24'(popcnt64(sj_v));
                            3'd1: areg[fi] <= 24'(popcnt64(sj_v) & 7'd1);
                            3'd7: areg[fi] <= (cluster == 3'd0) ? 24'd0 : cl_sb_rdata;
                            default: ;
                        endcase
                        7'o027: case (fk)
                            3'd0: areg[fi] <= 24'(lzc64(sj_v));
                            3'd7: if (cluster != 3'd0) begin cl_sb_we <= 1'b1; cl_wdata <= {40'd0, ai_v}; end
                            default: ;
                        endcase
                        7'o030: areg[fi] <= aj_v + ak_v;
                        7'o031: areg[fi] <= aj_v - ak_v;
                        7'o032: areg[fi] <= 24'(aj_v * ak_v);
                        7'o033: if (fj == 3'd0) areg[fi] <= ch_int_id;
                                else if (fk == 3'd0) areg[fi] <= ch_addr_rdata;
                                else if (fk == 3'd1) areg[fi] <= {23'd0, ch_err_rdata};

                        // ---- block transfers (B/T <-> memory)
                        7'o034, 7'o035, 7'o036, 7'o037: begin
                            ml_kind   <= (gh == 7'o034) ? ML_LD_B : (gh == 7'o035) ? ML_ST_B :
                                         (gh == 7'o036) ? ML_LD_T : ML_ST_T;
                            ml_cnt    <= ai_v[6:0];
                            ml_idx    <= '0;
                            ml_addr   <= a0_v;
                            ml_stride <= 24'd1;
                            ml_gather <= 1'b0;
                            ml_reg    <= jk;
                            st        <= S_ML;
                        end

                        // ---- scalar register operations
                        7'o040: sreg[fi] <= {42'd0, jkm};
                        7'o041: sreg[fi] <= ~{42'd0, jkm};
                        7'o042: sreg[fi] <= 64'hFFFF_FFFF_FFFF_FFFF >> jk;
                        7'o043: sreg[fi] <= (jk == 6'd0) ? 64'd0 : (64'hFFFF_FFFF_FFFF_FFFF << (7'd64 - {1'b0, jk}));
                        7'o044: sreg[fi] <= sj_v & sk_v;
                        7'o045: sreg[fi] <= sj_v & ~sk_v;
                        7'o046: sreg[fi] <= sj_v ^ sk_v;
                        7'o047: sreg[fi] <= ~sj_v ^ sk_v;
                        7'o050: sreg[fi] <= (sj_v & sk_v) | (si_v & ~sk_v);
                        7'o051: sreg[fi] <= sj_v | sk_v;
                        7'o052: sreg[0]  <= shl(si_v, {18'd0, jk});
                        7'o053: sreg[0]  <= shr(si_v, 24'd64 - {18'd0, jk});
                        7'o054: sreg[fi] <= shl(si_v, {18'd0, jk});
                        7'o055: sreg[fi] <= shr(si_v, 24'd64 - {18'd0, jk});
                        7'o056: sreg[fi] <= dshl(si_v, sj_v, ak_v);
                        7'o057: sreg[fi] <= dshr(sj_v, si_v, ak_v);
                        7'o060: sreg[fi] <= sj_v + sk_v;
                        7'o061: sreg[fi] <= sj_v - sk_v;
                        7'o062, 7'o063, 7'o064, 7'o065, 7'o066, 7'o067: begin
                            fpu_start <= 1'b1;
                            fpu_a     <= sj_v;
                            fpu_b     <= sk_v;
                            case (gh)
                                7'o062:  fpu_op <= FOP_ADD;
                                7'o063:  fpu_op <= FOP_SUB;
                                7'o064:  fpu_op <= FOP_MUL;
                                7'o065:  fpu_op <= FOP_MULH;
                                7'o066:  fpu_op <= FOP_MULR;
                                default: fpu_op <= FOP_RECI;
                            endcase
                            st <= S_SFPW;
                        end
                        7'o070: if (fk == 3'd0) begin
                            fpu_start <= 1'b1;
                            fpu_a     <= sj_v;
                            fpu_b     <= 64'd0;
                            fpu_op    <= FOP_RECA;
                            st        <= S_SFPW;
                        end
                        7'o071: case (fj)
                            3'd0: sreg[fi] <= {40'd0, ak_v};
                            3'd1: sreg[fi] <= {{40{ak_v[23]}}, ak_v};
                            3'd2: sreg[fi] <= {ak_v[23], 15'o40060, 24'd0, ak_v[23] ? 24'(-ak_v) : ak_v};
                            3'd3: sreg[fi] <= 64'h4030_C000_0000_0000;
                            3'd4: sreg[fi] <= 64'h4000_8000_0000_0000;
                            3'd5: sreg[fi] <= 64'h4001_8000_0000_0000;
                            3'd6: sreg[fi] <= 64'h4002_8000_0000_0000;
                            default: sreg[fi] <= 64'h4003_8000_0000_0000;
                        endcase
                        7'o072: case (fk)
                            3'd0: sreg[fi] <= rtc;
                            3'd2: if (cluster != 3'd0) sreg[fi] <= sm_as_s;
                            3'd3: if (cluster != 3'd0) sreg[fi] <= cl_st_rdata;
                            default: ;
                        endcase
                        7'o073: case (fk)
                            3'd0: sreg[fi] <= vm;
                            3'd1: case (fj)
                                3'd0: sreg[fi] <= sr0;
                                3'd1: if (mode[M_MM]) sreg[fi] <= 64'd0;   // performance counter
                                default: ;
                            endcase
                            3'd2: if (cluster != 3'd0) begin
                                logic [31:0] smw;
                                for (int n = 0; n < 32; n++) smw[n] = si_v[63 - n];
                                cl_sm_we    <= 1'b1;
                                cl_sm_wdata <= smw;
                            end
                            3'd3: if (cluster != 3'd0) begin cl_st_we <= 1'b1; cl_wdata <= si_v; end
                            3'd5: if (fi == 3'd0 && fj == 3'd1) sim_terminate <= 1'b1;
                            default: ;
                        endcase
                        7'o074: sreg[fi] <= t_rd;
                        7'o075: ;                                // see T RAM port
                        7'o076: sreg[fi] <= v_rd_a;
                        7'o077: vnu <= 1'b0;                     // element write: see V RAM port

                        // ---- scalar memory references
                        7'o100, 7'o101, 7'o102, 7'o103, 7'o104, 7'o105, 7'o106, 7'o107,
                        7'o110, 7'o111, 7'o112, 7'o113, 7'o114, 7'o115, 7'o116, 7'o117,
                        7'o120, 7'o121, 7'o122, 7'o123, 7'o124, 7'o125, 7'o126, 7'o127,
                        7'o130, 7'o131, 7'o132, 7'o133, 7'o134, 7'o135, 7'o136, 7'o137: begin
                            logic [23:0] ea;
                            ea = ah_v + {{2{jkm[21]}}, jkm};
                            if (!eam) ea[23:22] = 2'b00;
                            ml_kind   <= (gh[4:3] == 2'd0) ? ML_LD_A : (gh[4:3] == 2'd1) ? ML_ST_A :
                                         (gh[4:3] == 2'd2) ? ML_LD_S : ML_ST_S;
                            ml_cnt    <= 7'd1;
                            ml_idx    <= '0;
                            ml_addr   <= ea;
                            ml_stride <= '0;
                            ml_gather <= 1'b0;
                            st        <= S_ML;
                        end

                        // ---- vector memory references
                        7'o176: if (fj == 3'd0 || fj == 3'd1) begin
                            ml_kind   <= ML_LD_V;
                            ml_cnt    <= (vl > 7'd64) ? 7'd64 : vl;
                            ml_idx    <= '0;
                            ml_addr   <= a0_v;
                            ml_stride <= ak_v;
                            ml_gather <= fj[0];
                            st        <= S_ML;
                        end
                        7'o177: if (fi == 3'd0 || fi == 3'd1) begin
                            ml_kind   <= ML_ST_V;
                            ml_cnt    <= (vl > 7'd64) ? 7'd64 : vl;
                            ml_idx    <= '0;
                            ml_addr   <= a0_v;
                            ml_stride <= ak_v;
                            ml_gather <= fi[0];
                            st        <= S_ML;
                        end

                        // ---- vector register operations
                        7'o140, 7'o141, 7'o142, 7'o143, 7'o144, 7'o145, 7'o146, 7'o147,
                        7'o150, 7'o151, 7'o152, 7'o153, 7'o154, 7'o155, 7'o156, 7'o157,
                        7'o160, 7'o161, 7'o162, 7'o163, 7'o164, 7'o165, 7'o166, 7'o167,
                        7'o170, 7'o171, 7'o172, 7'o173, 7'o174, 7'o175: begin
                            if (gh == 7'o174 && fk > 3'd2) begin
                                // not an X-MP instruction: no-op
                            end else begin
                                v_cnt   <= (vl > 7'd64) ? 7'd64 : vl;
                                v_idx   <= '0;
                                v_widx  <= '0;
                                v_dst   <= '0;
                                v_prev  <= '0;
                                v_newvm <= '0;
                                st      <= S_VEC;
                            end
                        end

                        default: ;   // unknown instructions behave as no-ops
                    endcase
                end

                // ---------------------------------------------------------------- scalar FP
                S_SFPW: if (fpu_done) begin
                    sreg[fi] <= fpu_res;
                    if (!SIM_COMPAT && fpu_rerr) begin
                        mode[M_FPS] <= 1'b1;
                        if (mode[M_FPE]) flags[F_FPE] <= 1'b1;
                    end
                    st <= S_DONE;
                end

                // ---------------------------------------------------------------- memory loop
                S_ML: begin
                    if (ml_idx == ml_cnt) begin
                        if (ml_kind == ML_LD_V) vnu <= 1'b0;
                        st <= S_DONE;
                    end else begin
                        logic is_st;
                        logic [63:0] wd;
                        is_st = (ml_kind == ML_ST_A) || (ml_kind == ML_ST_S) || (ml_kind == ML_ST_B) ||
                                (ml_kind == ML_ST_T) || (ml_kind == ML_ST_V);
                        case (ml_kind)
                            ML_ST_A: wd = {40'd0, ai_v};
                            ML_ST_S: wd = si_v;
                            ML_ST_B: wd = {40'd0, b_rd};
                            ML_ST_T: wd = t_rd;
                            default: wd = v_rd_a;
                        endcase
                        if (d_oob) begin
                            if (mode[M_ORE]) begin
                                // operand range error: abort, P is not advanced
                                flags[F_ORE] <= 1'b1;
                                next_p       <= p;
                                st           <= S_DONE;
                            end else begin
                                // out of range: reads return 0, writes are dropped
                                if (!is_st) begin    // B/T/V loads: see the RAM ports
                                    case (ml_kind)
                                        ML_LD_A: areg[fi] <= 24'd0;
                                        ML_LD_S: sreg[fi] <= 64'd0;
                                        default: ;
                                    endcase
                                end
                                ml_idx  <= ml_idx + 7'd1;
                                ml_reg  <= ml_reg + 6'd1;
                                ml_addr <= ml_addr + ml_stride;
                            end
                        end else begin
                            mem_req   <= 1'b1;
                            mem_we    <= is_st;
                            mem_addr  <= d_phys;
                            mem_hi    <= 8'(d_wide >> MEM_AW);
                            mem_wdata <= wd;
                            st        <= S_MLW;
                        end
                    end
                end
                S_MLW: if (mem_ack) begin
                    mem_req <= 1'b0;
                    mem_we  <= 1'b0;
                    case (ml_kind)
                        ML_LD_A: areg[fi] <= mem_rdata[23:0];
                        ML_LD_S: sreg[fi] <= mem_rdata;
                        default: ;                           // B/T/V loads: see the RAM ports
                    endcase
                    ml_idx  <= ml_idx + 7'd1;
                    ml_reg  <= ml_reg + 6'd1;
                    ml_addr <= ml_addr + ml_stride;
                    st      <= S_ML;
                end

                // ---------------------------------------------------------------- vector loop
                S_VEC: begin
                    if (v_idx == v_cnt) begin
                        if (gh == 7'o175) vm <= v_newvm;
                        vnu <= 1'b0;
                        st  <= S_DONE;
                    end else if (v_is_fp) begin
                        st <= S_VFPW;                        // stream the elements through the unit
                    end else if (gh == 7'o175) begin
                        if (v_test) begin
                            v_newvm[63 - ve] <= 1'b1;
                            if (fk[2]) v_dst <= v_dst + 7'd1;   // index written through the V RAM port
                        end
                        v_idx <= v_idx + 7'd1;
                    end else begin
                        v_prev <= vj_e;                      // result written through the V RAM port
                        v_idx  <= v_idx + 7'd1;
                    end
                end
                // one element per clock into the FP unit; results are written back as they
                // emerge (element e of Vi is written after element e of the operands is read,
                // and no later element depends on it, so Vi may be Vj or Vk)
                S_VFPW: begin
                    if (v_idx != v_cnt) begin
                        fpu_start <= 1'b1;
                        fpu_op    <= v_fop;
                        fpu_a     <= (gh == 7'o174) ? vj_e : (v_fsel_s ? sj_v : vj_e);
                        fpu_b     <= vk_e;
                        v_idx     <= v_idx + 7'd1;
                    end
                    if (fpu_done) begin
                        if (!SIM_COMPAT && fpu_rerr) begin
                            mode[M_FPS] <= 1'b1;
                            if (mode[M_FPE]) flags[F_FPE] <= 1'b1;
                        end
                        v_widx <= v_widx + 7'd1;
                        if (v_widx + 7'd1 == v_cnt) st <= S_VEC;   // all back: v_idx == v_cnt ends the loop
                    end
                end

                // ---------------------------------------------------------------- slot end
                S_DONE: begin
                    p         <= next_p;
                    slot_done <= 1'b1;
                    st        <= S_IDLE;
                end

                default: st <= S_IDLE;
            endcase

            // master clear wins over everything else
            if (master_clear) begin
                in_reset   <= 1'b1;
                ts_blocked <= 1'b0;
                mode[M_MM] <= 1'b0;
                flags      <= '0;
                ipi_p <= 1'b0; dl_p <= 1'b0; mcu_p <= 1'b0; io_p <= 1'b0;
            end
        end
    end

    // combinational outputs
    assign cl_num = cluster;
    assign cl_idx = fj;
    assign ch_num = aj_v;
endmodule
