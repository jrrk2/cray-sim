// Cray X-MP floating-point functional unit.
//
// Bit-exact with the C++ simulator's floating-point model (simulator/sim_lib/cray_float.cpp):
//   op 0  FADD   a + b                    (Si Sj+FSk, Vi Sj+FVk, ...)
//   op 1  FSUB   a - b
//   op 2  FMUL   a * b      (truncating)  (Si Sj*FSk)
//   op 3  FMULR  a * b      (rounded)     (Si Sj*RSk)
//   op 4  FMULH  a * b      (half prec.)  (Si Sj*HSk)
//   op 5  FRECI  2 - a * b  (reciprocal iteration, Si Sj*ISk)
//   op 6  FRECA  1 / a      (reciprocal approximation, Si /HSj)
//
// Number format: bit 63 sign, bits 62:48 biased exponent (bias 040000, ExpOfs 040001),
// bits 47:0 fraction (normalized when bit 47 is set).
//
// The unit is iterative (one functional unit, start/done handshake) to keep FPGA area small:
//   add/sub: 2 cycles, multiply: 13 cycles, reciprocal approximation: ~40 cycles.
//
// range_err flags a result with exponent >= 060000 (floating-point range error). Whether the
// CPU acts on it is decided by the CPU (the simulator never raises the FP error interrupt).
module cray_fpu (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic [2:0]  op,
    input  logic [63:0] a,
    input  logic [63:0] b,
    output logic        done,
    output logic [63:0] result,
    output logic        range_err
);
    localparam logic [2:0] OP_FADD  = 3'd0;
    localparam logic [2:0] OP_FSUB  = 3'd1;
    localparam logic [2:0] OP_FMULR = 3'd3;
    localparam logic [2:0] OP_FMULH = 3'd4;
    localparam logic [2:0] OP_FRECI = 3'd5;
    localparam logic [2:0] OP_FRECA = 3'd6;

    localparam logic [14:0] EXP_MIN = 15'o20000;
    localparam logic [14:0] EXP_OFS = 15'o40001;
    localparam logic [14:0] EXP_ERR = 15'o60000;

    typedef enum logic [3:0] {
        F_IDLE, F_ADD2, F_MUL, F_MUL_FIN,
        F_RA1, F_RA2, F_RA3, F_RA_FIN, F_DONE
    } fstate_t;
    fstate_t st;

    // ------------------------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------------------------
    function automatic logic [63:0] underflow_or_value(input logic [63:0] v);
        return (v[62:48] < EXP_MIN) ? 64'd0 : v;
    endfunction

    function automatic logic [5:0] lzc48(input logic [47:0] v);
        logic [5:0] n;
        n = 6'd48;
        for (int i = 0; i < 48; i++) if (v[i]) n = 6'(47 - i);
        return n;
    endfunction

    // Reciprocal seed table: {2*A0 (9 bits) , A0^2 (16 bits), 2 bits} per 7-bit fraction index
    function automatic logic [27:0] recip_lookup(input logic [6:0] idx);
        case (idx)
            7'd0:   return 28'h7FBF804; 7'd1:   return 28'h7EBE824; 7'd2:   return 28'h7DBD864; 7'd3:   return 28'h7CBC8C4;
            7'd4:   return 28'h7BBB944; 7'd5:   return 28'h7ABA9E4; 7'd6:   return 28'h7A3A240; 7'd7:   return 28'h7939310;
            7'd8:   return 28'h7838400; 7'd9:   return 28'h7737510; 7'd10:  return 28'h76B6DA4; 7'd11:  return 28'h75B5EE4;
            7'd12:  return 28'h74B5044; 7'd13:  return 28'h7434900; 7'd14:  return 28'h7333A90; 7'd15:  return 28'h7232C40;
            7'd16:  return 28'h71B2524; 7'd17:  return 28'h70B1704; 7'd18:  return 28'h7031000; 7'd19:  return 28'h6F30210;
            7'd20:  return 28'h6EAFB24; 7'd21:  return 28'h6DAED64; 7'd22:  return 28'h6D2E690; 7'd23:  return 28'h6C2D900;
            7'd24:  return 28'h6BAD244; 7'd25:  return 28'h6AAC4E4; 7'd26:  return 28'h6A2BE40; 7'd27:  return 28'h69AB7A4;
            7'd28:  return 28'h68AAA84; 7'd29:  return 28'h682A400; 7'd30:  return 28'h67A9D84; 7'd31:  return 28'h66A90A4;
            7'd32:  return 28'h6628A40; 7'd33:  return 28'h65A83E4; 7'd34:  return 28'h6527D90; 7'd35:  return 28'h6427100;
            7'd36:  return 28'h63A6AC4; 7'd37:  return 28'h6326490; 7'd38:  return 28'h62A5E64; 7'd39:  return 28'h6225840;
            7'd40:  return 28'h6124C10; 7'd41:  return 28'h60A4604; 7'd42:  return 28'h6024000; 7'd43:  return 28'h5FA3A04;
            7'd44:  return 28'h5F23410; 7'd45:  return 28'h5EA2E24; 7'd46:  return 28'h5E22840; 7'd47:  return 28'h5DA2264;
            7'd48:  return 28'h5D21C90; 7'd49:  return 28'h5CA16C4; 7'd50:  return 28'h5C21100; 7'd51:  return 28'h5BA0B44;
            7'd52:  return 28'h5B20590; 7'd53:  return 28'h5A9FFE4; 7'd54:  return 28'h5A1FA40; 7'd55:  return 28'h599F4A4;
            7'd56:  return 28'h591EF10; 7'd57:  return 28'h589E984; 7'd58:  return 28'h581E400; 7'd59:  return 28'h579DE84;
            7'd60:  return 28'h571D910; 7'd61:  return 28'h569D3A4; 7'd62:  return 28'h561CE40; 7'd63:  return 28'h559C8E4;
            7'd64:  return 28'h551C390; 7'd65:  return 28'h549BE44; 7'd66:  return 28'h541B900; 7'd67:  return 28'h541B900;
            7'd68:  return 28'h539B3C4; 7'd69:  return 28'h531AE90; 7'd70:  return 28'h529A964; 7'd71:  return 28'h521A440;
            7'd72:  return 28'h5199F24; 7'd73:  return 28'h5199F24; 7'd74:  return 28'h5119A10; 7'd75:  return 28'h5099504;
            7'd76:  return 28'h5019000; 7'd77:  return 28'h4F98B04; 7'd78:  return 28'h4F98B04; 7'd79:  return 28'h4F18610;
            7'd80:  return 28'h4E98124; 7'd81:  return 28'h4E17C40; 7'd82:  return 28'h4E17C40; 7'd83:  return 28'h4D97764;
            7'd84:  return 28'h4D17290; 7'd85:  return 28'h4C96DC4; 7'd86:  return 28'h4C96DC4; 7'd87:  return 28'h4C16900;
            7'd88:  return 28'h4B96444; 7'd89:  return 28'h4B96444; 7'd90:  return 28'h4B15F90; 7'd91:  return 28'h4A95AE4;
            7'd92:  return 28'h4A95AE4; 7'd93:  return 28'h4A15640; 7'd94:  return 28'h49951A4; 7'd95:  return 28'h49951A4;
            7'd96:  return 28'h4914D10; 7'd97:  return 28'h4894884; 7'd98:  return 28'h4894884; 7'd99:  return 28'h4814400;
            7'd100: return 28'h4793F84; 7'd101: return 28'h4793F84; 7'd102: return 28'h4713B10; 7'd103: return 28'h4713B10;
            7'd104: return 28'h46936A4; 7'd105: return 28'h4613240; 7'd106: return 28'h4613240; 7'd107: return 28'h4592DE4;
            7'd108: return 28'h4592DE4; 7'd109: return 28'h4512990; 7'd110: return 28'h4492544; 7'd111: return 28'h4492544;
            7'd112: return 28'h4412100; 7'd113: return 28'h4412100; 7'd114: return 28'h4391CC4; 7'd115: return 28'h4391CC4;
            7'd116: return 28'h4311890; 7'd117: return 28'h4291464; 7'd118: return 28'h4291464; 7'd119: return 28'h4211040;
            7'd120: return 28'h4211040; 7'd121: return 28'h4190C24; 7'd122: return 28'h4190C24; 7'd123: return 28'h4110810;
            7'd124: return 28'h4110810; 7'd125: return 28'h4090404; 7'd126: return 28'h4090404; default: return 28'h4010000;
        endcase
    endfunction

    // Partial-product description of the final truncated multiply of the reciprocal
    // approximation (ReciprocApproxFinalMul): per multiplier bit, the low-bit mask applied to
    // the shifted partial product, and which group it belongs to. Bit 2 is not used.
    function automatic logic [3:0] fm_mask(input logic [5:0] n);   // bits to clear (as a mask of the low 4 bits)
        case (n)
            6'd8, 6'd24:                   return 4'b0001;
            6'd9, 6'd10, 6'd11,
            6'd25, 6'd26, 6'd27:           return 4'b0000;
            6'd14, 6'd17, 6'd30:           return 4'b0111;
            6'd15, 6'd31:                  return 4'b1111;
            default:                       return 4'b0011;
        endcase
    endfunction
    // group final masks applied when a group is closed: last bit of each group and its mask
    function automatic logic fm_group_end(input logic [5:0] n);
        return (n == 6'd7) || (n == 6'd11) || (n == 6'd15) || (n == 6'd23) ||
               (n == 6'd27) || (n == 6'd31) || (n == 6'd35);
    endfunction
    function automatic logic [2:0] fm_group_mask(input logic [5:0] n);
        case (n)
            6'd7, 6'd23, 6'd35: return 3'b111;
            6'd11, 6'd27:       return 3'b011;
            default:            return 3'b000;
        endcase
    endfunction

    // ------------------------------------------------------------------------------------
    // state
    // ------------------------------------------------------------------------------------
    logic [2:0]  op_q;
    // add path
    logic        add_neg;
    logic [48:0] add_mag;
    logic [14:0] add_exp;
    // mult path
    logic [55:0] m_fa;
    logic [47:0] m_fb;
    logic [63:0] m_acc;
    logic [5:0]  m_idx;
    logic [17:0] m_exp;    // signed raw exponent (Exp + ExpOfs)
    logic        m_neg;
    logic        m_int;
    // reciprocal path
    logic [17:0] r_a1;
    logic [63:0] r_a1sq;
    logic [39:0] r_b2;
    logic [63:0] r_p, r_subp;
    logic [5:0]  r_idx;
    logic [63:0] r_in;

    // ---- combinational add stage 1 ----
    logic [63:0] add_a, add_b;
    logic [14:0] ea, eb;
    logic [47:0] fa_s, fb_s;
    logic [14:0] e_res;
    logic        s_a, s_b;
    logic [49:0] diff;
    logic [48:0] mag1;
    logic        neg1;
    always_comb begin
        add_a = underflow_or_value(a);
        add_b = underflow_or_value((op == OP_FSUB) ? (b ^ 64'h8000_0000_0000_0000) : b);
        ea = add_a[62:48];
        eb = add_b[62:48];
        s_a = add_a[63];
        s_b = add_b[63];
        fa_s = add_a[47:0];
        fb_s = add_b[47:0];
        e_res = eb;
        if (ea > eb) begin
            fb_s = ((ea - eb) > 15'd63) ? 48'd0 : (add_b[47:0] >> (ea - eb));
            e_res = ea;
        end else if (ea < eb) begin
            fa_s = ((eb - ea) > 15'd63) ? 48'd0 : (add_a[47:0] >> (eb - ea));
        end
        diff = '0;
        if (s_a == s_b) begin
            mag1 = {1'b0, fa_s} + {1'b0, fb_s};
            neg1 = s_a;
        end else begin
            diff = s_a ? ({2'b0, fb_s} - {2'b0, fa_s}) : ({2'b0, fa_s} - {2'b0, fb_s});
            neg1 = diff[49];
            mag1 = diff[49] ? 49'(-diff) : diff[48:0];
        end
    end

    // ---- combinational add stage 2 (carry + normalize + underflow) ----
    logic [63:0] add_result;
    always_comb begin
        logic [47:0] f;
        logic [14:0] e;
        logic [5:0]  lz;
        logic [14:0] room;
        logic [5:0]  sh;
        f = add_mag[47:0];
        e = add_exp;
        lz = 6'd0;
        room = 15'd0;
        sh = 6'd0;
        if (add_mag[48]) begin
            e = e + 15'd1;
            f = add_mag[48:1];
        end
        if (f == 48'd0) begin
            add_result = 64'd0;
        end else begin
            lz   = lzc48(f);
            room = (e > EXP_MIN) ? (e - EXP_MIN) : 15'd0;
            sh   = (room < 15'(lz)) ? room[5:0] : lz;
            f    = f << sh;
            e    = e - 15'(sh);
            add_result = (e < EXP_MIN) ? 64'd0 : {add_neg, e, f};
        end
    end

    // ---- multiply setup ----
    logic [63:0] mul_a, mul_b;
    always_comb begin
        mul_a = (a[62:48] == 15'd0) ? a : underflow_or_value(a);
        mul_b = (b[62:48] == 15'd0) ? b : underflow_or_value(b);
    end

    // ---- multiply step: 4 partial products per cycle ----
    logic [63:0] m_acc_next;
    always_comb begin
        m_acc_next = m_acc;
        for (int t = 0; t < 4; t++) begin
            if (m_fb[47 - (m_idx + 6'(t))]) m_acc_next = m_acc_next + 64'(m_fa >> (m_idx + 6'(t)));
        end
    end

    // ---- multiply finish ----
    logic [63:0] mul_result;
    always_comb begin
        logic [63:0] corr, acc;
        logic signed [18:0] e;
        logic neg;
        corr = 64'd18;
        if (op_q == OP_FMULR) corr = corr | 64'hC0;
        if (op_q == OP_FMULH) corr = corr | (64'd3 << 24);
        if (op_q == OP_FRECI) corr = ~corr;
        acc = m_acc + corr;
        if (op_q == OP_FRECI) acc = ~acc;
        e   = 19'(signed'(m_exp));   // m_exp is a signed 18-bit value
        neg = m_neg;
        if (!m_int) begin
            if (acc[56]) begin
                e   = e + 19'sd1;
                acc = acc >> 1;
            end
            if (e < 19'sd8192) begin   // 020000
                e   = 19'sd0;
                acc = 64'd0;
                neg = 1'b0;
            end
            if (op_q == OP_FMULH) acc = acc & 64'hFFFF_FFFF_F800_0000;
        end else begin
            acc = acc >> 1;
            e   = 19'sd0;               // integer multiply: exponent field is zero
        end
        mul_result = {neg, e[14:0], acc[55:8]};
    end

    // ---- reciprocal approximation stage 1: seed lookup and first Newton step ----
    logic [17:0] ra1_a1;
    always_comb begin
        logic [27:0] lv;
        logic [63:0] twice_a0, a0sq, mant24, a0sqb, rounded;
        logic [63:0] t;
        lv       = recip_lookup(r_in[46:40]);
        twice_a0 = 64'(lv >> 18);
        a0sq     = 64'(lv[17:2]);
        mant24   = 64'(r_in[47:24]);
        a0sqb    = 64'd0;
        for (int bi = 0; bi < 16; bi++) if (a0sq[bi]) a0sqb = a0sqb + (mant24 >> (15 - bi));
        rounded  = ((((twice_a0 << 8) + 64'd1) << 8) + (twice_a0 >> 1));
        t        = (rounded - a0sqb - 64'd256) >> 6;
        ra1_a1   = t[17:0];
    end

    // ---- reciprocal approximation final assembly ----
    logic [63:0] reca_result;
    always_comb begin
        logic [63:0] p, fm;
        logic [15:0] ex, fe;
        logic pos;
        p  = r_p >> 2;
        p  = (p >> 2) + 64'(p[1]);
        p  = p >> 2;
        fm = (64'(r_a1) << 31) - (p << 14) - 64'd1;
        fm = (fm | (64'd1 << 47)) & 64'h0000_FFFF_FFFF_8000;
        ex = {1'b0, r_in[62:48]};
        pos = ~r_in[63];
        if (ex < 16'h6000 && ex > 16'h2001) begin
            fe = 16'h8001 - ex;
        end else begin
            fe = 16'h6000;
            fm = fm & ~(64'd1 << 47);
        end
        reca_result = {~pos, fe[14:0], fm[47:0]};
    end

    // ---- sequencer ----
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st        <= F_IDLE;
            done      <= 1'b0;
            result    <= '0;
            range_err <= 1'b0;
            op_q      <= '0;
            add_neg   <= 1'b0;
            add_mag   <= '0;
            add_exp   <= '0;
            m_fa      <= '0;
            m_fb      <= '0;
            m_acc     <= '0;
            m_idx     <= '0;
            m_exp     <= '0;
            m_neg     <= 1'b0;
            m_int     <= 1'b0;
            r_a1      <= '0;
            r_a1sq    <= '0;
            r_b2      <= '0;
            r_p       <= '0;
            r_subp    <= '0;
            r_idx     <= '0;
            r_in      <= '0;
        end else begin
            done <= 1'b0;
            case (st)
                F_IDLE: if (start) begin
                    op_q <= op;
                    case (op)
                        OP_FADD, OP_FSUB: begin
                            add_neg <= neg1;
                            add_mag <= mag1;
                            add_exp <= e_res;
                            st      <= F_ADD2;
                        end
                        OP_FRECA: begin
                            r_in <= a;
                            st   <= F_RA1;
                        end
                        default: begin  // multiplies
                            if (mul_a == 64'd0 || mul_b == 64'd0) begin
                                result    <= 64'd0;
                                range_err <= 1'b0;
                                st        <= F_DONE;
                            end else begin
                                m_fa  <= {mul_a[47:0], 8'd0};
                                m_fb  <= mul_b[47:0];
                                m_acc <= 64'd0;
                                m_idx <= 6'd0;
                                m_exp <= 18'({3'b0, mul_a[62:48]}) + 18'({3'b0, mul_b[62:48]}) - 18'({3'b0, EXP_OFS});
                                m_neg <= mul_a[63] ^ mul_b[63];
                                m_int <= (mul_a[62:48] == 15'd0) && (mul_b[62:48] == 15'd0);
                                st    <= F_MUL;
                            end
                        end
                    endcase
                end
                F_ADD2: begin
                    result    <= add_result;
                    range_err <= add_result[62:48] >= EXP_ERR;
                    st        <= F_DONE;
                end
                F_MUL: begin
                    m_acc <= m_acc_next;
                    m_idx <= m_idx + 6'd4;
                    if (m_idx == 6'd44) st <= F_MUL_FIN;
                end
                F_MUL_FIN: begin
                    result    <= mul_result;
                    range_err <= (mul_result[62:48] >= EXP_ERR);
                    st        <= F_DONE;
                end
                F_RA1: begin
                    r_a1 <= ra1_a1;
                    r_b2 <= {r_in[47:11] | 37'h10_0000_0000, 3'b000};  // ((mant | 1<<47) >> 11) << 3
                    st   <= F_RA2;
                end
                F_RA2: begin
                    r_a1sq <= 64'(r_a1) * 64'(r_a1);
                    r_p    <= 64'd0;
                    r_subp <= 64'd0;
                    r_idx  <= 6'd0;
                    st     <= F_RA3;
                end
                F_RA3: begin
                    // one multiplier bit per cycle; bit 2 is not part of the product
                    logic [63:0] pp, sp;
                    pp = (r_a1sq[r_idx] && r_idx != 6'd2) ? (64'(r_b2) >> (6'd35 - r_idx)) : 64'd0;
                    pp = pp & ~64'(fm_mask(r_idx));
                    sp = r_subp + pp;
                    if (fm_group_end(r_idx)) begin
                        r_p    <= r_p + (sp & ~64'(fm_group_mask(r_idx)));
                        r_subp <= 64'd0;
                    end else begin
                        r_subp <= sp;
                    end
                    r_idx <= r_idx + 6'd1;
                    if (r_idx == 6'd35) st <= F_RA_FIN;
                end
                F_RA_FIN: begin
                    result    <= reca_result;
                    range_err <= reca_result[62:48] >= EXP_ERR;
                    st        <= F_DONE;
                end
                F_DONE: begin
                    done <= 1'b1;
                    st   <= F_IDLE;
                end
                default: st <= F_IDLE;
            endcase
        end
    end
endmodule
