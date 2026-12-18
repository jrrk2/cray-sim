// Cray X-MP floating-point functional units, fully pipelined: each unit accepts a new operand
// pair every clock, as the X-MP's did, with the X-MP's latencies:
//
//   floating add            (FADD, FSUB)                       LAT_ADD  = 6
//   floating multiply       (FMUL, FMULR, FMULH, FRECI, int)   LAT_MUL  = 7
//   reciprocal approximation (FRECA)                           LAT_RECA = 14
//
// Bit-exact with the simulator (simulator/sim_lib/cray_float.cpp) and with the iterative
// cray_fpu.sv, whose arithmetic it lays out spatially:
//   * multiply: the Cray multiplier sums 48 *truncated* partial products (A >> i for each set
//     bit of B, MSB first), so it is not a plain product: it is a 48-input adder tree, reduced
//     two to one per stage (24, 12, 6, 3, 1), then corrected, normalized and rounded/truncated.
//   * reciprocal approximation: a 128-entry seed table, a 16-term truncated product, a square
//     (one DSP), and a 36-term truncated product summed in seven groups, each group masked
//     (ReciprocApproxFinalMul), so again adder trees rather than a multiplier.
//
// Ops: 0 FADD, 1 FSUB, 2 FMUL, 3 FMULR, 4 FMULH, 5 FRECI, 6 FRECA.
// Results leave in issue order per unit. Issuing to units with different latencies so that two
// results would emerge in the same clock is the caller's job to avoid (out_valid would carry
// only one); the CPU drains the units between instructions of different kinds.
module cray_fpu_pipe (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        in_valid,
    input  logic [2:0]  op,
    input  logic [63:0] a,
    input  logic [63:0] b,
    output logic        out_valid,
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

    function automatic logic [63:0] underflow_or_value(input logic [63:0] v);
        return (v[62:48] < EXP_MIN) ? 64'd0 : v;
    endfunction

    function automatic logic [5:0] lzc48(input logic [47:0] v);
        logic [5:0] n;
        n = 6'd48;
        for (int i = 0; i < 48; i++) if (v[i]) n = 6'(47 - i);
        return n;
    endfunction

    wire is_add  = in_valid && (op == OP_FADD || op == OP_FSUB);
    wire is_reca = in_valid && (op == OP_FRECA);
    wire is_mul  = in_valid && !(op == OP_FADD || op == OP_FSUB || op == OP_FRECA);

    // =====================================================================================
    // floating add: 6 stages
    // =====================================================================================
    // A1: operands after underflow and subtract negation
    logic        a1_v;
    logic [63:0] a1_x, a1_y;
    // A2: aligned fractions
    logic        a2_v, a2_sx, a2_sy;
    logic [47:0] a2_fx, a2_fy;
    logic [14:0] a2_e;
    // A3: signed sum as sign + magnitude
    logic        a3_v, a3_neg;
    logic [48:0] a3_mag;
    logic [14:0] a3_e;
    // A4: carry folded in, leading zeros counted
    logic        a4_v, a4_neg;
    logic [47:0] a4_f;
    logic [14:0] a4_e;
    logic [5:0]  a4_lz;
    // A5: normalized result
    logic        a5_v;
    logic [63:0] a5_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            a1_v <= 1'b0; a2_v <= 1'b0; a3_v <= 1'b0; a4_v <= 1'b0; a5_v <= 1'b0;
        end else begin
            a1_v <= is_add; a2_v <= a1_v; a3_v <= a2_v; a4_v <= a3_v; a5_v <= a4_v;
        end
    end

    always_ff @(posedge clk) begin
        // ---- A1
        a1_x <= underflow_or_value(a);
        a1_y <= underflow_or_value((op == OP_FSUB) ? (b ^ 64'h8000_0000_0000_0000) : b);

        // ---- A2: align the smaller operand
        begin
            logic [14:0] ex, ey;
            ex = a1_x[62:48];
            ey = a1_y[62:48];
            a2_sx <= a1_x[63];
            a2_sy <= a1_y[63];
            a2_fx <= a1_x[47:0];
            a2_fy <= a1_y[47:0];
            a2_e  <= ey;
            if (ex > ey) begin
                a2_fy <= ((ex - ey) > 15'd63) ? 48'd0 : (a1_y[47:0] >> (ex - ey));
                a2_e  <= ex;
            end else if (ex < ey) begin
                a2_fx <= ((ey - ex) > 15'd63) ? 48'd0 : (a1_x[47:0] >> (ey - ex));
            end
        end

        // ---- A3: add or subtract magnitudes
        begin
            logic [49:0] diff;
            a3_e <= a2_e;
            if (a2_sx == a2_sy) begin
                a3_mag <= {1'b0, a2_fx} + {1'b0, a2_fy};
                a3_neg <= a2_sx;
            end else begin
                diff = a2_sx ? ({2'b0, a2_fy} - {2'b0, a2_fx}) : ({2'b0, a2_fx} - {2'b0, a2_fy});
                a3_neg <= diff[49];
                a3_mag <= diff[49] ? 49'(-diff) : diff[48:0];
            end
        end

        // ---- A4: carry out of the fraction, leading zeros
        begin
            logic [47:0] f;
            logic [14:0] e;
            f = a3_mag[47:0];
            e = a3_e;
            if (a3_mag[48]) begin
                e = e + 15'd1;
                f = a3_mag[48:1];
            end
            a4_f   <= f;
            a4_e   <= e;
            a4_neg <= a3_neg;
            a4_lz  <= lzc48(f);
        end

        // ---- A5: normalize (never below the minimum exponent), underflow to zero
        begin
            logic [47:0] f;
            logic [14:0] e, room;
            logic [5:0]  sh;
            f    = a4_f;
            e    = a4_e;
            room = (e > EXP_MIN) ? (e - EXP_MIN) : 15'd0;
            sh   = (room < 15'(a4_lz)) ? room[5:0] : a4_lz;
            f    = f << sh;
            e    = e - 15'(sh);
            if (a4_f == 48'd0 || e < EXP_MIN) a5_r <= 64'd0;
            else                              a5_r <= {a4_neg, e, f};
        end
    end

    // =====================================================================================
    // floating multiply: 7 stages (48 partial products -> 24 -> 12 -> 6 -> 3 -> 1)
    // =====================================================================================
    typedef struct packed {
        logic        zero;       // an operand is zero: the result is zero
        logic        int_mul;    // both exponents zero: integer multiply
        logic        neg;
        logic [17:0] exp;        // signed: Ea + Eb - ExpOfs
        logic [2:0]  op;
    } mul_side_t;

    logic [6:1]  m_v;
    mul_side_t   m_s [1:6];
    logic [63:0] m1 [24];
    logic [63:0] m2 [12];
    logic [63:0] m3 [6];
    logic [63:0] m4 [3];
    logic [63:0] m5;
    logic [63:0] m6_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_v <= '0;
        end else begin
            m_v <= {m_v[5:1], is_mul};
        end
    end

    always_ff @(posedge clk) begin
        // ---- M1: partial products, summed in pairs
        begin
            logic [63:0] ma, mb;
            logic [55:0] fa;
            logic [63:0] pp [48];
            ma = (a[62:48] == 15'd0) ? a : underflow_or_value(a);
            mb = (b[62:48] == 15'd0) ? b : underflow_or_value(b);
            fa = {ma[47:0], 8'd0};
            for (int i = 0; i < 48; i++) pp[i] = mb[47 - i] ? 64'(fa >> i) : 64'd0;
            for (int i = 0; i < 24; i++) m1[i] <= pp[2 * i] + pp[2 * i + 1];
            m_s[1].zero    <= (ma == 64'd0) || (mb == 64'd0);
            m_s[1].int_mul <= (ma[62:48] == 15'd0) && (mb[62:48] == 15'd0);
            m_s[1].neg     <= ma[63] ^ mb[63];
            m_s[1].exp     <= 18'({3'b0, ma[62:48]}) + 18'({3'b0, mb[62:48]}) - 18'({3'b0, EXP_OFS});
            m_s[1].op      <= op;
        end
        for (int s = 2; s <= 6; s++) m_s[s] <= m_s[s - 1];

        // ---- M2..M5: adder tree
        for (int i = 0; i < 12; i++) m2[i] <= m1[2 * i] + m1[2 * i + 1];
        for (int i = 0; i < 6; i++)  m3[i] <= m2[2 * i] + m2[2 * i + 1];
        for (int i = 0; i < 3; i++)  m4[i] <= m3[2 * i] + m3[2 * i + 1];
        m5 <= m4[0] + m4[1] + m4[2];

        // ---- M6: correction, normalization, rounding / half precision
        begin
            logic [63:0] corr, acc;
            logic signed [18:0] e;
            logic neg;
            corr = 64'd18;
            if (m_s[5].op == OP_FMULR) corr = corr | 64'hC0;
            if (m_s[5].op == OP_FMULH) corr = corr | (64'd3 << 24);
            if (m_s[5].op == OP_FRECI) corr = ~corr;
            acc = m5 + corr;
            if (m_s[5].op == OP_FRECI) acc = ~acc;
            e   = 19'(signed'(m_s[5].exp));
            neg = m_s[5].neg;
            if (!m_s[5].int_mul) begin
                if (acc[56]) begin
                    e   = e + 19'sd1;
                    acc = acc >> 1;
                end
                if (e < 19'sd8192) begin
                    e   = 19'sd0;
                    acc = 64'd0;
                    neg = 1'b0;
                end
                if (m_s[5].op == OP_FMULH) acc = acc & 64'hFFFF_FFFF_F800_0000;
            end else begin
                acc = acc >> 1;
                e   = 19'sd0;
            end
            m6_r <= m_s[5].zero ? 64'd0 : {neg, e[14:0], acc[55:8]};
        end
    end

    // =====================================================================================
    // reciprocal approximation: 14 stages
    // =====================================================================================
    // Seed table: {2*A0 (9 bits), A0^2 (16 bits), 2 bits} per 7-bit fraction index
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

    // final truncated multiply (ReciprocApproxFinalMul): low bits cleared per partial product
    function automatic logic [3:0] fm_mask(input int n);
        case (n)
            8, 24:              return 4'b0001;
            9, 10, 11,
            25, 26, 27:         return 4'b0000;
            14, 17, 30:         return 4'b0111;
            15, 31:             return 4'b1111;
            default:            return 4'b0011;
        endcase
    endfunction
    // the seven groups of partial products: first bit, size, and the mask applied to the group sum
    function automatic int grp_first(input int g);
        case (g) 0: return 0; 1: return 8; 2: return 12; 3: return 16; 4: return 24; 5: return 28; default: return 32; endcase
    endfunction
    function automatic int grp_size(input int g);
        case (g) 0: return 8; 3: return 8; default: return 4; endcase
    endfunction
    function automatic logic [2:0] grp_mask(input int g);
        case (g) 0, 3, 6: return 3'b111; 1, 4: return 3'b011; default: return 3'b000; endcase
    endfunction

    logic [13:1] r_v;
    logic [63:0] r_in [1:10];      // the operand, carried to the final assembly
    logic [17:0] r_a1 [3:10];      // first Newton step result, carried likewise
    // R1: seed
    logic [27:0] r1_lv;
    // R2: 16-term product in four partial sums
    logic [63:0] r2_s [4];
    logic [63:0] r2_rounded;
    // R4: square of A1 and the multiplicand
    logic [35:0] r4_sq;
    logic [39:0] r4_b2;
    // R5..R7: group sums
    logic [63:0] r5 [28];
    logic [63:0] r6 [14];
    logic [63:0] r7 [7];
    // R8..R10: the sum of the groups
    logic [63:0] r8 [4];
    logic [63:0] r9 [2];
    logic [63:0] r10;
    // R11: result, then a delay line to the X-MP's latency of 14
    logic [63:0] r_res [11:13];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            r_v <= '0;
        end else begin
            r_v <= {r_v[12:1], is_reca};
        end
    end

    always_ff @(posedge clk) begin
        // ---- R1
        r_in[1] <= a;
        r1_lv   <= recip_lookup(a[46:40]);
        for (int s = 2; s <= 10; s++) r_in[s] <= r_in[s - 1];

        // ---- R2: A0^2 * B (16 truncated terms) in four partial sums
        begin
            logic [63:0] twice_a0, a0sq, mant24;
            twice_a0 = 64'(r1_lv >> 18);
            a0sq     = 64'(r1_lv[17:2]);
            mant24   = 64'(r_in[1][47:24]);
            for (int q = 0; q < 4; q++) begin
                logic [63:0] s;
                s = 64'd0;
                for (int t = 0; t < 4; t++)
                    if (a0sq[4 * q + t]) s = s + (mant24 >> (15 - (4 * q + t)));
                r2_s[q] <= s;
            end
            r2_rounded <= ((((twice_a0 << 8) + 64'd1) << 8) + (twice_a0 >> 1));
        end

        // ---- R3: first Newton step
        begin
            logic [63:0] t;
            t = (r2_rounded - (r2_s[0] + r2_s[1] + r2_s[2] + r2_s[3]) - 64'd256) >> 6;
            r_a1[3] <= t[17:0];
        end
        for (int s = 4; s <= 10; s++) r_a1[s] <= r_a1[s - 1];

        // ---- R4: A1^2 and the multiplicand ((mant | 1<<47) >> 11) << 3
        r4_sq <= 36'(r_a1[3]) * 36'(r_a1[3]);
        r4_b2 <= {r_in[3][47:11] | 37'h10_0000_0000, 3'b000};

        // ---- R5: partial products, each group padded to eight and summed in pairs
        begin
            logic [63:0] pp [56];
            for (int g = 0; g < 7; g++)
                for (int t = 0; t < 8; t++) begin
                    int n;
                    n = grp_first(g) + t;
                    pp[8 * g + t] = 64'd0;
                    if (t < grp_size(g) && n != 2 && r4_sq[n])
                        pp[8 * g + t] = (64'(r4_b2) >> (35 - n)) & ~64'(fm_mask(n));
                end
            for (int i = 0; i < 28; i++) r5[i] <= pp[2 * i] + pp[2 * i + 1];
        end
        // ---- R6, R7: group sums, masked
        for (int i = 0; i < 14; i++) r6[i] <= r5[2 * i] + r5[2 * i + 1];
        for (int g = 0; g < 7; g++)  r7[g] <= (r6[2 * g] + r6[2 * g + 1]) & ~64'(grp_mask(g));
        // ---- R8..R10: sum of the groups
        for (int i = 0; i < 3; i++) r8[i] <= r7[2 * i] + r7[2 * i + 1];
        r8[3] <= r7[6];
        r9[0] <= r8[0] + r8[1];
        r9[1] <= r8[2] + r8[3];
        r10   <= r9[0] + r9[1];

        // ---- R11: final assembly
        begin
            logic [63:0] p, fm;
            logic [15:0] ex, fe;
            p  = r10 >> 2;
            p  = (p >> 2) + 64'(p[1]);
            p  = p >> 2;
            fm = (64'(r_a1[10]) << 31) - (p << 14) - 64'd1;
            fm = (fm | (64'd1 << 47)) & 64'h0000_FFFF_FFFF_8000;
            ex = {1'b0, r_in[10][62:48]};
            if (ex < 16'h6000 && ex > 16'h2001) begin
                fe = 16'h8001 - ex;
            end else begin
                fe = 16'h6000;
                fm = fm & ~(64'd1 << 47);
            end
            r_res[11] <= {r_in[10][63], fe[14:0], fm[47:0]};
        end
        r_res[12] <= r_res[11];
        r_res[13] <= r_res[12];
    end

    // =====================================================================================
    // output register
    // =====================================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            result    <= '0;
            range_err <= 1'b0;
        end else begin
            logic [63:0] r;
            r = a5_r;
            if (m_v[6])  r = m6_r;
            if (r_v[13]) r = r_res[13];
            out_valid <= a5_v | m_v[6] | r_v[13];
            result    <= r;
            range_err <= r[62:48] >= EXP_ERR;
        end
    end
endmodule
