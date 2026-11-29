// tb_fs2_short — the fragment core's shortened units against the forms they replace, bit for bit, both pipelines fed
// every cycle and the shorter one's output delayed to the longer one's:
//   +PART_A  float_addsub TWO_PATH (3 stages) against the 5-stage structure, FP24: random operands, close exponents,
//            near cancellation at exponent differences 0 and 1 (down to the underflow), every exponent difference
//            with trailing-zero patterns in the smaller operand (the sticky's edges), rounding ties and carries,
//            zeros / denormals / infinities / NaNs
//   +PART_B  sincos_sfu FAST (10 stages) against the 12-stage form: every FP24 input, both operations
//   +PART_C  float_mul B_PRE on float_sfu's unpacked view against float_mul on float_sfu's registered result: every
//            FP24 input of each of the four operations, the other operand random with specials among them (float_sfu
//            itself asserts that its unpacked view packs to its result)
//   +N_<count>: the part's vector count (default: A 40 000 000, B 2^25, C 2^26 = exhaustive); +SEED_<n>;
//   +STEP_<odd n>: parts B and C walk the inputs in steps of n (a short run then visits every exponent)
// A part passes when every result matched AND the number of compared results is the number of vectors.
`default_nettype none
module tb_fs2_short;
    localparam int E = 7, M = 16, W = 24;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1;

    function automatic [W-1:0] special(input int k);
        case (k % 12)
            0: special = 24'h000000;                    // +0
            1: special = 24'h800000;                    // -0
            2: special = {1'b0, 7'd0, 16'h1234};        // denormal: zero (FTZ)
            3: special = {1'b0, 7'h7f, 16'h0000};       // +inf
            4: special = {1'b1, 7'h7f, 16'h0000};       // -inf
            5: special = {1'b0, 7'h7f, 16'h8000};       // NaN
            6: special = {1'b0, 7'h7e, 16'hffff};       // the largest finite
            7: special = {1'b1, 7'h01, 16'h0000};       // the smallest normal
            8: special = {1'b0, 7'h01, 16'hffff};
            9: special = {1'b0, 7'd63, 16'h0000};       // 1.0
            10: special = {1'b1, 7'd63, 16'hffff};
            default: special = {1'b0, 7'h02, 16'h0001};
        endcase
    endfunction

    // ---------------------------------------------------------------- part A: the adders
    reg av = 0, aop = 0; reg [W-1:0] aa = 0, ab = 0;
    wire o5v, o3v; wire [W-1:0] o5, o3;
    float_addsub #(.EXP_W(E), .MAN_W(M), .TWO_PATH(1'b0)) u_a5 (.clk, .rst, .in_valid(av), .op(aop), .a(aa), .b(ab),
        .in_ready(), .out_valid(o5v), .result(o5));
    float_addsub #(.EXP_W(E), .MAN_W(M), .TWO_PATH(1'b1)) u_a3 (.clk, .rst, .in_valid(av), .op(aop), .a(aa), .b(ab),
        .in_ready(), .out_valid(o3v), .result(o3));
    reg [W:0] a3d [0:1];                                            // the 3-stage result, 2 cycles later
    reg [2*W:0] ain [0:4];                                          // the operands beside the 5-stage result
    longint na = 0, ea = 0;
    always @(posedge clk) begin
        a3d[0] <= {o3v, o3}; a3d[1] <= a3d[0];
        ain[0] <= {aop, aa, ab}; for (int i = 1; i < 5; i++) ain[i] <= ain[i-1];
        if (!rst && (o5v || a3d[1][W])) begin
            na <= na + 1;
            if ({o5v, o5} !== a3d[1]) begin
                ea <= ea + 1;
                if (ea < 12) $display("  A: %h %s %h: 5-stage %b %h, 3-stage %b %h", ain[4][2*W-1:W], ain[4][2*W] ? "-" : "+", ain[4][W-1:0],
                                      o5v, o5, a3d[1][W], a3d[1][W-1:0]);
            end
        end
    end
    task automatic gen_a(input longint i);
        reg [M-1:0] ma, mb; reg [E-1:0] xa, xb; reg sa, sb; int d, k, t, r;
        sa = $urandom; sb = $urandom; ma = $urandom; mb = $urandom; aop <= $urandom;
        case (i % 8)
            0: begin aa <= $urandom; ab <= $urandom; end
            1, 2: begin                                             // exponents within two of each other
                xa = 7'(1 + $urandom_range(0, 125)); d = $urandom_range(0, 4) - 2;
                xb = (int'(xa) + d < 1) ? 7'd1 : (int'(xa) + d > 126) ? 7'd126 : 7'(int'(xa) + d);
                aa <= {sa, xa, ma}; ab <= {sb, xb, mb};
            end
            3: begin                                                // the same exponent, mantissas equal above bit k
                xa = ($urandom_range(0, 1) == 0) ? 7'(1 + $urandom_range(0, 19)) : 7'(1 + $urandom_range(0, 125));
                k = $urandom_range(0, 16);
                mb = ma ^ (M'($urandom) & M'((1 << k) - 1));
                aa <= {sa, xa, ma}; ab <= {~sa ^ ($urandom_range(0, 7) == 0), xa, mb};
            end
            4: begin                                                // exponents one apart: 1.00..0x against 1.11..1y
                xa = ($urandom_range(0, 1) == 0) ? 7'(2 + $urandom_range(0, 19)) : 7'(2 + $urandom_range(0, 124));
                k = $urandom_range(0, 16);
                ma = ma & M'((1 << k) - 1); mb = ~(mb & M'((1 << k) - 1));
                if ($urandom_range(0, 1) == 0) begin aa <= {sa, xa, ma}; ab <= {~sa, 7'(xa - 7'd1), mb}; end
                else                          begin ab <= {sa, xa, ma}; aa <= {~sa, 7'(xa - 7'd1), mb}; end
            end
            5: begin                                                // every exponent difference, trailing zeros below bit t
                d = int'((i >> 3) % 26); t = $urandom_range(0, 16);
                xa = 7'(27 + $urandom_range(0, 99)); xb = 7'(int'(xa) - d);
                mb = M'(mb << t);
                r = $urandom_range(0, 3);
                if (r == 0) ma = {M{1'b1}}; else if (r == 1) ma = '0;
                if ($urandom_range(0, 1) == 0) begin aa <= {sa, xa, ma}; ab <= {sb, xb, mb}; end
                else                          begin ab <= {sa, xa, ma}; aa <= {sb, xb, mb}; end
            end
            6: begin                                                // specials against specials and against numbers
                r = $urandom_range(0, 2);
                aa <= (r != 1) ? special($urandom_range(0, 11)) : {sa, 7'(1 + $urandom_range(0, 125)), ma};
                ab <= (r != 2) ? special($urandom_range(0, 11)) : {sb, 7'(1 + $urandom_range(0, 125)), mb};
            end
            default: begin                                          // rounding: all-ones mantissas, one bit at a tie position
                d = $urandom_range(0, 21); xa = 7'(23 + $urandom_range(0, 103)); xb = 7'(int'(xa) - d);
                r = $urandom_range(0, 3);
                ma = (r == 0) ? {M{1'b1}} : (r == 1) ? (ma | M'(~((1 << $urandom_range(0, 16)) - 1))) : ma;
                r = $urandom_range(0, 2);
                mb = (r == 0) ? M'(1 << $urandom_range(0, 15)) : (r == 1) ? M'((1 << $urandom_range(0, 15)) - 1) : '0;
                aa <= {sa, xa, ma}; ab <= {sb, xb, mb};
            end
        endcase
    endtask

    // ---------------------------------------------------------------- part B: SIN / COS
    reg bv = 0, bop = 0; reg [W-1:0] bx = 0;
    wire s12v, s10v; wire [W-1:0] s12, s10;
    sincos_sfu #(.EXP_W(E), .MAN_W(M), .KSIN(10), .FAST(1'b0), .SIN_MEM("tools/gen/fp24_sin_lut.mem")) u_s12 (.clk, .rst,
        .in_valid(bv), .op(bop), .x(bx), .out_valid(s12v), .result(s12));
    sincos_sfu #(.EXP_W(E), .MAN_W(M), .KSIN(10), .FAST(1'b1), .SIN_MEM("tools/gen/fp24_sin_lut.mem")) u_s10 (.clk, .rst,
        .in_valid(bv), .op(bop), .x(bx), .out_valid(s10v), .result(s10));
    reg [W:0] s10d [0:1];
    reg [W:0] bin [0:11];
    longint nb = 0, eb = 0;
    always @(posedge clk) begin
        s10d[0] <= {s10v, s10}; s10d[1] <= s10d[0];
        bin[0] <= {bop, bx}; for (int i = 1; i < 12; i++) bin[i] <= bin[i-1];
        if (!rst && (s12v || s10d[1][W])) begin
            nb <= nb + 1;
            if ({s12v, s12} !== s10d[1]) begin
                eb <= eb + 1;
                if (eb < 12) $display("  B: %s(%h): 12-stage %b %h, 10-stage %b %h", bin[11][W] ? "cos" : "sin", bin[11][W-1:0],
                                      s12v, s12, s10d[1][W], s10d[1][W-1:0]);
            end
        end
    end

    // ---------------------------------------------------------------- part C: the SFU's result into a multiplier
    reg cv = 0; reg [2:0] cop = 0; reg [W-1:0] cx = 0, ca = 0;
    wire sov; wire [W-1:0] sy; wire suv, sus, suz, sui, sun; wire [E-1:0] sue; wire [M-1:0] sum;
    float_sfu #(.EXP_W(E), .MAN_W(M), .K(12), .KLOG(11), .SPLIT6(1'b1), .SPLIT1B(1'b1),
        .RCP_MEM("tools/gen/fp24_rcp_seed.mem"), .RSQRT_MEM("tools/gen/fp24_rsqrt_seed.mem"),
        .LOG2_MEM("tools/gen/fp24_log2_lut.mem"), .EXP2_MEM("tools/gen/fp24_exp2_lut.mem")) u_sfu (.clk, .rst,
        .in_valid(cv), .op(cop), .x(cx), .out_valid(sov), .result(sy),
        .u_valid(suv), .u_sign(sus), .u_zero(suz), .u_inf(sui), .u_nan(sun), .u_exp(sue), .u_man(sum));
    reg [W-1:0] cad [0:11];                                         // the other operand: [11] beside the registered result, [10] beside the unpacked view
    reg [W+2:0] cin [0:14];
    always @(posedge clk) begin
        cad[0] <= ca; for (int i = 1; i < 12; i++) cad[i] <= cad[i-1];
        cin[0] <= {cop, cx}; for (int i = 1; i < 15; i++) cin[i] <= cin[i-1];
    end
    wire pov, pnv; wire [W-1:0] po, pn;
    float_mul #(.EXP_W(E), .MAN_W(M)) u_mo (.clk, .rst, .in_valid(sov), .a(cad[11]), .b(sy), .in_ready(), .out_valid(pov), .result(po));
    float_mul #(.EXP_W(E), .MAN_W(M), .B_PRE(1'b1)) u_mn (.clk, .rst, .in_valid(suv), .a(cad[10]), .b({W{1'b0}}), .in_ready(),
        .out_valid(pnv), .result(pn), .pb_sign(sus), .pb_zero(suz), .pb_inf(sui), .pb_nan(sun), .pb_exp(sue), .pb_man(sum));
    reg [W:0] pnd;
    longint nc = 0, ec = 0;
    always @(posedge clk) begin
        pnd <= {pnv, pn};
        if (!rst && (pov || pnd[W])) begin
            nc <= nc + 1;
            if ({pov, po} !== pnd) begin
                ec <= ec + 1;
                if (ec < 12) $display("  C: op %0d x %h: on the result %b %h, on the unpacked view %b %h", cin[14][W+2:W], cin[14][W-1:0],
                                      pov, po, pnd[W], pnd[W-1:0]);
            end
        end
    end

    longint n, i; int seed, step;
    initial begin
        if (!$value$plusargs("SEED_%d", seed)) seed = 1;
        if (!$value$plusargs("STEP_%d", step)) step = 1;
        seed = $urandom(seed);                                      // seeds the generator
        repeat (4) @(posedge clk); rst <= 0; @(posedge clk);
        if ($test$plusargs("PART_A")) begin
            if (!$value$plusargs("N_%d", n)) n = 40_000_000;
            for (i = 0; i < n; i++) begin av <= 1; gen_a(i); @(posedge clk); end
            av <= 0; repeat (40) @(posedge clk);
            $display("tb_fs2_short A: %0d sums compared of %0d, errors = %0d", na, n, ea);
            if (ea == 0 && na == n) $display("TB_PASS tb_fs2_short A"); else $display("TB_FAIL tb_fs2_short A");
        end
        if ($test$plusargs("PART_B")) begin
            if (!$value$plusargs("N_%d", n)) n = 64'd1 << 25;
            for (i = 0; i < n; i++) begin bv <= 1; bop <= i[0]; bx <= W'((i >> 1) * step); @(posedge clk); end
            bv <= 0; repeat (40) @(posedge clk);
            $display("tb_fs2_short B: %0d results compared of %0d, errors = %0d", nb, n, eb);
            if (eb == 0 && nb == n) $display("TB_PASS tb_fs2_short B"); else $display("TB_FAIL tb_fs2_short B");
        end
        if ($test$plusargs("PART_C")) begin
            if (!$value$plusargs("N_%d", n)) n = 64'd1 << 26;
            for (i = 0; i < n; i++) begin
                cv <= 1; cop <= {1'b0, i[1:0]}; cx <= W'((i >> 2) * step);
                ca <= ($urandom_range(0, 15) == 0) ? special($urandom_range(0, 11)) : W'($urandom);
                @(posedge clk);
            end
            cv <= 0; repeat (40) @(posedge clk);
            $display("tb_fs2_short C: %0d products compared of %0d, errors = %0d", nc, n, ec);
            if (ec == 0 && nc == n) $display("TB_PASS tb_fs2_short C"); else $display("TB_FAIL tb_fs2_short C");
        end
        $finish;
    end
endmodule
`default_nettype wire
