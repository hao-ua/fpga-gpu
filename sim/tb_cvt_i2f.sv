// tb_cvt_i2f — float_cvt_i2f (signed integer -> FP24, round to nearest even) against a reference written with 64-bit
// integers: every input width in use (25, 32, 34, 49), latency 2 and 3, two's complement and sign and magnitude. The
// values: 0, all powers of two and their neighbours, the rounding ties around every mantissa position, the extremes, random
// values of random length. The latency is checked with the value (in_valid has random gaps).
`timescale 1ns/1ps
`default_nettype none
module cvt_i2f_chk #(parameter int IW = 32, parameter bit SPLIT = 1'b0, parameter bit SMAG = 1'b0, parameter int N = 200000) (
    input wire clk, input wire rst, output bit fin, output int errs, output int cnt);
    localparam int LAT = SPLIT ? 3 : 2;
    reg iv = 0; reg [IW-1:0] x = 0; wire ov; wire [23:0] r;
`ifdef NO_SMAG
    float_cvt_i2f #(.IW(IW), .EXP_W(7), .MAN_W(16), .SPLIT(SPLIT)) dut (.clk, .rst, .in_valid(iv), .ival(x), .out_valid(ov), .result(r));
`else
    float_cvt_i2f #(.IW(IW), .EXP_W(7), .MAN_W(16), .SPLIT(SPLIT), .SMAG(SMAG)) dut (.clk, .rst, .in_valid(iv), .ival(x), .out_valid(ov), .result(r));
`endif
    function automatic [23:0] model(input [IW-1:0] v);
        longint unsigned m, q, rem, half; int msb; bit s;
        s = v[IW-1];
        if (SMAG) m = 64'(v[IW-2:0]); else m = s ? (64'd1 << IW) - 64'(v) : 64'(v);
        if (m == 0) return 24'd0;
        msb = 63; while (!m[msb]) msb--;
        if (msb <= 16) q = m << (16 - msb);
        else begin
            rem = m & ((64'd1 << (msb - 16)) - 1); half = 64'd1 << (msb - 17); q = m >> (msb - 16);
            if (rem > half || (rem == half && q[0])) q++;
            if (q[17]) begin q = q >> 1; msb++; end
        end
        if (msb + 63 >= 127) return {s, 7'h7F, 16'd0};
        return {s, 7'(msb + 63), q[15:0]};
    endfunction
    reg [LAT-1:0] pv = 0; reg [23:0] pe [0:LAT-1]; reg [IW-1:0] px [0:LAT-1];
    always @(posedge clk) begin
        pv <= rst ? '0 : LAT'({pv, iv}); pe[0] <= model(x); px[0] <= x;
        for (int k = 1; k < LAT; k++) begin pe[k] <= pe[k-1]; px[k] <= px[k-1]; end
        if (!rst) begin
            if (ov !== pv[LAT-1]) begin errs++; if (errs < 8) $display("  IW %0d SPLIT %0d SMAG %0d: out_valid %b expected %b", IW, SPLIT, SMAG, ov, pv[LAT-1]); end
            if (pv[LAT-1]) begin
                cnt++;
                if (r !== pe[LAT-1]) begin errs++; if (errs < 8) $display("  IW %0d SPLIT %0d SMAG %0d: %h -> %h expected %h", IW, SPLIT, SMAG, px[LAT-1], r, pe[LAT-1]); end
            end
        end
    end
    task automatic send(input [IW-1:0] v);
        while ($urandom % 8 == 0) begin @(posedge clk); iv <= 0; end
        @(posedge clk); iv <= 1; x <= v;
    endtask
    initial begin
        errs = 0; cnt = 0; fin = 0;
        @(negedge rst);
        for (int s = 0; s < 2; s++) begin
            send({1'(s), {(IW-1){1'b0}}}); send({1'(s), {(IW-1){1'b1}}});
            for (int b = 0; b < IW - 1; b++)
                for (int d = -2; d <= 2; d++) begin
                    automatic longint v = (64'sd1 << b) + d;
                    if (v >= 0) begin
                        if (SMAG) send({1'(s), (IW-1)'(v)}); else send(s ? IW'(-v) : IW'(v));
                        // the ties: a random mantissa on top of a half (and its neighbours) at every position
                        for (int t = 0; t < 4; t++) if (b >= 17) begin
                            automatic longint w = ((64'sd65536 | longint'($urandom % 65536)) << (b - 16)) + (64'sd1 << (b - 17)) + d;
                            if (t == 3) w = ((64'sd1 << 17) - 1) * (64'sd1 << (b - 16)) + (64'sd1 << (b - 17)) + d;   // it carries into the exponent
                            if (SMAG) send({1'(s), (IW-1)'(w)}); else send(s ? IW'(-w) : IW'(w));
                        end
                    end
                end
        end
        for (int k = 0; k < N; k++) begin
            automatic longint unsigned v = {$urandom, $urandom};
            automatic int len = 1 + ($urandom % (IW - 1));
            v = v & ((64'd1 << len) - 1);
            if (SMAG) send({1'($urandom), (IW-1)'(v)}); else send(($urandom % 2) ? IW'(-longint'(v)) : IW'(v));
        end
        @(posedge clk); iv <= 0; repeat (8) @(posedge clk); fin = 1;
    end
endmodule

module tb_cvt_i2f;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1; initial begin repeat (4) @(posedge clk); rst <= 0; end
`ifdef NO_SMAG
    localparam int NC = 8;
`else
    localparam int NC = 10;
`endif
    bit fin [0:NC-1]; int errs [0:NC-1], cnt [0:NC-1];
    cvt_i2f_chk #(.IW(25), .SPLIT(0)) c0 (.clk, .rst, .fin(fin[0]), .errs(errs[0]), .cnt(cnt[0]));
    cvt_i2f_chk #(.IW(25), .SPLIT(1)) c1 (.clk, .rst, .fin(fin[1]), .errs(errs[1]), .cnt(cnt[1]));
    cvt_i2f_chk #(.IW(32), .SPLIT(0)) c2 (.clk, .rst, .fin(fin[2]), .errs(errs[2]), .cnt(cnt[2]));
    cvt_i2f_chk #(.IW(32), .SPLIT(1)) c3 (.clk, .rst, .fin(fin[3]), .errs(errs[3]), .cnt(cnt[3]));
    cvt_i2f_chk #(.IW(34), .SPLIT(0)) c4 (.clk, .rst, .fin(fin[4]), .errs(errs[4]), .cnt(cnt[4]));
    cvt_i2f_chk #(.IW(34), .SPLIT(1)) c5 (.clk, .rst, .fin(fin[5]), .errs(errs[5]), .cnt(cnt[5]));
    cvt_i2f_chk #(.IW(49), .SPLIT(0)) c6 (.clk, .rst, .fin(fin[6]), .errs(errs[6]), .cnt(cnt[6]));
    cvt_i2f_chk #(.IW(49), .SPLIT(1)) c7 (.clk, .rst, .fin(fin[7]), .errs(errs[7]), .cnt(cnt[7]));
`ifndef NO_SMAG
    cvt_i2f_chk #(.IW(49), .SPLIT(1), .SMAG(1)) c8 (.clk, .rst, .fin(fin[8]), .errs(errs[8]), .cnt(cnt[8]));
    cvt_i2f_chk #(.IW(17), .SPLIT(0), .SMAG(1)) c9 (.clk, .rst, .fin(fin[9]), .errs(errs[9]), .cnt(cnt[9]));
`endif
    initial begin
        automatic int e = 0, n = 0;
        for (int k = 0; k < NC; k++) begin wait (fin[k]); e += errs[k]; n += cnt[k]; end
        $display("tb_cvt_i2f: %0d values in %0d configurations, errors = %0d", n, NC, e);
        if (e == 0 && n > 0) $display("TB_PASS tb_cvt_i2f"); else $display("TB_FAIL tb_cvt_i2f");
        $finish;
    end
    initial begin #40ms; $display("TB_FAIL tb_cvt_i2f: TIMEOUT"); $finish; end
endmodule
`default_nettype wire
