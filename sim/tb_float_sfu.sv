// tb_float_sfu — checks float_sfu RCP/RSQRT/LOG2/EXP2 against float_ref.py (SIN/COS: tb_sincos_sfu)
// golden (positive finite-normal outputs) within +/-2 ULP (raw-int distance).
`default_nettype none
module tb_float_sfu;
    reg clk=0; always #5 clk=~clk;
    reg rst=1;
    localparam int TOL = 2;

    // TB_SPLIT: both extra stages (SPLIT1B, SPLIT6 — the vertex core's setting, latency 12);
    // the inputs are held, so the fixed wait below covers every latency up to 13
`ifdef TB_SPLIT
    localparam bit SP = 1'b1;
`else
    localparam bit SP = 1'b0;
`endif
    reg [15:0] x16; reg [2:0] op16; reg v16; wire [15:0] r16; wire vv16;
    float_sfu #(.EXP_W(5),.MAN_W(10),.K(8),.KLOG(8),.SPLIT1B(SP),.SPLIT6(SP),
        .RCP_MEM("tools/gen/fp16_rcp_seed.mem"), .RSQRT_MEM("tools/gen/fp16_rsqrt_seed.mem"),
        .LOG2_MEM("tools/gen/fp16_log2_lut.mem"), .EXP2_MEM("tools/gen/fp16_exp2_lut.mem"))
      u16(.clk,.rst,.in_valid(v16),.op(op16),.x(x16),.out_valid(vv16),.result(r16));

    reg [23:0] x24; reg [2:0] op24; reg v24; wire [23:0] r24; wire vv24;
    float_sfu #(.EXP_W(7),.MAN_W(16),.K(12),.KLOG(11),.SPLIT1B(SP),.SPLIT6(SP),
        .RCP_MEM("tools/gen/fp24_rcp_seed.mem"), .RSQRT_MEM("tools/gen/fp24_rsqrt_seed.mem"),
        .LOG2_MEM("tools/gen/fp24_log2_lut.mem"), .EXP2_MEM("tools/gen/fp24_exp2_lut.mem"))
      u24(.clk,.rst,.in_valid(v24),.op(op24),.x(x24),.out_valid(vv24),.result(r24));

    // two units on one shared table set (EXT_TAB with sfu_tab2), each beside a unit with tables of its own that gets the
    // same operands: random operands on both ports every cycle, the results equal in every cycle
    reg [23:0] xs [0:1]; reg [2:0] ops [0:1]; reg [1:0] vs = 2'b00;
    wire [23:0] rs [0:1], ro [0:1]; wire [1:0] vvs, vvo;
    wire [3*11-1+2*12-1:0] ta [0:1]; wire [4*24+2*18-1:0] tq [0:1];
    sfu_tab2 #(.MAN_W(16), .K(12), .KLOG(11), .RCP_MEM("tools/gen/fp24_rcp_seed.mem"), .RSQRT_MEM("tools/gen/fp24_rsqrt_seed.mem"),
        .LOG2_MEM("tools/gen/fp24_log2_lut.mem"), .EXP2_MEM("tools/gen/fp24_exp2_lut.mem"))
      u_tab(.clk, .a0(ta[0]), .a1(ta[1]), .q0(tq[0]), .q1(tq[1]));
    genvar gu;
    generate for (gu = 0; gu < 2; gu = gu + 1) begin : PR
        float_sfu #(.EXP_W(7),.MAN_W(16),.K(12),.KLOG(11),.SPLIT1B(SP),.SPLIT6(SP),.EXT_TAB(1'b1))
          u_s(.clk,.rst,.in_valid(vs[gu]),.op(ops[gu]),.x(xs[gu]),.out_valid(vvs[gu]),.result(rs[gu]),.tab_a(ta[gu]),.tab_q(tq[gu]));
        float_sfu #(.EXP_W(7),.MAN_W(16),.K(12),.KLOG(11),.SPLIT1B(SP),.SPLIT6(SP),
            .RCP_MEM("tools/gen/fp24_rcp_seed.mem"), .RSQRT_MEM("tools/gen/fp24_rsqrt_seed.mem"),
            .LOG2_MEM("tools/gen/fp24_log2_lut.mem"), .EXP2_MEM("tools/gen/fp24_exp2_lut.mem"))
          u_o(.clk,.rst,.in_valid(vs[gu]),.op(ops[gu]),.x(xs[gu]),.out_valid(vvo[gu]),.result(ro[gu]));
    end endgenerate
    integer total_err = 0, total_n = 0;
    integer ns = 0, es = 0;
    always @(posedge clk) if (!rst)
        for (int p = 0; p < 2; p++) begin
            if (vvs[p] !== vvo[p]) es = es + 1;
            else if (vvo[p]) begin
                ns = ns + 1;
                if (rs[p] !== ro[p]) begin es = es + 1; if (es < 8) $display("    port %0d: shared tables %h, own %h", p, rs[p], ro[p]); end
            end
        end
    // an operand: any bit pattern, or one with a small exponent (the EXP2 / LOG2 tables' range), the mantissa's top
    // bits all ones now and then (the tables' last index)
    function automatic [23:0] rnd_x(input int dummy);
        rnd_x = 24'($urandom);
        if ($urandom_range(3) != 0) rnd_x[22:16] = 7'(63 + $urandom_range(12) - 6);
        if ($urandom_range(15) == 0) rnd_x[15:5] = '1;
    endfunction
    task run_pair(input int cycles);
        begin
            repeat (cycles) begin
                for (int p = 0; p < 2; p++) begin xs[p] = rnd_x(0); ops[p] = 3'($urandom_range(3)); vs[p] = ($urandom_range(7) != 0); end
                @(posedge clk); #1;
            end
            vs = 2'b00; repeat (14) @(posedge clk); #1;
            $display("  shared tables: %0d results on two ports, differences = %0d", ns, es);
            total_err = total_err + es + (ns == 0); total_n = total_n + ns;
        end
    endtask

    integer fd, code, n, err, worst;
    reg [31:0] xb, eb; integer d;

    int tol = TOL;                       // per run: TOL (vs ideal maths), 0 for float_ref's bit-exact LOG2-near-1 vectors
    task run16(input [2:0] opc, input string fname);
        begin
            fd=$fopen(fname,"r"); n=0; err=0; worst=0;
            if (fd==0) begin $display("  MISSING %0s", fname); total_err = total_err + 1; disable run16; end   // a missing golden fails the bench
            while (!$feof(fd)) begin
                code=$fscanf(fd,"%h %h", xb, eb);
                if (code==2) begin
                    x16=xb[15:0]; op16=opc; v16=1;
                    repeat(13) @(posedge clk); #1;  // pipelined SFU latency (10 .. 12 by the SPLIT parameters)
                    d = (r16 >= eb[15:0]) ? (r16 - eb[15:0]) : (eb[15:0] - r16);
                    if (d>tol) begin err=err+1; if(err<5) $display("    x=%h got=%h exp=%h d=%0d",x16,r16,eb[15:0],d); end
                    if (d>worst) worst=d;
                    n=n+1;
                end
            end
            $fclose(fd);
            $display("  FP16 op%0d: %0d vec  err(>%0dulp)=%0d  worst=%0d ulp", opc,n,tol,err,worst);
            total_err = total_err + err + (n == 0); total_n = total_n + n;
        end
    endtask

    task run24(input [2:0] opc, input string fname);
        begin
            fd=$fopen(fname,"r"); n=0; err=0; worst=0;
            if (fd==0) begin $display("  MISSING %0s", fname); total_err = total_err + 1; disable run24; end
            while (!$feof(fd)) begin
                code=$fscanf(fd,"%h %h", xb, eb);
                if (code==2) begin
                    x24=xb[23:0]; op24=opc; v24=1;
                    repeat(13) @(posedge clk); #1;  // pipelined SFU latency (10 .. 12 by the SPLIT parameters)
                    d = (r24 >= eb[23:0]) ? (r24 - eb[23:0]) : (eb[23:0] - r24);
                    if (d>tol) begin err=err+1; if(err<5) $display("    x=%h got=%h exp=%h d=%0d",x24,r24,eb[23:0],d); end
                    if (d>worst) worst=d;
                    n=n+1;
                end
            end
            $fclose(fd);
            $display("  FP24 op%0d: %0d vec  err(>%0dulp)=%0d  worst=%0d ulp", opc,n,tol,err,worst);
            total_err = total_err + err + (n == 0); total_n = total_n + n;
        end
    endtask

    initial begin
        v16=0; v24=0; repeat(4) @(posedge clk); rst=0;
        $display("== FP16 ==");
        run16(0,"tools/gen/fp16_rcp_vectors.hex");
        run16(1,"tools/gen/fp16_rsqrt_vectors.hex");
        run16(2,"tools/gen/fp16_log2_vectors.hex");
        run16(3,"tools/gen/fp16_exp2_vectors.hex");
        tol = 0; run16(2,"tools/gen/fp16_log2near_vectors.hex"); tol = TOL;   // LOG2 near 1.0: bit-exact
        tol = 0; run16(3,"tools/gen/fp16_exp2spec_vectors.hex"); tol = TOL;   // EXP2 at its limits (infinities, |x| beyond the fixed-point range): exact
        $display("== FP24 ==");
        run24(0,"tools/gen/fp24_rcp_vectors.hex");
        run24(1,"tools/gen/fp24_rsqrt_vectors.hex");
        run24(2,"tools/gen/fp24_log2_vectors.hex");
        run24(3,"tools/gen/fp24_exp2_vectors.hex");
        tol = 0; run24(2,"tools/gen/fp24_log2near_vectors.hex"); tol = TOL;   // LOG2 near 1.0: bit-exact
        tol = 0; run24(3,"tools/gen/fp24_exp2spec_vectors.hex"); tol = TOL;   // EXP2 at its limits: exact
        run_pair(300000);                                      // the shared tables against a unit's own
        // SIN / COS: tb_sincos_sfu (sincos_sfu, bit-exact)
        $display("TB DONE: %0d vectors, errors = %0d", total_n, total_err);
        if (total_err == 0) $display("TB_PASS tb_float_sfu"); else $display("TB_FAIL tb_float_sfu");
        $finish;
    end
endmodule
`default_nettype wire
