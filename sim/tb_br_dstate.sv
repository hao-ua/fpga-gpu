`timescale 1ns/1ps
// tb_br_dstate — the sampler table of the render engine's draw-state store: random sampler records, a good share of them
// with a width and / or height of zero, loaded through bursts 2..5 of a bucket into both banks in random order and
// reloaded many times; after every bucket all 32 words {bank, k} are read and compared with the rule:
//   a sampler k < 8 reads back field by field; a size of zero reads as 1 with the incomplete flag set, whatever the
//   record's own flag says; the entries k >= 8 read incomplete.
// Records are random in every bit the table does not store as well.
`default_nettype none
module tb_br_dstate;
    import br_pkg::*;
    reg clk = 0; always #5 clk = ~clk;
    reg rst = 1, ds_ld = 0, ld_bank = 0; reg [2:0] ds_i = 0; reg [255:0] rf_head = '0;
    reg [4:0] dsel = 0; wire [79:0] s_sel;
    wire [DSW-1:0] ds0, ds1, dsr; wire po_en; wire [W-1:0] po_factor; wire [23:0] po_units; wire [1:0] elig_b;
    br_dstate dut(.clk, .rst, .ds_ld, .ds_i, .ld_bank, .rf_head, .ds0, .ds1, .db(1'b0), .po_en, .po_factor, .po_units, .rop_bank(1'b0), .dsr,
                  .dsel, .s_sel, .wfd(2'b00), .bank_busy(2'b00), .elig_b);
    reg [127:0] rec [0:1][0:7]; bit have [0:1];
    integer err = 0, n = 0, nz = 0, nhi = 0;
    function automatic [127:0] rnd_rec();
        reg [127:0] r; int z;
        r = {$urandom, $urandom, $urandom, $urandom};
        z = $urandom_range(0, 7);
        if (z == 0 || z == 2) r[32 +: 12] = '0;
        if (z == 1 || z == 2) r[48 +: 12] = '0;
        if (z == 3) r = '0;                                    // an unused sampler: every word zero
        if (z == 4) begin r[32 +: 12] = 12'(1 << $urandom_range(0, 11)); r[48 +: 12] = 12'(1 << $urandom_range(0, 11)); end
        rnd_rec = r;
    endfunction
    task automatic check_all();
        for (int d = 0; d < 32; d++) begin
            reg [127:0] r; reg w0, h0, inc; reg [79:0] ex;
            dsel = 5'(d); #1;
            if (d[3]) begin
                nhi++;
                if (s_sel[67] !== 1'b1) begin err++; if (err < 10) $display("FAIL: entry %0d of bank %0d reads complete (%h)", d % 16, d / 16, s_sel); end
            end else if (have[d[4]]) begin
                r = rec[d[4]][d[2:0]];
                w0 = r[32 +: 12] == 0; h0 = r[48 +: 12] == 0; inc = r[79] | w0 | h0;
                ex = {r[106], r[105:104], r[103:96], r[80], inc, r[77:76], r[75:74], r[73:70], r[69:66], r[65:64],
                      h0 ? 12'd1 : r[59:48], w0 ? 12'd1 : r[43:32], r[28:0]};
                n++; nz += (w0 | h0);
                if (s_sel !== ex) begin err++; if (err < 10) $display("FAIL: sampler %0d of bank %0d reads %h, expected %h (record %h)", d % 16, d / 16, s_sel, ex, r); end
            end
        end
    endtask
    initial begin
        have[0] = 0; have[1] = 0;
        repeat (4) @(posedge clk); rst <= 1'b0; repeat (3) @(posedge clk);
        #1 check_all();                                        // before any bucket: the entries k >= 8
        for (int b = 0; b < 400; b++) begin
            bit bk; bk = 1'($urandom_range(0, 1));
            for (int i = 0; i < 6; i++) begin
                reg [255:0] v;
                v = {rnd_rec(), rnd_rec()};
                if (i >= 2) begin rec[bk][2*(i-2)] = v[127:0]; rec[bk][2*(i-2)+1] = v[255:128]; end
                ds_ld <= 1'b1; ds_i <= 3'(i); ld_bank <= bk; rf_head <= v; @(posedge clk);
                if ($urandom_range(0, 3) == 0) begin ds_ld <= 1'b0; rf_head <= {8{$urandom}}; repeat ($urandom_range(1, 3)) @(posedge clk); end
            end
            ds_ld <= 1'b0; have[bk] = 1; @(posedge clk); #1 check_all(); @(posedge clk);
        end
        if (err == 0 && nz > 100) $display("TB_PASS tb_br_dstate: %0d sampler words read, %0d of zero size, %0d reads of entries 8..15, errors = 0", n, nz, nhi);
        else $display("TB_FAIL tb_br_dstate: %0d errors (%0d words, %0d of zero size)", err, n, nz);
        $finish;
    end
endmodule
`default_nettype wire
