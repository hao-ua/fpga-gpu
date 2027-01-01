// tb_img_table — unit bench of img_table: random writes (entries made valid or invalid), reads on both ports and
// resets against a model of the table — a read's valid flag and, for a valid entry, its descriptor, at each port's
// latency (port 0 one cycle, port 1 two); a reset empties the table at once. The reads keep the table's rule: an
// entry is not read in the cycle after its write was issued (the cycle the write lands). A run of more resets than
// the table has generations checks that entries never written stay invalid; a walk over the generation's bits reads
// an entry in the generation that differs from the entry's in that bit alone.
//   +SEED_<n>   the random sequence
// With the define IT_REF a second table (module img_table_ref, a file img_table_ref.sv in the run directory) gets
// the same inputs: its valid flags, and a valid entry's descriptor, must match outside the cycles around a reset.
`timescale 1ns/1ps
`ifdef IT_REF
`include "img_table_ref.sv"
`endif
module tb_img_table;
    import img_pkg::*;
    logic clk = 1'b0; always #5 clk = ~clk;
    integer rseed = 1;
    function automatic int unsigned rnd(input int unsigned n);
        int unsigned v; v = $random(rseed); return v % n;
    endfunction
    int errors = 0;
    task automatic fail(input string s);
        errors++;
        if (errors <= 30) $display("FAIL @%0t: %s", $time, s);
    endtask

    logic        rst = 1'b1, we = 1'b0, wvalid = 1'b0;
    logic [9:0]  widx = '0, ridx = '0, ridx2 = '0;
    img_desc_t   wdesc = '0;
    wire         rvalid, rvalid2;
    img_desc_t   rdesc, rdesc2;
    img_table dut (.clk(clk), .rst(rst), .we(we), .widx(widx), .wvalid(wvalid), .wdesc(wdesc),
                   .ridx(ridx), .rvalid(rvalid), .rdesc(rdesc), .ridx2(ridx2), .rvalid2(rvalid2), .rdesc2(rdesc2));

    // ---------------- the model: the write registered, landing a cycle later; the two read pipelines ----------------
    bit          mv [0:1023];
    logic [127:0] md [0:1023];
    logic        m_we = 1'b0, m_wv = 1'b0; logic [9:0] m_wi = '0; logic [127:0] m_wd = '0;
    logic        e_v0 = 1'b0, s_v2 = 1'b0, e_v2 = 1'b0; logic [127:0] e_d0 = '0, s_d2 = '0, e_d2 = '0;
    int          quiet = 0;                         // cycles since the reset's last cycle
    int          n_v0 = 0, n_i0 = 0, n_v2 = 0, n_i2 = 0;
    always @(posedge clk) begin
        // the outputs of this cycle against the expectations set at the edges before (not in a reset's first cycle:
        // port 0's valid flag falls with the reset itself)
        if (quiet >= 3 && !rst) begin
            if (rvalid !== e_v0) fail($sformatf("port 0: valid %b, expected %b", rvalid, e_v0));
            else if (e_v0 && rdesc !== e_d0) fail("port 0: the descriptor of a valid entry");
            if (rvalid2 !== e_v2) fail($sformatf("port 1: valid %b, expected %b", rvalid2, e_v2));
            else if (e_v2 && rdesc2 !== e_d2) fail("port 1: the descriptor of a valid entry");
            if (e_v0) n_v0++; else n_i0++;
            if (e_v2) n_v2++; else n_i2++;
        end
        quiet <= rst ? 0 : quiet + 1;
        // the reads taken at this edge see the table before this edge's write
        e_v0 <= rst ? 1'b0 : mv[ridx];  e_d0 <= md[ridx];
        s_v2 <= rst ? 1'b0 : mv[ridx2]; s_d2 <= md[ridx2];
        e_v2 <= rst ? 1'b0 : s_v2;      e_d2 <= s_d2;
        // the registered write lands; a reset empties the table
        if (m_we) md[m_wi] = m_wd;
        if (rst) begin for (int i = 0; i < 1024; i++) mv[i] = 1'b0; end
        else if (m_we) mv[m_wi] = m_wv;
        m_we <= we & ~rst; m_wi <= widx; m_wv <= wvalid; m_wd <= wdesc;
    end

`ifdef IT_REF
    wire q_rvalid, q_rvalid2; img_desc_t q_rdesc, q_rdesc2; int n_ref = 0;
    img_table_ref u_ref (.clk(clk), .rst(rst), .we(we), .widx(widx), .wvalid(wvalid), .wdesc(wdesc),
                         .ridx(ridx), .rvalid(q_rvalid), .rdesc(q_rdesc), .ridx2(ridx2), .rvalid2(q_rvalid2), .rdesc2(q_rdesc2));
    always @(posedge clk) if (quiet >= 3 && !rst) begin
        n_ref++;
        if (rvalid !== q_rvalid || rvalid2 !== q_rvalid2) fail("a valid flag differs from the reference table's");
        if ((q_rvalid && rdesc !== q_rdesc) || (q_rvalid2 && rdesc2 !== q_rdesc2)) fail("a descriptor differs from the reference table's");
    end
`endif

    // ---------------- stimulus ----------------
    // an index: mostly one of 48 busy entries, else any below 900 (900..1023 are never written)
    function automatic [9:0] rnd_idx();
        return (rnd(8) != 0) ? 10'(rnd(48) * 13 + 5) : 10'(rnd(900));
    endfunction
    // a descriptor: any bits in the fields; the reserved ones and the low five of the base are 0, as in every image
    function automatic [127:0] rnd_desc();
        logic [127:0] v; v = {$random(rseed), $random(rseed), $random(rseed), $random(rseed)};
        return {28'h0, v[99:5], 5'h0};
    endfunction
    logic       lw = 1'b0; logic [9:0] lwi = '0;     // the write issued at the edge before
    task automatic cycle(input bit writes, input bit never);
        logic [9:0] a, b;
        a = never ? 10'(900 + rnd(124)) : rnd_idx();
        b = never ? 10'(900 + rnd(124)) : rnd_idx();
        while (lw && a == lwi) a = rnd_idx();
        while (lw && b == lwi) b = rnd_idx();
        ridx <= a; ridx2 <= b;
        we <= writes && (rnd(3) == 0); widx <= rnd_idx(); wvalid <= (rnd(5) != 0);
        wdesc <= rnd_desc();
        @(posedge clk);
        lw = we; lwi = widx;
    endtask
    // the table's generation as its definition gives it: 1 at configuration, +1 per reset edge, 4 095 -> 1
    bit [11:0]  g_model = 12'd2;                     // (the reset the bench starts in was the first edge)
    task automatic reset(input int n);
        rst <= 1'b1; repeat (n) cycle(1'b1, 1'b0);
        rst <= 1'b0;
        g_model = (g_model == 12'hFFF) ? 12'd1 : g_model + 12'd1;
    endtask
    // a cycle with a chosen write (entry wi made valid) and both ports reading entry ri
    task automatic step(input bit w, input [9:0] wi, input [9:0] ri);
        ridx <= ri; ridx2 <= ri;
        we <= w; widx <= wi; wvalid <= 1'b1;
        wdesc <= rnd_desc();
        @(posedge clk);
        lw = we; lwi = widx;
    endtask
    initial begin
        int seed;
        if ($value$plusargs("SEED_%d", seed)) rseed = seed;
        for (int i = 0; i < 1024; i++) begin mv[i] = 1'b0; md[i] = '0; end
        repeat (8) @(posedge clk);
        rst <= 1'b0;
        // writes, reads and resets of one to five cycles
        repeat (6) begin
            repeat (3000 + rnd(2000)) cycle(1'b1, 1'b0);
            reset(1 + rnd(5));
        end
        repeat (3000) cycle(1'b1, 1'b0);
        // more resets than there are generations, no write between them; then the entries never written
        repeat (4200) begin reset(1); repeat (2) cycle(1'b0, 1'b0); end
        repeat (2000) cycle(1'b0, 1'b1);
        // every bit of the tag: an entry written in a generation with bit k clear is read 2^k resets later, in the
        // generation that differs from its tag in bit k alone
        for (int k = 0; k < 12; k++) begin
            while (g_model[k]) begin reset(1); repeat (2) cycle(1'b0, 1'b0); end
            repeat (4) cycle(1'b0, 1'b0);
            step(1'b1, 10'(600 + k), 10'd0);
            step(1'b0, 10'd0, 10'd0);
            repeat (6) step(1'b0, 10'd0, 10'(600 + k));
            repeat (1 << k) begin reset(1); repeat (2) cycle(1'b0, 1'b0); end
            repeat (4) cycle(1'b0, 1'b0);
            repeat (6) step(1'b0, 10'd0, 10'(600 + k));
        end
        // and on as before
        repeat (4) begin
            repeat (3000 + rnd(2000)) cycle(1'b1, 1'b0);
            reset(1 + rnd(5));
        end
        repeat (3000) cycle(1'b1, 1'b0);
        repeat (4) @(posedge clk);
        $display("INFO_TB img_table: port 0 %0d valid / %0d invalid reads, port 1 %0d valid / %0d invalid reads", n_v0, n_i0, n_v2, n_i2);
`ifdef IT_REF
        $display("INFO_TB reference table: %0d cycles compared", n_ref);
        if (n_ref == 0) fail("the reference table was never compared");
`endif
        if (n_v0 < 1000 || n_i0 < 1000 || n_v2 < 1000 || n_i2 < 1000) fail("too few reads of a kind");
        if (errors == 0) $display("TB_PASS tb_img_table");
        else $display("TB_FAIL tb_img_table: %0d errors", errors);
        $finish;
    end
endmodule
