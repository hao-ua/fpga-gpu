// tb_lbp_acct — unit bench of lbp_acct: the two credit counters against their definitions (a count +1 per take, +2
// for a double pop; a SYNC beat re-bases them, also in a cycle with a take), every cycle, under random strobes, SYNC
// beats with and without the render word, counts near the 32-bit wrap, and resets.
//   +SEED_<n>   the random sequence
`timescale 1ns/1ps
module tb_lbp_acct;
    logic clk = 1'b0; always #5 clk = ~clk;
    integer rseed = 1;
    function automatic int unsigned rnd(input int unsigned n);
        int unsigned v; v = $random(rseed); return v % n;
    endfunction
    logic rst = 1'b1, sync_now = 1'b0, rx_cnt2 = 1'b0, w_take = 1'b0, c_take = 1'b0, rs_take = 1'b0, rs_pop = 1'b0, rs_pop2 = 1'b0;
    logic [63:0] rx_data = '0;
    wire [31:0] consumed, rs_consumed;
    lbp_acct dut (.clk, .rst, .sync_now, .rx_cnt2, .rx_data, .w_take, .c_take, .rs_take, .rs_pop, .rs_pop2, .consumed, .rs_consumed);

    // the counts as their definitions give them
    logic [31:0] m_cons = '0, m_rcvd = '0, m_rs_cons = '0, m_rs_rcvd = '0;
    always @(posedge clk) begin
        if (rst) begin m_cons <= '0; m_rcvd <= '0; m_rs_cons <= '0; m_rs_rcvd <= '0; end
        else begin
            if (sync_now) begin
                m_rcvd <= rx_data[31:0];
                m_cons <= rx_data[31:0] - m_rcvd + m_cons + {31'h0, c_take};
            end else begin
                if (w_take) m_rcvd <= m_rcvd + 32'd1;
                if (c_take) m_cons <= m_cons + 32'd1;
            end
            if (sync_now && rx_cnt2) begin
                m_rs_rcvd <= rx_data[63:32];
                m_rs_cons <= rx_data[63:32];
            end else begin
                if (rs_take) m_rs_rcvd <= m_rs_rcvd + 32'd1;
                if (rs_pop) m_rs_cons <= m_rs_cons + 32'd1 + 32'(rs_pop2);
            end
        end
    end

    int errors = 0, n_cmp = 0, n_sync = 0, n_sync_take = 0, n_pop2 = 0, n_wrap = 0;
    logic started = 1'b0;
    always @(posedge clk) if (started) begin
        n_cmp++;
        if (consumed !== m_cons || rs_consumed !== m_rs_cons) begin
            errors++;
            if (errors <= 10) $display("FAIL @%0t: consumed %h, expected %h; rs_consumed %h, expected %h", $time, consumed, m_cons, rs_consumed, m_rs_cons);
        end
        if (sync_now && !rst) begin n_sync++; if (c_take) n_sync_take++; end
        if (rs_pop && rs_pop2 && !rst) n_pop2++;
        if (!rst && !sync_now && c_take && m_cons == 32'hFFFF_FFFF) n_wrap++;
    end
    initial begin
        int seed;
        if ($value$plusargs("SEED_%d", seed)) rseed = seed;
        repeat (4) @(posedge clk);
        started <= 1'b1;
        rst <= 1'b0;
        repeat (400000) begin
            rst      <= (rnd(20000) == 0);
            sync_now <= (rnd(200) == 0);
            rx_cnt2  <= rnd(2);
            // the counts of a SYNC: any value, or just below a wrap of the 32-bit counters
            rx_data  <= (rnd(4) == 0) ? {32'hFFFF_FFF0 + rnd(16), 32'hFFFF_FFF0 + rnd(16)} : {$random(rseed), $random(rseed)};
            w_take   <= (rnd(8) < 5);
            c_take   <= (rnd(3) != 0);
            rs_take  <= rnd(2);
            rs_pop   <= (rnd(3) != 0);
            rs_pop2  <= rnd(2);
            @(posedge clk);
        end
        repeat (4) @(posedge clk);
        $display("INFO_TB lbp_acct: %0d cycles, %0d SYNC beats (%0d with a take), %0d double pops, %0d wraps of consumed", n_cmp, n_sync, n_sync_take, n_pop2, n_wrap);
        if (n_sync < 500 || n_sync_take < 100 || n_pop2 < 1000) begin errors++; $display("FAIL: too few cases of a kind"); end
        if (errors == 0) $display("TB_PASS tb_lbp_acct");
        else $display("TB_FAIL tb_lbp_acct: %0d errors", errors);
        $finish;
    end
endmodule
