// tmu_cache — the texture unit's cache (a part of tmu24): the texture cache (tex_cache) with its DDR read port, and
// the back halves' lookup ports in front of it. A back half (tmu_burst) asks for the bursts it lacks, one lookup at
// a time (valid / ready), and gets their data back in the order it asked: lu_done is its strobe, lu_data the burst,
// one bus for all. With one back half the port is the cache's own. With two the cache takes one lookup per cycle,
// from the back halves in turn when both ask (RUN / ROW: by the DDR rows the lookups read); it returns results in
// lookup order, and a queue of the askers gives each result's strobe to its back half.
`default_nettype none
module tmu_cache #(
    parameter int NB = 1,                     // back halves (1 or 2)
    parameter int TC_SETS = 512,              // tex_cache SETS, HASH, PF, DM, MIX, DMN, B2B
    parameter bit TC_HASH = 1'b0,
    parameter bit TC_PF   = 1'b1,
    parameter bit TC_DM   = 1'b0,
    parameter bit TC_MIX  = 1'b1,
    parameter int TC_DMN  = 8,
    parameter bit TC_B2B  = 1'b0,
    parameter int RUN     = 1,                // two back halves both asking: lookups one of them gets in a row at most
                                              // while the other waits (1..15; 1 = they alternate)
    parameter bit ROW     = 1'b0              // ... the one whose lookup stays in the open row of its DDR bank
)(
    input  wire        clk, rst,
    input  wire        cache_inval,          // pulse: texture data changed — when the unit is idle
    input  wire [NB-1:0] lu_valid,
    input  wire [NB*26-1:0] lu_burst,        // back half k's burst at [k*26 +: 26]
    input  wire [NB*18-1:0] lu_next,         // the DDR bank and row (burst[24:7]) of the lookup back half k has queued
    input  wire [NB-1:0] lu_more,            // behind that one, and whether it has one
    output wire [NB-1:0] lu_ready, lu_done,
    output wire [255:0] lu_data,
    // the DDR port
    output wire        tmu_en,
    output wire [28:0] tmu_addr,
    input  wire        tmu_rdy,
    input  wire        tmu_rd_valid,
    input  wire [255:0] tmu_rd_data,
    output wire [31:0] st_hits, st_misses
);
    // the part's own reset register: one cycle behind the input (kept: not merged with the other parts')
    (* keep = "true", max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    wire c_valid, c_ready, c_done, c_sel;
    tex_cache #(.SETS(TC_SETS), .HASH(TC_HASH), .PF(TC_PF), .DM(TC_DM), .MIX(TC_MIX), .DMN(TC_DMN), .B2B(TC_B2B), .NP(NB)) U_TC (.clk, .rst(rst_q), .inval(cache_inval),
        .lu_valid(c_valid), .lu_burst, .lu_sel(c_sel), .lu_ready(c_ready), .lu_done(c_done), .lu_data,
        .mig_en(tmu_en), .mig_addr(tmu_addr), .mig_rdy(tmu_rdy), .mig_rd_valid(tmu_rd_valid), .mig_rd_data(tmu_rd_data),
        .n_hit(st_hits), .n_miss(st_misses));
    generate if (NB == 1) begin : ONE
        assign c_valid = lu_valid[0]; assign c_sel = 1'b0;
        assign lu_ready[0] = c_ready; assign lu_done[0] = c_done;
    end else begin : TWO
        // One lookup per cycle: the only asker's, or with both asking the one whose turn it is.
        // ROW 0: the asker of the last lookup keeps the turn for up to RUN lookups in a row (RUN 1: they alternate).
        // ROW 1: by the DDR rows. The memory keeps one row open in each of its eight banks (a burst's bank is
        // burst[9:7], its row burst[24:10]), and a read of another row of a bank waits until that bank has closed its
        // row and opened the other. A miss reads the memory in lookup order, so the lookups taken say how the banks
        // stand: orow is the row each bank is left in, and a waiting lookup FITS when its bank stands in its row.
        // With both asking, the one that fits goes before the one that does not, for up to RUN lookups in a row;
        // when both fit or neither does, the other asker than the last goes. Two back halves on two textures, or on
        // two pixel rows of one texture, then read each row in runs; taken in turn, their lookups would have the
        // memory reopen a row for every read.
        // The select reads registers and the two valids only (the cache picks the burst and its set index by it):
        // fit is a register, worked out a cycle ahead for the lookup that is the head then — the head itself, or,
        // when the head is taken, the lookup queued behind it (lu_next) — against the rows as this cycle's lookup
        // leaves them. A head that was not queued a cycle ahead reads as not fitting in its first cycle.
        reg last, more; reg [3:0] cnt;                // the asker of the last lookup, the lookups it has had in a row,
                                                      // and whether that is fewer than RUN
        reg [1:0] fit = 2'b00;
        wire pick = (fit[0] ^ fit[1]) & (more | (fit[1] != last));
        wire sel = (lu_valid[0] & lu_valid[1]) ? (ROW ? (pick ? fit[1] : ~last) : (more ? last : ~last)) : lu_valid[1];
        wire [4:0] row_n = (sel == last) ? {1'b0, cnt} + 5'd1 : 5'd1;
        wire take = c_valid & c_ready;
        assign c_valid = lu_valid[0] | lu_valid[1];
        assign c_sel = sel;
        assign lu_ready = {c_ready & sel, c_ready & ~sel};
        if (ROW) begin : FIT
            (* ram_style = "distributed" *) reg [14:0] orow [0:7];
            initial for (int b = 0; b < 8; b++) orow[b] = '0;
            // each back half's head lookup and the one behind it: bank, row
            wire [2:0] hk [0:1], nk [0:1]; wire [14:0] hr [0:1], nr [0:1];
            // the head fits the rows as they stand; so does the lookup behind it; that one is in the head's bank, row
            wire [1:0] hs, ns, nxk, nxr;
            for (genvar g = 0; g < 2; g++) begin : H
                assign hk[g] = lu_burst[g*26+7 +: 3];  assign hr[g] = lu_burst[g*26+10 +: 15];
                assign nk[g] = lu_next[g*18 +: 3];     assign nr[g] = lu_next[g*18+3 +: 15];
                assign hs[g] = (orow[hk[g]] == hr[g]); assign ns[g] = (orow[nk[g]] == nr[g]);
                assign nxk[g] = (nk[g] == hk[g]);      assign nxr[g] = (nr[g] == hr[g]);
            end
            wire hxk = (hk[0] == hk[1]), hxr = (hr[0] == hr[1]);   // the two heads: one bank, one row
            // next cycle's head of back half g: its head taken now -> the lookup behind it, against the rows with the
            // head's bank in the head's row; else the head, against the rows with the other one's lookup taken
            always @(posedge clk) begin
                if (take) orow[hk[sel]] <= hr[sel];
                for (int g = 0; g < 2; g++)
                    fit[g] <= ~rst_q & ((take && sel == 1'(g)) ? (lu_more[g] & (nxk[g] ? nxr[g] : ns[g]))
                                                               : (lu_valid[g] & ((take & hxk) ? hxr : hs[g])));
            end
            // synthesis translate_off
            // fit is the head's row against its bank's (known: the head was queued a cycle ahead), else 0
            reg [1:0] known = 2'b00;
            always @(posedge clk) for (int g = 0; g < 2; g++) begin
                known[g] <= ~rst_q & ((take && sel == 1'(g)) ? lu_more[g] : lu_valid[g]);
                if (!rst_q && lu_valid[g] && fit[g] !== (known[g] & (orow[hk[g]] == hr[g])))
                    $fatal(1, "tmu_cache: back half %0d's lookup reads fit %b; its row against its bank's gives %b (known a cycle ahead: %b)",
                           g, fit[g], orow[hk[g]] == hr[g], known[g]);
            end
            // synthesis translate_on
        end
        // the askers of the lookups in flight, in lookup order (the cache holds 16 results and its stages: 32 is
        // room to spare). id_hd is the head asker, a register read a cycle ahead: a result comes no sooner than
        // four cycles after its lookup, so the entry it reads is written by then.
        (* ram_style = "distributed" *) reg idq [0:31];
        reg [4:0] id_h, id_t; reg id_hd;
        wire [4:0] id_n = c_done ? id_h + 5'd1 : id_h;
        assign lu_done = {c_done & id_hd, c_done & ~id_hd};
        always @(posedge clk) begin
            if (take) idq[id_t] <= sel;
            id_hd <= idq[id_n];
            if (rst_q) begin last <= 1'b1; more <= 1'b0; cnt <= 4'd0; id_h <= 5'd0; id_t <= 5'd0; end
            else begin
                if (take) begin
                    last <= sel; cnt <= row_n[4] ? 4'd15 : row_n[3:0];
                    more <= (RUN > 1) && (row_n < 5'(RUN));
                    id_t <= id_t + 5'd1;
                end
                id_h <= id_n;
            end
        end
        // synthesis translate_off
        initial if (NB != 2) $fatal(1, "tmu_cache: one or two back halves");
        always @(posedge clk) if (!rst_q && c_done && id_h == id_t) $fatal(1, "tmu_cache: a result with no lookup in flight");
        always @(posedge clk) if (!rst_q && take && (id_t + 5'd1) == id_h) $fatal(1, "tmu_cache: the asker queue overflows");
        // synthesis translate_on
    end endgenerate
endmodule
`default_nettype wire
