// vf_vref — the vertex feed's vertex cache and its reference stream.
//   The cache: 32 entries, direct-mapped by the index's low 5 bits, tag = the upper 27 bits; an entry holds the
//   vertex's reference {result slot, lane}. hit answers for vidx in the same cycle (read without a register).
//   In the cycle s_ptq is high the reference of vidx goes out (ref_valid with ref_slot / ref_lane, held until
//   ref_ready): the cached one on a hit; on a miss the forming warp's slot cs and its next lane, and the cache takes
//   the entry. dr_go (one cycle: a draw starts) empties the cache; nw_go (one cycle: slot ns is taken for the next
//   warp) drops every entry that points at ns.
//   Ports: vidx, cs, cl levels; s_ptq a level of one cycle per index; dr_go, nw_go one-cycle strobes; the reference
//   stream valid / ready.
`default_nettype none
module vf_vref #(
    parameter int NL = 16,
    parameter int NSLOT = 8
)(
    input  wire        clk, rst,
    input  wire        dr_go,
    input  wire        s_ptq,
    input  wire        nw_go,
    input  wire [$clog2(NSLOT)-1:0] ns,
    input  wire [31:0] vidx,
    input  wire [$clog2(NSLOT)-1:0] cs,
    input  wire [$clog2(NL+1)-1:0] cl,
    output wire        hit,
    // reference stream (one per index, in index order) to the assembler
    output reg         ref_valid,
    output reg  [$clog2(NSLOT)-1:0] ref_slot,
    output reg  [$clog2(NL)-1:0] ref_lane,
    input  wire        ref_ready
);
    localparam int SW = $clog2(NSLOT);
    localparam int LNW = $clog2(NL);
    (* keep = "true" *) reg rst_q = 1'b1;                      // the part's own copy
    always @(posedge clk) rst_q <= rst;
    reg  [31:0] pv; reg [26:0] ptag [0:31]; reg [SW-1:0] pslot [0:31]; reg [LNW-1:0] plane [0:31];
    assign hit = pv[vidx[4:0]] & (ptag[vidx[4:0]] == vidx[31:5]);
    always @(posedge clk) begin
        if (rst_q) begin
            ref_valid <= 1'b0;
            pv <= 32'd0;
        end else begin
            if (ref_valid & ref_ready) ref_valid <= 1'b0;
            if (dr_go) begin
                pv <= 32'd0;
            end
            // the reference (hit: the cached one; miss: the forming warp's next lane)
            if (s_ptq) begin
                ref_valid <= 1'b1; ref_slot <= hit ? pslot[vidx[4:0]] : cs; ref_lane <= hit ? plane[vidx[4:0]] : cl[LNW-1:0];
                pv[vidx[4:0]] <= 1'b1;                       // (a hit: it is set already)
            end
            if (nw_go) begin
                for (int k = 0; k < 32; k++) if (pslot[k] == ns) pv[k] <= 1'b0;
            end
        end
    end
    // the entry's fields a cycle later, from the reference that went out (a hit's are what the entry holds): the lookup is
    // not in front of their enables. vidx stands, and no lookup, draw start or slot change comes in that cycle
    reg ptq_q;
    always @(posedge clk) begin
        ptq_q <= s_ptq & ~rst_q;
        if (ptq_q) begin ptag[vidx[4:0]] <= vidx[31:5]; pslot[vidx[4:0]] <= ref_slot; plane[vidx[4:0]] <= ref_lane; end
    end
    // synthesis translate_off
    reg [31:0] vidx_q;
    always @(posedge clk) begin
        vidx_q <= vidx;
        if (!rst_q && ptq_q && (s_ptq || nw_go || dr_go || vidx != vidx_q)) $fatal(1, "vf_vref: the cycle after a lookup is not free");
    end
    // synthesis translate_on
    wire _unused = &{1'b0, cl};
endmodule
`default_nettype wire
