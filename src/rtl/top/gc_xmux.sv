// gc_xmux — the one-chip core's transfer engine (xfer_lin) shared by its two users: the dispatcher (a_*: the host's
// MEM_WRITE / MEM_READ / MEMTEST on the geometry side's memory) and the command processor (c_*: the same on the
// pixel side's, the buffers, the draw buckets). One transfer at a time; each user starts one only when the engine is
// idle and the other is not starting.
//   The command processor asks first (c_own, a level it holds for the whole command): while it does, the dispatcher
//   finds the engine not ready. A dispatcher command already on its way (a_cv) makes the command processor wait.
//   cur_c: the transfer in the engine is the command processor's. Each user sees the engine busy, and its data
//   streams and memory-test result, only for its own transfer.
//   a_cv / c_cv are one-cycle strobes beside registered command fields (the engine takes them in that cycle).
`default_nettype none
module gc_xmux (
    input  wire        clk, rst,
    // the dispatcher
    input  wire        a_cv,
    input  wire [1:0]  a_op, a_flags,
    input  wire [29:0] a_addr, a_len,
    input  wire [31:0] a_seed,
    output wire        a_crdy, a_busy,
    input  wire        a_wdv,
    input  wire [31:0] a_wdd,
    output wire        a_wdr,
    output wire        a_rdv,
    input  wire        a_rdr,
    output wire        a_mtd,
    // the command processor
    input  wire        c_own, c_cv,
    input  wire [1:0]  c_op, c_flags,
    input  wire [29:0] c_addr, c_len,
    input  wire [31:0] c_seed,
    output wire        c_crdy, c_busy,
    input  wire        c_wdv,
    input  wire [31:0] c_wdd,
    output wire        c_wdr,
    output wire        c_rdv,
    input  wire        c_rdr,
    output wire        c_mtd,
    // the engine
    output wire        x_cv,
    output wire [1:0]  x_op, x_flags,
    output wire [29:0] x_addr, x_len,
    output wire [31:0] x_seed,
    input  wire        x_crdy, x_busy,
    output wire        x_wdv,
    output wire [31:0] x_wdd,
    input  wire        x_wdr,
    input  wire        x_rdv,
    output wire        x_rdr,
    input  wire        x_mtd
);
    reg cur_c;
    always @(posedge clk) begin
        if (rst) cur_c <= 1'b0;
        else if (x_cv) cur_c <= c_cv;
    end
    assign a_crdy  = x_crdy && !c_own && !c_cv;
    assign c_crdy  = x_crdy && !a_cv;
    assign x_cv    = a_cv | c_cv;
    assign x_op    = c_cv ? c_op    : a_op;
    assign x_flags = c_cv ? c_flags : a_flags;
    assign x_addr  = c_cv ? c_addr  : a_addr;
    assign x_len   = c_cv ? c_len   : a_len;
    assign x_seed  = c_cv ? c_seed  : a_seed;
    assign a_busy  = x_busy && !cur_c;
    assign c_busy  = x_busy && cur_c;
    assign x_wdv   = cur_c ? c_wdv : a_wdv;
    assign x_wdd   = cur_c ? c_wdd : a_wdd;
    assign a_wdr   = x_wdr && !cur_c;
    assign c_wdr   = x_wdr && cur_c;
    assign a_rdv   = x_rdv && !cur_c;
    assign c_rdv   = x_rdv && cur_c;
    assign x_rdr   = cur_c ? c_rdr : a_rdr;
    assign a_mtd   = x_mtd && !cur_c;
    assign c_mtd   = x_mtd && cur_c;
    // synthesis translate_off
    always @(posedge clk) if (!rst) begin
        if (a_cv && c_cv) $fatal(1, "gc_xmux: both users start a transfer");
        if (x_cv && !x_crdy) $fatal(1, "gc_xmux: a transfer started while the engine is busy");
    end
    // synthesis translate_on
endmodule
`default_nettype wire
