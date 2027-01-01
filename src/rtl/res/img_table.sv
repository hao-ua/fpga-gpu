// img_table — image descriptor table of board B: 1024 entries of
// img_pkg::img_desc_t (128 bits) in block RAM.
// Validity: a GENERATION TAG stored with the entry instead of 1 024 valid flip-flops and their 1 024:1 read muxes
// (as in buf_table). `gen` counts the resets (initialised at configuration, +1 per reset edge, never 0); an entry is
// valid when its stored tag equals the current generation and its valid bit is set, so a reset invalidates the whole
// table at once without clearing the RAM (the RAM powers up as 0 = tag 0, never current). A stale entry becomes
// visible again only after 4 095 further resets with that index never rewritten.
// Two independent read ports (the memory is kept twice, every write goes to both copies): port 0 for the bring-up
// harness, one cycle of latency, its rvalid the tag compare on the registered RAM output; port 1 for the command
// processor, two cycles of latency, descriptor and rvalid2 registered.
`default_nettype none
module img_table
    import img_pkg::*;
(
    input  wire        clk, rst,
    input  wire        we,
    input  wire [9:0]  widx,
    input  wire        wvalid,
    input  img_desc_t  wdesc,
    input  wire [9:0]  ridx,
    output wire        rvalid,
    output img_desc_t  rdesc,
    input  wire [9:0]  ridx2,
    output reg         rvalid2,
    output img_desc_t  rdesc2
);
    reg  [11:0] gen = 12'd1;                        // the current generation (configuration value 1, counts resets)
    reg         rst_d = 1'b0;
    always @(posedge clk) begin
        rst_d <= rst;
        if (rst & ~rst_d) gen <= (gen == 12'hFFF) ? 12'd1 : gen + 12'd1;
    end
    // An entry is 108 bits = three 36-bit block RAM columns: the descriptor without what never carries anything — the
    // reserved bits and the base's five low bits (an image is 32-byte aligned). They read 0.
    localparam int EW = 12 + 1 + 95;
    (* ram_style = "block" *) reg [EW-1:0] mem  [0:1023];   // {tag[11:0], valid, descriptor[99:5]}
    (* ram_style = "block" *) reg [EW-1:0] mem2 [0:1023];
    // the configuration value (tag 0 = never current); X in xsim otherwise
    initial for (int i = 0; i < 1024; i++) begin mem[i] = '0; mem2[i] = '0; end
    // the write is registered here first (the writers sit across the die): a write lands one cycle later — every
    // writer reads back no earlier than two cycles after its write (fb_cmd_b: a command's write, then the next
    // command's header; b_bringup: JTAG-paced). A write that lands in the cycle a reset begins carries the generation
    // that ends there, so the reset invalidates it too.
    reg we_r; reg [9:0] widx_r; reg wvalid_r; img_desc_t wdesc_r;
    always @(posedge clk) begin we_r <= we & ~rst; widx_r <= widx; wvalid_r <= wvalid; wdesc_r <= wdesc; end
    wire [EW-1:0] wword = {gen, wvalid_r, wdesc_r[99:5]};
    // synthesis translate_off
    always @(posedge clk) if (we_r && wvalid_r && (wdesc_r[127:100] != '0 || wdesc_r[4:0] != '0))
        $fatal(1, "img_table: image %0d with reserved bits or a base off 32 bytes: %h", widx_r, wdesc_r);
    // synthesis translate_on
    reg  [11:0] rtag; reg rv; reg [94:0] rd1;
    assign rdesc = {28'h0, rd1, 5'h0};
    always @(posedge clk) begin
        if (we_r) mem[widx_r] <= wword;
        {rtag, rv, rd1} <= mem[ridx];
    end
    assign rvalid = rv & (rtag == gen) & ~rst;
    // port 1 (the command processor) has the block RAM's output register as well (timing: else the RAM's 2.1 ns
    // clock-to-out sits in front of fb_cmd_b's checks): the descriptor arrives one cycle later, which every read of
    // fb_cmd_b already allows for (set ridx2, one wait state, use); the tag compare sits between the two registers
    reg [94:0] rd2_q, rd2; reg [11:0] rtag2_q; reg rv2_q;
    assign rdesc2 = {28'h0, rd2, 5'h0};
    always @(posedge clk) begin
        if (we_r) mem2[widx_r] <= wword;
        {rtag2_q, rv2_q, rd2_q} <= mem2[ridx2];
        rd2     <= rd2_q;
        rvalid2 <= rv2_q & (rtag2_q == gen) & ~rst;
    end
endmodule
`default_nettype wire
