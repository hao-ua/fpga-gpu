// ag_loader — the vertex program loader of board A's geometry stage (a part of a_geom): reads the program's 64-bit
// instructions from A's memory, four per burst (two words each, the low half first), and writes them into the vertex
// core's instruction memory in order from address 0. One burst outstanding.
// Ports, by neighbour:
//   the command port   g_ld_start (a strobe, taken when no load runs) with g_ld_addr (the word address of the first
//                      instruction) and g_ld_len (instructions); g_ld_done (a registered strobe: the last instruction
//                      is on the write port, or at once for a length of 0);
//   mem_arb            one read port: r_en (a level decoded from the state register, held until r_rdy), r_addr (a
//                      level, the register), r_valid with rd_data (a strobe with the burst's 256 bits);
//   a_vertex           the instruction write port iram_we / iram_waddr / iram_wdata (registered: a strobe with its
//                      address and data);
//   ag_ctl, ag_prof    ld_run (a level decoded from the state register: a load is in progress).
`default_nettype none
module ag_loader (
    input  wire        clk, rst,
    input  wire        g_ld_start,
    input  wire [28:0] g_ld_addr,
    input  wire [11:0] g_ld_len,
    output reg         g_ld_done,
    output wire        r_en,
    output wire [28:0] r_addr,
    input  wire        r_rdy, r_valid,
    input  wire [255:0] rd_data,
    output reg         iram_we,
    output reg  [11:0] iram_waddr,
    output reg  [63:0] iram_wdata,
    output wire        ld_run
);
    // the part's own reset register: one cycle behind the input
    reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;

    // ---- the program loader: one burst outstanding, 4 instructions per burst (two words each, the low half first)
    typedef enum logic [1:0] {L_IDLE, L_REQ, L_WAIT, L_WRITE} ld_t;
    ld_t ld_st;
    reg [28:0] ld_addr; reg [11:0] ld_left, ld_w; reg [255:0] ld_b; reg [1:0] ld_k;
    assign ld_run = (ld_st != L_IDLE);
    assign r_en = (ld_st == L_REQ); assign r_addr = ld_addr;
    always @(posedge clk) begin
        if (rst_q) begin ld_st <= L_IDLE; g_ld_done <= 1'b0; iram_we <= 1'b0; end
        else begin
            g_ld_done <= 1'b0; iram_we <= 1'b0;
            case (ld_st)
                L_IDLE: if (g_ld_start) begin ld_addr <= g_ld_addr; ld_left <= g_ld_len; ld_w <= 12'd0; ld_st <= (g_ld_len == 12'd0) ? L_IDLE : L_REQ; g_ld_done <= (g_ld_len == 12'd0); end
                L_REQ:  if (r_rdy) ld_st <= L_WAIT;
                L_WAIT: if (r_valid) begin ld_b <= rd_data; ld_k <= 2'd0; ld_addr <= ld_addr + 29'd8; ld_st <= L_WRITE; end
                L_WRITE: begin
                    iram_we <= 1'b1; iram_waddr <= ld_w; iram_wdata <= ld_b[ld_k*64 +: 64]; ld_w <= ld_w + 1'b1; ld_left <= ld_left - 1'b1;
                    if (ld_left == 12'd1) begin ld_st <= L_IDLE; g_ld_done <= 1'b1; end
                    else if (ld_k == 2'd3) ld_st <= L_REQ;
                    else ld_k <= ld_k + 1'b1;
                end
                default: ld_st <= L_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
