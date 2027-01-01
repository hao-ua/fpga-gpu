// br_peek — the render engine's depth-peek port: the ROP's one peek port (a pixel pair's stored depths) shared by the
// launch's exact early-depth test and the early queue's conservative one.
// A requester asks for one row of a quad per cycle (x_req with the pair's position, cell address, "from the preload
// bank" and its own tag {slot, row}); the launch's request goes first, the early queue's in the cycles it leaves free
// (e_gnt). The request is registered here (pk_*) and the ROP registers the read and then the depths, so a row's stored
// depths are on the ROP's pk_z three cycles after its grant: pd3_v then names the row (pd3_e: the early queue's, else
// the launch's; pd3_s / pd3_p: the requester's tag).
`default_nettype none
module br_peek import br_pkg::*; #(
    parameter int CELLS = 4096,
    localparam int RB_AW = $clog2(CELLS)
)(
    input  wire             clk, rst,
    // the launch's request (granted whenever asked)
    input  wire             l_req, l_next,
    input  wire [CW-1:0]    l_x, l_y,
    input  wire [RB_AW-1:0] l_addr,
    input  wire [3:0]       l_s,
    input  wire             l_p,
    // the early queue's request
    input  wire             e_req, e_next,
    input  wire [CW-1:0]    e_x, e_y,
    input  wire [RB_AW-1:0] e_addr,
    input  wire [3:0]       e_s,
    input  wire             e_p,
    output wire             e_gnt,
    // the ROP's peek port
    output reg              pk_en, pk_next,
    output reg  [CW-1:0]    pk_x, pk_y,
    output reg  [RB_AW-1:0] pk_addr,
    // the row whose depths are on the ROP's pk_z
    output reg              pd3_v, pd3_e,
    output reg  [3:0]       pd3_s,
    output reg              pd3_p
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg        pd1_v, pd2_v, pd1_e, pd2_e; reg [3:0] pd1_s, pd2_s; reg pd1_p, pd2_p;
    assign e_gnt = e_req && !l_req;
    always @(posedge clk) begin
        if (rst_q) begin pk_en <= 1'b0; pd1_v <= 1'b0; pd2_v <= 1'b0; pd3_v <= 1'b0; end
        else begin
            pk_en <= 1'b0; pd1_v <= 1'b0;
            if (l_req) begin
                pk_en <= 1'b1; pk_next <= l_next; pk_x <= l_x; pk_y <= l_y;
                pk_addr <= l_addr;
                pd1_v <= 1'b1; pd1_e <= 1'b0; pd1_s <= l_s; pd1_p <= l_p;
            end else if (e_req) begin
                pk_en <= 1'b1; pk_next <= e_next; pk_x <= e_x; pk_y <= e_y;
                pk_addr <= e_addr;
                pd1_v <= 1'b1; pd1_e <= 1'b1; pd1_s <= e_s; pd1_p <= e_p;
            end
            pd2_v <= pd1_v; pd2_e <= pd1_e; pd2_s <= pd1_s; pd2_p <= pd1_p;
            pd3_v <= pd2_v; pd3_e <= pd2_e; pd3_s <= pd2_s; pd3_p <= pd2_p;
        end
    end
endmodule
`default_nettype wire
