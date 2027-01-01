// lap_credit — link_a_port's registered credit: what B's command buffer (room) and render buffer (rs_room) can still
// take by A's counts, and "the credit sync is complete" (synced). All three are registers and lag sent, consumed and
// the sync state by one cycle. That is safe: a CMD packet has at least two words, so after a start the packer spends
// a cycle in its body state before the next start can use the room; a CREDIT with the current id only ever adds room;
// and the CREDIT answering a SYNC (which may lower it) sets consumed two cycles before synced rises.
// Ports: levels in, levels out.
`default_nettype none
module lap_credit (
    input  wire        clk, rst,
    input  wire [2:0]  ys,                      // credit sync state
    input  wire [31:0] sent, consumed,          // CMD words sent / reported taken by B
    input  wire [31:0] rs_sent, rs_consumed,    // render beats sent / reported taken by B
    output reg  [12:0] room,                    // CMD_BUF_WORDS - (sent - consumed)
    output reg  [11:0] rs_room,                 // RS_BUF_BEATS - (rs_sent - rs_consumed)
    output reg         synced
);
    import fb_pkg::*;
    import lap_pkg::*;
    always @(posedge clk) begin : credit_r
        reg [31:0] infl, rinfl;
        infl = sent - consumed; rinfl = rs_sent - rs_consumed;
        synced  <= !rst && ys == Y_OK;
        room    <= (infl > CMD_BUF_WORDS) ? 13'd0 : 13'(CMD_BUF_WORDS - infl);
        rs_room <= (rinfl > RS_BUF_BEATS) ? 12'd0 : 12'(RS_BUF_BEATS - rinfl);
    end
endmodule
`default_nettype wire
