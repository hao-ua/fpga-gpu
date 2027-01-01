// es_snaps — counter snapshot, clk_sys side: every SNAP_CYCLES cycles the request toggles; when the wire side's
// acknowledge comes back the shadow copy is taken into cnt_snap. snap_age counts the cycles since the last
// completed snapshot.
`default_nettype none
module es_snaps #(
    parameter int SNAP_CYCLES = 100_000
)(
    input  wire        clk,
    input  wire        rst,
    input  wire        snap_ack,        // rxc: toggle
    input  wire [32*14-1:0] shadow,     // rxc: settled when the acknowledge has crossed
    output reg         snap_req = 0,
    output reg  [32*14-1:0] cnt_snap,
    output reg  [31:0] snap_age
);
    (* ASYNC_REG = "TRUE" *) reg [2:0] ack_s = 0;
    reg [31:0] st_t;
    reg        waiting;
    always @(posedge clk) begin
        ack_s <= {ack_s[1:0], snap_ack};
        if (rst) begin st_t <= 0; waiting <= 0; snap_age <= 0; cnt_snap <= 0; end
        else begin
            snap_age <= snap_age + 1;
            if (waiting) begin
                if (ack_s[2] != ack_s[1]) begin cnt_snap <= shadow; waiting <= 0; snap_age <= 0; end
            end else if (st_t >= SNAP_CYCLES - 1) begin
                st_t <= 0; snap_req <= ~snap_req; waiting <= 1'b1;
            end else st_t <= st_t + 1;
        end
    end
endmodule
`default_nettype wire
