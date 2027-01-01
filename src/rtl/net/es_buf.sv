// es_buf — a byte buffer written in one clock domain and read in the other (one-cycle read); the two sides are
// kept apart by the handshake of whoever uses it.
`default_nettype none
module es_buf #(
    parameter int AW = 11
)(
    input  wire          wclk,
    input  wire          we,
    input  wire [AW-1:0] wa,
    input  wire [7:0]    wd,
    input  wire          rclk,
    input  wire [AW-1:0] ra,
    output reg  [7:0]    rd
);
    (* ram_style = "block" *) reg [7:0] mem [0:(1<<AW)-1];
    always @(posedge wclk) if (we) mem[wa] <= wd;
    always @(posedge rclk) rd <= mem[ra];
endmodule
`default_nettype wire
