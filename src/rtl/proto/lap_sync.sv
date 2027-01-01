// lap_sync — link_a_port's credit sync: after reset and whenever B reports a restart, first a flush SYNC (id 0),
// answered by a CREDIT with id 0 once every CREDIT B sent before it has arrived; then SYNC k (1..127), answered by the
// CREDIT with id k, whose count B has re-based on A's count. The dispatcher's resync asks for a SYNC k from the
// synchronised state.
// Ports:
//   sync_start   one cycle from the packer: a SYNC packet starts now (the flush while ys = Y_FLUSH, id next_id while
//                ys = Y_SYNC); a restart reported in the same cycle wins
//   y_zero / y_restart / y_ack   one cycle each from the receiver: CREDIT with id 0 / "restarted" / the current id
//   resync       one cycle from the dispatcher
//   ys, sync_id, next_id   levels: the state, the id of the last SYNC k sent (0: none since reset), the next id
`default_nettype none
module lap_sync (
    input  wire        clk, rst,
    input  wire        sync_start,
    input  wire        y_zero, y_restart, y_ack,
    input  wire        resync,
    output reg  [2:0]  ys,
    output reg  [6:0]  sync_id,
    output wire [6:0]  next_id
);
    import lap_pkg::*;
    assign next_id = (sync_id == 7'd127) ? 7'd1 : sync_id + 7'd1;
    always @(posedge clk) begin
        if (rst) begin
            ys <= Y_FLUSH; sync_id <= 7'd0;
        end else begin
            if (sync_start) begin
                if (ys == Y_SYNC) begin sync_id <= next_id; ys <= Y_SYNC_W; end else ys <= Y_FLUSH_W;
            end
            // credit sync events (after the packer's: a restart wins over a SYNC sent in this cycle). A CREDIT with id 0
            // after the flush is one B sent before it took our SYNC k (it was still emptying its buffer): ignored
            if (y_restart && ys != Y_FLUSH && ys != Y_FLUSH_W) ys <= Y_FLUSH;
            else if (resync && ys == Y_OK) ys <= Y_SYNC;          // the dispatcher gives a frame up for good
            else case (ys)
                Y_FLUSH_W: if (y_zero) ys <= Y_SYNC;
                Y_SYNC_W:  if (y_ack)  ys <= Y_OK;
                Y_OK:      if (y_zero) ys <= Y_FLUSH;  // B's id is 0 again: it restarted
                default: ;
            endcase
        end
    end
endmodule
`default_nettype wire
