// ar_pkg — what the parts of board A's render side (a_render: ar_fetch, ar_walk, ar_cz, ar_out) share: the kinds of the
// visit queue's entries, the types of the output queue's, the two queues' depths.
`ifndef AR_PKG_SV
`define AR_PKG_SV
package ar_pkg;
    // the visit queue (allocated by the fetcher, taken by the walk): a band marker, a primitive, the frame's end
    localparam int VQ = 16;
    localparam [1:0] V_BAND = 2'd0, V_PRIM = 2'd1, V_END = 2'd2;
    // the output queue (the walk's items on their way to the stream): a BAND beat, a QUAD beat, a visit's entry (the two
    // reference beats and the TRI item's facts), FRAME_END
    localparam int OQD = 16;
    localparam [1:0] Q_BAND = 2'd0, Q_QUAD = 2'd1, Q_VIS = 2'd2, Q_FEND = 2'd3;
endpackage
`endif
