// da_fwd — board A's dispatcher, the forward stream: composes the link CMD packet of the command being forwarded to
// board B as a word stream for link_a_port (valid / ready, f_len = the packet's payload words on every word, f_last on
// the last). Payload word fw_i: 0 = {sub-message index, type, body bytes}, 1 = seq, 2 .. 1 + fi = the fields already
// read, then the entry reader's remaining body words (fw_body: the stream is in that part; the reader then steps its
// word on f_ready). Combinational: the sequencer keeps the word index and the length (fw_i, fw_len) and its phase
// (s_fwd); no state, no reset. fw_end: the packet's last word is taken this cycle.
`default_nettype none
module da_fwd (
    input  wire          s_fwd,
    input  wire [15:0]   fw_i, fw_len,
    // the command and the body word stream
    input  wire [7:0]    sub_idx, mtype,
    input  wire [15:0]   blen,
    input  wire [31:0]   mseq,
    input  wire [3:0]    fi,
    input  wire [479:0]  fld,
    input  wire [31:0]   wcur,
    input  wire          bvalid,
    input  wire          w_nz,                      // body words left
    output wire          fw_body,
    // board link: CMD word stream to link_a_port
    output wire          f_valid,
    output wire [31:0]   f_data,
    output wire [15:0]   f_len,
    output wire          f_last,
    input  wire          f_ready,
    output wire          fw_end
);
    wire [31:0]  f [0:14];                          // the command's fixed fields
    generate for (genvar gk = 0; gk < 15; gk = gk + 1) begin : FI
        assign f[gk] = fld[gk*32 +: 32];
    end endgenerate

    assign fw_body  = (fw_i >= 16'd2 + {12'h0, fi});
    assign f_valid  = s_fwd && (!fw_body || (bvalid && w_nz));
    assign f_data   = (fw_i == 16'd0) ? {sub_idx, mtype, blen} : (fw_i == 16'd1) ? mseq :
                      !fw_body ? f[fw_i[3:0] - 4'd2] : wcur;
    assign f_len    = fw_len;
    assign f_last   = (fw_i == fw_len - 16'd1);
    assign fw_end   = s_fwd && f_valid && f_ready && f_last;
endmodule
`default_nettype wire
