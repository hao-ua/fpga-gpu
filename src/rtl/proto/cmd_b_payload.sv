// cmd_b_payload — the command processor's payload streamer: a command's payload words (MEM_WRITE, WRITE_BUFFER,
// WRITE_IMAGE, SET_PALETTE, CURSOR SHAPE, DRAW_STATE's passed-through words, COPY_IMAGE's list pairs) from the command
// stream to the sink the controller selects, with the count of words still to deliver.
//   ld sets the count (the controller's decision to start a payload); clr_k restarts the palette / cursor index.
//   A word is taken (d_take) when the selected sink is ready, words remain and the command still has words; when the
//   command has ended early (got_last), the xfer_lin and img_write sinks get zero words instead (d_pad) and `dpad`
//   remembers it for the controller's ERR_LEN. DRAW_STATE's computed words (emit, emit_data) go out on the xfer_lin
//   sink too. dpad is cleared when a command starts (dpad_clr) and set by a padded word or by DRAW_STATE's held words
//   arriving after the command's end (dpad_set).
`default_nettype none
module cmd_b_payload (
    input  wire          clk, rst,
    // the count of payload words to deliver, the palette / cursor index restart
    input  wire          ld,
    input  wire [15:0]   ld_n,
    input  wire          clr_k,
    output wire          dleft_z,                    // no payload word left
    output reg           dpad,
    input  wire          dpad_clr, dpad_set,
    // the command stream
    input  wire          c_valid,
    input  wire [31:0]   c_data,
    input  wire          got_last,                   // the command's last word has been taken
    output wire          d_take, d_pad,
    // the sink in use (one at a time): xfer_lin write data (MEM_WRITE / WRITE_BUFFER, DRAW_STATE's passed words),
    // img_write data, the palette, the cursor shape, COPY_IMAGE's list pairs
    input  wire          sk_x, sk_iw, sk_pal, sk_cs, sk_cp,
    // DRAW_STATE: a computed word on the xfer_lin sink
    input  wire          emit,
    input  wire [31:0]   emit_data,
    // the first palette entry / cursor shape word
    input  wire [7:0]    pal_first,
    input  wire [15:0]   cs_first,
    // the sinks
    output wire          x_wd_valid,
    output wire [31:0]   x_wd_data,
    input  wire          x_wd_ready,
    output wire          iw_d_valid,
    output wire [31:0]   iw_d_data,
    input  wire          iw_d_ready,
    output wire          cs_wr,
    output wire [11:0]   cs_idx,
    output wire [31:0]   cs_data,
    input  wire          cs_ready,
    output reg           pm_we,
    output reg  [7:0]    pm_idx,
    output reg  [23:0]   pm_data
);
    reg rst_q = 1'b1;                                // the part's own reset register (rst = the processor's reset input)
    always @(posedge clk) rst_q <= rst;
    reg  [15:0] dleft;                               // payload words still to deliver
    reg  [15:0] dk;                                  // index of the next payload word (palette / cursor)
    wire        d_src = c_valid && !got_last;
    wire        d_sink_rdy = (sk_x && x_wd_ready) || (sk_iw && iw_d_ready) || sk_pal || (sk_cs && cs_ready) || sk_cp;
    assign dleft_z    = (dleft == 0);
    assign x_wd_valid = emit || (sk_x && dleft != 0 && (d_src || got_last));
    assign x_wd_data  = emit ? emit_data : got_last ? 32'h0 : c_data;
    assign iw_d_valid = sk_iw && dleft != 0 && (d_src || got_last);
    assign iw_d_data  = got_last ? 32'h0 : c_data;
    assign cs_wr      = sk_cs && dleft != 0 && d_src;
    assign cs_data    = c_data;
    assign cs_idx     = 12'(cs_first + dk);
    assign d_take     = d_sink_rdy && dleft != 0 && d_src;
    assign d_pad      = ((sk_x && x_wd_ready) || (sk_iw && iw_d_ready)) && dleft != 0 && got_last;
    always @(posedge clk) begin
        pm_we <= 1'b0;
        if (!rst_q) begin
            if (ld) dleft <= ld_n; else if (d_take || d_pad) dleft <= dleft - 16'd1;
            if (clr_k) dk <= 0; else if (d_take || d_pad) dk <= dk + 16'd1;
            if (dpad_clr) dpad <= 1'b0; else if (d_pad || dpad_set) dpad <= 1'b1;
            if (d_take && sk_pal) begin pm_we <= 1'b1; pm_idx <= 8'(pal_first + dk[7:0]); pm_data <= c_data[23:0]; end
        end
    end
endmodule
`default_nettype wire
