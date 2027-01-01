// ix_pkg — what the parts of img_xfer share: the operation and transfer-format codes and the pixel conversions.
// Storage format codes: 0 RGBA8 (word 0xRRGGBBAA), 1 RGB565 ({R5, G6, B5}), 2 P8 (raw values only).
package ix_pkg;
    localparam [1:0] OP_COPY = 2'd0, OP_FILL = 2'd1, OP_READ = 2'd2;
    localparam [7:0] TF_RAW = 8'h00, TF_RGBA = 8'h01, TF_BGRA = 8'h02, TF_BGRX = 8'h03, TF_565 = 8'h04,
                     TF_RGB = 8'h0A, TF_BGR = 8'h0B;

    // exact 5 / 6 -> 8 bit expansion: round(c * 255 / 31), round(c * 255 / 63) (ES 2.0 §4.3.1; no ties exist)
    localparam logic [7:0] E5 [0:31] = '{8'd0, 8'd8, 8'd16, 8'd25, 8'd33, 8'd41, 8'd49, 8'd58, 8'd66, 8'd74, 8'd82,
        8'd90, 8'd99, 8'd107, 8'd115, 8'd123, 8'd132, 8'd140, 8'd148, 8'd156, 8'd165, 8'd173, 8'd181, 8'd189, 8'd197,
        8'd206, 8'd214, 8'd222, 8'd230, 8'd239, 8'd247, 8'd255};
    localparam logic [7:0] E6 [0:63] = '{8'd0, 8'd4, 8'd8, 8'd12, 8'd16, 8'd20, 8'd24, 8'd28, 8'd32, 8'd36, 8'd40,
        8'd45, 8'd49, 8'd53, 8'd57, 8'd61, 8'd65, 8'd69, 8'd73, 8'd77, 8'd81, 8'd85, 8'd89, 8'd93, 8'd97, 8'd101,
        8'd105, 8'd109, 8'd113, 8'd117, 8'd121, 8'd125, 8'd130, 8'd134, 8'd138, 8'd142, 8'd146, 8'd150, 8'd154, 8'd158,
        8'd162, 8'd166, 8'd170, 8'd174, 8'd178, 8'd182, 8'd186, 8'd190, 8'd194, 8'd198, 8'd202, 8'd206, 8'd210, 8'd215,
        8'd219, 8'd223, 8'd227, 8'd231, 8'd235, 8'd239, 8'd243, 8'd247, 8'd251, 8'd255};
    // 8 -> 5 / 6 bits, round to nearest (Blinn's exact division, as img_write)
    function automatic [4:0] r5(input [7:0] v);
        reg [13:0] t;
        t = ({1'b0, v, 5'b0} - {6'b0, v}) + 14'd128; r5 = 5'((t + (t >> 8)) >> 8);
    endfunction
    function automatic [5:0] r6(input [7:0] v);
        reg [14:0] t;
        t = ({1'b0, v, 6'b0} - {7'b0, v}) + 15'd128; r6 = 6'((t + (t >> 8)) >> 8);
    endfunction
    function automatic [1:0] bl_of(input [1:0] f);           // log2 bytes per pixel
        bl_of = (f == 2'd0) ? 2'd2 : (f == 2'd1) ? 2'd1 : 2'd0;
    endfunction
    // stored value -> {r, g, b, a}
    function automatic [31:0] st_rgba(input [1:0] f, input [31:0] v);
        st_rgba = (f == 2'd1) ? {E5[v[15:11]], E6[v[10:5]], E5[v[4:0]], 8'hFF} : v;
    endfunction
    // {r, g, b, a} -> stored value (RGBA8 / RGB565)
    function automatic [31:0] rgba_st(input [1:0] f, input [31:0] c);
        rgba_st = (f == 2'd1) ? {16'h0, r5(c[31:24]), r6(c[23:16]), r5(c[15:8])} : c;
    endfunction
    // transfer bytes (byte 0 in [7:0]) -> {r, g, b, a}
    function automatic [31:0] tf_rgba(input [7:0] tf, input [31:0] b);
        case (tf)
            TF_RGBA: tf_rgba = {b[7:0], b[15:8], b[23:16], b[31:24]};
            TF_BGRA: tf_rgba = {b[23:16], b[15:8], b[7:0], b[31:24]};
            TF_BGRX: tf_rgba = {b[23:16], b[15:8], b[7:0], 8'hFF};
            TF_RGB:  tf_rgba = {b[7:0], b[15:8], b[23:16], 8'hFF};
            TF_BGR:  tf_rgba = {b[23:16], b[15:8], b[7:0], 8'hFF};
            default: tf_rgba = {E5[b[15:11]], E6[b[10:5]], E5[b[4:0]], 8'hFF};    // TF_565
        endcase
    endfunction
    // {r, g, b, a} (and the raw value for RAW) -> transfer bytes
    function automatic [31:0] rgba_tf(input [7:0] tf, input [31:0] c, input [31:0] raw);
        case (tf)
            TF_RAW:  rgba_tf = raw;
            TF_RGBA: rgba_tf = {c[7:0], c[15:8], c[23:16], c[31:24]};
            TF_BGRA: rgba_tf = {c[7:0], c[31:24], c[23:16], c[15:8]};
            TF_BGRX: rgba_tf = {8'hFF, c[31:24], c[23:16], c[15:8]};
            TF_RGB:  rgba_tf = {8'h00, c[15:8], c[23:16], c[31:24]};
            TF_BGR:  rgba_tf = {8'h00, c[31:24], c[23:16], c[15:8]};
            default: rgba_tf = {16'h0, r5(c[31:24]), r6(c[23:16]), r5(c[15:8])};   // TF_565
        endcase
    endfunction
endpackage
