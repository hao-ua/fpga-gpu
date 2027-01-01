// br_collect — the render engine's collector: quad_setup's 4 pixel results per quad -> one quad FIFO entry.
// quad_setup returns a quad's pixels in issue order (o_valid, o_tag = the pixel); with the last one the entry is
// pushed into the launch's quad FIFO (qf_push, the qf_* fields in the same cycle) together with the quad's info
// from the issuer's ring (read at qi_rp).
//   qs_infl: the quads inside quad_setup (q_take: one more goes in).
//   ev_qso (strobe, registered): a quad of quad_setup slot ev_qso_qs left quad_setup.
`default_nettype none
module br_collect import br_pkg::*; #(
    parameter int NTS = 16,
    localparam int TSW = $clog2(NTS)
)(
    input  wire           clk, rst,
    // quad_setup's results
    input  wire           o_valid,
    input  wire [1:0]     o_tag,
    input  wire [W-1:0]   o_fw, o_l1, o_l2, o_fcx, o_fcy, o_fcz, o_mu1, o_mu2,
    input  wire [23:0]    o_d24,
    // the issuer (br_early)
    input  wire           q_take,
    output reg  [3:0]     qi_rp,
    input  wire [11:0]    qi_qx_r, qi_qy_r,
    input  wire [3:0]     qi_cov_r,
    input  wire [TSW-1:0] qi_ts_r,
    input  wire [1:0]     qi_qs_r,
    input  wire           qi_front_r, qi_bank_r,
    input  wire [1:0]     qi_slot_r,
    input  wire           qi_er_r,
    output reg  [4:0]     qs_infl,
    // the quad FIFO's write (br_launch)
    output wire           qf_push,
    output wire [95:0]    qf_fc_w,               // gl_FragCoord.xy {y + 1.5, y + 0.5, x + 1.5, x + 0.5}
    output wire [11:0]    qf_qx_w, qf_qy_w,
    output wire [3:0]     qf_cov_w,
    output wire [TSW-1:0] qf_ts_w,
    output wire           qf_front_w, qf_bank_w,
    output wire [1:0]     qf_slot_w,
    output wire           qf_er_w,
    output wire [191:0]   qf_pc_w,               // gl_PointCoord rows: the mus per pixel
    output wire [95:0]    qf_d24_w, qf_fz_w, qf_fw_w,
    output wire [191:0]   qf_lam_w,
    output reg            ev_qso,
    output reg  [1:0]     ev_qso_qs
);
    (* max_fanout = 64 *) reg rst_q = 1'b1;
    always @(posedge clk) rst_q <= rst;
    reg [95:0] cl_d24, cl_fz, cl_fw; reg [191:0] cl_lam, cl_pc; reg [71:0] cl_fc;
    assign qf_push    = o_valid && (o_tag == 2'd3);
    assign qf_fc_w    = {o_fcy, cl_fc[47:24], cl_fc[71:48], cl_fc[23:0]};   // pixel 3: y + 1.5
    assign qf_qx_w    = qi_qx_r; assign qf_qy_w = qi_qy_r; assign qf_cov_w = qi_cov_r;
    assign qf_ts_w    = qi_ts_r; assign qf_front_w = qi_front_r; assign qf_bank_w = qi_bank_r;
    assign qf_slot_w  = qi_slot_r; assign qf_er_w = qi_er_r;
    assign qf_pc_w    = {o_mu2, o_mu1, cl_pc[143:0]};
    assign qf_d24_w   = {o_d24, cl_d24[71:0]}; assign qf_fz_w = {o_fcz, cl_fz[71:0]};
    assign qf_fw_w    = {o_fw, cl_fw[71:0]};   assign qf_lam_w = {o_l2, o_l1, cl_lam[143:0]};
    always @(posedge clk) begin
        if (rst_q) begin qi_rp <= 4'd0; ev_qso <= 1'b0; qs_infl <= 5'd0; end
        else begin
            ev_qso <= 1'b0;
            qs_infl <= qs_infl + 5'(q_take) - 5'(o_valid && o_tag == 2'd3);
            if (o_valid) begin
                cl_d24[o_tag*24 +: 24] <= o_d24; cl_fz[o_tag*24 +: 24] <= o_fcz; cl_fw[o_tag*24 +: 24] <= o_fw;
                cl_lam[o_tag*48 +: 48] <= {o_l2, o_l1}; cl_pc[o_tag*48 +: 48] <= {o_mu2, o_mu1};
                if (o_tag == 2'd0) cl_fc[47:0] <= {o_fcy, o_fcx};          // pixel 0: x + 0.5, y + 0.5
                if (o_tag == 2'd1) cl_fc[71:48] <= o_fcx;                   // pixel 1: x + 1.5
                if (o_tag == 2'd3) begin
                    qi_rp <= qi_rp + 4'd1;
                    ev_qso <= 1'b1; ev_qso_qs <= qi_qs_r;
                end
            end
        end
    end
endmodule
`default_nettype wire
