// tb_cmd_b_img — board B's command processor (fb_cmd_b) with the image table and stand-ins for the image engines:
// the pixel-range rules of WRITE_IMAGE and READ_IMAGE and the pair rules of COPY_IMAGE's list, directed at the limits
// and at random, with idle cycles in the command stream and stalls in the stand-ins; images the table does not hold
// (never created, destroyed, lost with a reset). Every command is followed by a FENCE; the bench works out from the
// rule what the command must do — an EV_ERROR with its code and detail, or the jobs handed to the engines, field by
// field — and compares.
//   +SEED_<n>   the random sequence
// With the define XJOB_REF a second copy of the jobs part (module cb_xjob_ref, a file cb_xjob_ref.sv in the run
// directory) runs on the part's inputs: every other output must match in every cycle, the verdicts wi4_rng, ri4_rng
// and cl_bad in the cycles the sequencer reads them.
`timescale 1ns/1ps
`ifdef XJOB_REF
`include "cb_xjob_ref.sv"
`endif
module tb_cmd_b_img;
    import fb_pkg::*;
    import img_pkg::*;
    import cb_pkg::*;

    logic clk = 1'b0; always #5 clk = ~clk;
    logic rst = 1'b1;
    integer rseed = 1;
    function automatic int unsigned rnd(input int unsigned n);          // 0 .. n - 1
        int unsigned v; v = $random(rseed); return v % n;
    endfunction
    int errors = 0;
    task automatic fail(input string s);
        errors++;
        if (errors <= 40) $display("FAIL @%0t: %s", $time, s);
    endtask
    int gap = 0, stall = 0;                         // percent: an idle cycle before a command word / a stand-in not ready

    // ---------------- the processor, the image table ----------------
    logic        c_valid = 1'b0, c_first = 1'b0, c_last = 1'b0; logic [31:0] c_data = '0; wire c_ready;
    wire         e_valid; wire [159:0] e_data; logic e_ready = 1'b1;
    wire         r_req, r_valid; wire [15:0] r_words; wire [31:0] r_data;
    wire [9:0]   it_ridx, it_widx; wire it_rvalid, it_we, it_wvalid; img_desc_t it_rdesc, it_wdesc;
    wire         iw_cmd_valid; logic iw_cmd_ready = 1'b1; wire [29:0] iw_row; wire [15:0] iw_pitch;
    wire [12:0]  iw_x, iw_w, iw_i0; wire [23:0] iw_npix; wire [7:0] iw_tfmt;
    wire         iw_d_valid; logic iw_d_ready = 1'b1; int iw_busy_n = 0;
    wire         xf_cmd_valid; logic xf_cmd_ready = 1'b0; int xf_busy_n = 0;
    wire [1:0]   xf_op; wire [29:0] xf_s_row0, xf_d_row0;
    wire [12:0]  xf_s_x, xf_s_y, xf_s_w, xf_s_h, xf_d_x, xf_d_y, xf_d_w, xf_d_h, xf_j0, xf_i0; wire [23:0] xf_npix;
    wire         xo_ready; logic [31:0] xo_cnt = '0;

    fb_cmd_b dut (.clk(clk), .rst(rst),
        .c_valid(c_valid), .c_data(c_data), .c_first(c_first), .c_last(c_last), .c_ready(c_ready),
        .c_old(1'b0), .sync_wipe(1'b0),
        .e_valid(e_valid), .e_data(e_data), .e_ready(e_ready),
        .r_req(r_req), .r_words(r_words), .r_valid(r_valid), .r_data(r_data), .r_ready(1'b1),
        .it_ridx(it_ridx), .it_rvalid(it_rvalid), .it_rdesc(it_rdesc),
        .it_we(it_we), .it_widx(it_widx), .it_wvalid(it_wvalid), .it_wdesc(it_wdesc),
        .h_active(1'b0), .x_own(), .x_cmd_valid(), .x_op(), .x_addr(), .x_len(), .x_seed(), .x_flags(),
        .x_cmd_ready(1'b1), .x_busy(1'b0), .x_wd_valid(), .x_wd_data(), .x_wd_ready(1'b1),
        .x_rd_valid(1'b0), .x_rd_data(32'h0), .x_rd_ready(), .x_mt_done(1'b0), .x_mt_errors(32'h0), .x_mt_first_bad(30'h0),
        .iw_cmd_valid(iw_cmd_valid), .iw_cmd_ready(iw_cmd_ready), .iw_row(iw_row), .iw_pitch(iw_pitch), .iw_x(iw_x),
        .iw_w(iw_w), .iw_i0(iw_i0), .iw_npix(iw_npix), .iw_tfmt(iw_tfmt), .iw_sf(),
        .iw_d_valid(iw_d_valid), .iw_d_data(), .iw_d_ready(iw_d_ready), .iw_busy(iw_busy_n != 0),
        .xf_cmd_valid(xf_cmd_valid), .xf_cmd_ready(xf_cmd_ready), .xf_op(xf_op), .xf_s_fmt(), .xf_d_fmt(),
        .xf_s_row0(xf_s_row0), .xf_d_row0(xf_d_row0), .xf_s_pitch(), .xf_d_pitch(),
        .xf_s_x(xf_s_x), .xf_s_y(xf_s_y), .xf_s_w(xf_s_w), .xf_s_h(xf_s_h),
        .xf_d_x(xf_d_x), .xf_d_y(xf_d_y), .xf_d_w(xf_d_w), .xf_d_h(xf_d_h),
        .xf_hq(), .xf_hu0(), .xf_vq(), .xf_vu0(), .xf_hr2(), .xf_ha0(), .xf_vr2(), .xf_va0(),
        .xf_mir_x(), .xf_mir_y(), .xf_bottom_up(), .xf_key(), .xf_rmw(), .xf_key_lo(), .xf_key_hi(), .xf_value(),
        .xf_mask(), .xf_tfmt(), .xf_j0(xf_j0), .xf_i0(xf_i0), .xf_npix(xf_npix),
        .xf_alpha1(), .xf_swz(), .xf_wrap(), .xf_swz_sel(), .xf_px(), .xf_py(),
        .xf_busy(xf_busy_n != 0), .xo_valid(1'b1), .xo_data(xo_cnt), .xo_ready(xo_ready),
        .set_mode(), .set_mode_id(), .mode_busy(1'b0), .mode_done(1'b0), .mode_ok(1'b0), .video_on(1'b0), .frames(32'h0),
        .pres_valid(), .pres_base(), .pres_pitch(), .pres_w(), .pres_h(), .pres_fmt(), .pres_origin(), .pres_now(),
        .pres_tag(), .pres_done(1'b0), .cur_tag(32'h0),
        .pm_we(), .pm_idx(), .pm_data(), .pal_pub(), .pal_busy(1'b0),
        .cur_cmd(), .cur_op(), .cur_mode(), .cur_take(), .cur_setpos(), .cur_hx(), .cur_hy(), .cur_x(), .cur_y(),
        .cs_wr(), .cs_idx(), .cs_data(), .cs_ready(1'b1),
        .rd_go(), .rd_discard(), .rd_rt_base(), .rd_rt_bpl(), .rd_rt_width(), .rd_rt_height(), .rd_clear_c16(),
        .rd_clear_dither(), .rd_clear_en(), .rd_clear_sc(), .rd_clear_cmask(), .rd_clear_x0(), .rd_clear_y0(),
        .rd_clear_x1(), .rd_clear_y1(), .rd_clear_depth(), .rd_clear_stencil(), .rd_rt_fmt(), .rd_depth16(),
        .rd_ds_en(), .rd_ds_base(), .rd_ds_bpl(), .rd_clear_depth_en(), .rd_clear_stencil_en(), .rd_clear_smask(),
        .rd_done(1'b0), .rd_frame_err(1'b0),
        .c_cmds(), .c_errs(), .c_images(), .c_draws(), .busy());

    img_table u_it (.clk(clk), .rst(rst), .we(it_we), .widx(it_widx), .wvalid(it_wvalid), .wdesc(it_wdesc),
        .ridx(10'h0), .rvalid(), .rdesc(), .ridx2(it_ridx), .rvalid2(it_rvalid), .rdesc2(it_rdesc));

    // ---------------- the stand-ins and the monitors ----------------
    typedef struct { bit [31:0] seq; bit [7:0] code; bit [31:0] a0, a1, a2; } ev_t;
    typedef struct { bit [29:0] row; bit [15:0] pitch; bit [12:0] x, w, i0; bit [23:0] npix; bit [7:0] tfmt; } iwj_t;
    typedef struct { bit [1:0] op; bit [29:0] s_row0, d_row0; bit [12:0] sx, sy, sw, sh, dx, dy, dw, dh, j0, i0;
                     bit [23:0] npix; } xfj_t;
    typedef struct { bit [31:0] seq, tag, off; int n; } rdp_t;
    ev_t  evq [$];
    iwj_t iwq [$];
    xfj_t xfq [$];
    rdp_t rdq [$];
    int   iwd_n = 0;                                // payload words the write engine's data port has taken
    int   rd_idx = 0; rdp_t rd_cur;
    always @(posedge clk) begin
        e_ready      <= rnd(100) >= stall;
        iw_d_ready   <= rnd(100) >= stall;
        iw_cmd_ready <= rnd(100) >= stall;
        if (e_valid && e_ready)
            evq.push_back('{seq: e_data[31:0], code: e_data[39:32], a0: e_data[95:64], a1: e_data[127:96], a2: e_data[159:128]});
        // the write engine: a command (one cycle), then busy for a while
        if (iw_cmd_valid) begin
            iwq.push_back('{row: iw_row, pitch: iw_pitch, x: iw_x, w: iw_w, i0: iw_i0, npix: iw_npix, tfmt: iw_tfmt});
            iw_busy_n <= rnd(8);
        end else if (iw_busy_n != 0) iw_busy_n <= iw_busy_n - 1;
        if (iw_d_valid && iw_d_ready) iwd_n <= iwd_n + 1;
        // the copy engine: takes the waiting job when it is idle, then busy for a while
        xf_cmd_ready <= (xf_busy_n == 0) && !(xf_cmd_valid && xf_cmd_ready) && rnd(100) >= stall;
        if (xf_cmd_valid && xf_cmd_ready) begin
            xfq.push_back('{op: xf_op, s_row0: xf_s_row0, d_row0: xf_d_row0, sx: xf_s_x, sy: xf_s_y, sw: xf_s_w, sh: xf_s_h,
                            dx: xf_d_x, dy: xf_d_y, dw: xf_d_w, dh: xf_d_h, j0: xf_j0, i0: xf_i0, npix: xf_npix});
            xf_busy_n <= rnd(10);
        end else if (xf_busy_n != 0) xf_busy_n <= xf_busy_n - 1;
        if (xo_ready) xo_cnt <= xo_cnt + 32'd1;
        // READ_DATA packets: {seq, tag, offset, bytes, data}
        if (!r_req) rd_idx <= 0;
        else if (r_valid) begin
            case (rd_idx)
                0: rd_cur.seq = r_data;
                1: rd_cur.tag = r_data;
                2: rd_cur.off = r_data;
                3: begin rd_cur.n = r_data[15:0]; rdq.push_back(rd_cur); end
                default: ;
            endcase
            rd_idx <= rd_idx + 1;
        end
    end

`ifdef XJOB_REF
    // ---------------- the reference copy of the jobs part on the part's inputs ----------------
    cb_xjob_ref u_ref (.clk(clk), .rst(rst),
        .wi3(dut.u_xj.wi3), .wi4(dut.u_xj.wi4), .wi5(dut.u_xj.wi5), .wi6(dut.u_xj.wi6), .wi7(dut.u_xj.wi7),
        .ri3(dut.u_xj.ri3), .ri4(dut.u_xj.ri4), .ri5(dut.u_xj.ri5), .fi4(dut.u_xj.fi4),
        .cp2(dut.u_xj.cp2), .cp3_fast(dut.u_xj.cp3_fast), .cp3_div(dut.u_xj.cp3_div), .cp4(dut.u_xj.cp4),
        .cp5(dut.u_xj.cp5), .cp6(dut.u_xj.cp6), .cp7(dut.u_xj.cp7), .cp9(dut.u_xj.cp9),
        .rc_ld_ri(dut.u_xj.rc_ld_ri), .blen(dut.u_xj.blen), .f_v(dut.u_xj.f_v), .c_data(dut.u_xj.c_data),
        .d_v(dut.u_xj.d_v), .g_wl(dut.u_xj.g_wl), .g_hl(dut.u_xj.g_hl), .g_pitchl(dut.u_xj.g_pitchl),
        .g_off(dut.u_xj.g_off), .dv_q(dut.u_xj.dv_q), .dv_r(dut.u_xj.dv_r),
        .xf_cmd_ready(dut.u_xj.xf_cmd_ready), .xf_busy(dut.u_xj.xf_busy));
    // every output but the three verdicts
    `define XJ_SAME(p) {p.dv_start, p.dv_a, p.dv_b, p.iw_cmd_valid, p.iw_row, p.iw_pitch, p.iw_x, p.iw_w, p.iw_i0, \
        p.iw_npix, p.iw_tfmt, p.iw_sf, p.xf_cmd_valid, p.xf_op, p.xf_s_fmt, p.xf_d_fmt, p.xf_s_row0, p.xf_d_row0, \
        p.xf_s_pitch, p.xf_d_pitch, p.xf_s_x, p.xf_s_y, p.xf_s_w, p.xf_s_h, p.xf_d_x, p.xf_d_y, p.xf_d_w, p.xf_d_h, \
        p.xf_hq, p.xf_hu0, p.xf_vq, p.xf_vu0, p.xf_hr2, p.xf_ha0, p.xf_vr2, p.xf_va0, p.xf_mir_x, p.xf_mir_y, \
        p.xf_bottom_up, p.xf_key, p.xf_rmw, p.xf_key_lo, p.xf_key_hi, p.xf_value, p.xf_mask, p.xf_tfmt, p.xf_j0, \
        p.xf_i0, p.xf_npix, p.xf_alpha1, p.xf_swz, p.xf_wrap, p.xf_swz_sel, p.xf_px, p.xf_py, p.rc_len, p.rc_tag, \
        p.rc_base, p.t_bad, p.wi4_rem, p.wi4_none, p.cp_fmt_bad, p.cp_bad_f, p.cp_bad_len, p.cp_bad_s, p.cp_bad_d, \
        p.cp_fast, p.dvi_last, p.cl_xy, p.pbytes, p.xq_busy}
    logic wi_w = 1'b0, ri_w = 1'b0, cp7_d1 = 1'b0, cp7_d2 = 1'b0;
    int   n_ref_wi = 0, n_ref_ri = 0, n_ref_cl = 0, n_ref_cyc = 0;
    always @(posedge clk) if (!rst) begin
        n_ref_cyc++;
        if (`XJ_SAME(dut.u_xj) !== `XJ_SAME(u_ref)) fail("the reference copy's outputs differ");
        // WRITE_IMAGE's and READ_IMAGE's range verdicts: read in the divider's done cycle after wi3 / ri3
        if (dut.u_xj.wi3) wi_w <= 1'b1;
        if (dut.u_xj.ri3) ri_w <= 1'b1;
        if (dut.dv_done && wi_w) begin
            n_ref_wi++; wi_w <= 1'b0;
            if (dut.u_xj.wi4_rng !== u_ref.wi4_rng)
                fail($sformatf("wi4_rng %b, the reference copy %b", dut.u_xj.wi4_rng, u_ref.wi4_rng));
        end
        if (dut.dv_done && ri_w) begin
            n_ref_ri++; ri_w <= 1'b0;
            if (dut.u_xj.ri4_rng !== u_ref.ri4_rng)
                fail($sformatf("ri4_rng %b, the reference copy %b", dut.u_xj.ri4_rng, u_ref.ri4_rng));
        end
        // a list pair's verdict: read from the second cycle after cp7
        cp7_d1 <= dut.u_xj.cp7; cp7_d2 <= cp7_d1;
        if (cp7_d2) begin
            n_ref_cl++;
            if (dut.u_xj.cl_bad !== u_ref.cl_bad)
                fail($sformatf("cl_bad %b, the reference copy %b", dut.u_xj.cl_bad, u_ref.cl_bad));
        end
    end
`endif

    // ---------------- commands ----------------
    bit [31:0] nseq = 32'h100, nfence = 0;
    // a command into the stream: {0, type, body bytes}, its sequence number, the body's words
    task automatic send_cmd(input [7:0] typ, input int blen, input bit [31:0] body [$], output bit [31:0] seq);
        bit [31:0] w [$];
        seq = nseq; nseq++;
        w = {{8'h00, typ, 16'(blen)}, seq, body};
        foreach (w[i]) begin
            while (rnd(100) < gap) @(posedge clk);
            c_valid <= 1'b1; c_data <= w[i]; c_first <= (i == 0); c_last <= (i == w.size() - 1);
            do @(posedge clk); while (!c_ready);
            c_valid <= 1'b0; c_first <= 1'b0; c_last <= 1'b0;
        end
    endtask
    // a FENCE behind the command with sequence number seq; got / e = the command's EV_ERROR, if one came first
    task automatic finish(input bit [31:0] seq, output bit got, output ev_t e);
        bit [31:0] fs, id; bit [31:0] b [$]; int t; ev_t x; bit done;
        id = 32'hFE00_0000 | nfence; nfence++;
        b = {id};
        send_cmd(T_FENCE, 4, b, fs);
        got = 1'b0; done = 1'b0; t = 0;
        while (!done) begin
            @(posedge clk); t++;
            if (t > 400000) begin fail("no FENCE event"); done = 1'b1; end
            while (evq.size() != 0 && !done) begin
                x = evq.pop_front();
                if (x.code == EV_FENCE && x.a0 == id && x.seq == fs) done = 1'b1;
                else if (x.code == EV_ERROR && x.seq == seq && !got) begin got = 1'b1; e = x; end
                else fail($sformatf("an event out of place: code %0h seq %0h a0 %0h", x.code, x.seq, x.a0));
            end
        end
    endtask
    task automatic exp_err(input string tag, input bit got, input ev_t e, input [7:0] code, input [7:0] typ,
                           input bit [31:0] detail);
        if (!got) fail($sformatf("%s: no EV_ERROR, code %0d expected", tag, code));
        else if (e.a0 != {24'h0, code} || e.a1 != {24'h0, typ} || e.a2 != detail)
            fail($sformatf("%s: EV_ERROR code %0d type %0h detail %0h, expected %0d %0h %0h", tag, e.a0, e.a1, e.a2, code,
                           typ, detail));
    endtask
    task automatic exp_none(input string tag, input bit got, input ev_t e);
        if (got) fail($sformatf("%s: EV_ERROR code %0d detail %0h, none expected", tag, e.a0, e.a2));
    endtask

    typedef struct { int w, h, pitch, bpp; bit [31:0] base; } im_t;
    im_t im [int];
    task automatic create(input int idx, input bit rgb565, input int w, input int h, input bit [31:0] base);
        bit [31:0] b [$], s; bit got; ev_t e; int bpp;
        bpp = rgb565 ? 2 : 4;
        b = {{16'h000D, 16'hC000 | 16'(idx)}, base, {8'h00, rgb565 ? 8'h04 : 8'h00, 16'(w * bpp)}, {16'(h), 16'(w)},
             {16'h0, 8'd1, 8'd1}};
        send_cmd(T_CREATE_IMAGE, 20, b, s);
        finish(s, got, e);
        exp_none($sformatf("CREATE_IMAGE %0d", idx), got, e);
        im[idx] = '{w: w, h: h, pitch: w * bpp, bpp: bpp, base: base};
    endtask
    function automatic int tbpp(input [7:0] tf, input int bpp);
        case (tf)
            TF_RAW:         return bpp;
            TF_565:         return 2;
            TF_RGB, TF_BGR: return 3;
            default:        return 4;
        endcase
    endfunction

    // WRITE_IMAGE of pbytes payload bytes into the rectangle from pixel `first`: a payload that is no whole number of
    // pixels is ERR_LEN, no pixel at all does nothing, first + pixels beyond the rectangle is ERR_RANGE {first}
    int n_w_ok = 0, n_w_rng = 0, n_w_len = 0, n_w_none = 0;
    task automatic wr(input int idx, input [7:0] tf, input int x, input int y, input int w, input int h,
                      input bit [31:0] first, input int pbytes);
        im_t m; int tb, nw, d0; bit [31:0] b [$], s; bit got; ev_t e; longint wh, n; string tag; iwj_t j;
        m = im[idx]; tb = tbpp(tf, m.bpp); nw = (pbytes + 3) / 4; wh = longint'(w) * h; n = pbytes / tb;
        tag = $sformatf("WRITE_IMAGE image %0d rect %0d,%0d %0dx%0d first %0d, %0d bytes, format %0h", idx, x, y, w, h,
                        first, pbytes, tf);
        b = {{16'h0, 16'hC000 | 16'(idx)}, {24'h0, tf}, {16'(y), 16'(x)}, {16'(h), 16'(w)}, first, 32'h0};
        for (int k = 0; k < nw; k++) b.push_back($random(rseed));
        iwq.delete(); d0 = iwd_n;
        send_cmd(T_WRITE_IMAGE, 24 + pbytes, b, s);
        finish(s, got, e);
        if (pbytes % tb != 0) begin
            n_w_len++; exp_err(tag, got, e, ERR_LEN, T_WRITE_IMAGE, 32'(24 + pbytes));
            if (iwq.size() != 0) fail({tag, ": a job for the write engine"});
        end else if (n == 0) begin
            n_w_none++; exp_none(tag, got, e);
            if (iwq.size() != 0) fail({tag, ": a job for the write engine"});
        end else if (longint'(first) + n > wh) begin
            n_w_rng++; exp_err(tag, got, e, ERR_RANGE, T_WRITE_IMAGE, first);
            if (iwq.size() != 0) fail({tag, ": a job for the write engine"});
        end else begin
            n_w_ok++; exp_none(tag, got, e);
            if (iwq.size() != 1) fail($sformatf("%s: %0d jobs for the write engine", tag, iwq.size()));
            else begin
                j = iwq[0];
                if (j.row != 30'(m.base + (y + first / w) * m.pitch) || j.pitch != 16'(m.pitch) || j.x != 13'(x) ||
                    j.w != 13'(w) || j.i0 != 13'(first % w) || j.npix != 24'(n) || j.tfmt != tf)
                    fail($sformatf("%s: the job row %0h pitch %0d x %0d w %0d i0 %0d pixels %0d", tag, j.row, j.pitch, j.x,
                                   j.w, j.i0, j.npix));
            end
            if (iwd_n - d0 != nw) fail($sformatf("%s: %0d payload words at the engine, %0d expected", tag, iwd_n - d0, nw));
        end
    endtask

    // READ_IMAGE of `count` pixels from pixel `first` (0 = to the rectangle's end): first at or beyond the end, or
    // first + count beyond it, is ERR_RANGE {first}
    int n_r_ok = 0, n_r_rng = 0;
    task automatic rdi(input int idx, input [7:0] tf, input int x, input int y, input int w, input int h,
                       input bit [31:0] first, input bit [31:0] count);
        im_t m; int tb; bit [31:0] b [$], s, tagv; bit got; ev_t e; longint wh, npix, bytes; string tag; xfj_t j;
        m = im[idx]; tb = tbpp(tf, m.bpp); wh = longint'(w) * h; tagv = $random(rseed);
        tag = $sformatf("READ_IMAGE image %0d rect %0d,%0d %0dx%0d first %0d count %0d format %0h", idx, x, y, w, h, first,
                        count, tf);
        b = {{16'h0, 16'hC000 | 16'(idx)}, {24'h0, tf}, {16'(y), 16'(x)}, {16'(h), 16'(w)}, first, count, tagv};
        xfq.delete(); rdq.delete();
        send_cmd(T_READ_IMAGE, 28, b, s);
        finish(s, got, e);
        if (longint'(first) >= wh || (count != 0 && longint'(first) + longint'(count) > wh)) begin
            n_r_rng++; exp_err(tag, got, e, ERR_RANGE, T_READ_IMAGE, first);
            if (xfq.size() != 0 || rdq.size() != 0) fail({tag, ": a job or a READ_DATA packet"});
        end else begin
            n_r_ok++; exp_none(tag, got, e);
            npix = (count != 0) ? longint'(count) : wh - first;
            if (xfq.size() != 1) fail($sformatf("%s: %0d jobs for the copy engine", tag, xfq.size()));
            else begin
                j = xfq[0];
                if (j.op != XF_READ || j.s_row0 != 30'(m.base) || j.sx != 13'(x) || j.sy != 13'(y) || j.sw != 13'(w) ||
                    j.sh != 13'(h) || j.j0 != 13'(first / w) || j.i0 != 13'(first % w) || j.npix != 24'(npix))
                    fail($sformatf("%s: the job op %0d rect %0d,%0d %0dx%0d j0 %0d i0 %0d pixels %0d", tag, j.op, j.sx, j.sy,
                                   j.sw, j.sh, j.j0, j.i0, j.npix));
            end
            bytes = 0;
            foreach (rdq[k]) begin
                if (rdq[k].seq != s || rdq[k].tag != tagv || rdq[k].off != 32'(first * tb + bytes))
                    fail($sformatf("%s: READ_DATA packet %0d seq %0h tag %0h offset %0d", tag, k, rdq[k].seq, rdq[k].tag,
                                   rdq[k].off));
                bytes += rdq[k].n;
            end
            if (bytes != npix * tb) fail($sformatf("%s: %0d READ_DATA bytes, %0d expected", tag, bytes, npix * tb));
        end
    endtask

    // COPY_IMAGE with a list: the first rectangle 1:1 from (sx, sy) of image si to (dx, dy) of image di, then the pairs
    // (destination rectangles; each one's source lies at the first rectangle's offset). A pair with a zero or 8192+
    // size, outside the destination, or with its source outside the source image is ERR_RANGE {dy, dx} of that pair;
    // the rectangles before it are carried out.
    typedef struct { int x, y, w, h; } rc_t;
    function automatic rc_t rc(input int x, input int y, input int w, input int h);
        rc_t r; r.x = x; r.y = y; r.w = w; r.h = h; return r;
    endfunction
    int n_c_ok = 0, n_c_rng = 0, n_c_pairs = 0;
    function automatic bit pair_bad(input rc_t p, input int ox, input int oy, input im_t ms, input im_t md);
        return p.w == 0 || p.h == 0 || p.w >= 8192 || p.h >= 8192 || p.x + p.w > md.w || p.y + p.h > md.h ||
               p.x + ox < 0 || p.y + oy < 0 || p.x + ox + p.w > ms.w || p.y + oy + p.h > ms.h;
    endfunction
    // a 1:1 COPY job of w x h pixels between the images' level 0
    function automatic xfj_t cjob(input im_t ms, input im_t md, input int sx, input int sy, input int dx, input int dy,
                                  input int w, input int h);
        xfj_t j;
        j.op = XF_COPY; j.s_row0 = ms.base[29:0]; j.d_row0 = md.base[29:0];
        j.sx = sx[12:0]; j.sy = sy[12:0]; j.sw = w[12:0]; j.sh = h[12:0];
        j.dx = dx[12:0]; j.dy = dy[12:0]; j.dw = w[12:0]; j.dh = h[12:0];
        j.j0 = '0; j.i0 = '0; j.npix = '0;
        return j;
    endfunction
    function automatic bit cjob_same(input xfj_t a, input xfj_t b);
        return a.op == b.op && a.s_row0 == b.s_row0 && a.d_row0 == b.d_row0 && a.sx == b.sx && a.sy == b.sy &&
               a.sw == b.sw && a.sh == b.sh && a.dx == b.dx && a.dy == b.dy && a.dw == b.dw && a.dh == b.dh;
    endfunction
    function automatic string cjob_str(input xfj_t a);
        return $sformatf("op %0d %0d,%0d %0dx%0d -> %0d,%0d %0dx%0d", a.op, a.sx, a.sy, a.sw, a.sh, a.dx, a.dy, a.dw, a.dh);
    endfunction
    task automatic cpl(input int si, input int di, input int sx, input int sy, input int w, input int h,
                       input int dx, input int dy, input rc_t rl [$]);
        im_t ms, md; bit [31:0] b [$], s; bit got; ev_t e; string tag; xfj_t ex [$]; int nbad; rc_t p; xfj_t a, x;
        ms = im[si]; md = im[di];
        tag = $sformatf("COPY_IMAGE list %0d -> %0d, %0d,%0d %0dx%0d -> %0d,%0d, %0d pairs", si, di, sx, sy, w, h, dx, dy,
                        rl.size());
        b = {{16'h0, 16'hC000 | 16'(si)}, {16'h0, 16'hC000 | 16'(di)}, {16'(sy), 16'(sx)}, {16'(h), 16'(w)},
             {16'(dy), 16'(dx)}, {16'(h), 16'(w)}, 32'h0000_0040, 32'h0, 32'h0};
        foreach (rl[k]) begin b.push_back({16'(rl[k].y), 16'(rl[k].x)}); b.push_back({16'(rl[k].h), 16'(rl[k].w)}); end
        ex.push_back(cjob(ms, md, sx, sy, dx, dy, w, h));
        nbad = -1;
        for (int k = 0; k < rl.size() && nbad < 0; k++) begin
            p = rl[k];
            if (pair_bad(p, sx - dx, sy - dy, ms, md)) nbad = k;
            else ex.push_back(cjob(ms, md, p.x + sx - dx, p.y + sy - dy, p.x, p.y, p.w, p.h));
        end
        xfq.delete();
        send_cmd(T_COPY_IMAGE, 36 + 8 * rl.size(), b, s);
        finish(s, got, e);
        n_c_pairs += rl.size();
        if (nbad >= 0) begin
            n_c_rng++; exp_err(tag, got, e, ERR_RANGE, T_COPY_IMAGE, {16'(rl[nbad].y), 16'(rl[nbad].x)});
        end else begin
            n_c_ok++; exp_none(tag, got, e);
        end
        if (xfq.size() != ex.size()) fail($sformatf("%s: %0d jobs for the copy engine, %0d expected", tag, xfq.size(), ex.size()));
        else for (int k = 0; k < ex.size(); k++) begin
            a = xfq[k]; x = ex[k];
            if (!cjob_same(a, x))
                fail($sformatf("%s: job %0d is %s, expected %s", tag, k, cjob_str(a), cjob_str(x)));
        end
    endtask

    // an image the table does not hold — never created, destroyed, or lost with a reset — is ERR_HANDLE {the
    // handle's word}
    int n_h = 0;
    task automatic rd_nohandle(input int idx);
        bit [31:0] b [$], s; bit got; ev_t e;
        b = {{16'h0, 16'hC000 | 16'(idx)}, {24'h0, TF_RGBA}, 32'h0, {16'd1, 16'd1}, 32'h0, 32'h0, 32'h0};
        xfq.delete(); rdq.delete();
        send_cmd(T_READ_IMAGE, 28, b, s);
        finish(s, got, e);
        n_h++;
        exp_err($sformatf("READ_IMAGE of image %0d, not in the table", idx), got, e, ERR_HANDLE, T_READ_IMAGE,
                {16'h0, 16'hC000 | 16'(idx)});
        if (xfq.size() != 0 || rdq.size() != 0) fail("a job or a READ_DATA packet for an image not in the table");
    endtask
    task automatic destroy(input int idx);
        bit [31:0] b [$], s; bit got; ev_t e;
        b = {{16'h0, 16'hC000 | 16'(idx)}};
        send_cmd(T_DESTROY, 4, b, s);
        finish(s, got, e);
        exp_none($sformatf("DESTROY %0d", idx), got, e);
    endtask
    task automatic handles();
        rd_nohandle(30);                                               // never created
        create(30, 1'b0, 16, 16, 32'h2500_0000);
        rdi(30, TF_RGBA, 0, 0, 16, 16, 32'd0, 32'd4);
        destroy(30);
        rd_nohandle(30);
        create(30, 1'b0, 8, 8, 32'h2500_0000);                         // again, another size
        rdi(30, TF_RGBA, 0, 0, 8, 8, 32'd60, 32'd0);
        rdi(30, TF_RGBA, 0, 0, 8, 8, 32'd60, 32'd5);
    endtask
    task automatic images();
        create(20, 1'b0, 64, 48, 32'h2100_0000);
        create(21, 1'b1, 100, 80, 32'h2200_0000);
        create(22, 1'b0, 2048, 2048, 32'h3000_0000);
        create(23, 1'b0, 1, 1, 32'h2300_0000);
        create(24, 1'b0, 300, 200, 32'h2400_0000);
    endtask

    // ---------------- the cases ----------------
    function automatic bit [7:0] rnd_tf();
        case (rnd(7))
            0: return TF_RAW; 1: return TF_RGBA; 2: return TF_BGRA; 3: return TF_BGRX; 4: return TF_565; 5: return TF_RGB;
            default: return TF_BGR;
        endcase
    endfunction
    function automatic int rnd_img();
        case (rnd(5)) 0: return 20; 1: return 21; 2: return 22; 3: return 23; default: return 24; endcase
    endfunction
    // a start pixel at the rectangle's limits (n = the pixels that follow it) and far beyond them
    function automatic bit [31:0] rnd_first(input longint wh, input longint n);
        longint v;
        case (rnd(10))
            0, 1, 2: v = wh - n + longint'(rnd(5)) - 2;
            3:       v = rnd(32'(wh));
            4:       v = wh + rnd(4);
            5:       v = (64'd1 << 26) + wh - n + longint'(rnd(3)) - 1;
            6:       v = (64'd1 << 26) - longint'(rnd(2));
            7:       v = (64'd1 << 32) - n - longint'(rnd(2));
            8:       v = (rnd(2) != 0) ? (64'd1 << 31) : (64'd1 << 32) - 1;
            default: v = longint'($random(rseed)) & 64'hFFFF_FFFF;
        endcase
        if (v < 0) v = 0;
        return v[31:0];
    endfunction
    task automatic directed();
        rc_t rl [$];
        // WRITE_IMAGE, a rectangle of 200 pixels, 4 bytes a pixel
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd0, 32);
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd192, 32);                    // to the last pixel
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd193, 32);                    // one beyond
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd199, 4);
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd200, 4);                     // first = the pixel count
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd201, 16);
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'h0400_0000, 16);              // 2^26 and beyond: wider than the pixel count
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'h0400_00C4, 16);
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'h8000_0000, 16);
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'hFFFF_FFFF, 16);
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'hFFFF_FFFC, 16);              // first + pixels = 2^32
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd0, 7);                       // no whole number of pixels
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd0, 0);                       // no pixel
        wr(20, TF_RGBA, 4, 6, 20, 10, 32'd500, 0);
        wr(20, TF_RGBA, 0, 0, 64, 48, 32'd3071, 4);
        wr(20, TF_RGBA, 0, 0, 64, 48, 32'd3071, 8);
        // the largest rectangle: 2^22 pixels
        wr(22, TF_RGBA, 0, 0, 2048, 2048, 32'h003F_FFFB, 20);
        wr(22, TF_RGBA, 0, 0, 2048, 2048, 32'h003F_FFFC, 20);
        wr(22, TF_RGBA, 0, 0, 2048, 2048, 32'h0040_0000, 4);
        wr(22, TF_RGBA, 0, 0, 2048, 2048, 32'h043F_FFFB, 20);
        wr(22, TF_RGB,  0, 0, 2048, 2048, 32'h003F_FFF8, 24);
        wr(22, TF_RGB,  0, 0, 2048, 2048, 32'h003F_FFF8, 27);
        // RGB565, 2 and 3 bytes a pixel; one pixel
        wr(21, TF_565, 10, 20, 30, 40, 32'd1190, 20);
        wr(21, TF_565, 10, 20, 30, 40, 32'd1191, 20);
        wr(21, TF_RGB, 10, 20, 30, 40, 32'd1196, 12);
        wr(21, TF_RGB, 10, 20, 30, 40, 32'd1197, 12);
        wr(21, TF_RGB, 10, 20, 30, 40, 32'd0, 10);
        wr(23, TF_RGBA, 0, 0, 1, 1, 32'd0, 4);
        wr(23, TF_RGBA, 0, 0, 1, 1, 32'd1, 4);
        wr(23, TF_RGBA, 0, 0, 1, 1, 32'd0, 8);
        // READ_IMAGE
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd0, 32'd0);                   // the whole rectangle
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd0, 32'd200);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd0, 32'd201);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd199, 32'd0);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd199, 32'd1);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd199, 32'd2);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd200, 32'd0);                 // first = the pixel count
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd200, 32'd1);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd57, 32'd143);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd57, 32'd144);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd5, 32'hFFFF_FFFB);           // first + count = 2^32
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'd5, 32'hFFFF_FFFF);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'h0400_0000, 32'd1);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'h0400_0005, 32'd0);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'h8000_0000, 32'd0);
        rdi(20, TF_RGBA, 4, 6, 20, 10, 32'hFFFF_FFFF, 32'd1);
        rdi(22, TF_RGBA, 0, 0, 2048, 2048, 32'h003F_FFF0, 32'd0);
        rdi(22, TF_RGBA, 0, 0, 2048, 2048, 32'h003F_FFF0, 32'd16);
        rdi(22, TF_RGBA, 0, 0, 2048, 2048, 32'h003F_FFF0, 32'd17);
        rdi(22, TF_RGBA, 0, 0, 2048, 2048, 32'h0040_0000, 32'd0);
        rdi(22, TF_RGB,  0, 0, 2048, 2048, 32'h0000_1234, 32'd1000);   // several READ_DATA packets
        rdi(21, TF_565, 10, 20, 30, 40, 32'd1100, 32'd0);
        rdi(21, TF_RGBA, 10, 20, 30, 40, 32'd1100, 32'd101);
        rdi(23, TF_RGBA, 0, 0, 1, 1, 32'd0, 32'd0);
        rdi(23, TF_RGBA, 0, 0, 1, 1, 32'd0, 32'd2);
        rdi(23, TF_RGBA, 0, 0, 1, 1, 32'd1, 32'd0);
        // COPY_IMAGE lists: a source offset of (+95, +44), 300 x 200 -> 64 x 48
        rl = {rc(0, 0, 64, 48), rc(63, 47, 1, 1), rc(10, 5, 20, 30)};
        cpl(24, 20, 100, 50, 10, 8, 5, 6, rl);
        rl = {rc(0, 0, 64, 48), rc(60, 0, 5, 1), rc(1, 1, 1, 1)};        // beyond the destination's width
        cpl(24, 20, 100, 50, 10, 8, 5, 6, rl);
        rl = {rc(0, 40, 1, 9)};                                         // beyond the destination's height
        cpl(24, 20, 100, 50, 10, 8, 5, 6, rl);
        // a source offset of (-98, -47), 64 x 48 -> 300 x 200
        rl = {rc(98, 47, 10, 10), rc(98, 47, 64, 48), rc(161, 94, 1, 1)};
        cpl(20, 24, 2, 3, 4, 4, 100, 50, rl);
        rl = {rc(98, 47, 1, 1), rc(97, 47, 1, 1)};                       // the source's x = -1
        cpl(20, 24, 2, 3, 4, 4, 100, 50, rl);
        rl = {rc(98, 46, 1, 1)};                                        // the source's y = -1
        cpl(20, 24, 2, 3, 4, 4, 100, 50, rl);
        rl = {rc(0, 0, 1, 1)};                                          // the source at (-98, -47)
        cpl(20, 24, 2, 3, 4, 4, 100, 50, rl);
        rl = {rc(158, 47, 4, 1), rc(158, 47, 5, 1)};                     // the source's x + w = 65
        cpl(20, 24, 2, 3, 4, 4, 100, 50, rl);
        rl = {rc(98, 87, 1, 8), rc(98, 87, 1, 9)};                       // the source's y + h = 49
        cpl(20, 24, 2, 3, 4, 4, 100, 50, rl);
        // sizes of zero, of 8192, positions at the fields' ends; one surface
        rl = {rc(10, 10, 0, 4)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(20, 30, 4, 0)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(20, 30, 8192, 1)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(20, 30, 1, 8192)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(65535, 30, 1, 1)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(20, 65535, 1, 1)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(20, 30, 65535, 65535)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(20, 30, 280, 170), rc(299, 199, 1, 1), rc(20, 30, 281, 170)};
        cpl(24, 24, 0, 0, 16, 16, 20, 30, rl);
        rl = {rc(0, 0, 2048, 2048), rc(2047, 2047, 1, 1), rc(2047, 2047, 2, 1)};
        cpl(22, 22, 5, 5, 8, 8, 5, 5, rl);
    endtask
    task automatic random_cases(input int n);
        int idx, x, y, w, h, tb, np, pb, si, di, sx, sy, dx, dy, lo, hi, k; bit [7:0] tf; bit [31:0] first, count;
        longint wh, left; im_t m, ms, md; rc_t rl [$]; rc_t p;
        for (int i = 0; i < n; i++) begin
            // a WRITE_IMAGE
            idx = rnd_img(); m = im[idx]; tf = rnd_tf(); tb = tbpp(tf, m.bpp);
            w = 1 + rnd(m.w); h = 1 + rnd(m.h); x = rnd(m.w - w + 1); y = rnd(m.h - h + 1); wh = longint'(w) * h;
            np = 1 + rnd(24); first = rnd_first(wh, np); pb = np * tb;
            if (tb > 1 && rnd(12) == 0) pb += 1 + rnd(tb - 1);
            if (rnd(24) == 0) pb = 0;
            wr(idx, tf, x, y, w, h, first, pb);
            // a READ_IMAGE
            idx = rnd_img(); m = im[idx]; tf = rnd_tf();
            w = 1 + rnd(m.w); h = 1 + rnd(m.h); x = rnd(m.w - w + 1); y = rnd(m.h - h + 1); wh = longint'(w) * h;
            np = 1 + rnd(40); first = rnd_first(wh, np); left = wh - longint'(first);
            case (rnd(7))
                0:       count = 32'd0;
                1:       count = 32'(left);
                2:       count = 32'(left + 1);
                3:       count = 32'(np);
                4:       count = 32'd0 - first;
                5:       count = 32'(np + 1 + rnd(3));
                default: count = $random(rseed);
            endcase
            // a read that passes stays short
            if (left > 0 && ((count == 0 && left > 3000) || (count != 0 && longint'(count) <= left && count > 3000)))
                count = (left < 40) ? 32'(left) : 32'(1 + rnd(40));
            rdi(idx, tf, x, y, w, h, first, count);
            // a COPY_IMAGE list
            si = rnd_img(); di = rnd_img(); ms = im[si]; md = im[di];
            w = 1 + rnd((ms.w < md.w ? ms.w : md.w) < 24 ? (ms.w < md.w ? ms.w : md.w) : 24);
            h = 1 + rnd((ms.h < md.h ? ms.h : md.h) < 24 ? (ms.h < md.h ? ms.h : md.h) : 24);
            sx = rnd(ms.w - w + 1); sy = rnd(ms.h - h + 1); dx = rnd(md.w - w + 1); dy = rnd(md.h - h + 1);
            rl.delete(); k = 1 + rnd(5);
            repeat (k) begin
                // a pair inside both images where there is room, then one limit crossed now and then
                p.w = 1 + rnd(16); p.h = 1 + rnd(16);
                lo = (dx - sx > 0) ? dx - sx : 0; hi = (md.w - p.w < ms.w - p.w + dx - sx) ? md.w - p.w : ms.w - p.w + dx - sx;
                p.x = (hi > lo) ? lo + rnd(hi - lo + 1) : lo;
                lo = (dy - sy > 0) ? dy - sy : 0; hi = (md.h - p.h < ms.h - p.h + dy - sy) ? md.h - p.h : ms.h - p.h + dy - sy;
                p.y = (hi > lo) ? lo + rnd(hi - lo + 1) : lo;
                case (rnd(28))
                    0: p.x = p.x + 1 + rnd(3);
                    1: p.y = p.y + 1 + rnd(3);
                    2: p.x = (p.x > 0) ? p.x - 1 : 65535;
                    3: p.y = (p.y > 0) ? p.y - 1 : 65535;
                    4: p.w = p.w + 1 + rnd(40);
                    5: p.h = p.h + 1 + rnd(40);
                    6: p.w = (rnd(2) != 0) ? 0 : 8192 + rnd(57344);
                    7: p.h = (rnd(2) != 0) ? 0 : 8192 + rnd(57344);
                    8: begin p.x = rnd(65536); p.y = rnd(65536); end
                    default: ;
                endcase
                rl.push_back(p);
            end
            cpl(si, di, sx, sy, w, h, dx, dy, rl);
        end
    endtask

    initial begin
        int seed;
        if ($value$plusargs("SEED_%d", seed)) rseed = seed;
        repeat (20) @(posedge clk);
        rst <= 1'b0;
        repeat (20) @(posedge clk);
        images();
        gap = 0;  stall = 0;  handles(); directed(); random_cases(60);
        // a reset empties the table: the images are gone, then made again
        rst <= 1'b1;
        repeat (3) @(posedge clk);
        rst <= 1'b0;
        repeat (20) @(posedge clk);
        rd_nohandle(20); rd_nohandle(22); rd_nohandle(24); rd_nohandle(30);
        images();
        gap = 30; stall = 30; handles(); directed(); random_cases(60);
        gap = 70; stall = 60; random_cases(60);
        repeat (50) @(posedge clk);
        if (evq.size() != 0) fail("events left over");
        $display("INFO_TB WRITE_IMAGE: %0d written, %0d ERR_RANGE, %0d ERR_LEN, %0d without a pixel; READ_IMAGE: %0d read, %0d ERR_RANGE; COPY_IMAGE lists: %0d whole, %0d ERR_RANGE, %0d pairs",
                 n_w_ok, n_w_rng, n_w_len, n_w_none, n_r_ok, n_r_rng, n_c_ok, n_c_rng, n_c_pairs);
`ifdef XJOB_REF
        $display("INFO_TB reference copy: %0d cycles compared, verdicts compared: %0d wi4_rng, %0d ri4_rng, %0d cl_bad",
                 n_ref_cyc, n_ref_wi, n_ref_ri, n_ref_cl);
        if (n_ref_wi == 0 || n_ref_ri == 0 || n_ref_cl == 0) fail("a verdict was never compared");
`endif
        $display("INFO_TB images not in the table: %0d ERR_HANDLE", n_h);
        if (n_w_ok == 0 || n_w_rng == 0 || n_w_len == 0 || n_w_none == 0 || n_r_ok == 0 || n_r_rng == 0 || n_c_ok == 0 ||
            n_c_rng == 0 || n_h == 0) fail("a kind of case never ran");
        if (errors == 0) $display("TB_PASS tb_cmd_b_img");
        else $display("TB_FAIL tb_cmd_b_img: %0d errors", errors);
        $finish;
    end
    initial begin
        #2_000_000_000;
        $display("TB_FAIL tb_cmd_b_img: timeout");
        $finish;
    end
endmodule
