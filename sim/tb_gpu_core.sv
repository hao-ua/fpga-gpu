`timescale 1ns/1ps
// tb_gpu_core — the one-chip core's 3D path end to end: host (Ethernet with the RTL8211E variant of the PHY, Go-Back-N)
// -> gpu_core (geometry: vertex core, setup, records, bins, the band walk; the render stream queue; quad setup, FS, ROP)
// -> the one DDR memory. The scenes are the two-board bench's: the pixel side's resources and draw state
// (tools/gen/ab_<seed>_cmds.hex up to the FLUSH: program buffer, the target's and the depth-stencil image's initial
// pixels, CREATE_IMAGE, DRAW_STATE), then the geometry side's draw (as_<seed>_cmds.hex as datagrams, the buffers
// uploaded from av_<seed>_ddr.hex), then the FLUSH and a FENCE. The scene files were made for two memories: the pixel
// side's program buffer lies where this core's map has the triangle records, so its CREATE_BUFFER is moved up by
// PBUF_MOVE, into the heap and clear of the scene's other buffers and images. The target image is read back (MEM_READ
// through the command processor, a part of it also through the dispatcher) and compared with ab_<seed>_expect.hex bit
// for bit. Then the heap's bounds: buffers of either side at its first and last addresses are taken, buffers in the
// records, in the draw buckets and across the heap's end are refused (ERR_HEAP), and STATUS words 71 / 72 give the
// bounds.
//   +SEED_<n>   (11, 12: tools/gen_a_goldens.sh, then python3 tools/b_ref.py aframe <n>)
//   +BATCH      every sequenced command goes in BATCH datagrams of up to 1400 body bytes; the FENCE's EVENT must come
//               back with its sub-message index
//   +SKIP       every FLUSH with flags bit 10: the bands with nothing binned that the clear does not reach are left out
//               (the same image); STATUS word 122 must count ab_<seed>_skip_count.hex bands per frame walked
//   +ABORT / +TOABORT / +TOTAIL / +TOSYNC   frames given up or kept (described at their code); +TOABORT needs the bench
//               compiled with TB_RSQ_AW8 (a frame then does not fit the render stream queue)
//   +NODISP     without the display test that runs first (an image written, presented, filled, copied, read back and
//               compared on the HDMI lanes; the cursor)
// Compiled with TB_VS_NL8 / TB_VS_NL4: the vertex core with 8 / 4 lanes a warp instead of 16; with TB_TMU_NB2: the
// texture unit with two back halves.
`default_nettype none
module tb_gpu_core;
    import net_pkg::*;
    import fb_pkg::*;
    reg clk = 0, clk200 = 0;
    always #5.0 clk = ~clk;
    always #2.5 clk200 = ~clk200;
    reg  rst = 1, cal = 0;
    int  errs = 0;
    task automatic fail(input string m); errs++; $display("FAIL: %s", m); endtask
    int  n_walked = 0;                                            // frames the band walk started (g_render)
    always @(posedge clk) if (dut.g_render) n_walked++;

`ifdef TB_RSQ_AW8
    localparam int RSQ_AW = 8;                                    // 512 beats: the walk of a frame nobody takes stays blocked
`else
    localparam int RSQ_AW = 11;
`endif
`ifdef TB_VS_NL8
    localparam int VS_NL = 8;                                     // the vertex core with 8 lanes a warp
`elsif TB_VS_NL4
    localparam int VS_NL = 4;
`else
    localparam int VS_NL = 16;
`endif
`ifdef TB_TMU_NB2
    localparam int TMU_NB = 2;                                    // the texture unit with two back halves
`else
    localparam int TMU_NB = 1;
`endif
    localparam [31:0] PBUF_MOVE = 32'h0D00_0000;                  // the scene's pixel-side buffer base 0x1000_0000 -> 0x1D00_0000
    localparam [31:0] HEAP_LO = 32'h1800_0000, HEAP_HI = 32'h3F00_0000;   // the core's heap (its default map)
    localparam [47:0] BMAC = 48'h00_0a_35_01_02_03, HMAC = 48'h02_00_00_00_00_01;
    localparam [31:0] BIP  = 32'hC0A8010A, HIP = 32'hC0A80170;
    localparam [15:0] HPORT = 16'd40000;
    reg         giga = 1; reg [15:0] physr = 16'h0000;
    wire rxc, rx_ctl, txc, tx_ctl, phy_rstn, mdc, mdio_o, mdio_oe; wire [3:0] rxd, txd;
    tri1 mdio;
    assign mdio = mdio_oe ? mdio_o : 1'bz;
    rgmii_phy_model #(.PHY_E(1'b1)) u_phy (.giga(giga), .rgmii_rxc(rxc), .rgmii_rx_ctl(rx_ctl), .rgmii_rxd(rxd),
        .rgmii_txc(txc), .rgmii_tx_ctl(tx_ctl), .rgmii_txd(txd), .mdc(mdc), .mdio(mdio), .physr(physr));
    wire        aen, awren, aend, ardy, awrdy, arv; wire [2:0] acmd; wire [28:0] aaddr; wire [255:0] awd, ard; wire [31:0] amask;
    int mig_err; longint nwr, nrd;
    mig_app_model #(.RD_LAT(24), .RDY_PCT(80), .WDF_PCT(85), .SEED(3)) u_mig (
        .ui_clk(clk), .rst(rst), .app_en(aen), .app_cmd(acmd), .app_addr(aaddr), .app_wdf_data(awd), .app_wdf_mask(amask),
        .app_wdf_wren(awren), .app_wdf_end(aend), .app_rdy(ardy), .app_wdf_rdy(awrdy), .app_rd_data(ard),
        .app_rd_data_valid(arv), .errors(mig_err), .n_wr(nwr), .n_rd(nrd));
    wire hdmi_clk_p, hdmi_clk_n; wire [2:0] hdmi_data_p, hdmi_data_n; wire [3:0] led; wire [STATUS_WORDS*32-1:0] stat;
    gpu_core #(.BUILD_ID(32'h0000_0C01), .CLK_HZ(100_000_000), .IDELAY_DEFAULT(5'd3), .PHY_E(1'b1), .DHCP(1'b0),
               .MDIO_RST_MS(1), .MDIO_WAIT_MS(1), .MDIO_POLL_US(100), .STATUS_PERIOD(300_000), .TRIAL_CYCLES(50_000),
               .PHY_TRIAL_CYCLES(600_000), .SNAP_CYCLES(2000), .RING_LOG2(10),
               .RENDER_TIMEOUT(200_000), .RSQ_AW(RSQ_AW),         // a frame nobody takes is given up after 2 ms
               .DEFAULT_MODE(5), .SIM_MODE4(1'b1), .LOCK_TIMEOUT(200_000), .MS_CYCLES(1000),
               .R_NLINES(4), .R_MAXW(1280), .VS_NL(VS_NL), .TMU_NB(TMU_NB)) dut (
        .clk_sys(clk), .rst_sys(rst), .calib_done(cal), .clk200(clk200),
        .rgmii_rxc(rxc), .rgmii_rx_ctl(rx_ctl), .rgmii_rxd(rxd), .rgmii_txc(txc), .rgmii_tx_ctl(tx_ctl), .rgmii_txd(txd),
        .phy_rstn(phy_rstn), .mdc(mdc), .mdio_o(mdio_o), .mdio_oe(mdio_oe), .mdio_i(mdio),
        .app_en(aen), .app_cmd(acmd), .app_addr(aaddr), .app_wdf_data(awd), .app_wdf_mask(amask),
        .app_wdf_wren(awren), .app_wdf_end(aend), .app_rdy(ardy), .app_wdf_rdy(awrdy),
        .app_rd_data_valid(arv), .app_rd_data(ard),
        .hdmi_clk_p(hdmi_clk_p), .hdmi_clk_n(hdmi_clk_n), .hdmi_data_p(hdmi_data_p), .hdmi_data_n(hdmi_data_n),
        .led(led), .status_vec(stat));
    // HDMI receiver, and the frames it sees: the active pixels row by row. A frame is complete at the vsync edge after
    // its rows (vsync has two edges a frame, both in the blanking; the second finds no rows).
    wire ws, c_de, c_hs, c_vs; wire [7:0] c_r, c_g, c_b; int misalign, bad_ctl; longint words;
    tmds_capture u_cap (.ser_clk(dut.u_video.ser_clk), .lane_clk(hdmi_clk_p), .lane_d(hdmi_data_p),
        .pix_clk(dut.u_video.pix_clk), .w_b(dut.u_video.u_dout.tmds_b), .w_g(dut.u_video.u_dout.tmds_g),
        .w_r(dut.u_video.u_dout.tmds_r), .ws(ws),
        .de(c_de), .hs(c_hs), .vs(c_vs), .r(c_r), .g(c_g), .b(c_b), .misalign(misalign), .bad_ctl(bad_ctl), .words(words));
    bit [23:0] fr_px [$], ff_px [$];                              // the frame being received / the last complete one
    int        fr_w [$], ff_w [$];                                // their rows' widths
    int        n_frames = 0, fr_roww = 0;
    bit        fr_pde = 0, fr_pvs = 0;
    always @(ws) begin
        if (c_de) begin fr_px.push_back({c_r, c_g, c_b}); fr_roww++; end
        else begin
            if (fr_pde) begin fr_w.push_back(fr_roww); fr_roww = 0; end
            if (c_vs != fr_pvs && fr_w.size() != 0) begin
                ff_px = fr_px; ff_w = fr_w; n_frames++;
                fr_px.delete(); fr_w.delete();
            end
            fr_pvs = c_vs;
        end
        fr_pde = c_de;
    end
    // render beats into and out of the queue
    int unsigned n_rs_in = 0, n_rs_out = 0;
    always @(posedge clk) begin
        if (dut.rs_v && dut.rs_r) n_rs_in++;
        n_rs_out += (dut.u_rsq.pop ? 1 : 0) + (dut.u_rsq.pop2 ? 1 : 0);
    end

    // ---------------- host model ----------------
    typedef byte unsigned bq [$];
    function automatic bq be16(input [15:0] v); bq q; q.push_back(v[15:8]); q.push_back(v[7:0]); return q; endfunction
    function automatic bq be32(input [31:0] v); return {be16(v[31:16]), be16(v[15:0])}; endfunction
    function automatic bq le16(input [15:0] v); bq q; q.push_back(v[7:0]); q.push_back(v[15:8]); return q; endfunction
    function automatic bq le32(input [31:0] v); return {le16(v[15:0]), le16(v[31:16])}; endfunction
    function automatic bq mac(input [47:0] m); bq q; for (int i = 5; i >= 0; i--) q.push_back(m[8*i +: 8]); return q; endfunction
    function automatic [15:0] csum(input bq d);
        bit [31:0] s = 0;
        for (int i = 0; i < d.size(); i += 2) s += {d[i], (i + 1 < d.size()) ? d[i+1] : 8'h00};
        while (s >> 16) s = (s & 16'hFFFF) + (s >> 16);
        return ~s[15:0];
    endfunction
    function automatic [63:0] gbe(input bq q, input int i, input int n);
        bit [63:0] v = 0; for (int k = 0; k < n; k++) v = (v << 8) | q[i + k]; return v;
    endfunction
    function automatic [31:0] gle32(input bq q, input int i); return {q[i+3], q[i+2], q[i+1], q[i]}; endfunction
    function automatic bq udp_frame(input bq pl);
        bq u, h; bit [15:0] c;
        u = {be16(HPORT), be16(16'd5000), be16(8 + pl.size()), be16(16'h0000), pl};
        h = {8'h45, 8'h00, be16(20 + u.size()), be16(16'h0001), be16(16'h4000), 8'd64, 8'd17, be16(16'h0), be32(HIP), be32(BIP)};
        c = csum(h); h[10] = c[15:8]; h[11] = c[7:0];
        h = {mac(BMAC), mac(HMAC), be16(16'h0800), h, u};
        while (h.size() < 60) h.push_back(0);
        return h;
    endfunction
    function automatic bq msg(input [7:0] t, input [31:0] seq, input bq body);
        return {le16(FB_MAGIC), FB_VERSION, t, le32(seq), body};
    endfunction
    // replies
    int        n_ack = 0, n_status = 0, n_err_ev = 0;
    bit [31:0] ack_exp, ack_flags, ack_free;
    bit [31:0] st_w [0:STATUS_WORDS-1];
    bit [31:0] ev_seq [$], ev_code [$], ev_a0 [$], ev_a1 [$], ev_a2 [$];
    byte unsigned rd_bytes [bit [31:0]][int];    // READ_DATA bytes by tag and offset
    event      ack_ev;
    always begin
        bq f, pl;
        @(posedge clk);
        while (u_phy.txq.size() > 0) begin
            f = u_phy.txq.pop_front();
            f = f[8:f.size() - 5];
            if (gbe(f, 12, 2) != 16'h0800 || f[23] != 8'd17) continue;
            pl = f[42:42 + gbe(f, 38, 2) - 9];
            case (pl[3])
                R_ACK: begin ack_exp = gle32(pl, 8); ack_flags = gle32(pl, 12); ack_free = gle32(pl, 16); n_ack++; -> ack_ev; end
                R_STATUS: begin for (int i = 0; i < STATUS_WORDS; i++) st_w[i] = gle32(pl, 8 + 4*i); n_status++; end
                R_EVENT: begin
                    ev_seq.push_back(gle32(pl, 4)); ev_code.push_back(gle32(pl, 8)); ev_a0.push_back(gle32(pl, 12));
                    ev_a1.push_back(gle32(pl, 16)); ev_a2.push_back(gle32(pl, 20));
                    if (gle32(pl, 8) == EV_ERROR) begin
                        n_err_ev++;
                        $display("  EV_ERROR seq %0d code %0d type %h detail %h", gle32(pl, 4), gle32(pl, 12), gle32(pl, 16), gle32(pl, 20));
                    end
                end
                R_READ_DATA: begin
                    bit [31:0] tag, off;
                    tag = gle32(pl, 8); off = gle32(pl, 12);
                    for (int i = 16; i < pl.size(); i++) rd_bytes[tag][off + i - 16] = pl[i];
                end
                default: ;
            endcase
        end
    end
    // Go-Back-N sender
    bit [31:0] next_seq = 1;
    bq         sent_q [$];
    bit [31:0] sent_seq [$];
    int        n_resend = 0;
    localparam int WINDOW = 8;
    task automatic send_raw(input bq m); u_phy.send_frame(udp_frame(m)); endtask
    longint last_progress = 0; int unsigned cyc = 0;
    task automatic send_seq(input [7:0] t, input bq body, output bit [31:0] seq);
        seq = next_seq; next_seq++;
        while (sent_q.size() >= WINDOW) @(posedge clk);
        if (sent_q.size() == 0) last_progress = cyc;
        begin bq m = msg(t, seq, body); sent_q.push_back(m); sent_seq.push_back(seq); send_raw(m); end
    endtask
    // +BATCH: sequenced commands collected into BATCH datagrams (sub-messages {u8 type, u8 0, u16 bytes, body padded})
    bit use_batch = 0; bq batch_q; int batch_cnt = 0, n_batch = 0;
    task automatic batch_send(output bit [31:0] seq);
        send_seq(T_BATCH, batch_q, seq); batch_q.delete(); batch_cnt = 0; n_batch++;
    endtask
    task automatic batch_flush();
        bit [31:0] s_;
        if (batch_cnt != 0) batch_send(s_);
    endtask
    // a command: plain, or (+BATCH) into the open batch, sent when it would exceed 1400 body bytes; `idx` = its sub-message
    // index (0 plain) and `seq` its datagram's seq once sent (`flush`: send the batch now, so seq is known for an EVENT)
    task automatic send_cmd(input [7:0] t, input bq body, input bit flush, output bit [31:0] seq, output bit [7:0] idx);
        if (!use_batch) begin send_seq(t, body, seq); idx = 0; end
        else begin
            if (batch_q.size() + 4 + body.size() > 1400) batch_flush();
            batch_q = {batch_q, t, 8'h00, le16(16'(body.size())), body};
            while (batch_q.size() % 4) batch_q.push_back(8'h00);
            idx = 8'(batch_cnt); batch_cnt++; seq = 0;
            if (flush) batch_send(seq);
        end
    endtask
    always @(posedge clk) cyc++;
    task automatic resend_all();
        int n = sent_q.size();
        for (int i = 0; i < n && i < sent_q.size(); i++) begin send_raw(sent_q[i]); n_resend++; end
    endtask
    initial forever begin
        @(ack_ev);
        while (sent_seq.size() > 0 && $signed(sent_seq[0] - ack_exp) < 0) begin
            void'(sent_q.pop_front()); void'(sent_seq.pop_front()); last_progress = cyc;
        end
        if ((ack_flags[ACKF_NAK] || ack_flags[ACKF_FULL]) && sent_q.size() > 0) begin
            if (ack_flags[ACKF_FULL]) repeat (2000) @(posedge clk);
            resend_all();
        end
    end
    initial forever begin
        repeat (1000) @(posedge clk);
        if (sent_q.size() > 0 && cyc - last_progress > 60000) begin last_progress = cyc; resend_all(); end
    end
    task automatic wait_acked(input int tmo_us = 5000);
        int t = 0;
        while (sent_q.size() > 0 && t < tmo_us * 100) begin @(posedge clk); t++; end
        if (sent_q.size() > 0) fail($sformatf("datagrams not acknowledged: %0d (exp %0d)", sent_q.size(), ack_exp));
    endtask
    // the EVENT's code word = {16'h0, sub-message index (BATCH), code}
    task automatic expect_event(input [31:0] seq, input [31:0] code, input [31:0] a0, input bit chk_a0, input int tmo_us = 3000,
                                input [7:0] idx = 8'd0);
        int t = 0;
        while (ev_seq.size() == 0 && t < tmo_us * 100) begin @(posedge clk); t++; end
        if (ev_seq.size() == 0) begin fail($sformatf("no EVENT for seq %0d", seq)); return; end
        if (ev_seq[0] != seq || ev_code[0] != {16'h0, idx, code[7:0]} || (chk_a0 && ev_a0[0] != a0))
            fail($sformatf("EVENT seq %0d code %h a0 %h a1 %h (exp seq %0d code %h idx %0d a0 %h)", ev_seq[0], ev_code[0], ev_a0[0], ev_a1[0], seq, code, idx, a0));
        void'(ev_seq.pop_front()); void'(ev_code.pop_front()); void'(ev_a0.pop_front()); void'(ev_a1.pop_front()); void'(ev_a2.pop_front());
    endtask
    // a host command of the ab_<seed>_cmds.hex file (w0 = {type, bytes}, w1 = its own seq, body words); flush: send
    // its batch at once (an EVENT is expected under seq / idx)
    task automatic send_words(input reg [31:0] w [], input int n, output bit [31:0] s, input bit flush = 0, output bit [7:0] idx);
        bq body;
        for (int i = 2; i < n; i++) body = {body, le32(w[i])};
        send_cmd(w[0][23:16], body, flush, s, idx);
    endtask
    // CREATE_BUFFER of [base, base + size): handle bit 15 clear = a geometry-side buffer (the dispatcher's heap check),
    // set = a pixel-side buffer (the command processor's). refused: ERR_HEAP must come back.
    int n_heap_ev = 0;
    task automatic heap_buf(input [15:0] h, input [31:0] base, input [31:0] size, input bit refused);
        bit [31:0] s;
        send_seq(T_CREATE_BUFFER, {le16(h), le16(16'h0), le32(base), le32(size)}, s);
        if (refused) begin expect_event(s, EV_ERROR, {24'h0, ERR_HEAP}, 1, 6000); n_heap_ev++; end
    endtask
    // the display test's image: the bench mode's size, RGBA8 (stored 0xRRGGBBAA), every pixel its own value
    localparam int DW = 64, DH = 48;
    localparam [31:0] DBASE = 32'h3000_0000;
    localparam [15:0] DHND  = 16'hC010;
    function automatic [31:0] dpix(input int x, input int y);
        return {8'(x * 4 + 1), 8'(y * 5 + 3), 8'(x ^ (y << 2) ^ 8'h5A), 8'hFF};
    endfunction
    bit [31:0] dmod [0:DW*DH-1];                                  // the image as the commands sent so far leave it
    // FILL_IMAGE of a rectangle with a value in the storage format, every channel
    task automatic d_fill(input int x, input int y, input int w, input int hh, input [31:0] v);
        bit [31:0] s;
        for (int j = 0; j < hh; j++) for (int i = 0; i < w; i++) dmod[(y + j) * DW + x + i] = v;
        send_seq(T_FILL_IMAGE, {le16(DHND), 8'd0, 8'd0, 8'h00, 8'h0F, le16(16'h0), le16(16'(x)), le16(16'(y)),
                                le16(16'(w)), le16(16'(hh)), le32(v)}, s);
    endtask
    // COPY_IMAGE inside the image, 1:1, the source read whole before the writes; mx: mirrored in x
    task automatic d_copy(input int sx, input int sy, input int w, input int hh, input int dx, input int dy, input bit mx);
        bit [31:0] s; bit [31:0] snap [$];
        for (int j = 0; j < hh; j++) for (int i = 0; i < w; i++) snap.push_back(dmod[(sy + j) * DW + sx + i]);
        for (int j = 0; j < hh; j++) for (int i = 0; i < w; i++) dmod[(dy + j) * DW + dx + i] = snap[j * w + (mx ? w - 1 - i : i)];
        send_seq(T_COPY_IMAGE, {le16(DHND), 8'd0, 8'd0, le16(DHND), 8'd0, 8'd0, le16(16'(sx)), le16(16'(sy)), le16(16'(w)),
                                le16(16'(hh)), le16(16'(dx)), le16(16'(dy)), le16(16'(w)), le16(16'(hh)), le32({31'h0, mx}),
                                le32(32'h0), le32(32'h0)}, s);
    endtask
    // READ_IMAGE of the whole image in its storage format, against the model
    task automatic d_read(input bit [31:0] tag, input string what);
        bit [31:0] s; int t, bad;
        rd_bytes.delete(tag);
        send_seq(T_READ_IMAGE, {le16(DHND), 8'd0, 8'd0, 8'h00, 8'h00, le16(16'h0), le16(16'd0), le16(16'd0), le16(16'(DW)),
                                le16(16'(DH)), le32(32'h0), le32(32'h0), le32(tag)}, s);
        t = 0;
        while ((!rd_bytes.exists(tag) || rd_bytes[tag].size() < DW * DH * 4) && t < 2_000_000) begin @(posedge clk); t++; end
        if (!rd_bytes.exists(tag) || rd_bytes[tag].size() != DW * DH * 4) begin
            fail($sformatf("%s: READ_DATA %0d of %0d bytes", what, rd_bytes.exists(tag) ? rd_bytes[tag].size() : 0, DW * DH * 4));
            return;
        end
        bad = 0;
        for (int p = 0; p < DW * DH; p++) for (int q = 0; q < 4; q++)
            if (rd_bytes[tag][p * 4 + q] !== dmod[p][q*8 +: 8]) begin
                bad++; if (bad < 6) $display("  %s: pixel (%0d, %0d) byte %0d = %h, expected %h", what, p % DW, p / DW, q, rd_bytes[tag][p * 4 + q], dmod[p][q*8 +: 8]);
            end
        if (bad) fail($sformatf("%s: %0d READ_IMAGE bytes differ", what, bad));
        else $display("tb_gpu_core: %s: READ_IMAGE returns the %0d bytes expected", what, DW * DH * 4);
    endtask
    task automatic wait_frames(input int n);                      // n more frames complete on the HDMI lanes
        int f0, t;
        f0 = n_frames; t = 0;
        while (n_frames < f0 + n && t < 400_000) begin @(posedge clk); t++; end
        if (n_frames < f0 + n) fail($sformatf("no frame on the HDMI lanes (%0d words decoded)", words));
    endtask
    // the next whole frame off the HDMI lanes (the one in flight when this is called is let pass) against the image
    task automatic check_frame(input string what);
        int f0, t, nb;
        f0 = n_frames; t = 0;
        while (n_frames < f0 + 2 && t < 400_000) begin @(posedge clk); t++; end
        if (n_frames < f0 + 2) begin fail($sformatf("%s: no frame on the HDMI lanes (%0d words decoded)", what, words)); return; end
        nb = 0;
        if (ff_w.size() != DH) begin fail($sformatf("%s: %0d rows in the frame, %0d expected", what, ff_w.size(), DH)); return; end
        for (int y = 0; y < DH; y++) if (ff_w[y] != DW) begin
            fail($sformatf("%s: row %0d is %0d pixels wide, %0d expected", what, y, ff_w[y], DW)); return;
        end
        for (int y = 0; y < DH; y++) for (int x = 0; x < DW; x++)
            if (ff_px[y * DW + x] !== dmod[y * DW + x][31:8]) begin
                nb++; if (nb < 6) $display("  %s: pixel (%0d, %0d) = %h, expected %h", what, x, y, ff_px[y * DW + x], dmod[y * DW + x][31:8]);
            end
        if (nb) fail($sformatf("%s: %0d displayed pixels differ", what, nb));
        else $display("tb_gpu_core: %s: frame %0d on the HDMI lanes, %0d x %0d pixels as expected", what, n_frames, DW, DH);
    endtask
    // MEM_READ of [a0, a0 + len) -> rd_bytes[tag]; board 1: through the command processor, 0: through the dispatcher
    task automatic mem_read(input bit [7:0] board, input longint a0, input int len, input bit [31:0] tag);
        bit [31:0] s; int t;
        rd_bytes.delete(tag);
        send_seq(T_MEM_READ, {board, 8'd0, le16(16'h0), le32(32'(a0)), le32(32'(len)), le32(tag)}, s);
        t = 0;
        while ((!rd_bytes.exists(tag) || rd_bytes[tag].size() < len) && t < 4_000_000) begin @(posedge clk); t++; end
        if (!rd_bytes.exists(tag) || rd_bytes[tag].size() != len)
            fail($sformatf("READ_DATA %0d of %0d bytes (tag %h)", rd_bytes.exists(tag) ? rd_bytes[tag].size() : 0, len, tag));
    endtask

    // ---------------- a state monitor while the frame renders (every 500 us of sim time) ----------------
    bit in_frame = 0;
    bit to_abort = 0, to_tail = 0, to_sync = 0, held = 0, hang_armed = 0;   // +TOABORT / +TOTAIL / +TOSYNC below
    // the command processor held (those cases), then let go: it stopped — no command word and no render beat taken for
    // 3 ms while busy (a frame here takes < 2 ms)
    initial begin
        reg [31:0] c0; int unsigned r0; int still = 0;
        wait (hang_armed);
        forever begin
            c0 = dut.cq_out; r0 = n_rs_out;
            #1ms;
            still = (c0 == dut.cq_out && r0 == n_rs_out && dut.u_cp.busy) ? still + 1 : 0;
            if (still == 3) begin
                $display("tb_gpu_core: HUNG at %0t: command processor st %0d (busy %b), b_render ms %0d (busy %b), render queue %0d beats, %0d beats in / %0d out, command words queued %0d, frames %0d, dispatcher st %0d",
                         $time, dut.u_cp.u_seq.st, dut.u_cp.busy, dut.u_render.u_seq.ms, dut.u_render.busy, dut.rs_level, n_rs_in, n_rs_out,
                         dut.cq_in - dut.cq_out, dut.rd_frames, dut.u_disp.u_seq.st);
                $display("TB_FAIL tb_gpu_core: hung");
                $finish;
            end
        end
    end
    initial forever begin
        #500us;
        if (in_frame)
            $display("MON @%0t: disp st %0d g_busy %b walk st %0d band %0d quads %0d | render queue %0d beats (%0d in, %0d out) held %b | command queue %0d words | render quads %0d tris %0d frames %0d cp busy %b st %0d draws %0d errs %0d | acks %0d events %0d",
                     $time, dut.u_disp.u_seq.st, dut.g_busy, dut.u_geom.u_rn.u_walk.st, dut.u_geom.u_rn.u_walk.band, dut.u_geom.c_quads,
                     dut.rs_level, n_rs_in, n_rs_out, dut.rs_held, dut.cq_in - dut.cq_out,
                     dut.rd_quads, dut.rd_tris, dut.rd_frames, dut.cp_busy, dut.u_cp.u_seq.st, dut.cp_draws, dut.cp_errs, n_ack, ev_seq.size());
    end

    // ---------------- the test ----------------
    initial begin
        string seed; int fd, r, n, nb, k, t; reg [31:0] w [0:300]; reg [31:0] s, sfence; reg [255:0] bd; reg [31:0] bi;
        bit [31:0] img [longint]; bq body; bit [7:0] ty; int blen_; longint t0;
        reg [31:0] pv [0:23]; reg [51:0] c16; int W, H, bpp; reg [31:0] e; longint base; int bad;
        reg [31:0] flush_w [0:300]; int flush_n, fence_n; reg [31:0] fence_w [0:300]; int n_abort_ev = 0;
        int unsigned rs0; reg [31:0] wp0, sflush;
        // the MEM_WRITEs of the initial target / depth-stencil contents, kept for the second frame
        localparam int MWMAX = 4096;
        reg [31:0] mw [0:MWMAX-1][0:300]; int mw_n [0:MWMAX-1]; int nmw;
        bit [7:0] ix;
        if (!$value$plusargs("SEED_%s", seed)) seed = "11";
        use_batch = $test$plusargs("BATCH");
        repeat (20) @(posedge clk); rst <= 0;
        repeat (200) @(posedge clk); cal <= 1;
        wait (dut.u_eth.mdio_init_done);
        physr <= 16'hAC00;                                        // 1000 Mbit/s, full duplex, link up
        wait (dut.u_eth.link_up); repeat (2000) @(posedge clk);
        if (dut.u_eth.speed != 2'b10 || !dut.u_eth.duplex) fail($sformatf("PHY status: speed %b duplex %b", dut.u_eth.speed, dut.u_eth.duplex));
        send_raw(msg(T_HELLO, 0, le32(1)));
        @(ack_ev); if (ack_exp != 1) fail($sformatf("HELLO ACK exp %0d", ack_exp));
        last_progress = cyc;
        $display("tb_gpu_core seed %s: host known at %0t", seed, $time);
        // ---- the display path: an image of the mode's size, written by WRITE_IMAGE (four rows a datagram), presented;
        //      then a whole frame off the HDMI lanes, pixel for pixel. It stays on screen: the scanout reads the one
        //      memory while the scene below renders, and the frame is compared again at the end. ----
        if (!$test$plusargs("NODISP")) begin
            bit [31:0] sp; bq wb;
            send_seq(T_CREATE_IMAGE, {le16(DHND), le16(16'h000D), le32(DBASE), le16(16'(DW * 4)), 8'h00, 8'h00,
                                      le16(16'(DW)), le16(16'(DH)), 8'd1, 8'd1, le16(16'h0)}, sp);
            for (int y = 0; y < DH; y += 4) begin
                wb = {le16(DHND), 8'd0, 8'd0, 8'h00, 8'h00, le16(16'h0), le16(16'd0), le16(16'd0), le16(16'(DW)), le16(16'(DH)),
                      le32(32'(y * DW)), le32(32'h0)};
                for (int i = 0; i < 4 * DW; i++) begin
                    dmod[y * DW + i] = dpix(i % DW, y + i / DW);
                    wb = {wb, le32(dpix(i % DW, y + i / DW))};
                end
                send_seq(T_WRITE_IMAGE, wb, sp);
            end
            send_seq(T_PRESENT, {le16(DHND), le16(16'h0000), le32(32'h0000_D15B)}, sp);
            expect_event(sp, EV_PRESENT, 32'h0000_D15B, 1, 6000);
            check_frame("after PRESENT");
            // FILL_IMAGE, COPY_IMAGE (1:1, and mirrored in x over part of the fill) and READ_IMAGE on the image on
            // screen: read back in its storage format, and seen on the HDMI lanes
            d_fill(8, 4, 16, 8, 32'h1122_33FF);
            d_copy(0, 0, 12, 6, 40, 30, 1'b0);
            d_copy(4, 2, 24, 12, 20, 34, 1'b1);
            d_read(32'h3A, "after FILL and COPY");
            check_frame("after FILL and COPY");
            // the hardware cursor: a shape, SHOW with a hot spot, a move over the unsequenced fast path, HIDE. The
            // display's cursor registers and its shape memory follow; the frames compared here are taken with it hidden.
            begin
                bit [31:0] cs [0:4095]; int bad;
                for (int i = 0; i < 4096; i++) cs[i] = {8'hFF, 24'(i * 24'h01_0203 + 24'h55)};
                for (int k = 0; k < 4096; k += 340) begin
                    wb = {8'd1, 8'd0, le16(16'h0), le16(16'(k)), le16(16'h0)};
                    for (int i = 0; i < 340 && k + i < 4096; i++) wb = {wb, le32(cs[k + i])};
                    send_seq(T_CURSOR, wb, sp);
                end
                send_seq(T_CURSOR, {8'd2, 8'd0, 8'h03, 8'd0, 8'd5, 8'd7, le16(16'h0), le16(16'd20), le16(16'd15)}, sp);
                wait_acked(60000); wait_frames(3);
                bad = 0;
                for (int i = 0; i < 4096; i++) if (dut.u_video.u_dout.u_post.cram[{dut.u_video.u_dout.u_post.c_bank, 12'(i)}] !== cs[i]) bad++;
                if (dut.u_video.u_dout.u_post.c_en !== 1'b1 || dut.u_video.u_dout.u_post.c_mode != 0 ||
                    $signed(dut.u_video.u_dout.u_post.c_ox) != 15 || $signed(dut.u_video.u_dout.u_post.c_oy) != 8 || bad != 0)
                    fail($sformatf("cursor SHOW: on %b mode %0d at %0d, %0d (expected on, mode 0, at 15, 8), %0d shape words differ",
                                   dut.u_video.u_dout.u_post.c_en, dut.u_video.u_dout.u_post.c_mode,
                                   $signed(dut.u_video.u_dout.u_post.c_ox), $signed(dut.u_video.u_dout.u_post.c_oy), bad));
                send_raw(msg(T_CURSOR_POS, 0, {le16(16'd40), le16(16'd30)}));
                wait_frames(3);
                if ($signed(dut.u_video.u_dout.u_post.c_ox) != 35 || $signed(dut.u_video.u_dout.u_post.c_oy) != 23)
                    fail($sformatf("cursor fast path: at %0d, %0d (expected 35, 23)",
                                   $signed(dut.u_video.u_dout.u_post.c_ox), $signed(dut.u_video.u_dout.u_post.c_oy)));
                send_seq(T_CURSOR, {8'd3, 8'd0, le16(16'h0)}, sp);
                wait_acked(60000); wait_frames(3);
                if (dut.u_video.u_dout.u_post.c_en !== 1'b0) fail("cursor HIDE: still on");
                else $display("tb_gpu_core: cursor: shape, SHOW, fast-path move and HIDE reached the display");
            end
        end
        // ---- the pixel side's resources and draw state (ab_<seed>_cmds.hex up to the FLUSH; FLUSH and FENCE kept) ----
        fd = $fopen({"tools/gen/ab_", seed, "_cmds.hex"}, "r");
        if (fd == 0) begin $display("TB_FAIL tb_gpu_core: no tools/gen/ab_%s_cmds.hex (python3 tools/b_ref.py aframe %s)", seed, seed); $finish; end
        n = 0; flush_n = 0; fence_n = 0; nb = 0; nmw = 0;
        forever begin
            r = $fscanf(fd, "%h", n);
            if (r != 1 || n == 0) break;
            for (int i = 0; i < n; i++) r = $fscanf(fd, "%h", w[i]);
            if (w[0][23:16] == T_CREATE_BUFFER) w[3] = w[3] + PBUF_MOVE;   // body word 1 = the buffer's base
            if (w[0][23:16] == T_FLUSH) begin
                flush_n = n; for (int i = 0; i < n; i++) flush_w[i] = w[i];
                if ($test$plusargs("SKIP")) flush_w[2][26] = 1'b1;          // body word 0 {flags, image}: flags bit 10
            end
            else if (w[0][23:16] == T_FENCE) begin fence_n = n; for (int i = 0; i < n; i++) fence_w[i] = w[i]; end
            else begin
                send_words(w, n, s, 0, ix); nb++;
                if (w[0][23:16] == T_MEM_WRITE) begin                      // the initial memory (target, depth-stencil image): kept for the second frame
                    if (nmw == MWMAX) fail($sformatf("more than %0d MEM_WRITEs: the second frame's memory cannot be restored", MWMAX));
                    else begin mw_n[nmw] = n; for (int i = 0; i < n; i++) mw[nmw][i] = w[i]; nmw++; end
                end
            end
        end
        $fclose(fd);
        batch_flush(); wait_acked(60000);
        $display("tb_gpu_core: %0d pixel-side commands sent (%0d batches) at %0t", nb, n_batch, $time);
        // ---- the geometry side's draw: the buffers from the DDR image, the command stream ----
        fd = $fopen({"tools/gen/av_", seed, "_ddr.hex"}, "r");
        while ($fscanf(fd, "%h %h", bi, bd) == 2) for (k = 0; k < 8; k++) img[longint'(bi) * 8 + k] = bd[k*32 +: 32];
        $fclose(fd);
        fd = $fopen({"tools/gen/as_", seed, "_cmds.hex"}, "r");
        nb = 0;
        while ($fscanf(fd, "%h", bd) == 1) begin
            if (bd[31:24] == Q_MARK) begin
                ty = bd[23:16]; blen_ = bd[15:0]; body.delete();
                for (k = 0; k < (blen_ + 31) / 32; k++) begin
                    void'($fscanf(fd, "%h", bd));
                    for (int j = 0; j < 32 && body.size() < blen_; j++) body.push_back(bd[j*8 +: 8]);
                end
                send_cmd(ty, body, ty == T_FENCE, s, ix); nb++;
                if (ty == T_FENCE) expect_event(s, EV_FENCE, 32'h5EED, 1, 200000, ix);   // through the command queue: its EVENT comes back
                if (ty == T_CREATE_BUFFER) begin
                    longint base_w = gle32(body, 4) / 4, size = gle32(body, 8) / 4, used = 0;
                    bit [15:0] h = {body[1], body[0]};
                    batch_flush();                                          // the uploads below must follow the CREATE_BUFFER
                    foreach (img[ak]) if (ak >= base_w && ak < base_w + size && ak - base_w + 1 > used) used = ak - base_w + 1;
                    size = (used + 7) / 8 * 8;
                    for (longint o = 0; o < size; o += 350) begin
                        bq d; longint nw = (size - o > 350) ? 350 : size - o;
                        d.delete();
                        for (longint ww = 0; ww < nw; ww++) begin
                            bit [31:0] v = img.exists(base_w + o + ww) ? img[base_w + o + ww] : 32'h0;
                            d = {d, le32(v)};
                        end
                        send_seq(T_WRITE_BUFFER, {le16(h), le16(0), le32(32'(o * 4)), d}, s);
                    end
                    wait_acked(60000);
                end
            end
        end
        $fclose(fd);
        batch_flush();
        $display("tb_gpu_core: draw sent (%0d commands, %0d batches so far), records %0d at %0t", nb, n_batch, dut.u_geom.tri_count, $time);
        // ---- +ABORT: a FLUSH the command processor rejects (a handle with the image bit but no image): the frame is
        //      streamed regardless, the render engine consumes and drops it (discard mode: every FLUSH owns one frame of
        //      the stream), then ERR_HANDLE. The real frame below must then still come out bit-exact, nothing left queued.
        if ($test$plusargs("ABORT")) begin
            reg [31:0] bad_w [0:300]; reg [31:0] sbad;
            for (int i = 0; i < flush_n; i++) bad_w[i] = flush_w[i];
            bad_w[2][15:0] = 16'hCC00;
            send_words(bad_w, flush_n, sbad, 1, ix);
            expect_event(sbad, EV_ERROR, {24'h0, ERR_HANDLE}, 1, 6000, ix);
            t = 0; while ((dut.rs_level != 0 || dut.g_rbusy) && t < 400_000) begin @(posedge clk); t++; end
            $display("tb_gpu_core: rejected FLUSH: ERR_HANDLE at %0t after its frame was dropped; render queue %0d beats, frames %0d",
                     $time, dut.rs_level, dut.rd_frames);
            if (dut.rs_level != 0) fail("render beats of the rejected frame still queued");
            n_abort_ev = 1;
        end
        // ---- FLUSH (the frame is walked and rendered); then the same draw's geometry commands again as a SECOND FRAME
        //      while the first still renders; the initial memory (the target and the depth-stencil image) is written again
        //      by the file's MEM_WRITEs, which queue behind the first FLUSH, so the second frame reproduces the golden
        //      exactly; then its FLUSH and the FENCE ----
        // ---- the command processor held as a game's backlog holds it, so it has not reached the FLUSH while the frame is
        //      walked; then, before it is let go:
        //      +TOABORT    the frame is given up after RENDER_TIMEOUT (2 ms here): it ends in-band (FRAME_END with its abort
        //                  bit), the command processor pairs it with the FLUSH: ERR_RENDER, the second frame below
        //                  bit-exact. The walk must still run at the timeout: compile with TB_RSQ_AW8.
        //      +TOTAIL     the walk has ended, the frame's tail waits in the render stream queue: the first timeout leaves
        //                  the frame alone (nothing to end in-band), the command processor is let go before the second: no
        //                  error, no wipe, both frames render.
        //      +TOSYNC     as +TOTAIL, but the command processor stays held: after twice the timeout the frame is wiped (the
        //                  queued beats and the FLUSH in the command queue are dropped): ERR_RENDER, the second frame
        //                  bit-exact.
        to_abort = $test$plusargs("TOABORT"); to_tail = $test$plusargs("TOTAIL"); to_sync = $test$plusargs("TOSYNC");
        held = to_abort || to_tail || to_sync;
        if (held) begin
            @(negedge clk); force dut.u_cmdq.c_ready = 1'b0; force dut.u_cp.c_valid = 1'b0;
            rs0 = n_rs_in; wp0 = dut.c_wipes;
        end
        send_words(flush_w, flush_n, s, held, ix);
        t0 = $time; in_frame = 1;
        if (held) begin
            sflush = s;
            t = 0; while (n_rs_in - rs0 < 64 && t < 400_000) begin @(posedge clk); t++; end
            if (n_rs_in - rs0 < 64) fail("no render beats queued while the command processor is held");
            if (to_abort) begin
                t = 0; while (!dut.u_disp.u_rmon.r_aborted && dut.u_disp.u_rmon.r_active && t < 400_000) begin @(posedge clk); t++; end
                if (!dut.u_disp.u_rmon.r_aborted) fail("no RENDER_TIMEOUT abort while the command processor is held (the walk must still run then: TB_RSQ_AW8)");
                repeat (2000) @(posedge clk);
                if (dut.c_wipes != wp0) fail("a wipe after the timeout abort");
            end else begin
                t = 0; while (dut.g_rwalk && t < 400_000) begin @(posedge clk); t++; end
                if (dut.g_rwalk || !dut.rs_held || !dut.u_disp.u_rmon.r_active || dut.u_disp.u_rmon.rt >= 200_000)
                    fail($sformatf("the walk did not end with its tail queued before the timeout (walk %b, tail %b, monitor %b at %0d cycles, %0d beats queued)",
                                   dut.g_rwalk, dut.rs_held, dut.u_disp.u_rmon.r_active, dut.u_disp.u_rmon.rt, dut.rs_level));
                t = 0; while (dut.u_disp.u_rmon.rt < 202_000 && dut.u_disp.u_rmon.r_active && t < 400_000) begin @(posedge clk); t++; end
                if (!dut.u_disp.u_rmon.r_active || dut.u_disp.u_rmon.r_aborted || dut.c_wipes != wp0 || !dut.rs_held)
                    fail($sformatf("the queued frame did not outlast the first timeout (monitor %b, aborted %b, wipes %0d, tail %b)",
                                   dut.u_disp.u_rmon.r_active, dut.u_disp.u_rmon.r_aborted, dut.c_wipes - wp0, dut.rs_held));
                if (to_sync) begin
                    t = 0; while (dut.c_wipes == wp0 && t < 400_000) begin @(posedge clk); t++; end
                    if (dut.c_wipes == wp0) fail("no wipe after twice the timeout");
                    repeat (8) @(posedge clk);
                    if (!dut.u_disp.u_rmon.r_aborted && !dut.u_disp.u_rmon.rerr_pend) fail("the queued frame was not dropped with the wipe");
                    if (dut.rs_level != 0) fail($sformatf("%0d render beats still queued after the wipe", dut.rs_level));
                end
            end
            $display("tb_gpu_core: command processor held at %0t: b_render ms %0d, render queue %0d beats, %0d beats queued in all, aborted %b, wipes %0d",
                     $time, dut.u_render.u_seq.ms, dut.rs_level, n_rs_in - rs0, dut.u_disp.u_rmon.r_aborted, dut.c_wipes - wp0);
            @(negedge clk); release dut.u_cmdq.c_ready; release dut.u_cp.c_valid;
            hang_armed = 1;
            if (to_abort || to_sync) begin
                expect_event(sflush, EV_ERROR, {24'h0, ERR_RENDER}, 1, 6000, ix);
                n_abort_ev = 1;
            end
            if (to_tail) begin                                    // the frame ends as any other, well before the wipe
                t = 0; while (dut.u_disp.u_rmon.r_active && t < 190_000) begin @(posedge clk); t++; end
                if (dut.u_disp.u_rmon.r_active || dut.u_disp.u_rmon.r_aborted || dut.c_wipes != wp0)
                    fail($sformatf("the queued frame did not end cleanly once it was taken (monitor %b, aborted %b, wipes %0d)",
                                   dut.u_disp.u_rmon.r_active, dut.u_disp.u_rmon.r_aborted, dut.c_wipes - wp0));
            end
        end
        if (!$test$plusargs("ONEFRAME")) begin
            fd = $fopen({"tools/gen/as_", seed, "_cmds.hex"}, "r");
            nb = 0;
            while ($fscanf(fd, "%h", bd) == 1) begin
                if (bd[31:24] == Q_MARK) begin
                    ty = bd[23:16]; blen_ = bd[15:0]; body.delete();
                    for (k = 0; k < (blen_ + 31) / 32; k++) begin
                        void'($fscanf(fd, "%h", bd));
                        for (int j = 0; j < 32 && body.size() < blen_; j++) body.push_back(bd[j*8 +: 8]);
                    end
                    if (ty >= 8'h51 && ty <= 8'h56) begin send_cmd(ty, body, 0, s, ix); nb++; end   // the geometry commands only
                end
            end
            $fclose(fd);
            batch_flush();
            $display("tb_gpu_core: second frame's geometry sent (%0d commands) at %0t; render side busy %b", nb, $time, dut.g_rbusy);
            for (int i = 0; i < nmw; i++) begin send_words(mw[i], mw_n[i], s, 0, ix); if (i % 8 == 7) begin batch_flush(); wait_acked(60000); end end
            batch_flush(); wait_acked(60000);
            send_words(flush_w, flush_n, s, 0, ix);
            $display("tb_gpu_core: the initial memory written again (%0d MEM_WRITEs) and the second FLUSH sent at %0t", nmw, $time);
        end
        send_words(fence_w, fence_n, sfence, 1, ix);              // +BATCH: in the batch after the FLUSH, its EVENT carries its index
        expect_event(sfence, EV_FENCE, 32'h5EED, 1, 16000, ix);   // two frames of these sizes take < 4 ms: a stall fails fast
        if (use_batch) $display("tb_gpu_core: FENCE answered under batch seq %0d sub-message %0d (%0d batches sent)", sfence, ix, n_batch);
        in_frame = 0;
        $display("tb_gpu_core: FENCE back at %0t (%0t after the FLUSH): walk quads %0d in the last frame, %0d primitive-band visits in all frames, %0d render beats, render quads %0d launched + %0d early-depth rejects, frames %0d, draws %0d",
                 $time, $time - t0, dut.u_geom.c_quads, dut.g_c_vis, n_rs_in, dut.rd_quads, dut.rd_ezrej, dut.rd_frames, dut.cp_draws);
        // ---- the target (and the depth-stencil image) in the DDR ----
        fd = $fopen({"tools/gen/ab_", seed, "_params.hex"}, "r");
        r = $fscanf(fd, "%h %h %h %h %h", pv[0], pv[1], pv[2], pv[3], c16);
        for (int i = 5; i < 24; i++) r = $fscanf(fd, "%h", pv[i]);
        $fclose(fd);
        base = pv[0]; W = pv[2]; H = pv[3]; bpp = (pv[16] == 0) ? 4 : 2;
        $display("tb_gpu_core: target %0d x %0d format %0d, depth %0d bits, depth-stencil image %0d", W, H, pv[16], pv[17] ? 16 : 24, pv[18]);
        mem_read(8'd1, base * 4, H * pv[1] * 32, 32'h3D);
        fd = $fopen({"tools/gen/ab_", seed, "_expect.hex"}, "r"); bad = 0;
        for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
            reg [31:0] got; int off;
            r = $fscanf(fd, "%h", e);
            off = y * pv[1] * 32 + x * bpp;
            got = 0; for (int q = 0; q < bpp; q++) got[q*8 +: 8] = rd_bytes[32'h3D].exists(off + q) ? rd_bytes[32'h3D][off + q] : 8'hXX;
            if (got !== e) begin bad++; if (bad < 10 || (bad < 400 && x == 0) || (bad % 50 == 0)) $display("  pixel (%0d, %0d): %h, expected %h (differing pixel %0d)", x, y, got, e, bad); end
        end
        $fclose(fd);
        if (bad) fail($sformatf("%0d pixels differ", bad)); else $display("tb_gpu_core: %0d pixels bit-exact", W * H);
        if (pv[18]) begin
            mem_read(8'd1, longint'(pv[19]) * 4, H * pv[20] * 32, 32'h3E);
            fd = $fopen({"tools/gen/ab_", seed, "_expect_ds.hex"}, "r"); bad = 0;
            for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) begin
                reg [31:0] got; int off;
                r = $fscanf(fd, "%h", e);
                off = y * pv[20] * 32 + x * 4;
                got = 0; for (int q = 0; q < 4; q++) got[q*8 +: 8] = rd_bytes[32'h3E].exists(off + q) ? rd_bytes[32'h3E][off + q] : 8'hXX;
                if (got !== e) begin bad++; if (bad < 80) $display("  depth-stencil (%0d, %0d): %h, expected %h", x, y, got, e); end
            end
            $fclose(fd);
            if (bad) fail($sformatf("%0d depth-stencil words differ", bad)); else $display("tb_gpu_core: depth-stencil image bit-exact");
        end
        // ---- the same memory through the dispatcher's MEM_READ: the first rows of the target ----
        begin
            int len = (H * pv[1] * 32 > 1024) ? 1024 : H * pv[1] * 32; int nd = 0;
            mem_read(8'd0, base * 4, len, 32'h3F);
            for (int i = 0; i < len; i++)
                if (!rd_bytes[32'h3F].exists(i) || !rd_bytes[32'h3D].exists(i) || rd_bytes[32'h3F][i] !== rd_bytes[32'h3D][i]) nd++;
            if (nd) fail($sformatf("%0d of %0d bytes differ between the dispatcher's and the command processor's MEM_READ", nd, len));
            else $display("tb_gpu_core: %0d bytes the same through both MEM_READ paths", len);
        end
        // ---- the heap's bounds, for a buffer of each side: taken at the heap's first and last addresses (an error
        //      EVENT for one of these would come before the refusals' and fail them); refused in the triangle records,
        //      in the draw buckets above the heap, and across the heap's end ----
        heap_buf(16'h03F0, HEAP_LO, 32'h20, 0);            heap_buf(16'h83F0, HEAP_LO + 32'h20, 32'h20, 0);
        heap_buf(16'h03F1, HEAP_HI - 32'h40, 32'h20, 0);   heap_buf(16'h83F1, HEAP_HI - 32'h20, 32'h20, 0);
        heap_buf(16'h03F2, 32'h1000_0000, 32'h100, 1);     heap_buf(16'h83F2, 32'h1000_0000, 32'h100, 1);
        heap_buf(16'h03F2, HEAP_HI, 32'h100, 1);           heap_buf(16'h83F2, HEAP_HI, 32'h100, 1);
        heap_buf(16'h03F2, HEAP_HI - 32'h20, 32'h40, 1);   heap_buf(16'h83F2, HEAP_HI - 32'h20, 32'h40, 1);
        wait_acked(60000);
        $display("tb_gpu_core: heap bounds checked on both sides (%0d refusals)", n_heap_ev);
        // ---- the presented image is still on screen after the frames rendered beside it ----
        if (!$test$plusargs("NODISP")) check_frame("after the scene");
        // ---- final status ----
        send_raw(msg(T_STATUS_REQ, 0, {}));
        begin int n0 = n_status; t = 0; while (n_status == n0 && t < 100000) begin @(posedge clk); t++; end end
        $display("tb_gpu_core final: layout %0d flags %h | cmds %0d errs %0d fwd %0d pixel-side events %0d | quads %0d render queue %0d | command queue words %0d in %0d out, commands %0d, wait %0d, wipes %0d | resends %0d mig %0d",
                 st_w[1], st_w[3], st_w[28], st_w[29], st_w[43], st_w[44], st_w[86], st_w[87][31:16], st_w[76], st_w[77], st_w[70], st_w[78],
                 st_w[79][15:0], n_resend, mig_err);
        if (!st_w[3][29]) fail("STATUS flags: the one-address-space bit is not set");
        if (st_w[71] != HEAP_LO || st_w[72] != HEAP_HI) fail($sformatf("STATUS heap bounds %h .. %h", st_w[71], st_w[72]));
        if (n_err_ev != n_abort_ev + n_heap_ev) fail($sformatf("%0d error events (%0d expected)", n_err_ev, n_abort_ev + n_heap_ev));
        begin : SKIPCNT                                           // the bands left out: per frame walked to the end
            int nsk = 0;
            if ($test$plusargs("SKIP")) begin
                fd = $fopen({"tools/gen/ab_", seed, "_skip_count.hex"}, "r");
                if (fd == 0 || $fscanf(fd, "%d", nsk) != 1) fail("no ab_<seed>_skip_count.hex");
                if (fd != 0) $fclose(fd);
            end
            $display("tb_gpu_core: %0d bands left out in %0d frames (%0d per frame expected)", st_w[122], n_walked, nsk);
            if (!to_abort && !to_sync && st_w[122] != 32'(nsk * n_walked))
                fail($sformatf("%0d bands left out, %0d expected", st_w[122], nsk * n_walked));
        end
        if (st_w[40][31:16] != 0) fail($sformatf("%0d scanout underruns", st_w[40][31:16]));
        if (st_w[87][31:16] != 0) fail("render beats still queued");
        if (st_w[76] != st_w[77]) fail("command words still queued");
        if (n_rs_in == 0) fail("no render beat queued");
        errs += mig_err;
        if (errs == 0) $display("TB_PASS tb_gpu_core %s", seed); else $display("TB_FAIL tb_gpu_core %s errors=%0d", seed, errs);
        $finish;
    end
    initial begin #400ms; $display("TB_FAIL tb_gpu_core TIMEOUT: dispatcher st %0d g_busy %b walk st %0d render queue %0d beats (%0d in, %0d out) render quads %0d",
                                    dut.u_disp.u_seq.st, dut.g_busy, dut.u_geom.u_rn.u_walk.st, dut.rs_level, n_rs_in, n_rs_out, dut.rd_quads); $finish; end
endmodule
`default_nettype wire
