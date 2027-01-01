// tri_binner2 — the geometry stage's two-bank binner.
// Given a setup primitive that has already been written to its record (the caller supplies its index) and the band range
// [band_lo, band_hi] it covers, the binner APPENDS the primitive to each covered band's linked bin list (so head -> next
// walk == GL SUBMISSION ORDER, required for ES2 alpha blending):
//   * BIN_HEADS — ON-CHIP table, one entry per band and bank = {pending, count, head, tail}. head = oldest entry (front
//     of the list), tail = newest. Empty when count == 0. pending: the band's pending line (below) holds entries the pool
//     does not have yet.
//   * BINLIST   — DDR linked-list pool of 8-byte entries {flags[7:0], next[23:0]}, {draw id, tri idx}, 4 entries per 32-byte
//     line. flags = {first[7], 0, TRI bursts[3:0]}: the entry's band is the primitive's first, where the render
//     side sends its TRI item, and the item's burst count — so a_render's fetcher can issue a visit's reads without waiting
//     for its header.
//     CHUNKED: a band's entries are allocated in chunks of 4 consecutive entries (one line); the next entry of a
//     band goes to the slot after its tail while the chunk has room, a full chunk links to a fresh one. The explicit next
//     pointers stay, so the render side's walk (a_render: head -> next, count entries) does not depend on the chunks.
//   * the PENDING LINES — on chip, one line per band: the band's open chunk, of every entry the bits that carry
//     information ({first, TRI bursts, draw id, record index}). An entry is put into its lane of the line, with no DDR
//     write; the pool's form is made when the line leaves (the next field of an entry inside a chunk is the slot after
//     its own). The line goes to the pool as ONE burst when the band's next entry opens a new chunk (the last
//     entry's next field is known then: the new chunk's first slot), and in the FLUSH SWEEP for a chunk that is still
//     open: with flush high and the binner idle, every band whose line is ahead of the pool has the lanes filled so far
//     written (the last next = NULL). A chunk can still take entries after a sweep: the line stays here, and the
//     chunk's end or the next sweep writes it again, whole. dirty: some band's line is ahead of the pool. A lane of
//     the pool is written only with a complete entry, and a lane no entry uses is never written.
//     The lines belong to the bank being built alone (the other bank's were swept before its frame was handed over).
// TWO BANKS: the heads table and the pool exist twice; the geometry side (clear, push, sweep) works on bank push_bank
// while the render side's query port reads bank q_bank, so the next frame's binning runs while the previous frame is
// walked. Each bank has its own bump allocator (chunks), rewound by its clear.
// The pool writes leave as JOBS (a line's address, its data, the lanes to write), one at a time, to the geometry
// stage's write queue; the binner goes on with the next band meanwhile.
`default_nettype none
module tri_binner2 #(
    parameter int NBANDS  = 400,            // max bands (e.g. 800 lines / NLINES=2)
    parameter int IDX_W   = 20,             // record index width
    parameter int DID_W   = 12,             // per-draw state-bucket id width; requires IDX_W+DID_W==32 (BINLIST low word)
    parameter int TRI_W   = 18,             // the record index's bits in use: a bank holds at most 2^TRI_W records (the pending
                                            // lines keep these; 19 with a 12-bit draw id still fill 36-bit block RAM words)
    parameter int PTR_W   = 23,             // BINLIST entry index width (8M @ 64MB/8B)
    parameter int COUNT_W = 16,             // per-band primitive count
    parameter [28:0] BINLIST_BASE = 29'h1200000,  // MM_BINLIST (app_addr units): bank 0's pool
    parameter [28:0] POOL_W = 29'h800000,   // words per pool (32 MB: 2^22 entries of 8 B); bank 1's pool follows bank 0's
    parameter int POOL_ENTRIES = 1 << 22,   // entries a pool holds (8 B each, a multiple of 4): pushes beyond it are dropped and flagged
    localparam int BANDW  = $clog2(NBANDS+1)   // +1: holds the COUNT, not just an index
)(
    input  wire        clk, rst,
    // control
    input  wire        clear,               // sweep BIN_HEADS of bank push_bank empty (frame start)
    output wire        clear_done,
    output wire        busy,
    output reg         ovf,                 // sticky until clear: the pool overflowed or a band's count saturated (entries lost)
    input  wire        push_bank,           // the bank the geometry side builds (clear, pushes, sweep)
    input  wire        flush,               // level: while idle, write every pending line that is ahead of the pool
    output reg         dirty,               // level: a pending line is ahead of the pool
    // primitive input (one set-up primitive, already in its record)
    input  wire        push_valid,
    output wire        push_ready,
    input  wire [IDX_W-1:0]  tri_idx,
    input  wire [DID_W-1:0]  draw_id,             // per-draw state-bucket id (stamped into the BINLIST entry)
    input  wire [BANDW-1:0]  band_lo, band_hi,   // inclusive covered-band range
    input  wire [3:0]        tri_nb,              // the record's TRI bursts (after the header burst): into the entries' flags
    // BIN_HEADS query port (render phase) — q_* valid 1 cycle after q_band
    input  wire               q_bank,            // the bank the render side walks
    input  wire [BANDW-1:0]   q_band,
    output wire [PTR_W-1:0]    q_head,
    output wire [COUNT_W-1:0]  q_count,
    output wire                q_valid_head,   // band non-empty
    // pool write jobs: one line (job_addr, app_addr units), the lanes of job_data to write (lane k = entry k of the line)
    output reg         job_valid,
    input  wire        job_ready,
    output reg  [28:0] job_addr,
    output reg  [255:0] job_data,
    output reg  [3:0]  job_lanes,
    output wire [3:0]  dbg_st                    // debug: binner FSM state for status readback
);
    localparam int TW = COUNT_W + 2*PTR_W;      // BIN_HEADS entry = {pending, count, head, tail}: TW + 1 bits
    localparam [23:0] NULL24    = 24'hFFFFFF;    // end-of-list sentinel in entry.next

    // ---- BIN_HEADS table, both banks (on-chip, simple dual-port: FSM r/w on the geometry bank + query read on the render bank) ----
    (* ram_style="block" *) reg [TW:0] heads [0:2*NBANDS-1];
    reg [BANDW-1:0] a_addr; reg [TW:0] a_wdata; reg a_we; reg [TW:0] a_rdata;
    reg bank_r;                                   // the geometry bank of the job in progress (latched with the push / clear / sweep)
    // bank 1's entries follow bank 0's NBANDS entries (BANDW counts 0..NBANDS, so {bank, band} would overshoot the table)
    wire [BANDW:0] a_idx = {1'b0, a_addr} + (bank_r ? (BANDW+1)'(NBANDS) : '0);
    wire [BANDW:0] q_idx = {1'b0, q_band} + (q_bank ? (BANDW+1)'(NBANDS) : '0);
    always @(posedge clk) begin
        if (a_we) heads[a_idx] <= a_wdata;
        a_rdata <= heads[a_idx];
    end
    reg [TW:0] b_rdata;
    always @(posedge clk) b_rdata <= heads[q_idx];
    assign q_head       = b_rdata[2*PTR_W-1:PTR_W];
    assign q_count      = b_rdata[TW-1:2*PTR_W];
    assign q_valid_head = (b_rdata[TW-1:2*PTR_W] != 0);

    // ---- the pending lines (block RAM, one per band and a RAM per lane: read with the band's heads entry; the new entry's
    //      lane written with it) ----
    localparam int EW = 1 + 4 + DID_W + TRI_W;     // a lane: {first, TRI bursts, draw id, record index}
    reg [BANDW-1:0] p_wa; reg [EW-1:0] p_wdata; reg [3:0] p_we; wire [EW-1:0] p_rdata [0:3];
    genvar gn;
    generate for (gn = 0; gn < 4; gn = gn + 1) begin : PL
        (* ram_style="block" *) reg [EW-1:0] pend [0:NBANDS-1];
        reg [EW-1:0] rd;
        always @(posedge clk) begin
            if (p_we[gn]) pend[p_wa] <= p_wdata;
            rd <= pend[a_addr];
        end
        assign p_rdata[gn] = rd;
    end endgenerate

    // ---- chunk allocators (one per bank, in entries: a chunk = 4) + the latched push job ----
    reg [PTR_W-1:0]  next_free [0:1];
    reg [PTR_W-1:0]  ptr_r, old_head_r, old_tail_r;
    reg [COUNT_W-1:0] old_cnt_r;
    reg [TRI_W-1:0]  tri_r;
    reg [DID_W-1:0]  did_r;                       // per-draw state-bucket id, latched with the primitive
    reg [BANDW-1:0]  band_r, band_hi_r, band_lo_r;
    reg [3:0]        nb_r;                        // the TRI bursts, latched with the primitive
    reg [BANDW-1:0]  t_lo, t_hi;                  // the bands pushed to since the clear: the sweep's range
    reg [BANDW-1:0]  f_band;                      // the sweep's band
    wire [PTR_W-1:0] nf = next_free[bank_r];
    wire [28:0] pool_base = BINLIST_BASE + (bank_r ? POOL_W : 29'd0);

    typedef enum logic [3:0] {B_IDLE,B_CLR,B_RD,B_RD2,B_JOB,B_UPD,B_UPD2,F_RD,F_RD2,F_JOB,F_NEXT} st_t; st_t st;

    // the band's line in the pool's form, entries {flags, next, {draw id, record index}} (requires IDX_W+DID_W==32): the
    // next field is the slot after the entry's own (the chunk is the tail's); the entry of a full chunk's last lane links to
    // the new chunk's first slot (ptr_r), the sweep's last entry ends the list. (The lanes after the sweep's last entry
    // hold nothing of this chunk: job_lanes leaves them out.)
    wire         sweep = (st == F_JOB);
    wire [255:0] line_out;
    generate for (gn = 0; gn < 4; gn = gn + 1) begin : LO
        wire [EW-1:0] e = p_rdata[gn];
        wire          last = sweep && (gn == 3 || old_tail_r[1:0] == 2'(gn));
        wire [23:0]   nxt  = (gn == 3) ? 24'(ptr_r) : 24'({old_tail_r[PTR_W-1:2], 2'(gn + 1)});
        assign line_out[gn*64 +: 64] = {e[EW-1], 3'd0, e[EW-2 -: 4], last ? NULL24 : nxt, e[TRI_W +: DID_W], IDX_W'(e[TRI_W-1:0])};
    end endgenerate
    wire job_free = !job_valid || job_ready;

    reg [BANDW:0] csweep;                       // clear sweep counter (0..NBANDS)

    assign busy       = (st != B_IDLE) | job_valid;
    assign dbg_st     = st;                      // debug tap for the network status readback
    assign push_ready = (st == B_IDLE) & ~clear;
    assign clear_done = (st == B_IDLE);

    always @(posedge clk) begin
        if (rst) begin
            st<=B_IDLE; a_we<=0; p_we<=4'd0; job_valid<=0; dirty<=1'b0;
            next_free[0]<=0; next_free[1]<=0; bank_r<=1'b0; ovf<=1'b0; t_lo<='1; t_hi<='0;
        end else begin
            a_we<=0; p_we<=4'd0;
            if (job_ready) job_valid<=1'b0;
            case (st)
                B_IDLE: begin
                    // Frame start: empty the bank's bins AND rewind its allocator (the pool is per frame: each frame's
                    // entries are consumed by the render before the bank's next clear); lines still pending are given up
                    if (clear) begin
                        csweep<=0; next_free[push_bank]<=0; bank_r<=push_bank; ovf<=1'b0; dirty<=1'b0; t_lo<='1; t_hi<='0; st<=B_CLR;
                    end
                    // a push with a full pool (the primitive needs up to band_hi - band_lo + 1 chunks; checked per band
                    // below as well) is taken and dropped: the handshake completes, the flag records the loss
                    else if (push_valid && next_free[push_bank] >= PTR_W'(POOL_ENTRIES)) ovf<=1'b1;
                    else if (push_valid) begin
                        tri_r<=tri_idx[TRI_W-1:0]; did_r<=draw_id; band_r<=band_lo; band_hi_r<=band_hi; band_lo_r<=band_lo; nb_r<=tri_nb; bank_r<=push_bank;
                        if (band_lo < t_lo) t_lo<=band_lo;
                        if (band_hi > t_hi) t_hi<=band_hi;
                        a_addr<=band_lo; st<=B_RD;          // kick read of first band's entry
                    end
                    else if (flush && dirty) begin bank_r<=push_bank; f_band<=t_lo; a_addr<=t_lo; st<=F_RD; end
                end
                B_CLR: begin                                 // BIN_HEADS[*] <- {0,0,0,0} (empty, nothing pending)
                    a_we<=1'b1; a_wdata<={(TW+1){1'b0}}; a_addr<=csweep[BANDW-1:0];
                    if (csweep==NBANDS) begin a_we<=0; st<=B_IDLE; end
                    else csweep<=csweep+1'b1;
                end
                B_RD:  st<=B_RD2;                            // BRAM read latency
                B_RD2: begin : RD2                           // a_rdata = {pending, count, head, tail}: where the new entry goes
                    reg [PTR_W-1:0] tl; reg [COUNT_W-1:0] cn; reg room;
                    tl = a_rdata[PTR_W-1:0]; cn = a_rdata[TW-1:2*PTR_W];
                    room = (cn != 0) && (tl[1:0] != 2'b11);               // the band's chunk has a free slot after its tail
                    old_tail_r<=tl; old_head_r<=a_rdata[2*PTR_W-1:PTR_W]; old_cnt_r<=cn;
                    // no room for this band's entry (pool full for a new chunk, or the band's count would wrap): drop the rest
                    // of the primitive's bands and flag it (the render would walk count mod 2^COUNT_W entries otherwise)
                    if ((!room && nf >= PTR_W'(POOL_ENTRIES)) || (&cn)) begin ovf<=1'b1; st<=B_IDLE; end
                    else if (room) begin ptr_r<=tl+1'b1; st<=B_UPD; end
                    else begin
                        ptr_r<=nf; next_free[bank_r]<=nf+PTR_W'(4);
                        st<=(cn != 0) ? B_JOB : B_UPD;       // the band's full chunk goes to the pool first
                    end
                end
                B_JOB: if (job_free) begin                   // BINLIST[the full chunk's line] <- its four entries
                    job_valid<=1'b1; job_addr<=pool_base + ({6'd0, old_tail_r[PTR_W-1:2]} << 3); job_data<=line_out; job_lanes<=4'b1111;
                    st<=B_UPD;
                end
                B_UPD: begin                                 // BIN_HEADS[band] <- {pending, count+1, head, tail=ptr}; the entry's lane
                    a_we<=1'b1; a_addr<=band_r;
                    a_wdata<={ 1'b1, old_cnt_r+1'b1, (old_cnt_r==0)?ptr_r:old_head_r, ptr_r };
                    p_we<=4'd1 << ptr_r[1:0]; p_wa<=band_r; p_wdata<={band_r == band_lo_r, nb_r, did_r, tri_r}; dirty<=1'b1;
                    st<=B_UPD2;
                end
                B_UPD2: begin                                // the two writes committed
                    if (band_r==band_hi_r) st<=B_IDLE;
                    else begin band_r<=band_r+1'b1; a_addr<=band_r+1'b1; st<=B_RD; end
                end
                // ---- the sweep over the bands pushed to: a pending line -> the pool, its heads entry no longer pending
                F_RD:  st<=F_RD2;                            // BRAM read latency
                F_RD2: begin
                    old_tail_r<=a_rdata[PTR_W-1:0]; old_head_r<=a_rdata[2*PTR_W-1:PTR_W]; old_cnt_r<=a_rdata[TW-1:2*PTR_W];
                    if (a_rdata[TW] && a_rdata[TW-1:2*PTR_W] != 0) st<=F_JOB;
                    else if (f_band==t_hi) begin dirty<=1'b0; st<=B_IDLE; end
                    else begin f_band<=f_band+1'b1; a_addr<=f_band+1'b1; st<=F_RD; end
                end
                F_JOB: if (job_free) begin                   // BINLIST[the open chunk's line] <- the entries it holds so far
                    job_valid<=1'b1; job_addr<=pool_base + ({6'd0, old_tail_r[PTR_W-1:2]} << 3); job_data<=line_out;
                    job_lanes<=4'b1111 >> (2'd3 - old_tail_r[1:0]);
                    a_we<=1'b1; a_wdata<={1'b0, old_cnt_r, old_head_r, old_tail_r};
                    st<=F_NEXT;
                end
                F_NEXT: begin                                // the heads write committed
                    if (f_band==t_hi) begin dirty<=1'b0; st<=B_IDLE; end
                    else begin f_band<=f_band+1'b1; a_addr<=f_band+1'b1; st<=F_RD; end
                end
                default: st<=B_IDLE;
            endcase
        end
    end
    // synthesis translate_off
    if (IDX_W + DID_W != 32 || TRI_W > IDX_W) $error("tri_binner2: IDX_W + DID_W must be 32, TRI_W at most IDX_W");
    always @(posedge clk) if (!rst && push_valid && push_ready && (tri_idx >> TRI_W) != '0)
        $fatal(1, "tri_binner2: record index %0d does not fit the pending lines' %0d bits", tri_idx, TRI_W);
    // synthesis translate_on
endmodule
`default_nettype wire
