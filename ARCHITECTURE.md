# Architecture

The GPU in one Kintex-7 (XC7K325T-2) with one 1 GB DDR3 memory. The host is a Windows PC running user-mode drop-in
libraries. The exact RTL the chip is built from is listed in `tools/build_k7.tcl`; its board, pins and build steps are
in the [README](README.md#the-one-chip-kintex-7-design).

This branch also builds the older two-board design from the same blocks. Its boards, its link and its memory maps are
described in the [`master` branch's ARCHITECTURE.md](../../blob/master/ARCHITECTURE.md).

## 1. Overview

```
              ┌──────────────────────────────── XC7K325T ────────────────────────────────┐
              │  host side             geometry side            pixel side               │
 Windows PC   │                                                                          │
 ── UDP over ─┼▶ protocol engine  ──▶  vertex shading           quad setup, early depth  │
 1 Gbit/s     │  dispatcher            clip · setup · bins      fragment shading         │
 Ethernet     │     │                  band walk + raster ───▶  texturing, blending      │
              │     │                       render stream       band flush               │
              │     └──────── commands ───────────────────────▶ images, scanout ─────────┼──▶ HDMI
              │                                                                          │
              │  ════════════════════ one memory arbiter (mem_arb) ════════════════════  │
              └────────────────────────────────────┬─────────────────────────────────────┘
                                              DDR3, 1 GB
```

1. **Host.** The PC sends commands to UDP port 5000 (the address from DHCP, else 192.168.1.11). The protocol engine
   writes them into an ingress ring in the DDR, and the dispatcher runs them in order:
   - the geometry side's commands: buffers, vertex programs, uniforms, attributes, draws;
   - the pixel side's commands: handed on through a queue.
2. **Geometry.** Vertex shading, then clipping and setup, then triangle records and per-band bin lists in the DDR.
   - At a FLUSH, the band walk rasterizes the bands into 2×2-pixel quads.
   - The quads go to the pixel side as the render stream.
   - Records and bins are frame-banked, so frame *N + 1*'s geometry overlaps frame *N*'s stream.
3. **Pixels.** Quad setup and early depth, then the fragment core with the texture unit, then the ROP into an on-chip
   band buffer.
   - Each finished band is flushed to the render-target image in the DDR.
   - A PRESENT shows the image on HDMI.
4. **Replies.** Acknowledgements, STATUS (every 100 ms and on request), events and read-back data go back to the PC
   through one reply writer.

There are two shader cores: the vertex core on the geometry side, and the fragment core with one texture unit on the
pixel side. Setup, binning and rasterization are geometry work; attribute interpolation is fragment-shader work.

**Names in the RTL:** `a_` / `_a` marks a block of the host and geometry sides, `b_` / `_b` one of the pixel side, and
`gc_` what joins them in this chip. The top is `src/rtl/top/gpu_core.sv`, and `k7_top.sv` puts it on the board.

## 2. Host side and geometry

- **Network and protocol:**
  - `eth_stack`: RGMII receive, MAC with FCS check and an 8 KB store-and-forward buffer, ARP / IPv4 / ICMP / UDP,
    transmit.
  - `dhcp_client`: the IPv4 address. DHCP (RFC 2131) on each link-up, with ARP probes of a leased address (RFC 5227),
    renewal and rebinding; 192.168.1.11 when no lease is bound within 10 s.
  - `mdio_mgr`: auto-negotiation and PHY status polling, with energy-efficient Ethernet off.
  - `fb_proto_a`: Go-Back-N receive, ACKs, STATUS.
  - `ddr_fifo`: the ingress ring.
- **`fb_dispatch_a`:** in-order execution and BATCH sub-messages, with a 3 s render timeout.
  - `xfer_lin` does buffer transfers and memory tests, `buf_table` holds 1024 buffer descriptors, `fb_reply` builds the
    replies.
  - A write into a vertex or index buffer waits until no draw is fetching.
- **`a_vertex`:** the vertex core `shader_core_vs2`, 4 warps of 8 vertices, plus its front end.
  - `vtx_feed`: index prefetch, a 32-entry vertex cache, a 16-entry burst cache and `attr_conv`, which converts BYTE
    through FLOAT and FP24 attributes.
  - `vtx_rbuf`: a lane-banked result buffer with 16 slots.
  - `vtx_asm`: assembles triangles, strips, fans, points and lines.
  - Draws overlap: uniforms and descriptors use two banks, chosen by the draw's parity.
- **`a_setup`:**
  - `clip_near` clips triangles and lines (Sutherland–Hodgman) against 7 planes: w ≥ 2⁻⁷, near, far and the ±2040-pixel
    x/y guard band. Primitives that need no clipping take a fast path. For the others a cheap look at the vertices'
    signs and exponents drops a primitive wholly outside w, near or far at once, and names the planes that can cut it:
    only those are scanned.
    - It works in a format of its own: FP24's sign and exponent with a 31-bit mantissa (`float_addsub_w`,
      `float_mul_w`). Vertices are extended on the way in and rounded to FP24 once, on the way out.
    - The lerp factor is FP24's reciprocal of the denominator refined by one Newton step in that format.
  - `vtx_setup2` computes window x/y in 1/16 pixel.
  - Then area and culling, depth gradients, integer edge steps, and conservative depth bounds per triangle (`zq_tri`).
  - Each primitive becomes a 512-byte record plus a bin push.
  - A draw is bounded by its scissor / viewport rectangle.
  - A VS_STATE flag selects the 0 ≤ z ≤ w clip volume (reversed depth in the Direct3D libraries).
- **`tri_binner2`:** on-chip head tables and linked bin lists in DDR, in submission order, 4 entries per burst. Each
  band's open burst is kept on chip and written once, when it is full or at the end of the frame's geometry.
- **`ag_wq`:** a queue of write bursts (triangle records, bin-list bursts) in front of the geometry's one memory write
  port, so the setup and the binner do not wait for the memory. A frame is rendered once the queue is empty.
- **`a_render`:** the band walk and rasterizer. It covers one quad position per cycle, uses the top-left fill rule, and
  handles points and lines up to 64 pixels.
  - **Coarse depth:** per band, a conservative upper bound of the stored depth in every 4×2 block (one block RAM). A
    quad that the depth test would drop anyway is not sent. The bounds come from opaque draws, the quad's depth range
    from the same edge values the pixel side forms; each draw's flags (VS_STATE, set by the libraries from its depth
    state) say what may be culled.
  - **Lazy TRI items:** a primitive's setup goes to the pixel side only in front of its first quad that is sent in a
    band.
  - Both are switched by the libraries (`GPU2_COARSE_Z`, `GPU2_LAZY_TRI`, on by default) and counted in STATUS.
  - **Band skipping** (FLUSH flags bit 10): a band with an empty bin list that the pass's clear does not reach is left
    out, so it is neither loaded nor written. A pass that draws into a few bands of a target it keeps costs those bands.
    Each BAND item names the next band walked, so the pixel side preloads the right one. The libraries set the bit
    (`GPU2_SKIP_BANDS=0` turns it off); STATUS counts the bands left out.

## 3. Pixel side: fragments, images and display

- **`fb_cmd_b`:** the in-order command processor for images, buffers, DRAW_STATE buckets, FLUSH, PRESENT and FENCE. A
  FLUSH blocks it until its frame is written.
- **Images:**
  - `img_table` holds 1024 image descriptors.
  - `img_write` does WRITE_IMAGE with format conversion.
  - `img_xfer` does READ / FILL / COPY, with colour key, stretch, mirrors, a channel swizzle, alpha = 255 and repeated
    tiles. A 1:1 copy of one format without a key moves whole 32-byte bursts instead of a pixel a cycle; overlapping
    copies stay exact. One COPY_IMAGE can carry a list of 1:1 rectangles.
  - COPY and FILL_IMAGE end once their job is handed over: one job runs while the next waits, and the command processor
    goes on with commands that do not touch images (FLUSH, FENCE, PRESENT and the transfers wait for the engine).
  - `img_geom` checks the rectangles.
- **Display:** `disp_b`, `scan_reader`, `disp_post` (8-bit palette, 64×64 cursor), `disp_out_b`, `video_mmcm` (mode
  switching by DRP) and the TMDS encoder and serializer.
  - Modes: 640×480, 800×600 (the default), 1280×720, 1280×800 and 1024×768, all at 60 Hz.
- **`b_render`:**
  - `quad_setup` handles 1 pixel per cycle.
  - An early-depth queue (16 entries, using the depth bounds the setup computed) comes next.
  - Then the fragment core `shader_core_fs2`, with `tmu24` + `tex_cache` + `cube_rcp`.
  - Then `b_rop` + `pixel_blend_b` at 2 pixels per cycle, with ES 2.0 blend, dither, stencil and depth.
  - It keeps no triangle store: a triangle's data comes again with its quads in every band.

## 4. What joins the sides

- **Queues:**

  | block | carries |
  |---|---|
  | `gc_cmdq` | the dispatcher's commands for the pixel side, in order: 4096 words. A command enters only when the queue has room for all of it |
  | `gc_rsq` | the render stream: 4096 beats of 64 bits, one beat a cycle in, up to two out. The band walk runs ahead by its depth |
  | `gc_evq`, `gc_rdata` | the pixel side's events and read-back data, to the reply writer |

  The cursor's fast path goes from the protocol engine straight to the display.
- **The next frame's stream** begins when the last one has drained to half of `gc_rsq`.
- **Giving a frame up:** a frame not finished 3 s after its FLUSH is ended in the stream. If that does not get through
  for another 3 s, `gc_wipe` empties both queues and both sides drop the frame together, between two commands. The host
  gets an ERR_RENDER event.
- **Memory:** `mem_arb` puts 10 read and 6 write ports onto the one DDR3 controller. A command is one 32-byte burst.
  - Reads come first, in port order, then the write owner:

    | port | read | write |
    |---|---|---|
    | 0 | scanout (always served) | ingress ring |
    | 1 | ingress ring | buffer transfers |
    | 2 | image copy and read-back | WRITE_IMAGE |
    | 3 | buffer transfers | image copy and fill |
    | 4 | band load | band flush |
    | 5 | texture unit | triangle records and bin lists |
    | 6 | draw states, uniforms, fragment programs | – |
    | 7–9 | vertex fetch; vertex programs; bin lists and records | – |

  - One writer owns the bus at a time, round-robin. A port that has waited too long becomes urgent and goes first.
  - Each read port has its own copy of the returned data.
  - One transfer engine (`xfer_lin`) serves the dispatcher and the command processor, shared by `gc_xmux`.

## 5. The host protocol

- **Datagrams:** UDP with an 8-byte little-endian header: magic 0x4246, version 1, type and a 32-bit sequence number
  (0 = unsequenced).
- **Ordering and flow control:**
  - The board takes a datagram only at the expected sequence number and only if its queue has room.
  - It ACKs every 16 datagrams, after 100 µs, at once with a NAK on a gap, and as a 1 ms heartbeat. Each ACK carries
    the free queue space as credit.
  - The board replies to the most recent valid sender.
- **Message groups:**
  - session and debug (0x01–0x07);
  - resources (0x10–0x12);
  - transfers (0x20–0x27);
  - display: SET_MODE, PRESENT, CURSOR, SET_PALETTE (0x30–0x34);
  - FENCE and FLUSH (0x40–0x41);
  - 3D: DRAW_STATE for the pixel side (0x50), and VS_PROGRAM, VS_UNIFORMS, VERTEX_ATTR, VS_STATE, DRAW and FRAME_BEGIN
    for the geometry side (0x51–0x56);
  - BATCH (0x60);
  - replies (0x81–0x86).
- **Handles** are 16 bits: bit 15 picks the side (1 = pixels), bit 14 buffer or image, bits 9:0 the index. The host
  allocates them.
- **STATUS** (`gc_status`): flags bit 29 says that both sides share one memory, and words 71 and 72 give the heap's
  first address and the address after its last. Some words are reserved and read 0.
- **Implementations:** `host/fb/fbproto.py` is the reference; `host/win/core` is the C one the libraries use.

## 6. Number formats and shader cores

- **FP24** for every shader value: sign 1, exponent 7 (bias 63), mantissa 16.
  - Rounding is round-to-nearest-even, with denormals flushed to zero.
  - Relative precision is 2⁻¹⁷ and the range about 2^±62, which meets GLSL `highp`.
  - There is no FP16 path.
- **Integers** are 24-bit two's complement in a lane.
- **Positions:** window x / y are integers in 1/16 pixel, and edge values are exact integers.
- **Depth** is unorm 24 or 16 bits; **colour** is in channel units.
- **ISA:** 64-bit instruction words.
  - A vec4 instruction runs as one scalar micro-op per written component, across a warp's lanes.
  - All three sources take swizzles and modifiers.
  - DP3, DP4 and varying loads run as accumulator chains.
- **Fragment core** (`shader_core_fs2`):
  - A warp is 16 lanes, which is 4 quads; there are 8 warps.
  - 32 vec4 registers per lane, 64 uniforms, 8 varyings (perspective-correct), 8 samplers, 4096 instructions.
  - 16 multiply-add lanes, 6 stages each: the multiplier's 3, and an adder of 3 that aligns and adds in one DSP48.
  - The register file takes one write a cycle. A multiply-add reserves its write cycle when it issues. A one-cycle
    result (a move, a uniform or constant load, a select, an integer operation) whose own write cycle is reserved
    is written in the multiply-add's cycle of its issue instead, so such an operation never waits for a write.
  - Quarter-rate units (4 lanes) for the SFU functions (RCP, RSQRT, LOG2, EXP2, SIN, COS, SQRT, RCPM, RSQM),
    conversions, and integer multiply and divide.
    - From the feed, the SFU functions take 15 stages and SIN / COS 12.
  - Up to 8 quarter-rate micro-ops in flight per unit class.
  - Up to 8 texture requests in flight.
  - Branches, loops, DISCARD, DDX / DDY.
- **Vertex core** (`shader_core_vs2`): the same design with vertices in the lanes, 4 warps of 8.
  - The same 6-stage multiply-add lanes. The triangle setup's shared adder and the per-vertex window transform use
    the same 3-stage adder.
  - 16 attributes, 256 uniforms with run-time indexing, outputs gl_Position + gl_PointSize + 16 varyings.
  - No texture, derivative or discard instructions.
- **Both cores are a frame with attached parts:**
  - The frame (`shader_core_fs2`, `shader_core_vs2`) holds no lane data: the program memory, the warps' state, the
    issue logic, the scoreboard and what follows a result to its write.
  - A lane module is four lanes with everything they need: `fs_lane4` (one quad) and `vs_lane4` (four vertices). A
    core has `NL / 4` of them, and every micro-op runs on all of them, so each module widens the warp: `NL` is 4, 8,
    16 or 32. The builds have 16 fragment lanes and 8 vertex lanes.
  - A unit module is one quarter-rate unit, the same for both cores: `shu_sfu`, `shu_sincos`, `shu_cvt`, `shu_int`.
    Each kind has its own count (`NSFU`, `NSC`, `NCVT`, `NINT`): one per lane module by default, fewer for a longer
    feed of that kind, or none for SIN / COS and the integer units, whose operations the compilers then lower.
  - Nothing is broadcast across the core. A lane module carries a micro-op from its issue to its write by itself:
    it has its own copy of the issued micro-op, its own pre-decode (`fs_xdec`, `vs_xdec`), delay lines, feed
    counter, queue control, write decisions and uniform memory. The frame keeps the same control for the scoreboard;
    the copies hold the same values in every cycle. What the frame sends a lane module ends in one register or one
    memory's write port there, and a unit takes its controls from the lane module it is attached to.
  - Every block of a frame, every lane module and every unit has its own reset register, and only control bits are
    reset.
  - A part answers the frame with the compares' results for the predicate, the output rows, the quad's texture
    request and the lane it offers the units.
  - The render engine and the vertex front end follow the lane count. The counts are build-time parameters
    (`FS_NL`, `FS_NSFU` … for the fragment core, `VS_NL`, `VS_NSFU` … for the vertex core; see the README).

## 7. Texture unit (`tmu24` + `tex_cache`)

- **Targets and filtering:**
  - 2D and cube maps.
  - Level of detail with bias or an explicit LOD.
  - NEAREST, LINEAR, nearest-mipmap and trilinear filtering.
  - REPEAT, CLAMP_TO_EDGE and MIRRORED_REPEAT wrap modes.
- **Formats:** RGBA8, RGBA4444, RGBA5551 and RGB565, converted exactly as c / (2ⁿ − 1).
- **Limits:** up to 2048 texels per side and 12 mip levels.
- **Incomplete textures** sample as (0, 0, 0, 1), as OpenGL ES 2.0 requires (for example, a mipmap filter with levels
  missing).
- **Rate:**
  - One front end feeds two back halves, one per texture-result writer of the fragment core (`TMU_NB`, a build setting).
  - Each back half takes one texel job per pixel and level per cycle: a bilinear quad takes it about 4 cycles, a
    trilinear one about 8.
  - Pixels a quad does not cover fetch nothing.
- **Cache:** 64 KB (512 sets × 4 lines × 32 bytes), shared by the back halves.
- **Not in hardware:** 3D textures, compressed formats, anisotropic filtering and MSAA.

## 8. Memory map and frame organisation

- **The DDR is one address space:**

  | range | use |
  |---|---|
  | 0–64 MB | ingress ring |
  | 64–320 MB | triangle records: two frame banks of 2¹⁸ records × 512 B |
  | 320–384 MB | bin lists: two pools of 2²² entries × 8 B |
  | 384–1008 MB | host heap: vertex and index buffers, images, programs |
  | 1008–1024 MB | per-draw state (8192 draw ids × 2 KB) |

  - The host divides the heap between the two sides. An address outside it is refused (ERR_HEAP).
- **Descriptors:** 1024 buffer descriptors on each side, and 1024 image descriptors.
- **Bands:** 8 pixel rows for targets up to 1024 wide, 4 rows above that, up to 1280 wide.
- **The band buffer:**
  - Three banks of 4096 cells. A cell is 2 pixels of colour, depth, stencil and an epoch.
  - The next band is loaded while the current one renders: the one its BAND item names, else the band below.
  - A D24S8 target is loaded and flushed per band, so depth and stencil persist between passes.
- **Render stream:** 64-bit beats.
  - QUAD items take 1 beat.
  - TRI items take 13 + 5 per varying beats.
  - BAND, FRAME_END and NOP mark the structure. A BAND item carries its first row and the first row of the next band
    walked.

## 9. Clocks and resources

- **Clocks:**
  - The system clock is the DDR3 controller's user clock, so nothing crosses clocks on the way to the memory. It is a
    build setting (`CLK_MHZ`): 120, 133, 150, 167, 175, 190 or 200 MHz. The DDR3 runs at eight times it: 1524 MT/s at
    190.48 MHz.
  - One MMCM (`k7_clk_mig`) makes the controller's input clock and 200 MHz for the delay elements and the video clock
    generator from the board's 50 MHz oscillator.
  - Ethernet receive runs at 125 or 25 MHz; video uses a per-mode pixel clock.
- **Utilisation** of `k7_b11_190`: 158 983 LUT (78.0 %), 48 955 slices (96.1 %), 323 block-RAM tiles (72.6 %) and 544
  DSP slices (64.8 %). It misses setup by 0.064 ns on 41 of 419 077 endpoints. The other builds are in the
  [README](README.md#the-one-chip-kintex-7-design).
- **Throughput limits:**
  - The pixel side fills at most 1 pixel per cycle (188 Mpixels/s at 190 MHz).
  - In OpenArena it also sets the frame: its part takes more than twice as long as the geometry, and the fragment core
    is busy for 87 % of it.
  - See [PERF_TESTS.md](PERF_TESTS.md).
