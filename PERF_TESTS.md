# Performance tests

How to measure the one-chip GPU, what each test reports, and the latest results. Builds are named
`k7_b<number>_<MHz>`.

The tools and the statistics print `A` for the geometry side (with the host link) and `B` for the pixel side.

## Rules for every measurement

- **One program at a time.** The board replies to whoever spoke last, so a second program on it (a test, a status
  poll, a game) steals the first one's acknowledgements and both slow down. Check that no game or test is running
  first.
- **Check correctness before speed.** Run `fb_cube.py --check` before any sweep. Repeat a run whose wall time overshoots
  its `--secs`.
- **Keep the PC quiet.** No simulations or builds during frame-rate runs; they skew the transfer numbers.
- **Set the clock.**
  - The `host/fb` tools convert cycles to ms with `GPU2_CLK_MHZ`: set it to the build's clock, 190 for `k7_b11_190`
    (without it they take 120).
  - The libraries' statistics give the board's times in thousands of clock cycles (kcycles). Divided by the clock in
    MHz they are ms: 3 100 kcycles at 190 MHz are 16.3 ms.
- **Counters are 32-bit.** Take deltas modulo 2³², with a polling interval under 20 s.
- **OpenArena timedemos** run at the game's default settings. The frame rate depends on the PC too, and on PCs with two
  kinds of CPU cores on the kind the game's thread runs on: compare only runs taken under the same conditions.
- **Simulation overstates gains:** a gain in the pixel side's bench reaches the board at about a third of its size,
  because the bench's lock-step warps overstate contention.

## Tests on the board

The Python tools run from `host/fb` (Python 3, standard library). Set `GPU2_IP` to the board's address and
`GPU2_CLK_MHZ` to the build's clock.

| test | command | what it measures |
|---|---|---|
| **fb_bench** | `python3 fb_bench.py --mode M --secs 3 [--only a,b]` | fill, texture, ALU, triangle, copy and transfer rates, each printed as a RESULT line, the 3D ones with a PROFILE line (see below). About 1 min per mode. |
| **fb_cube** | `python3 fb_cube.py --check`; `--cubes N --nohold --secs 6` | exactness against the model (32 cubes, held to vsync); throughput |
| **fb_texperf** | `python3 fb_texperf.py --all --mode M [--check]` | 21 texture cases, cycles per quad; 6 s per case |
| **fb_shader** | `python3 fb_shader.py --shader raymarch\|spiral\|heart --mode M` | fragment-shader-bound full-screen scenes |
| **OpenArena timedemo** | `powershell -File tools/oa_timedemo.ps1 -Game <OpenArena's folder> -Dll host/win/build/x86/gl/opengl32.dll -Tag <build> -Mode 3\|4` (`-Game` may come from `OA_DIR`) | demo088-test1 frame rate (from `qconsole.log`), plus the library's statistics log at `GPU2_STATS=3` |
| **timedemo statistics** | `powershell -File tools/oa_td_stats.ps1 -Tags a,b` | a summary of the statistics lines of the runs named |
| **library statistics** | set `GPU2_STATS=<seconds>` and `GPU2_LOG=<file>` before starting a game | fps and the profile of both sides, every N seconds (see below) |
| **replays** | `host/win/build/x86/d3d9/d3_replay <file.g2rc> <outdir>` | replays a Direct3D recording (`GPU2_RECORD`) on the board, ms per frame |

`fb_bench --mode` and `fb_texperf --mode` take: 0 = 640×480, 1 = 800×600 (the default), 2 = 1280×720, 3 = 1280×800,
4 = 1024×768. `oa_timedemo -Mode 3 | 4` is the game's own mode number: 640×480 / 800×600.

### fb_bench's rates
- **fill:** fill rate, depth pass, depth reject, blend;
- **textures:** tex1 nearest / bilinear / trilinear, tex2, tex4, tex8;
- **ALU:** alu_16, alu_64 (16 / 64 chained vec4 multiply-adds a pixel);
- **triangles:** tri_culled, tri_8px, tri_32px, tri_128px, tri_512px;
- **partial redraws:** partial_2bands, partial_8bands (a full-width strip of 16 / 64 rows into a target that is not
  cleared), flush_empty (no draw, no clear): passes per second with band skipping, `--no-skip` for every band walked;
- **copies:** 1:1, stretched, and 100 rectangles as a command each and as one list;
- **host transfer:** upload and read-back.

Each 3D test prints a **RESULT** line with fps, the rate, the pixel side's frame ms, the geometry ms and the walk's band
visits. Its **PROFILE** line has the geometry split, and its **CZ** line the coarse depth and TRI items (see below).
Both features are on, as in the libraries; `--no-zc` sends no coarse-depth flags, `--no-lazy` sends every TRI item.

## Tests in simulation

These benches run one block each. The whole chip's bench, `sim/tb_gpu_core.sv`, checks correctness
([README](README.md#the-one-chip-kintex-7-design)).

| bench | command | reports |
|---|---|---|
| `tb_b_render` | `tools/sim_gpu.ps1 -Test tb_b_render -Extra src/rtl/mem/mem_arb.sv,sim/mig_app_model.sv -Defines TB_NWARP8,TB_BOARD,TB_TMU2 -Plusargs NOGAP,TMUSTAT` | cycles per frame of the render engine, texture statistics. The frames come from `python3 tools/b_ref.py frame …` in WSL. |
| `tb_a_setup_cyc` | `tools/sim_gpu.ps1 -Test tb_a_setup_cyc -Plusargs MEMSLOW,CULL,CLIP,FSMASK0` | cycles per triangle in the setup: drawn, culled, clipped, by varying count |
| `tb_a_render` | `tools/run_a_seeds.ps1 -Test tb_a_render -Seeds 41 -Plusargs FASTSINK,RNPROF` | the band walk's cycles per visit |
| `tb_tmu24` | `tools/sim_gpu.ps1 -Test tb_tmu24` or `tools/run_tmu24_seeds.ps1` | cold and warm cycles per quad of the texture unit |

Plusargs must not contain `=`, because `xsim.bat` splits there.

## Reading the library statistics (`GPU2_STATS`)

Every *N* seconds the library logs these lines. "Per frame" means divided by the frames presented in that window.

**Line 1** (`stats:`):
- **fps**, then per frame:
  - **draws** and **new draw states**;
  - **passes**: more than 1.0 means the library splits frames, which costs a band pass each time;
  - **KB vertices** (streamed), **KB to keep** and **kept binds** (vertex buffers held on the board), **datagrams**.
- **EVENTs lost**, **resent** (datagrams the library sent again) and **A gap** (gaps the board saw): protocol health.
  Lost must be 0; the other two only cost time.
- **B last frame**: the pixel side's frame in kcycles, with its shares: flush, band change, draw change, FS busy, band
  set-up, starved (the render stream was empty, so the geometry side is the bound) and ROP stall.
  - This is a single frame sampled in the window, not an average.
  - The shares overlap and do not add up to 100 %.
- **quads / tris:** mid-frame snapshots. Don't quote them as frame totals.
- **A per frame:** geometry and walk, in kcycles (the walk includes waiting for room in the render stream queue), and
  band visits.

**Line 2** (`A geometry … kcycles/frame`): the geometry side's busy cycles per frame and the share of them each stage
was busy. The shares overlap.
- **load:** program loads;
- **copy:** uniform and descriptor copies;
- **feed:** the vertex feed;
- **fetch-wait:** the feed's refused DDR requests;
- **core:** the vertex core;
- **asm:** the primitive assembler;
- **vo-stall:** a vertex waiting for the setup;
- **setup:** primitive setup;
- **push-stall:** the setup waiting for the binner;
- **bin:** the binner;
- **clear:** the frame's bin clear.

Then loads / draws / vertex references (`prims`) per frame, and in kcycles the dispatcher's idle time (no command
waiting: host-bound) and its geometry wait.

**Line 3** (`A per frame: … quads walked`, STATUS layout 12): coarse depth and TRI items per frame.
- **quads walked / culled / sent:** the band walk found them; it did not send the culled ones, because the depth test
  would have dropped them anyway (the draws' flags allow it);
- **TRI items sent / held back / sent with no quad:** a triangle's setup goes to the pixel side only in a band where it
  sends a quad; the held-back ones are what that saves; "sent with no quad" is the waste when lazy TRI items are off;
- **blocks lowered:** the coarse-depth bounds that opaque draws lowered.

The two features have switches in the libraries, both on by default: `GPU2_COARSE_Z=0` (no culling) and
`GPU2_LAZY_TRI=0` (every TRI item sent); the line names the one that is off. The line ends with the **bands left out**
per frame (STATUS layout 13; `GPU2_SKIP_BANDS=0` walks every band).

## Latest results

All on `k7_b11_190`: 190.48 MHz, DDR3 at 1524 MT/s, 8 vertex lanes, 16 fragment lanes.

### OpenArena timedemo

demo088-test1, 3 398 frames, the game's default settings, two runs of each, the game held on the PC's fastest CPU cores:

| | 640×480 | 800×600 |
|---|---|---|
| frame rate | **51.6 / 51.8 fps** | **39.2 / 39.3 fps** |
| frame time min / mean / max / std dev, first run | 9.0 / 19.4 / 115.0 / 6.3 ms | 10.0 / 25.5 / 332.0 / 9.6 ms |
| second run | 8.0 / 19.3 / 42.0 / 5.8 ms | 15.0 / 25.4 / 50.0 / 8.6 ms |
| pixel side's frame | 16.6 ms | 25.4 ms |
| fragment core busy / stream starved | 87 % / 7 % | 87 % / 9 % |
| geometry / walk per frame | 7.5 / 16.3 ms | 7.3 / 24.3 ms |
| dispatcher idle per frame (the wait for the PC) | 7.9 ms | 8.9 ms |
| quads walked / culled per frame | 804 k / 312 k (39 %) | 1.22 M / 487 k (40 %) |
| TRI items sent / held back per frame | 21.1 k / 11.0 k | 23.4 k / 13.7 k |
| events lost | 0 | 0 |

The rows from the pixel side's frame down to the TRI items are medians over the statistics lines of both runs. The pixel
side sets the pace: geometry takes less than half as long as its frame.

### fb_bench

800×600, `--secs 3`, coarse depth and lazy TRI items on:

| test | rate | | test | rate |
|---|---|---|---|---|
| fill_flat, fill_varying, fill_depth_pass | 188.2 Mpixels/s | | alu_16 | 2 339 Mscalar ops/s (76.2 fps) |
| fill_depth_reject | 486.9 Mpixels/s | | alu_64 | 2 828 Mscalar ops/s (23.0 fps) |
| fill_blend | 185.1 Mpixels/s | | tri_culled | 6.32 M triangles/s |
| tex1_nearest | 173.4 Msamples/s | | tri_8px | 3.61 M triangles/s |
| tex1_bilinear | 171.8 Msamples/s | | tri_32px | 2.71 M triangles/s |
| tex1_trilinear | 143.8 Msamples/s | | tri_128px | 0.95 M triangles/s |
| tex2_bilinear | 248.6 Msamples/s | | tri_512px | 0.29 M triangles/s |
| tex4_bilinear | 211.9 Msamples/s | | copy 1:1 / stretched | 514.0 / 177.0 Mpixels/s |
| tex8_bilinear | 199.4 Msamples/s | | copy of 100 rectangles, a command each / one list | 132.9 / 135.9 Mpixels/s |

- fill_depth_reject draws 12 layers with 11 hidden: coarse depth culls 91 % of the quads in the geometry side.
- Partial redraws with band skipping: partial_2bands 1 537 passes/s (the pixel side's frame 0.25 ms), partial_8bands
  1 064 (0.45 ms), flush_empty 2 810 (0.01 ms; the PC sets this rate).
- Transfers, the median of 12 readings: upload 43 MB/s (41 … 47), read-back 31 MB/s (30 … 44). The PC and its network
  card have a large part in them.

### fb_texperf

800×600, `--all`:

| case | fps | cycles per quad | | case | fps | cycles per quad |
|---|---|---|---|---|---|---|
| t1_256_bilinear | 153.9 | 9.8 | | t2_2048tri_256 | 117.5 | 13.0 |
| t1_256_nearest | 153.7 | 9.8 | | t2_2048tri_256_min6 | 118.3 | 12.9 |
| t1_256_565_bilinear | 154.0 | 9.8 | | t4_2x2048tri_2x256 | 74.8 | 20.9 |
| t1_2048_mag1 | 154.0 | 9.8 | | t4_2x2048tri_2x256_min6 | 73.4 | 21.4 |
| t1_2048_min8 | 87.3 | 18.3 | | t4_4x256_bilinear | 79.0 | 19.8 |
| t1_2048_tri_mag1 | 153.9 | 9.8 | | cube_256_bilinear | 147.2 | 10.3 |
| t1_2048_tri_min8 | 149.7 | 10.1 | | cube_256_trilinear | 147.2 | 10.3 |
| t1_2048_tri_min6 | 151.4 | 9.9 | | cube_256_tri_lv7 / lv8 | 147.2 / 146.9 | 10.3 |
| t1_2048_mipn_min8 | 153.7 | 9.8 | | tunnel | 56.5 | 27.9 |
| t1_2048_565_tri_min8 | 153.0 | 9.9 | | tunnel_naive | 81.4 | 19.2 |

### Shaders and cubes
- **fb_shader** (800×600): raymarch 7.56 fps (213.2 cycles per quad), spiral 62.2 (25.3), heart 27.3 (57.7).
- **fb_cube --nohold** (800×600): 32 cubes in one draw 481 fps; 500 cubes in one draw 271 fps, 1.63 M triangles/s.

### Correctness
- **fb_cube --check:** 0 mismatches; 32 cubes at the monitor's refresh rate, no underrun.
- **fb_texperf:** every case's own check passes. It compares pixels with the model where one texture is drawn; the five
  t2 / t4 cases draw products of several textures, which it does not compare.
- **The libraries' test programs** (`gl_test`, `gles_test`, `d3d_test`, `d3d8_test`, `dd_test` and the smaller ones,
  x86) pass.
