# fpga-gpu — an FPGA GPU on one chip or two boards

An OpenGL ES 2.0 / OpenGL 2.0 / Direct3D 9 (shader model 2.0) class GPU on FPGA boards. A Windows PC sends commands
over gigabit Ethernet. The **geometry side** runs the vertex shaders, clips, sets up and bins the primitives; the
**pixel side** runs the fragment shaders, textures, blends and shows the picture on HDMI. Drop-in Windows libraries
(`ddraw.dll`, `opengl32.dll`, `libGLESv2` / `libEGL`, `d3d9.dll`, `d3d8.dll`) let unmodified games render on it. On
Linux, a DRM / KMS kernel driver and a Mesa Gallium driver give OpenGL ES 2.0, OpenGL 2.0, EGL, GLX and GBM
([LINUX.md](LINUX.md)).

This branch (`kintex7`) holds two designs, made from the same RTL blocks:

**One-chip design:** both sides in one XC7K325T with one DDR3 memory,
[described below](#the-one-chip-kintex-7-design):
- 8 vertex lanes and 16 fragment lanes, at 190 MHz with DDR3 at 1524 MT/s (`k7_b11_190`);
- no board link: the two sides are joined by queues inside the chip;
- OpenArena's timedemo runs at 51.6 fps at 640×480 and 39.2 at 800×600.

**Two-board design:** the geometry side on **board A**, the pixel side on **board B**, each with its own XC7A200T and
DDR3, joined by ribbon cables:
- 16 lanes in both shader cores, at 120 MHz with DDR3 at 960 MT/s;
- OpenArena's timedemo runs at 31.2 fps at 640×480 and 24.0 at 800×600 (A 166 / B 170).

Both have:
- SIN / COS and integer-divide units in both cores, and the SQRT / RCPM / RSQM micro-ops in the fragment core;
- render targets up to 1280 pixels wide, video modes up to 1280×800;
- coarse depth in the geometry side: quads it proves hidden never reach the pixel side.

The two timedemo results were taken under different conditions on the PC, so they do not give the ratio of the designs.
How the one-chip design is measured, and all its results: [PERF_TESTS.md](PERF_TESTS.md). How to build and run each
design: the rest of this file.

**dEQP-GLES2** (Khronos VK-GL-CTS 3.2.14.1: the info, capability, functional and accuracy groups, 17 775 cases):

| driver | design | pass | fail | not supported | crash |
|---|---|---|---|---|---|
| Windows `libGLESv2` / `libEGL` | two boards (A 165 / A 166 with B 162) | 17 194 (4 of them with a quality or compatibility warning) | 2 | 579 | 0 |
| Linux Mesa Gallium driver | two boards (A 166 / B 162) | 17 275 | 8 | 492 | 0 |
| Linux Mesa Gallium driver | one chip (`k7_b11_190`) | 17 275 | 8 | 492 | 0 |

The Windows library has not been run through it on the one-chip design. The two Linux runs agree in every case.

The Windows 2 expect `texture2DLod` and `textureCubeLod` in a fragment shader to be refused. The fragment core reads a
given level, and the compiler does not refuse what the hardware does. The Linux 8 are the projected-mipmap cases: the
texture unit takes one level of detail per 2×2 quad, so a pixel or two at a level boundary are a level off; they are
left as they are. "Not supported" is what ES 2.0 lets an
implementation leave out: texture reads in vertex shaders, half-float textures, multisampling, separate 16-bit depth
and 8-bit stencil buffers, and (Windows) the loop and indexing forms beyond GLSL ES Appendix A's minimum. These are
dEQP runs, not a Khronos conformance submission.

<img src="images/two-boards.jpg" alt="The two PA200T-StarLite boards stacked on standoffs: board A on top with the Ethernet cable, board B below with the HDMI cable" width="600">

*Board A on top (Ethernet to the PC), board B below (HDMI to the monitor).*

**One-board variant:** the [`single-board`](../../tree/single-board) branch fits both halves into one board's FPGA and
DDR3, with no ribbon cables. It keeps the same host protocol and the OpenGL ES 2.0 feature set, at a lower speed:
- 4 shader lanes instead of 16, at 100 MHz;
- no SIN / COS or integer-divide units (the compilers lower them);
- targets and video modes up to 800×600.

OpenArena's timedemo runs at 7.2 fps at 640×480 there, against 31.2 on the two boards. How to build and run it:
[that branch's README](../../blob/single-board/README.md#the-one-board-build). Build its libraries from that branch too:
only they know the one-board memory map.

| document | contents |
|---|---|
| this file | what you need, and how to build, load, simulate and run it |
| [ARCHITECTURE.md](ARCHITECTURE.md) | how the one-chip design and the host protocol work (the two boards: [`master`](../../blob/master/ARCHITECTURE.md)) |
| [FEATURES.md](FEATURES.md) | what the one-chip hardware and each Windows library support, and what they refuse |
| [PERF_TESTS.md](PERF_TESTS.md) | the one-chip design's performance tests, how to run them, the latest results |
| [LINUX.md](LINUX.md) | the Linux DRM / KMS kernel driver and the Mesa Gallium driver (`host/linux`), design and status |

## Repository layout

| path | contents |
|---|---|
| `src/rtl/`, `src/constrs/` | the RTL of both designs and their constraints. `tools/build_board.tcl` lists exactly which files each board reads, `tools/build_k7.tcl` those of the one-chip design. |
| `ip/mig_7series_0/` | the DDR3 memory controller project (`mig_a.prj`), generated into `tools/gen/ip` by `tools/gen_mig.tcl` |
| `ip/mig_k7/` | the one-chip design's, generated by `tools/gen_mig_k7.tcl` into a folder per clock |
| `tools/` | build scripts, simulation runners, reference models and golden generators (Python), JTAG status tools, performance scripts |
| `bringup/` | load a bitstream over JTAG, write the QSPI flash, boot from the flash |
| `sim/` | simulation benches and models |
| `tests/` | shader test programs: assembly (`.sasm`) and GLSL |
| `host/win/` | the Windows libraries, the shader compiler (`shc`), test programs and game launchers |
| `host/linux/` | the Linux drivers: the DRM / KMS kernel module (`kernel/`), the Mesa Gallium driver (`mesa/`), X on the boards (`x11/`), test programs (`tools/`) |
| `host/fb/` | Python host tools: the protocol library, board status, acceptance tests, benchmarks |
| `images/` | photos used in this file |

Everything generated goes to `tools/gen/`: the MIG IP, tables, goldens, simulation work directories, bitstreams and
reports. `tools/gen/` is not in git.

## What you need

**Hardware** of the two-board design (the one-chip design's board:
[below](#the-one-chip-kintex-7-design))
- Two Puzhi PA200T-Starlite boards. Each has an XC7A200T-FBG484-2, 1 GB DDR3, an RTL8211F gigabit PHY, HDMI, FT232H
  JTAG and a W25Q128 QSPI flash.
  - **Board A** is the Ethernet side; **board B** is the HDMI side.
  - The JTAG scripts select a board by its JTAG target serial (`<serial>` below). Vivado's hardware manager lists them
    (`get_hw_targets`). Keep yours in `bringup/boards.local.tcl` (`set SER_A …` / `set SER_B …`), which git ignores;
    `tools/jtag_watch.tcl` reads it, or `GPU2_JTAG_A` / `GPU2_JTAG_B`.
- Two straight 40-pin 2.54 mm ribbon cables between the boards: JM1 to JM1 and JM2 to JM2, pin *k* to pin *k*, 3.3 V.
  A sends on JM1 and receives on JM2; B the other way round.
- A PC with a gigabit NIC and a 1000 Mbit/s full-duplex link to board A's RJ45: a direct cable, or a switch or router
  on the PC's network.
- An HDMI monitor that takes 640×480, 800×600, 1024×768, 1280×720 and 1280×800 at 60 Hz.
- One USB JTAG cable per board.
- Air cooling: without it the FPGAs pass the part's 100 °C limit.

**Software (Windows 11)**
- **AMD Vivado 2026.1** with Artix-7 devices, and Kintex-7 devices for the one-chip design.
  - The licence must cover the xc7a200t (the free Basic tier does) or the xc7k325t.
  - The commands below call `vivado.bat` from Vivado's `bin` folder: give its full path when it is not on PATH. The
    simulation runners (`tools/sim_*.ps1`) expect Vivado in its default install folder; `$viv` at the top of each
    names it.
  - Windows Smart App Control blocks xsim's compiled simulations: turn it off.
- **WSL2** with **Python 3**, standard library only (no numpy). It runs the golden generators and the table
  generator, and git.
- **MinGW-w64 GCC 8.3.0** for the Windows libraries. The copy that ships inside Vivado is used
  (`Model_Composer\tps\mingw\8.3.0\win64.o\nt` under the install folder). It has multilib (`-m32`) and the
  DirectDraw / Direct3D / GL headers. `GPU2_MINGW` points `host/win/build.ps1` at another copy.
- Python 3.8 or later on the PC or in WSL for `host/fb`, standard library only.

## One-time setup

1. **Generate the DDR3 controller (MIG IP)**, about 5 min:
   ```
   vivado.bat -mode batch -nojournal -source tools/gen_mig.tcl
   ```
   It creates the IP from `ip/mig_7series_0/mig_a.prj` (DDR3L, 32-bit, 4:1) into `tools/gen/ip/mig_7series_0/`.
2. **Generate the function tables** that both boards' shader units load at synthesis
   (`tools/gen/fp24_{rcp_seed,rsqrt_seed,log2_lut,exp2_lut,sin_lut}.mem`), plus the arithmetic golden vectors. From WSL,
   in the repository root:
   ```
   bash tools/gen_gpu_artifacts.sh
   ```
   `tools/build_board.tcl` stops before taking a build number when the MIG IP or any of the five tables is missing, for
   either board (a missing table is no synthesis error, only an all-zero ROM).
3. **Video modes.** `src/rtl/disp/video_modes.svh` is in git. Regenerate it only after changing the mode list, with
   `python3 tools/mmcm_drp_calc.py`; `tools/sim_a.ps1 -Test video_mmcm` checks the result.
4. **Network.** Board A takes UDP port **5000** (MAC 00:0a:35:01:02:03). Its IPv4 address:
   - Each time its link comes up it asks DHCP for one, under the host name `fpga-gpu`. It checks a leased address with
     ARP probes before using it, and renews the lease at T1 / T2 as RFC 2131 describes.
   - When no lease is bound within 10 s of the link coming up, it uses **192.168.1.10**. It goes on asking; a lease
     bound later replaces that address.
   - Cabled directly to the PC, board A is at 192.168.1.10. Give the PC's NIC a static address in 192.168.1.0/24, for
     example as administrator:
     `New-NetIPAddress -InterfaceAlias "Ethernet" -IPAddress 192.168.1.2 -PrefixLength 24`.
   - On a network with a DHCP server, set `GPU2_IP` to the leased address or a name for it; many routers put DHCP host
     names in their DNS (`fpga-gpu`, `fpga-gpu.lan`, …).
     - The router's lease list shows the address.
     - So do `python3 host/fb/fb_status.py` (once it can reach the board) and `tools/a_status_jtag.tcl` (over JTAG).
   - The MTU stays at 1500; no jumbo frames are needed.
   - Energy-efficient Ethernet needs no PC change: board A stops its PHY from advertising it.
   - Board A replies to whoever sent last, so only one program may talk to the boards at a time.

## Building the bitstreams

This section and the next are the two-board design's; the one-chip design has
[its own](#the-one-chip-kintex-7-design). From the repository root, in PowerShell. Both boards run at 120 MHz with DDR3 at 960 MT/s (`OC_MHZ=120`). Without
`OC_MHZ` the build uses the stock 100 MHz / 800 MT/s MIG.

```
$env:OC_MHZ = '120'
vivado.bat -mode batch -nojournal -source tools/build_board.tcl `
    -log tools/gen/build_board_A_oc120_<yyyy-mm-dd_HHMM>.log -tclargs A
vivado.bat -mode batch -nojournal -source tools/build_board.tcl `
    -log tools/gen/build_board_B_oc120_<yyyy-mm-dd_HHMM>.log -tclargs B
```

- **Build numbers** come from a counter both boards share, `tools/gen/board_build_id.txt`. Start a second build at
  least 30 s after the first so they don't read the same number.
- **Outputs** go to `tools/gen/`:
  - `board_<A|B>_b<id>_oc120.bit` (about 7 MB);
  - `_synth.dcp` and `_routed.dcp` checkpoints;
  - timing (`_timing.txt`, `_failing*.txt`), utilisation, IO, clock and congestion reports.
- **Timing:** the log ends with `TIMING WNS=… WHS=…` and `BIT_DONE`. The bitstream is written even when timing fails,
  so read the WNS first.
- **Time and memory:**
  - A board build takes one to two hours.
  - Synthesis with 8 threads peaks at about 12 GB. `$env:SYNTH_THREADS='2'` keeps it near 7.6 GB, so it fits beside
    another build's place and route (one 4–6 GB process).
- **Disk:** keep several GB free. Simulation work directories (`tools/gen/simg_*`, `sim_*`, about 0.3 GB each) add up.
- **Optional environment settings:** `SYNTH_ONLY`, `PLACE_DIRECTIVE` (default `AltSpreadLogic_high`),
  `ROUTE_DIRECTIVE`, `PHYS_OPT`, `OPT_DIRECTIVE`, `PHYS_OPT_FANOUT`, `B_PBLOCK=0` (board B's floorplan block off).
- **The shader cores' parts** (environment settings too; unset = 16 lanes and a unit of every kind per four lanes):
  - `VS_NL` (board A's vertex core) and `FS_NL` (board B's fragment core): lanes per warp, 4, 8, 16 or 32 — that many
    four-lane modules × 4.
  - `VS_NSFU`, `VS_NSC`, `VS_NCVT`, `VS_NINT` and `FS_NSFU`, `FS_NSC`, `FS_NCVT`, `FS_NINT`: the SFU, SIN / COS,
    convert and integer units of the core: 1, 2, 4 or 8, a divisor of the lane modules. Fewer units make that kind's
    operations slower. 0 leaves SIN / COS or the integer units out.
  - `VS_INT_DIV=0`, `FS_INT_DIV=0`: no integer divider.
  - A core without SIN / COS or without the divider says so in its STATUS flags (bits 31 and 30), and the libraries'
    compilers then lower those operations. There is no lowering for the integer multiply, so `…_NINT=0` is for
    shaders known not to use it.
- **Bring-up designs:** `tools/build_link.tcl` builds a board-link test design and `tools/build_mig_test.tcl` a DDR3
  calibration test.

## Loading and flashing

- **Load over JTAG** (lost at power-off):
  ```
  vivado.bat -mode batch -nojournal -source bringup/program.tcl -tclargs <serial> tools/gen/board_A_b<id>_oc120.bit
  ```
- **Write the QSPI flash** so the board boots the design by itself:
  1. Rewrite the routed design for SPI x4 at 33 MHz, compressed, plus a 16 MB `.mcs` (1–2 min). The plain build `.bit`
     would take about 25 s to boot.
     ```
     vivado.bat -mode batch -nojournal -nolog -source tools/write_bit_spi.tcl -tclargs tools/gen/board_A_b<id>_oc120_routed.dcp tools/gen/board_A_b<id>_oc120_spi
     ```
  2. Erase, program and verify the flash (about 2 min 40 s):
     ```
     vivado.bat -mode batch -nojournal -nolog -source bringup/flash_qspi.tcl -tclargs <serial> tools/gen/board_A_b<id>_oc120_spi.mcs
     ```
  3. Load the same design again with `program.tcl`: the flash programmer replaces the running design.
- **Return to the flashed design** without a power cycle:
  `vivado.bat -mode batch -nojournal -source bringup/boot_flash.tcl -tclargs <serial>`.
- The two boards must run builds of the same link and stream versions. Pair them as built together.

## Simulation (xsim, from the same Vivado)

- **Board-level and system benches:**
  `powershell -File tools/sim_a.ps1 -Test <name> [-Fast] [-Tag _x] [-Plusargs A,B]`.
  - Names: `mem`, `eth`, `dhcp`, `board_a`, `board_b`, `b3d`, `two`, `two3d`, `img_write`, `img_xfer`, `scan`,
    `video_mmcm`, `disp_post`, `credit`, and `gpu`, the one-chip design's. The script's header lists them all.
  - Example: `-Test two3d -Plusargs SEED_11 -Fast`, the whole chain from the host to the HDMI pixels, about 25 min.
- **Block benches:** `powershell -File tools/sim_gpu.ps1 -Test tb_<name> [-Extra …] [-Plusargs …]`.
  - Seed lists: `tools/run_a_seeds.ps1 -Test tb_a_cmd -Seeds 1,2,3` (also `tb_a_vertex`, `tb_a_geom`, `tb_a_render`).
  - The shader cores over every test program: `tools/run_vs2.ps1 -All`, `tools/run_fs2.ps1 -All`.
  - The compilers' replacements for a core without the integer divider or SIN / COS: `python3 tools/lower_check.py`
    (`--rtl` writes the `tb_vs2` / `tb_fs2` golden sets of `tests/lower_*`).
  - Other runners: `tools/run_tmu24_seeds.ps1`, `tools/run_b_frames.ps1`, `tools/sim_link.ps1` (one link bench at a time).
  - `tools/run_gpu_suite.ps1 -Benches a,b` runs a list of benches.
- **Long-stream stress of board A's geometry:** `tools/a_stress_gen.py` (streams) with `tb_a_stress` (see its header).
- **Goldens,** from WSL: `bash tools/gen_a_goldens.sh` (board A seeds 1–60), `python3 tools/b_ref.py aframe <seed>`
  (two3d) and `python3 tools/b_ref.py frame <seed> <ntri>` (`tb_b_render`, `tb_board_b3d`).
- Every bench prints `TB_PASS` or `TB_FAIL`. The runners also check the compile and elaboration steps.

## The one-chip Kintex-7 design

The board is an XC7K325T-FFG676-2 ("Kintex-7 Base C-FMC") with 1 GB of DDR3 on 32 data lines, a 50 MHz oscillator,
RTL8211E gigabit PHYs and HDMI sockets. It is one design, not the two boards' cores side by side:

- `src/rtl/top/gpu_core.sv` joins the Ethernet side, the geometry side, the pixel side and the video output.
  - The board link is not in it: no packets, credits or SYNC. The render stream, the pixel-side commands, the events
    and the read data go through plain queues (`gc_rsq`, `gc_cmdq`, `gc_evq`, `gc_rdata`).
  - A frame that cannot finish is given up on both sides at once, between two commands (`gc_wipe`).
- One DDR3 memory with one controller serves both sides through one arbiter (`mem_arb`, 10 read and 6 write ports;
  the scanout reads first).
- The memory is one address space. STATUS flags bit 29 says so, and STATUS words 71 and 72 give the heap's first
  address and the address after its last:

  | range | contents |
  |---|---|
  | 0 – 64 MB | the command ring |
  | 64 – 320 MB | primitive records: two banks of 2^18 records of 512 bytes |
  | 320 – 384 MB | bin lists: two banks of 32 MB |
  | 384 – 1008 MB | the host's heap: vertex and index buffers, images, programs, pixel-side buffers |
  | 1008 – 1024 MB | draw buckets: 8192 of 2048 bytes |

  - Below the heap the map is board A's, unchanged. Board B's only region of its own, the draw buckets, is at the top.
  - There is one heap of 624 MB for both sides, and the host divides it. The two boards have 640 MB (board A) and
    768 MB (board B).
  - A buffer or an image outside the heap is refused (`ERR_HEAP`). `gpu_core` stops elaboration when its regions
    overlap or leave the memory.
- Ethernet is socket ETH1: an RTL8211E-VL at PHY address 1, on 1.8 V pins. The board's straps set both RGMII clock
  delays, so no delay register is written (`mdio_mgr` with `PHY_E = 1`).
  - The board has its own network identity, so it can share a network with board A: Ethernet address
    00:0a:35:01:02:07, DHCP host name `fpga-gpu-k7`, address 192.168.1.11 when DHCP gives no lease (`k7_top`'s
    parameters).
- Video goes out on socket HDMI2, with the two-board design's mode list. Socket HDMI1 is not used: its 5 V switch is
  held off.
- LEDs: LED1 DDR3 calibrated, LED2 Ethernet link up, LED3 video running, LED4 a host is known, LED5 the clock MMCM is
  locked. KEY1 is the reset.
- The status is the STATUS datagram alone (`host/fb/fb_status.py`); the design has no JTAG status register. The
  STATUS words keep the two-board layout: those of the board link read 0, and `fb_status.py` prints the queues
  between the two sides in their place.
- The design clock is a build setting, `CLK_MHZ`: 120, 133, 150, 167, 175, 190 or 200 (default 150; 190 is
  190.48 MHz). The DDR3 runs at eight times it, 960 to 1600 MT/s. The 50 MHz oscillator feeds one MMCM that makes the
  controller's input clock (twice `CLK_MHZ`) and 200 MHz for the delay elements and the video clock generator
  (`src/rtl/k7_clk_mig.sv`).

**Status:** it runs on the board, with the `host/fb` tools, the Windows libraries and the Linux driver.

- The Windows libraries (`host/win`) read STATUS flags bit 29 and take both kinds of allocation, the vertex side's
  buffers and the pixel side's images, from the one heap that STATUS words 71 and 72 describe. On two boards they keep
  their two heaps. The board A build numbers the libraries ask for do not apply to this design: it counts its own.
- A program reaches the board through the environment: `GPU2_IP=192.168.1.11` (or the leased address). The game
  launchers in `host/win` set this board's address without a lease when the environment gives none. The libraries'
  statistics give the board's times in thousands of its clock cycles.
- The Linux driver (`host/linux`) reads the same flag and the same two words. Load it with `ip=192.168.1.11` (or the
  leased address). Its test results are in [LINUX.md](LINUX.md#6-status).
- The `host/fb` tools take the board's address and clock from the environment: `GPU2_IP=192.168.1.11` and
  `GPU2_CLK_MHZ=190`, the build's clock, which turns the cycle counters into milliseconds. Their fixed resource
  addresses all lie inside the one heap.

**Results** of `k7_b11_190`: the read-back checks of `fb_cube.py --check` and `fb_texperf.py --all` and the libraries'
test programs pass. At 800×600 it fills 188 Mpixels/s, reads up to 249 M bilinear texture samples/s, runs 2 828 M
scalar operations/s in the fragment core and sets up 6.3 M culled triangles/s. The full tables:
[PERF_TESTS.md](PERF_TESTS.md#latest-results).

**Size and speed.** The two boards together (A 182 / B 190) use 206 185 LUT and 533 block-RAM tiles; the part has 203 800
and 445. The builds give the vertex core 8 lanes instead of 16 (`VS_NL=8`).

| build | clock | LUT | slices | block-RAM tiles | DSP | setup / hold slack |
|---|---|---|---|---|---|---|
| `k7_b10_175` | 175 MHz | 158 696 (77.9 %) | 48 479 (95.2 %) | 323 (72.6 %) | 544 (64.8 %) | +0.028 / +0.020 ns |
| `k7_b11_190` | 190.48 MHz | 158 983 (78.0 %) | 48 955 (96.1 %) | 323 (72.6 %) | 544 (64.8 %) | −0.064 / +0.013 ns |

`k7_b11_190` misses setup on 41 of its 419 077 endpoints; `k7_b10_175` meets timing.

**Building it**, from the repository root, after the function tables of the one-time setup:

```
$env:CLK_MHZ = '190'; $env:VS_NL = '8'; $env:BITSTREAM = '1'
vivado.bat -mode batch -nojournal -source tools/gen_mig_k7.tcl -log tools/gen/gen_mig_k7_190.log
vivado.bat -mode batch -nojournal -source tools/build_k7.tcl -log tools/gen/build_k7_<yyyy-mm-dd_HHMM>.log
```

- `tools/gen_mig_k7.tcl` generates the DDR3 controller for that clock from `ip/mig_k7/mig_a.prj` into
  `tools/gen/ip_k7_<CLK_MHZ>/`. Each clock needs its own.
- `tools/build_k7.tcl` takes its build number from its own counter, `tools/gen/k7_build_id.txt`, and writes
  `tools/gen/k7_b<id>_<CLK_MHZ>_*`: checkpoints, timing, utilisation, IO and clock reports. The log ends with
  `TIMING WNS=… WHS=…` and `BUILD_DONE`.
  - After synthesis the log prints `=== FIT after synthesis: …`: LUT cells, flip-flops, block-RAM tiles and DSP slices
    against the part. A design over the part is not placed: the build stops there with `DOES_NOT_FIT` and keeps the
    synthesis checkpoint.
  - `ELAB_ONLY=1` stops after RTL elaboration (a few minutes, no build number), `SYNTH_ONLY=1` after synthesis;
    `BITSTREAM=1` also writes the bitstream.
  - The shader cores' parts are set as for the two boards (`VS_NL`, `FS_NL`, `VS_NSFU` …), plus `TMU_NB` (the texture
    unit's back halves, 1 or 2) and `R_NLINES`, `R_MAXW`, `R_CELLS` (the render engine's band).
  - The implementation directives default to `ExploreWithRemap`, `AltSpreadLogic_high`, `AggressiveExplore` after a
    fan-out pass, and `Explore`.
- Pins and clocks: `src/constrs/k7.xdc`; the video clocks: `src/constrs/k7_post.xdc`.
- `vivado.bat -mode batch -nojournal -nolog -source tools/k7_load.tcl -tclargs <cable serial> <bit file>` loads a
  bitstream over JTAG. The load is volatile: the configuration flash is not written. The script refuses a cable
  whose device is not an XC7K325T.
- To make the board boot a build at power-on, write its configuration flash (256 Mbit, SPI x4):
  1. `vivado.bat -mode batch -nojournal -nolog -source tools/write_bit_spi.tcl -tclargs tools/gen/k7_b<id>_<MHz>_routed.dcp tools/gen/k7_b<id>_<MHz>_spi 32`
     writes the bitstream for SPI boot and the flash image (`_spi.mcs`) from the routed checkpoint.
  2. `vivado.bat -mode batch -nojournal -nolog -source tools/k7_flash.tcl -tclargs <cable serial> backup <file.bin>`
     reads the flash's present contents into a file (optional).
  3. `vivado.bat -mode batch -nojournal -nolog -source tools/k7_flash.tcl -tclargs <cable serial> program tools/gen/k7_b<id>_<MHz>_spi.mcs`
     erases, programs and verifies the flash, then configures the FPGA from it as at power-on.
  - Both modes load Vivado's SPI bridge into the FPGA first, so the running design is gone until the board boots again.

**Simulating it:** `powershell -File tools/sim_a.ps1 -Test gpu -Fast -Plusargs SEED_11` runs `sim/tb_gpu_core.sv`:
- an image written with WRITE_IMAGE and presented, then a whole frame on the HDMI lanes compared pixel for pixel; it
  stays on screen while the scene renders and is compared again at the end (no scanout underrun allowed);
- FILL_IMAGE, COPY_IMAGE (plain and mirrored) and READ_IMAGE on that image, checked in the read-back and on the HDMI
  lanes; the hardware cursor's shape, SHOW, a move over the unsequenced fast path and HIDE, checked in the display's
  cursor registers;
- a scene's commands in over RGMII, both frames rendered, the target and the depth-stencil image read back and
  compared with the two-board goldens;
- the heap's bounds tried from both sides, the STATUS counters checked.
- Variants (plusargs): `BATCH` (commands in batches), `SKIP` (band skipping), `ABORT` (a FLUSH the command processor
  rejects), `TOTAIL` and `TOSYNC` (a frame whose tail waits past the render timeout: left alone once, then wiped),
  `ONEFRAME`.
- `-Defines TB_RSQ_AW8 -Tag _aw8` shrinks the render stream queue to 512 beats; with `TOABORT` the frame is given up
  while it is still walked.
- `-Defines TB_VS_NL8 -Tag _nl8` (or `TB_VS_NL4`) runs it with the vertex core at 8 (4) lanes; `TB_TMU_NB2` gives the
  texture unit its two back halves, as the board top does (`-Defines TB_VS_NL8,TB_TMU_NB2`).
- `-Test eth -Defines TB_PHY_E -Tag _e` runs the Ethernet bench against the RTL8211E's registers.

## Windows libraries

```
powershell -File host/win/build.ps1 [-Arch x64,x86] [-Target ddraw,gl,gles,d3d9,d3d8,tests] [-Clean]
```

- **Outputs** go to `host/win/build/<arch>/`: `ddraw/ddraw.dll`, `gl/opengl32.dll`,
  `gles/libGLESv2.dll` + `libEGL.dll`, `d3d9/d3d9.dll`, `d3d8/d3d8.dll` (x86 only), and the test programs (`gl_test`,
  `gles_test`, `d3d_test`, `d3d8_test`, …).
- **Running a game:** `host\win\run_game.cmd "C:\path\game.exe" [-Info] [-Check] [-Api ddraw|opengl|gles|d3d8|d3d9] [-GameArgs "…"]`.
  - It reads the game's imports to choose the library.
  - It copies the game to `%LOCALAPPDATA%\gpu2\<name>`, places the DLLs beside the copy and logs to
    `<copy>\fpga_gpu.log`.
  - The picture appears on the board's HDMI monitor.
  - `-Info` only reports which library the game would use.
- **Per-game launchers:** `run_halflife.cmd` (also `run_halflife.sh` from WSL), `run_nfshp2.cmd`, `run_homm3.cmd`,
  `run_homm4.cmd`.
  - Run from `host\win`, they use the libraries built there.
  - A copy placed beside the game needs `GPU2_REPO` set to the repository's folder.
  - Half-Life and NFS HP2 take the game the launcher sits beside, else `HL_DIR` / `NFS_DIR`, else the default install
    folder. The HoMM launchers take `HOMM3_DIR` / `HOMM4_DIR`, else GOG's default folders.
- **Settings:** environment variables, or a `gpu2.ini` of `key=value` lines beside the `.exe` (`host/win/core/g2_env.c`):
  - `GPU2_IP` (the board's address or host name; the libraries' default is 192.168.1.10, the launchers set
    192.168.1.11 when it is not given and ping it, and the `host/fb` tools take it as their default `--ip`),
    `GPU2_PORT` (5000);
  - `GPU2_LOG`, `GPU2_STATS` (seconds between statistics lines);
  - `GPU2_KEEP_MB`, `GPU2_FRAMES_AHEAD`, `GPU2_DUMP`, `GPU2_RECORD`, `GPU2_TRACE_DRAW`.

## Python host tools

Run them from `host/fb`; Python 3, standard library only (see `host/fb/README.md`).

- `fb_status.py` prints the status. A healthy board shows `calib 1 link 1 1000M`, a healthy pair also
  `link trained 1 … B alive 1`.
- `fb_a_test.py` is board A's acceptance test.
- `fb_3d_test.py`, `fb_cube.py --check` and `fb_bench.py` run the 3D path (see [PERF_TESTS.md](PERF_TESTS.md)).
- `fb_mode.py`, `fb_image.py`, `fb_video.py` and `fb_2d.py` exercise the display and the 2D path.
- `eth_rx_sweep.py` and `phy_opt.py` tune the Ethernet receive timing.

## Licence

MIT ([LICENSE](LICENSE)), with these additions:
- **Linux kernel module** (`host/linux/kernel`): `GPL-2.0 OR MIT`, so that it can use DRM's GPL-only helpers. Each
  source file starts with that SPDX identifier and the copyright line.
- **Its userspace header** `fpgagpu_drm.h`: `(GPL-2.0 WITH Linux-syscall-note) OR MIT`, like Linux's uapi headers.
  The Mesa driver carries an identical copy.
- **Mesa driver** (`host/linux/mesa`): MIT, like Mesa's drivers. Its files, and the five compiler files `apply.sh`
  copies into it from `host/win/shc`, start with `SPDX-License-Identifier: MIT` and the copyright line.
