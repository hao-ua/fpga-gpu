# fpgagpu Mesa driver (overlay)

`overlay/` is a Gallium driver, `fpgagpu`, for Mesa 26.3 (written against the tag `mesa-26.3.0`). It runs on the
`fpgagpu` DRM kernel driver (`../kernel`) and reaches the boards only through its ioctls.

- `overlay/src/gallium/drivers/fpgagpu/`: screen (caps, formats, fences), context (the command stream, render
  passes, clears, flushes), draws (state objects, shaders, a draw's messages), the shader compiler (`fg_compiler`),
  resources (board-B images through `BO_CREATE`, transfers through `READ` / `WRITE_IMAGE`).
- The compiler turns NIR into the assembler lines of the Windows libraries' compiler and runs that compiler's back
  end (optimizer, register allocator, assembler: `host/win/shc/shc_opt.c`, `shc_asm.c`, `shc_util.c`), which
  `apply.sh` copies into the driver's `shc/` directory.
- `overlay/src/gallium/winsys/fpgagpu/drm/`: one screen per DRM file description.
- `overlay/include/drm-uapi/fpgagpu_drm.h`: a copy of `../kernel/include/uapi/drm/fpgagpu_drm.h`; keep the two
  identical.
- `apply.sh <mesa-tree>`: copies the overlay into a Mesa tree and registers the driver: the `gallium-drivers`
  choice, `with_gallium_fpgagpu`, the `src/gallium` subdirectories, the DRI target's dependency, the
  `drm_helper.h` descriptor (before kmsro), the pipe loader's table (before kmsro, else the device falls back to
  kmsro), the dril entry point. Running it again changes nothing; it stops if an anchor line is missing.

Tested on the boards (`../tools/fg_egl_clear.c`, `fg_egl_draw.c`, `fg_egl_gl.c`): an OpenGL ES 2.0 context and a
desktop OpenGL 2.0 compatibility context on the device, chosen by the loader from the kernel driver's name (no
`MESA_LOADER_DRIVER_OVERRIDE`); vertex and fragment shaders compiled for the two cores, fixed function included;
triangles with vertices streamed into a ring on board A, `glDrawElements` with 32-bit indices far from 0 (rebased to
16 bits), quads through Gallium's primitive converter, interpolated varyings, textures (RGBA, RGB; nearest; mip
levels uploaded one by one, the chain grown with `COPY_IMAGE`), multitexture, alpha blending, alpha test, depth test
with `glDepthRange`; render passes ending in a FLUSH with the hardware's clear; reads of images (`glReadPixels`)
through `READ`, writes (`glTexImage2D`) through `WRITE_IMAGE`. L8, A8 and LA88 are stored as RGBA8 and converted on
the PC (board B has no such storage).

Also tested: face culling, Quake 3's sky state (`glDepthRange(1, 1)`), rendering into a texture whose tight rows are
no multiple of 32 bytes (board B renders into a shadow image with an aligned pitch, copied back after the pass), X's
glamor (OpenGL ES 2.0: A8, R8 and RG8 render targets kept as RGBA8 with masked writes; text, whose glyphs glamor
keeps in R8 textures read through `GL_TEXTURE_SWIZZLE_A = GL_RED`), texture swizzle (the driver applies a sampler
view's swizzle after the TEX; `apply.sh` lets GLES 2.0 contexts set it), and dma-buf import for DRI3 (BO_INFO). Every render pass holds the boards' render state for its process (the kernel's PASS ioctl), so X and a
game can share the boards.

dEQP-GLES2 (VK-GL-CTS, the x11_egl target: pbuffers through X's fpgagpu device; boards A 166 / B 170, and the one-chip
design `k7_b11_190` with the same result in every case): of the 17 775 cases of info, capability, functional and
accuracy, 17 275 pass, 492 are not supported (half-float textures, samplers in vertex programs: board A has no TMU,
separate 16-bit depth and 8-bit stencil renderbuffers: board B keeps them in one D24S8 word) and 8 fail, none of them
crashes: the projected mipmap cases (the TMU takes one level of detail per 2x2 quad, so a pixel or two at a level
boundary are a level off; left as they are). The clipping cases pass on board A 163
and later, which clips with a 32-bit significand (115 of them failed on A 160's FP24 clipper), and the two scoping
cases with `apply.sh`'s patch of Mesa's GLSL frontend. See LINUX.md for the runs.

OpenGL 2.0 with GLSL 1.10, the version the hardware supports (as the Windows `opengl32`): `apply.sh` keeps a
2.0 context's GLSL at the driver's 1.10 (Mesa would raise it to 1.20, which is compiler work beyond the hardware) and
gives the version string for it. ARB_shadow, the one thing Mesa missed for 2.0, is done in the fragment program: the
TMU reads a D24S8 image through an RGBA8 alias of its bytes (BO_CREATE with FPGAGPU_BO_CREATE_ALIAS; the TMU has no
D24S8 format) and the program decodes the depth and compares it with the clamped reference by the sampler's function
(`fg_egl_gl` tests 9 and 10). ioquake3's `opengl2` renderer writes GLSL 1.20 and is refused; its `opengl1`
renderer is the one for these boards.

Pitches: the TMU's descriptor has none (it reads tight rows), and board B renders into and shows images whose pitch
is a multiple of 32 bytes. A texture that is also rendered into keeps tight rows and is rendered in an aligned shadow,
copied back after the pass. The other way round, an image with padded rows that is sampled (a DRI3 or scan-out buffer
X draws a window from, a depth texture whose width is no multiple of 8) is read from a copy with tight rows, taken
before a pass that samples it when the image changed, and in every such pass for an image shared with another process
(`fg_egl_gl` test 11). Without it glxgears' 300-pixel window came out smeared sideways, each row 4 pixels further on.

Region passes: a pass costs board B about 33 ns for every pixel of the image its FLUSH names, whatever it draws
(board A walks every band, board B loads and stores each): 16 ms on an 800 x 600 screen. A pass into a target without
a depth-stencil image (and of at least 128 x 128) therefore renders into the rows it reaches only: the FLUSH names an
alias of those rows (BO_CREATE's alias at `alias_offset`, cached per image), board A gets their count as the target
size, and every coordinate of the pass (viewport, scissor, the draw's rectangle, the clear's scissor) is relative to
the first row. Whole rows, because board B writes each line of a FLUSH's image to its pitch. What a draw reaches is
its viewport and scissor, narrowed to its vertices' window positions where the vertex program's position can be
worked out on the CPU (`fg_eval`: the position's slice of the SSA form, kept at compile time; up to 2048 vertices a
draw). The first draw fixes the first row (a multiple of 8); a draw or clear above it ends the pass; after four such
passes in a row the next covers the whole target. `FPGAGPU_NOREGION=1` turns region passes off. A one-quad pass on
800 x 600 costs 0.35 ms instead of 16 (`fg_egl_gl` test 13).

Band skipping: where board A's STATUS layout is 13 or more and board B's flags have bit 13 (A 160 / B 161 on), every
FLUSH sets flag bit 10: board A leaves out the bands no draw and no clear reaches, and board B neither loads nor stores
them, so their pixels stay as they are. A pass then costs the bands it draws into, also on a target with depth (no
region pass): 100 passes of an 8 x 8 quad on 800 x 600 with depth, 0.36 ms a pass, 6.86 without (`fg_egl_gl` test
16). `FPGAGPU_NOSKIP=1` turns it off; older boards ignore the flag.

Draw states: board B keeps 8191 of a context's draw states by id. When they run out the pass ends and the ids start
again, before the next draw sends anything, with the images the draw reads on the next pass's list (`fg_egl_gl` test
12).

Blits (`glBlitFramebuffer`) are board B's COPY_IMAGE where it can: images of the same storage, a nearest stretch,
mirrors, the scissor when nothing stretches (`fg_egl_gl` test 8). A blit into an image whose alpha the board keeps at
1.0 (an X format) from one whose alpha is not sets it to 1.0, and a blit's swizzle is COPY_IMAGE's where board B has
the copy extensions (see Copies). The rest is drawn by Mesa's blitter (`u_blitter`: the source sampled by the TMU, a
quad into the destination's level and layer): a linear stretch, a conversion between storage formats (RGBA8 to
RGB565 and back), blending, a colour mask, a swizzle the copy engine has not. Depth and stencil are copied only.
Gallium's helpers write TGSI: the driver takes it through `tgsi_to_nir`.

Levels and layers: board B renders into level 0 of a one-layer image. A target that is a mip level above 0, a cube
face or a layer is rendered in a one-level image of that level's size (a shadow, one a level, the pitch board B
needs), copied back into the level and layer after each pass; the shadow takes the level and layer first when it
holds another or the image changed. The TMU starts at level 0 and reads the chain to its end: a view that starts at a
higher level (GL_TEXTURE_BASE_LEVEL, a blit from a level) or a filtered chain cut short reads a copy of those levels
of every layer, taken again when the image changed. `glGenerateMipmap` is Mesa's blit from each level to the next,
linear 2:1: each texel the average of 2 x 2 (`fg_egl_gl` test 17). Depth and stencil of a level or layer above 0 (or
of rows whose pitch is no multiple of 32 bytes) go through a shadow of their own the same way.

Depth and stencil: board B loads and stores depth as D24S8 words only ({stencil, depth 24}); a FLUSH with DEPTH16
keeps a 16-bit depth there as 0 .. 65535. Z16 is therefore a D24S8 image with DEPTH16 on its passes, converted on
the PC in transfers (like L8 / A8 kept as RGBA8) and decoded as (B 256 + A) / 65535 when sampled. Board B also loads
and stores a depth row in as many bursts as the colour row's times the bursts of a group (b_rop: twice an RGB565
row), and takes a depth-stencil image of exactly the colour image's size: depth images get a pitch that is a multiple
of 64 bytes (a narrower one, as for a mip level, goes through a shadow), and a bigger one is named by an alias of its
top left corner. Without two-sided stencil back faces take the front's state and reference (Mesa's clear quads set
the front reference alone: scissored stencil clears replaced the stencil with 0 where the quad was back-facing).
Points: board A draws 1 .. 64 pixels and clamps gl_PointSize to that, the range reported. Like lines and triangles
they are scissored to the viewport (board A clips them by near and far only): one whose centre is a little outside
has its fragments inside the viewport and none outside, as dEQP's reference draws. gl_PointCoord: the board's t runs
from the lower left of a surface's rows; where the rasterizer's sprite origin is the upper left (a window surface)
the fragment program uses 1 - t.

Logic ops (glLogicOp; board B has none), the Windows libraries' way: CLEAR, NOOP, COPY and INVERT by blending and the
colour mask, SET and COPY_INVERTED by the colour the program writes (all ones, 1 - the colour); the other ten drawn
over the target filled with zeros and with ones (blending off, depth and stencil tested, not written), the op worked
out on the PC where the two agree, through the colour mask, the result written back, then drawn once more with the
colour masked off for depth and stencil (`fg_egl_gl` test 18: all 16 exact). Slow: three reads of the target a draw.

Texture state the TMU has not got, done in the fragment program (2D textures; a variant per state): the sampler's
LOD bias (the texture's and the unit's, clamped to 15) is a read with BIAS, added to a program's own bias or level.
GL_TEXTURE_MIN_LOD / MAX_LOD: the program works out the level from the coordinate's derivatives and the first level's
size, clamps it and reads at that level. The border colour (GL_CLAMP_TO_BORDER; GL_CLAMP with a linear filter, where
the coordinate stops at the edge and half a texel of border is the most) is mixed into what the TMU read clamped to
the edge, by how far the coordinate is past the outer texel's middle: all of it past half a texel when nearest, its
share of the filter when linear, in texels of the level read (`fg_egl_gl` tests 19 and 20).

Projective texture reads: Mesa's fixed function reads every texture with a projector, the coordinate's fourth component,
and the TMU has no projection, so the program divides (RCP and MUL). When the shader is created the driver notes the
varyings that divide (`fg_fs_state.proj`), and for the vertex program where each varying's fourth component comes from
(`fg_vs_eval.w_from`). A draw whose component is 1 at every vertex (the constant, or an attribute of fewer than four
components) takes a variant compiled without the division (`fg_egl_gl` test 21: arrays of two and of four components and a
texture matrix through one state).

Programs: scalar constants share parameter vectors four to one (the fragment core has 64, uniforms included); a full
program buffer starts again (the pass ends, the boards finish, every program is placed again; `FPGAGPU_PROG_KB` makes
the buffers small to see it).

Clears outside a pass (`clear_render_target`, `clear_depth_stencil`, `clear_texture`) are FILL_IMAGE: the colour as
the format stores it (an X format's alpha 1.0, an L / A / LA / R / RG format's fixed channels), depth rounded to its
bits, stencil, each through FILL's byte mask (in a D24S8 word the stencil is the top byte).

Queries: board B counts no samples. GL_QUERY_COUNTER_BITS is 0, and an occlusion query's result is 1 when a draw ran
inside it, else 0: never 0 where samples passed, so a program that culls by it draws too much, never too little (the
Windows libraries' rule). `apply.sh` lets these queries reach the driver: Mesa makes the queries of a driver without a
counter dummies that answer 0. The blitter's own draws do not count.

Copies: a draw whose fragment program samples one 2D image at a varying and writes the texel as its colour, and does
nothing else (`fract()` of the coordinate allowed: a repeating tile), is board B's COPY_IMAGE when the varying runs one
to one with the window position. The program is recognised once (`fg_fs_copy`, from its last SSA form). Per draw, the
vertex program's position and that varying are worked out on the CPU for every vertex (`fg_eval`, up to 4096
vertices); the texel must sit at the same integer offset from the window position at every vertex, and the triangles
must pair into axis-aligned rectangles. Each rectangle, clipped to the scissor, viewport and target, is one COPY_IMAGE
(a tile that wraps: one per piece, at most 64 a draw), which gives what GL defines: the texel under each pixel's
centre. A copy into an image whose alpha the board keeps at 1.0 (an X format), or of a texel read with alpha 1, has
its alpha set by a FILL_IMAGE of the alpha channel. Drawn as before: blending, a colour mask without one of the image's
channels, depth or stencil tests, culling, clip planes, a compare or mip filtering in the sampler, swizzles other
than alpha 1, images of different storage, texels past the edge of a clamped image, and a draw into the target of an
open pass of the whole target that has draws (ending it for the copy would cost a frame with depth a second pass).
This is how the X server copies (glamor's copy and tile programs): 30 moves of a 604 x 394 xterm took 279 ms until
the boards were done instead of 546, of a 364 x 264 one 151 ms instead of 264 (`fg_egl_gl` test 14).
`FPGAGPU_NOCOPY=1` turns it off; `FPGAGPU_DEBUG_COPY=1` prints each copy, and why a copying draw was drawn.

Copy extensions: where board B's flags have bit 14 (B 162 on), its COPY_IMAGE also sets an RGBA8 destination's alpha
to 255, swizzles channels, repeats a source rectangle over the destination from a phase (a tile), and takes a list of
1:1 rectangles at one offset; its 1:1 copies of a format to the same go a burst at a time (~2.6 pixels a clock).
Mesa then sets the alpha in the copy instead of a FILL_IMAGE after it; copies a view's swizzle (any of R, G, B, A for
each channel, or alpha 1; not on the L / A / LA / R / RG formats, which keep fixed values in the other channels);
sends the rectangles of a draw that share an offset as one command with a list (up to 160); and lets a draw become up
to 256 copies, 1:1 pieces or tiles. A rectangle a repeating texture wraps over is one tile where its pieces would be
more than that or would cover fewer than 1 024 pixels per extra piece (a command costs about what 1 024 pixels take
longer as a tile, which goes a pixel a clock); a tile inside one image is not used (it has no overlap order).
`fg_egl_gl` test 14: an 8 x 8 tile over 200 x 150 and a 2-row run wrapping 5 times are one tile each, 20 rectangles of
a draw one command; the 64 x 64 tile over 800 x 600 is 130 pieces, 3.56 ms (one tile 4.70, drawn 5.10, as it was
before). 30 moves of the 604 x 394 xterm: the boards done 250 ms after they start, 18 ms after the moves (xdotool's
30 synced moves, 232 ms, pace them; 279 ms on B 161). `FPGAGPU_NOCOPYEXT=1` uses none of it.

Reading the target: GL_NV_texture_barrier and GL_MESA_tile_raster_order are offered, so the X server copies a window
inside the screen image directly instead of through a temporary image. A barrier ends the pass. A copy inside one
image is exact where its rectangles overlap (board B goes bottom-up for a copy down and reads a row before writing
it), and the rectangles of one draw go in the move's direction, the far rows first. A draw that is no copy and samples
its own target reads a copy of it taken once a pass, before the pass renders (the tight-row copy's mechanism), since
board B rewrites the target band by band while the pass's fragments read it; so any raster order gives what the
extension asks (`fg_egl_gl` test 14).

Flushes: a flush that submitted work waits for the one four flushes back (`FPGAGPU_FLUSH_DEPTH`, 0 = no wait), so a
process that makes work faster than the boards do it does not queue it ever deeper (a dragged window trails the
pointer by ~15 ms instead of ~130). A flush at the end of a frame also waits for the frame before (one frame in flight).

Contexts: the boards hold one context's state at a time (its programs, attributes, uniforms, draw states by id), and
a context that takes them from another sends its own again. The kernel keeps processes' passes apart (PASS), not the
contexts of one file: a context of the screen opening a pass waits until another's pass ends (at most 5 s, as the
kernel waits), and claims the boards inside its pass. `fg_egl_threads` checks it: two threads drawing at once in two
contexts with different programs.

Targets: board B renders at most 1280 wide. A framebuffer with a wider attachment (a texture level or a renderbuffer)
is GL_FRAMEBUFFER_UNSUPPORTED, the spec's answer for what an implementation cannot render (`apply.sh` adds the check
to Mesa's framebuffer validation for fpgagpu, as the Windows GLES library does; `fg_egl_gl` test 17).

Not offered, so never asked of the driver at OpenGL 2.0 / ES 2.0: instancing and indirect draws (no extension for them
is advertised; a draw of more than one instance would be drawn once), copies between a buffer and an image (pixel
buffer objects go through maps), buffers imported from other processes.

## Apply and build

`$MESA` is a Mesa source tree at the tag `mesa-26.3.0`; run `apply.sh` from this repository's root.

```sh
sh host/linux/mesa/apply.sh "$MESA"
cd "$MESA"
meson setup build-fg -Dprefix=/opt/fpgagpu-mesa -Dbuildtype=debugoptimized \
  -Dgallium-drivers=fpgagpu,softpipe -Dvulkan-drivers= -Dllvm=disabled -Dplatforms=x11,wayland -Degl=enabled \
  -Dgbm=enabled -Dglx=dri -Dgles2=enabled -Dvideo-codecs= -Dtools=
ninja -C build-fg
ninja -C build-fg install
```

Use `-Dplatforms=x11` where the system's `wayland-scanner` rejects the Wayland protocols Mesa 26.3 takes as a
subproject.

Stop any X server that runs on `/opt/fpgagpu-mesa` before `ninja install`, which rewrites the libraries the server
has mapped.

## Test

`host/linux/tools/fg_egl_clear.c`: GBM + EGL (no surface) on the render node given as its argument (default
`/dev/dri/renderD129`: the boards beside one other GPU), an ES 2.0 context, a 64 x 64
RGBA8 framebuffer object, two clears read back and checked pixel by pixel, then a texture uploaded with
`glTexImage2D` and read back through a framebuffer object; it fails if the context is not on the fpgagpu driver.

```sh
L=/opt/fpgagpu-mesa/lib/x86_64-linux-gnu
cc -O2 -Wall -I/opt/fpgagpu-mesa/include host/linux/tools/fg_egl_clear.c -o fg_egl_clear \
  -L$L -Wl,-rpath-link,$L -lEGL -lGLESv2 -lgbm $(pkg-config --cflags --libs libdrm)
LD_LIBRARY_PATH=$L ./fg_egl_clear
```

`host/linux/tools/fg_egl_draw.c` (built the same way): draws in the same context, read back and checked: a solid
triangle (with a map of the target), a triangle with interpolated colours, a 2 x 2 texture over the target, a
blend of white at alpha 0.5 over black, and a 2 x 2 R8 texture whose alpha is swizzled from red (as glamor reads
glyphs). `host/linux/tools/fg_egl_gl.c` (linked with `-lGL` instead of
`-lGLESv2`): desktop OpenGL with fixed function the way Quake 3 engines draw: `glBegin(GL_QUADS)`, client arrays
with `glDrawElements(GL_UNSIGNED_INT)` and two texture units, alpha test, depth test with `glDepthRange`, a mip chain
uploaded level by level.

`host/linux/tools/fg_egl_threads.c` (`-lEGL -lGLESv2 -lgbm`): two threads drawing at once, each in a context of its
own with its own programs, 300 frames each, every 10th read back whole.

`host/linux/tools/fg_kms_flip.c`: a GBM surface on the card (DRM master needed, no X on it), an EGL window surface,
frames cleared and flipped onto board B's HDMI with KMS the way SDL's kmsdrm driver runs a game; the buffers are
board-B images, shown without a copy.

`FPGAGPU_DEBUG=1` prints the boards' flags when the screen is created, every image created to be shown, any image
refused, what a framebuffer without a colour buffer holds and, for each read map, the time spent on the submission,
the wait and the `READ`. `FPGAGPU_SHADERS=1` prints each compiled program's assembler text.

## Licence

The driver is MIT, like Mesa's drivers.
- Every file of `overlay/`, and `apply.sh`, starts with `SPDX-License-Identifier: MIT` and the copyright line of the
  repository's `LICENSE`.
- So do the five files of the Windows libraries' compiler that `apply.sh` copies into the driver's `shc/` directory:
  `shc_internal.h`, `g2_shc.h`, `shc_opt.c`, `shc_asm.c` and `shc_util.c`.
- `overlay/include/drm-uapi/fpgagpu_drm.h` is `(GPL-2.0 WITH Linux-syscall-note) OR MIT`, like the kernel driver's
  copy (`../kernel/include/uapi/drm/fpgagpu_drm.h`), which it matches byte for byte.
- The lines `apply.sh` adds to Mesa's own files (the registrations and patches above) are changes to those files.
  Each comes under its file's licence.
