#!/usr/bin/env python3
"""a_stress_gen — command streams for board A's geometry shaped like a GL 1.x game through host/win/gl (a game of this shape
exposed a lost read in board A's vertex feed: the feed and the assembler busy, the core / setup / binner idle). For
tb_a_stress, which checks progress only (no record golden): every frame must reach its end and the stream its FENCE.

  python3 tools/a_stress_gen.py <seed> [--ndraw N] [--frames F] [--tag T] [--big P] [--lines P] [--reload P] [--nocull]
                                       [--mesh P [--far P] [--meshmin N] [--meshmax N] [--walk S]] [--fsmask M]
     -> tools/gen/as_<tag><seed>_cmds.hex (ingress-queue bursts, as a_setup_ref.write_cmds), tools/gen/av_<tag><seed>_ddr.hex
     --big: share of large model draws (40-400 vertices); --lines: lines / points; --reload: a VS_PROGRAM after a draw (the
     stage drains); --mesh: indexed model meshes (glDrawElements) whose indices reuse vertices far back (--far: the share)
  Streams that cover the vertex feed's read accounting (hl4 with +MIGJIT_80 stalls without it):
     hl1  --ndraw 600 --frames 2                hl2  --ndraw 800 --frames 2 --big 0.15
     hl4  --ndraw 800 --frames 2 --reload 0.08  hl6  --ndraw 600 --frames 3
     hl21 --ndraw 300 --frames 1 --mesh 0.9 --meshmin 34 --meshmax 90 --far 0.4
  A stream shaped like a Quake 3 engine's frame (meshes of ~60 vertices, two varyings; tb_a_stress +HOPROF profiles it):
     oa33 --tag oa --ndraw 60 --frames 1 --mesh 0.9 --meshmin 34 --meshmax 90 --fsmask 3 --walk 0.05 --far 0.03
     --fsmask: every draw's read-varying mask (default: drawn per draw from the library's usual sets); --walk: a mesh's
     vertices lie a short step apart (small triangles, a light back) instead of anywhere in the view
  The same engine's frame as its draws reach the geometry side one at a time (tb_a_stress +PACE +BPROF: the profile counters
  the host reads, to set beside a board's):
     oa48 --tag oa --ndraw 94 --frames 1 --mesh 0.9 --faces 0.17 --meshmin 20 --meshmax 61 --fsmask 7 --walk 0.05 --far 0.03
          --reload 0.44 --lines 0 --big 0 --prog tests/av_game_vs.sasm --gamelay --pace 3.9 --near 0.2 --nearstep 4
     --faces: this share of the meshes are batches of a map's faces (polygons with vertices of their own); --prog: the vertex
     program's source; --gamelay: a game's arrays (position, colour bytes, one or two texture coordinates); --pace: writes
     tools/gen/as_<tag><seed>_gap.hex, every draw's arrival this many cycles per stream byte after the one before it;
     --near (with --nearstep, a multiple of --walk): this share of the meshes cross the eye plane, their triangles are clipped

What the GL library sends (gl_draw.c emit_one): every draw INDEXED, u16 indices rebased to the draw's lowest vertex, a
triangles / lines / points LIST (to_list: GL_POLYGON -> (i, i+1, 0), GL_QUADS -> two per quad, strips and fans unrolled), the
attribute arrays gathered into the stream one after the other (each its own tight stride), the index list in the stream too;
VERTEX_ATTR for every attribute whose offset moved (all enabled ones, every draw), VS_UNIFORMS every draw, VS_STATE when the
viewport / cull / draw id changes, DRAW. Draw sizes from the game's counts (300-900 draws a frame, ~10 primitives a draw: most
are quads and small polygons, a few models of hundreds)."""
import os, sys, random
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import a_vtx_ref as av, a_setup_ref as asr, isa64
from a_vtx_ref import fb, encode, T_BYTE, T_UBYTE, T_SHORT, T_USHORT, T_FIXED, T_FLOAT, T_FP24, ESZ

GEN = isa64.GEN
FAR = 0.15                                                      # a mesh index reused far back (--far)
T = dict(CREATE_BUFFER=0x10, FENCE=0x40, VS_PROGRAM=0x51, VS_UNIFORMS=0x52, VERTEX_ATTR=0x53, VS_STATE=0x54, DRAW=0x55, FRAME_BEGIN=0x56)
# word addresses in A's host heap (as a_vtx_ref's bases): the program, the index stream, the vertex stream
PROG_W, IDX_W, STR_W = 0x6006000, 0x6040000, 0x6100000
PROG_SZ, IDX_SZ, STR_SZ = 0x4000, 0x100000, 0x800000            # bytes
H_STR, H_IDX, H_PROG = 1, 3, 4


def arg(a, k, d, f=int): return f(a[a.index(k) + 1]) if k in a else d


def to_list(kind, n, rng=None):
    """host/win/gl/gl_draw.c to_list, on vertices 0 .. n-1 -> (DRAW mode, indices). 'mesh': glDrawElements of an indexed
    model (a triangle list over n vertices, mostly local with some vertices reused far back: the vertex cache hits slots
    whose earlier references are all released)"""
    if kind == 'mesh':
        out = []
        for t in range(2 * n):
            c = min(n - 1, t // 2)
            for _ in range(3):
                out.append(rng.randrange(n) if rng.random() < FAR else max(0, min(n - 1, c + rng.randrange(-3, 3))))
        return 0, out
    if kind == 'faces':                                         # a batch of a map's faces: polygons of 3 .. 6 vertices of their own, each a fan
        out = []; v = 0
        while n - v >= 3:
            k = min(n - v, rng.choice([3, 4, 4, 4, 4, 4, 5, 6]))
            out += [x for i in range(1, k - 1) for x in (v, v + i, v + i + 1)]
            v += k
        return 0, out
    if kind == 'polygon': return 0, [x for i in range(1, n - 1) for x in (i, i + 1, 0)]
    if kind == 'quads':   return 0, [x for i in range(0, n - 3, 4) for x in (i, i + 1, i + 3, i + 1, i + 2, i + 3)]
    if kind == 'strip':   return 0, [x for i in range(n - 2) for x in ((i + 1, i, i + 2) if i & 1 else (i, i + 1, i + 2))]
    if kind == 'fan':     return 0, [x for i in range(1, n - 1) for x in (0, i, i + 1)]
    if kind == 'tris':    return 0, list(range(n - n % 3))
    if kind == 'lines':   return 4, list(range(n - n % 2))
    if kind == 'lstrip':  return 4, [x for i in range(n - 1) for x in (i, i + 1)]
    return 3, list(range(n))                                    # points


def main():
    a = sys.argv[1:]
    seed = int(a[0]) if a and not a[0].startswith('--') else 1
    ndraw, frames, tag = arg(a, '--ndraw', 600), arg(a, '--frames', 2), arg(a, '--tag', 'hl', str)
    p_big, p_lines, p_reload = arg(a, '--big', 0.04, float), arg(a, '--lines', 0.03, float), arg(a, '--reload', 0.01, float)
    p_mesh = arg(a, '--mesh', 0.0, float)                       # (0 by default: the streams of seeds made before it stay the same)
    global FAR
    FAR = arg(a, '--far', FAR, float)
    mesh_n = (arg(a, '--meshmin', 20), arg(a, '--meshmax', 300))
    fs_fixed = arg(a, '--fsmask', None, lambda s: int(s, 0))    # every draw reads these varyings (drawn after the random choice: the stream's other values stay)
    walk = arg(a, '--walk', 0.0, float)                         # a mesh's vertices step this far (clip units) from one to the next: small triangles
    p_faces = arg(a, '--faces', 0.0, float)                     # this share of the mesh draws are batches of faces (about as many indices, 4 x the vertices)
    prog = arg(a, '--prog', os.path.join(GEN, '..', '..', 'tests', 'av_vs.sasm'), str)   # the vertex program's source
    game_lay = '--gamelay' in a                                 # a game's arrays: position, colour bytes (mostly), one or two texture coordinates
    rng = random.Random(seed * 7919 + 13)
    memb = {}
    nvert_all = sbytes = nload = 0
    pace = arg(a, '--pace', 0.0, float)                         # a draw's commands arrive this many cycles per stream byte after the previous draw's (tb_a_stress +PACE)
    p_near, near_k = arg(a, '--near', 0.0, float), arg(a, '--nearstep', 12.0, float)   # meshes whose vertices step near_k x --walk: triangles that cross the clip planes
    marks = []

    def putb(addr, bs):
        for k, v in enumerate(bs): memb[addr + k] = v
    # ---- the program buffer (tests/av_vs.sasm, the bench program of tb_a_vertex)
    words, _ = isa64.assemble(open(prog).read().splitlines(), vs=True)
    for k, w in enumerate(words):
        putb(4 * (PROG_W + 2 * k), (w & 0xFFFFFFFF).to_bytes(4, 'little')); putb(4 * (PROG_W + 2 * k + 1), (w >> 32).to_bytes(4, 'little'))
    bursts = []; seq = [0]

    def cmd(t, body):
        seq[0] += 1
        bursts.append([(0x51 << 24) | (T[t] << 16) | (4 * len(body)), seq[0], 0, 0, 0, 0, 0, 0])
        for k in range(0, len(body), 8): bursts.append(body[k:k + 8] + [0] * (8 - len(body[k:k + 8])))
    wid, hgt = 640, 480
    vp = [asr.enc(wid * 8), asr.enc(wid * 8), asr.enc(hgt * 8), asr.enc(hgt * 8), asr.enc(asr.F(1, 2)), asr.enc(asr.F(1, 2))]
    gb = asr.guard_consts(vp)
    sp, ip = 0, 0                                               # stream / index stream write pointers (bytes into the buffers)
    # the attribute slots the fixed-function program of the GL library uses: 0 position, 1 colour, 2 / 3 / 4 texture units
    desc = [None] * 16                                          # what the stage holds: (en, handle, size, ty, nm, stride, off)
    nprim = nidx_all = 0; kinds = {}
    for f in range(frames):
        cmd('FRAME_BEGIN', [0])
        if f == 0:
            for h, wbase, size in ((H_STR, STR_W, STR_SZ), (H_IDX, IDX_W, IDX_SZ), (H_PROG, PROG_W, PROG_SZ)):
                cmd('CREATE_BUFFER', [h, 4 * wbase, size])
            cmd('VS_PROGRAM', [H_PROG, 0, len(words)])
            for i in range(16):                                 # every slot once: disabled, its constant
                cmd('VERTEX_ATTR', [i | (0 << 8) | (4 << 16) | (T_FP24 << 20), 0, 0, 0] + [fb(0.25 * (i % 4)), fb(0.5), fb(0.0), fb(1.0)])
                desc[i] = (0, 0, 4, T_FP24, 0, 0, 0)
        did = rng.randrange(1, 4096)
        for k in range(ndraw):
            # ---- the primitive: mostly quads and small polygons, some triangle lists of models, a few lines / points
            r = rng.random()
            if r < p_mesh: kind = 'mesh'
            elif r < p_mesh + p_lines: kind = rng.choice(['lines', 'lines', 'lstrip', 'points'])
            elif r < p_mesh + p_lines + p_big: kind = rng.choice(['tris', 'strip', 'fan'])
            else: kind = rng.choice(['quads', 'quads', 'polygon', 'polygon', 'polygon', 'tris', 'strip', 'fan'])
            if kind == 'mesh': nv = rng.randrange(*mesh_n)
            if kind == 'mesh' and p_faces and rng.random() < p_faces: kind = 'faces'; nv *= 4
            elif kind == 'mesh': pass
            elif kind in ('tris', 'strip', 'fan') and p_mesh + p_lines <= r < p_mesh + p_lines + p_big: nv = rng.randrange(40, 400)
            elif kind == 'quads': nv = 4 * rng.choice([1, 1, 1, 2, 3, 8, 20])
            elif kind == 'polygon': nv = rng.choice([3, 4, 4, 4, 5, 6, 7, 8, 12, 16, 24])
            elif kind == 'tris': nv = 3 * rng.choice([1, 1, 2, 4, 10])
            else: nv = rng.randrange(2, 30)
            mode, idx = to_list(kind, nv, rng)
            if not idx: continue
            kinds[kind] = kinds.get(kind, 0) + 1
            # ---- the attribute arrays, one after the other in the stream (the library's gather), 4-byte aligned
            lay = {0: (rng.choice([3, 3, 3, 4]), T_FLOAT, 0)}
            cr = rng.random()
            if cr < 0.45: lay[1] = (4, T_UBYTE, 1)
            elif cr < 0.6: lay[1] = (4, T_FLOAT, 0)             # else: a constant colour (glColor before glBegin)
            lay[2] = (2, T_FLOAT, 0)
            if rng.random() < 0.6: lay[3] = (2, T_FLOAT, 0)      # the lightmap's coordinates
            if rng.random() < 0.15: lay[4] = (2, T_FLOAT, 0)     # a detail texture
            if game_lay:
                lay = {0: (3, T_FLOAT, 0), 2: (2, T_FLOAT, 0)}
                if rng.random() < 0.85: lay[1] = (4, T_UBYTE, 1)
                if rng.random() < 0.35: lay[3] = (2, T_FLOAT, 0)
            wk = walk                                           # (--near: this share of the meshes are large triangles close to the eye)
            if p_near and kind in ('mesh', 'faces') and rng.random() < p_near: wk = walk * near_k
            dbytes = 2 * len(idx) + sum(nv * s[0] * ESZ[s[1]] for s in lay.values())
            nvert_all += nv; sbytes += dbytes
            if marks and marks[-1][1] is None: marks[-1][1] = max(1, int(dbytes * pace))
            for slot in range(5):
                if slot not in lay:
                    if desc[slot][0]:                           # an array turned off: its constant
                        cmd('VERTEX_ATTR', [slot | (4 << 16) | (T_FP24 << 20), 0, 0, 0] + [fb(rng.uniform(0, 1)) for _ in range(3)] + [fb(1.0)])
                        desc[slot] = (0, 0, 4, T_FP24, 0, 0, 0)
                    continue
                sz, ty, nm = lay[slot]
                stride = sz * ESZ[ty]
                if sp + nv * stride + 64 > STR_SZ: sp = 0        # the stream wraps
                off = sp; sp = (sp + nv * stride + 3) & ~3
                for v in range(nv):
                    if slot == 0:
                        vals = [rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-1, 1), 1.0]
                        if wk and kind in ('mesh', 'faces'):    # a model's surface: every vertex a short step from the one before it
                            wpos = vals[:3] if v == 0 else [max(-2.0, min(2.0, wpos[0] + wk * vals[0] / 2)), max(-2.0, min(2.0, wpos[1] + wk * vals[1] / 2)),
                                                            max(-1.0, min(1.0, wpos[2] + wk * vals[2]))]
                            vals = wpos + [1.0]
                    elif slot == 1: vals = [rng.uniform(0, 1) for _ in range(4)]
                    else: vals = [rng.uniform(-2, 4) for _ in range(2)]
                    for c in range(sz): putb(4 * STR_W + off + v * stride + c * ESZ[ty], encode(vals[c], ty, nm))
                cmd('VERTEX_ATTR', [slot | (1 << 8) | (sz << 16) | (ty << 20) | (nm << 24), H_STR, stride, off] + [0, 0, 0, fb(1.0)])
                desc[slot] = (1, H_STR, sz, ty, nm, stride, off)
            # ---- the index list (u16, rebased), 2-byte aligned in its stream
            if ip + 2 * len(idx) + 32 > IDX_SZ: ip = 0
            ioff = ip
            for j, x in enumerate(idx): putb(4 * IDX_W + ioff + 2 * j, x.to_bytes(2, 'little'))
            ip += 2 * len(idx)
            # ---- the uniforms (MVP rows and, now and then, more: the texture matrices / colours of the FF program)
            mvp = [[fb(0.45 + rng.uniform(-0.1, 0.1)), fb(rng.uniform(-0.1, 0.1)), fb(rng.uniform(-0.1, 0.1)), fb(rng.uniform(-0.2, 0.2))],
                   [fb(rng.uniform(-0.1, 0.1)), fb(0.45 + rng.uniform(-0.1, 0.1)), fb(rng.uniform(-0.1, 0.1)), fb(rng.uniform(-0.2, 0.2))],
                   [fb(rng.uniform(-0.1, 0.1)), fb(rng.uniform(-0.1, 0.1)), fb(0.4), fb(rng.uniform(-0.2, 0.2))],
                   [fb(rng.uniform(-0.15, 0.15)), fb(rng.uniform(-0.15, 0.15)), fb(rng.uniform(-0.45, 0.3)), fb(1.0)]]
            if wk != walk: mvp[3] = [fb(0.5), fb(0.5), fb(0.0), fb(0.2)]   # the eye plane runs through the mesh: its triangles are clipped
            nu = rng.choice([4, 4, 4, 8, 12, 24])
            rows = mvp + [[fb(rng.uniform(-1, 1)) for _ in range(4)] for _ in range(nu - 4)]
            cmd('VS_UNIFORMS', [(nu << 16) | 0] + [c for row in rows for c in row])
            # ---- the draw's state when it changes (the library: viewport, cull, draw id; HL changes cull and the id often)
            if k == 0 or rng.random() < 0.35:
                did = (did + 1) & 0x1FFF or 1
                cull = 0 if '--nocull' in a else rng.choice([0, 0, 1, 2])
                fsmask = rng.choice([0x27, 0x27, 0x03, 0x01, 0x07])
                if fs_fixed is not None: fsmask = fs_fixed
                lw = rng.choice([1, 1, 2])
                cmd('VS_STATE', vp[:4] + [cull | (rng.randrange(2) << 8) | (lw << 9) | (fsmask << 16), wid | (hgt << 16), did] + vp[4:] + gb)
            cmd('DRAW', [mode | (1 << 8), H_IDX, ioff, 0, len(idx)])
            nprim += len(idx) // (3 if mode == 0 else 2 if mode == 4 else 1); nidx_all += len(idx)
            marks.append([len(bursts), None])                   # the next draw's commands start here (its program change first)
            if rng.random() < p_reload: cmd('VS_PROGRAM', [H_PROG, 0, len(words)]); nload += 1   # a program change (the stage drains)
    cmd('FENCE', [0x5EED])
    name = f"{tag}{seed}"
    with open(f"{GEN}/as_{name}_cmds.hex", 'w') as fh:
        for bw in bursts: fh.write(''.join(f"{bw[7 - k]:08x}" for k in range(8)) + "\n")
    bs = {}
    for ad, v in memb.items(): bs[ad >> 5] = bs.get(ad >> 5, 0) | (v << (8 * (ad & 31)))
    with open(f"{GEN}/av_{name}_ddr.hex", 'w') as fh:
        for b in sorted(bs): fh.write(f"{b:08x} {bs[b]:064x}\n")
    if pace:
        with open(f"{GEN}/as_{name}_gap.hex", 'w') as fh:
            for at, gap in marks:
                if gap is not None: fh.write(f"{at} {gap}\n")
    print(f"as_{name}: {frames} frame(s) x {ndraw} draws, {nprim} primitives, {nidx_all} indices, {len(bursts)} queue bursts, {len(bs)} DDR bursts; "
          f"kinds {dict(sorted(kinds.items()))}; {nvert_all} vertices in the arrays ({nvert_all / max(1, nidx_all):.3f} per index), "
          f"{sbytes / max(1, nidx_all):.1f} stream bytes per index, {nload} program loads, a {len(words)}-instruction program")


if __name__ == '__main__': main()
