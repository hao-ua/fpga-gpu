#!/usr/bin/env python3
"""a_setup_ref — model of board A's setup / record / binning stage (src/rtl/a_setup.sv) on a
draw of tools/a_vtx_ref.py: the primitive vertices (gl_Position, 8 varyings) go through the clip (clip_near: w >= 2^-7,
near, far and the x / y guard band, Sutherland-Hodgman with lerps in the clipper's own wide format, lines through the
same planes), the per-vertex setup (vtx_setup2: 1/w by the SFU reciprocal, NDC,
viewport to 1/16-pixel window positions with round-half-even snapping and saturation to 16 bits, window z = ndc_z/2 +
1/2), the triangle setup (signed area in 1/256 pixel^2, facing / cull, trivial rejection outside the target, bands of
NL rows), and the TRIANGLE RECORD A keeps in its DDR (REC_BASE + id * 512 B) and streams to B: a raster header burst
then the TRI item (R, z0, dz1, dz2, q0..q2, dz/dx, dz/dy, the 6 edge steps, per read
varying f0, D1, D2). Every FP24
operation is the hardware's (float_ref / b_ref unit models); dz/dx = (dz1 * fdy2 - dz2 * fdy1) * rcp(a2 / 16) etc. with
the window deltas converted to FP24 — the formula b_ref.py adopts for its generator.

  python3 tools/a_setup_ref.py <seed> [a_vtx_ref options] [--cull 0|1|2|3] [--cw] [--fsmask HEX] [--hgt N] [--wid N] [--lw N] [--depth N F] [--z0]
     (cull 0 none, 1 back, 2 front, 3 front and back; --depth: glDepthRangef(n, f), default 0 1; a_vtx_ref's --types: client
      attribute formats — BYTE .. FLOAT, normalized, byte strides; --arrays --first N: a DrawArrays range, N may exceed 65535;
      --z0: the clip volume 0 <= z <= w (VS_STATE word 4 bit 24: a library that keeps depth reversed, far at z = 0) — plane 1
      is z >= 0 and window z = n + ndc_z (f - n), ndc_z in 0 .. 1)
     (--mode points|lines|lstrip|lloop draws points (gl_PointSize from the program) and lines of width --lw)
     -> the av_<seed> files (the draw) + tools/gen/as_<seed>_state.mem and as_<seed>_rec.hex (per emitted triangle:
        "id band_lo band_hi nwords w0 w1 ..." = the push to the binner and the record words at REC_BASE + id * 128),
        as_<seed>_cmds.hex (the draw as host commands for A's dispatcher, ingress-queue bursts; tb_a_cmd)
"""
import os, sys, random
from fractions import Fraction as F
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import float_ref as fr, isa64, b_ref, a_vtx_ref
from a_vtx_ref import build_draw, parse_args

FMT = fr.FP24; GEN = isa64.GEN
ONE = fr.encode_real(F(1), FMT); HALF = fr.encode_real(F(1, 2), FMT)
WEPS = (FMT.bias - 7) << FMT.M                                   # 2^-7, the clip plane of clip_near
def NLOF(st): return b_ref.band_lines(st['wid'])                 # rows per band (B's bands): 8 up to 1024 wide, else 4 (b_ref.band_lines)
REC_BASE = 0x1000000                                             # word address of triangle record 0 (64 MB)
REC_STRIDE = 128                                                 # words per record (512 B, as B's record store)


def mul(a, b): return fr.fmul(a, b, FMT)
def add(a, b): return fr.fadd(a, b, FMT)
def sub(a, b): return fr.fadd(a, b ^ (1 << (FMT.W - 1)), FMT)
def madd(a, b, c): return fr.madd(a, b, c, FMT)
def enc(v): return fr.encode_real(F(v), FMT)
rcp = b_ref.rcp


def ftoi_sat16(bits):
    """float_cvt_f2i (OW 18) then the 16-bit clamp of vtx_setup2: trunc toward 0, saturate; Inf / NaN -> 0"""
    r = fr.to_real(bits, FMT)
    v = int(r) if r is not None else 0
    return max(-32768, min(32767, v))


def inside(w): return (w >> (FMT.W - 1)) == 0 and (w & ((1 << (FMT.W - 1)) - 1)) >= WEPS


# ---- the clip volume (ES 2.0 §2.13): seven planes, each a signed FP24 distance d(v) >= 0 inside (clip_near.sv). Plane 0,
#      w >= 2^-7, is the guard against the division (its sign equals inside(w)); planes 1 and 2 are the near and far
#      planes -w <= z <= w; planes 3..6 are the GUARD BAND in x / y: x <= gxhi w, x >= gxlo w,
#      y <= gyhi w, y >= gylo w, where the four constants (VS_STATE words 9..12, FP24, computed by the host from the viewport)
#      are the NDC values whose window coordinate is +-2040 px, i.e. inside the 16-bit saturation of vtx_setup2 — so a
#      vertex is clipped exactly instead of being moved by the saturation. Points are discarded by the
#      first three only (§2.13: a point is passed unchanged unless outside near / far).
NPLANE = 7
NPLANE_PT = 3
GB = 32640                                                       # the guard band: +-2040 px in 1/16 pixel


def guard_consts(vp):
    """VS_STATE words 9..12 = (gxlo, gxhi, gylo, gyhi): (−GB − o) / s and (GB − o) / s per axis, ordered, as FP24"""
    out = []
    for s, o in ((vp[0], vp[1]), (vp[2], vp[3])):
        sr, orr = fr.to_real(s, FMT), fr.to_real(o, FMT)
        a, b = sorted([(-GB - orr) / sr, (GB - orr) / sr])
        out += [fr.encode_real(a, FMT), fr.encode_real(b, FMT)]
    return out


def plane_d(v, p, gb, z0=0):
    if p == 0: return sub(v[3], WEPS)        # w - 2^-7
    if p == 1: return add(v[2], 0 if z0 else v[3])   # z + w (near); z0: z + 0 — the volume 0 <= z <= w, far at z = 0
    if p == 2: return sub(v[3], v[2])        # w - z   (far)
    if p == 3: return sub(mul(gb[1], v[3]), v[0])   # gxhi w - x
    if p == 4: return sub(v[0], mul(gb[0], v[3]))   # x - gxlo w
    if p == 5: return sub(mul(gb[3], v[3]), v[1])   # gyhi w - y
    return sub(v[1], mul(gb[2], v[3]))              # y - gylo w


def dpos(d): return (d >> (FMT.W - 1)) == 0  # inside: the sign clear (the boundary is inside)


# ---- the clipper's own number format. A vertex far outside the view (a coordinate of 2^18 beside a w of 2^3) leaves
#      FP24 no bits for the part of an edge that is inside: the plane distances, t and the intersections need the
#      difference of two such numbers to a fraction of a pixel. So clip_near works in a format of its own — FP24's sign
#      and exponent, a significand of CLIP_M + 1 bits — from the vertices in (FP24, converted exactly) to the vertices
#      out (rounded to FP24, RNE, once): every distance, t and every stored intersection is of that format.
CLIP_M = 31
CFMT = fr.Fmt(FMT.E, CLIP_M, "fpclip")


def cw(v, cf=CFMT):
    """FP24 -> the clip format, exactly (the mantissa extended by zeros; zero, Inf and NaN stay what they are)"""
    s = v >> (FMT.W - 1); e = (v >> FMT.M) & ((1 << FMT.E) - 1); m = v & ((1 << FMT.M) - 1)
    return (s << (cf.W - 1)) | (e << cf.M) | (m << (cf.M - FMT.M))


def c24(v, cf=CFMT):
    """the clip format -> FP24: round to nearest even; a mantissa that rounds up to 2 raises the exponent, past the
    largest one the result is Inf"""
    s = v >> (cf.W - 1); e = (v >> cf.M) & ((1 << cf.E) - 1); m = v & ((1 << cf.M) - 1)
    if e == 0: return s << (FMT.W - 1)
    if e == cf.inf_exp: return (s << (FMT.W - 1)) | (FMT.inf_exp << FMT.M) | ((1 << (FMT.M - 1)) if m else 0)
    sh = cf.M - FMT.M
    q, g, st = m >> sh, (m >> (sh - 1)) & 1, (m & ((1 << (sh - 1)) - 1)) != 0
    q += g & (1 if (st or (q & 1)) else 0)
    if q >> FMT.M: q = 0; e += 1
    if e >= FMT.inf_exp: return (s << (FMT.W - 1)) | (FMT.inf_exp << FMT.M)
    return (s << (FMT.W - 1)) | (e << FMT.M) | q


def plane_dw(v, p, gb, z0, cf):
    """plane_d in the clip format: v and gb are of that format"""
    m = lambda a, b: fr.fmul(a, b, cf)
    a = lambda x, y: fr.fadd(x, y, cf)
    n = lambda x: x ^ (1 << (cf.W - 1))
    if p == 0: return a(v[3], n(cw(WEPS, cf)))
    if p == 1: return a(v[2], 0 if z0 else v[3])
    if p == 2: return a(v[3], n(v[2]))
    if p == 3: return a(m(gb[1], v[3]), n(v[0]))
    if p == 4: return a(v[0], n(m(gb[0], v[3])))
    if p == 5: return a(m(gb[3], v[3]), n(v[1]))
    return a(v[1], n(m(gb[2], v[3])))


def clip_t(din, dout, cf=CFMT):
    """t = d_in / (d_in - d_out) of a crossing edge: the FP24 reciprocal unit on the denominator rounded to FP24, then one
    Newton step in the clip format, r1 = r0 (2 - den r0), and t = d_in r1"""
    m = lambda a, b: fr.fmul(a, b, cf)
    den = fr.fadd(din, dout ^ (1 << (cf.W - 1)), cf)
    r0 = cw(rcp(c24(den, cf)), cf)
    two = (cf.bias + 1) << cf.M
    r1 = m(r0, fr.fadd(two, m(den, r0) ^ (1 << (cf.W - 1)), cf))
    return m(din, r1)


def lerp_in(vin, vout, din, dout, cf=CFMT):
    """the intersection of edge in -> out with the plane, lerped FROM THE INSIDE vertex: t = d_in / (d_in - d_out),
    new = v_in + t (v_out - v_in), all in the clip format — the two triangles sharing the edge get the same point
    whichever way they traverse it"""
    t = clip_t(din, dout, cf)
    return [fr.fadd(vin[k], fr.fmul(t, fr.fadd(vout[k], vin[k] ^ (1 << (cf.W - 1)), cf), cf), cf) for k in range(len(vin))]


def clip(tri, gb, z0=0, cf=CFMT):
    """clip_near on one triangle: vertices = [x, y, z, w, 32 varying scalars]; Sutherland-Hodgman against the seven
    planes in order (a plane every vertex is inside leaves the polygon as it is), the polygon grows to at most 6 + 2
    per further plane; returns the fan (0, i, i + 1) of the final polygon. FP24 in and out, the clip format between."""
    poly = [[cw(x, cf) for x in v] for v in tri]
    gbw = [cw(g, cf) for g in gb]
    for p in range(NPLANE):
        d = [plane_dw(v, p, gbw, z0, cf) for v in poly]
        if all(dpos_w(x, cf) for x in d): continue
        out = []; n = len(poly)
        for i in range(n):
            a, b = poly[i], poly[(i + 1) % n]; da, db = d[i], d[(i + 1) % n]
            ia, ib = dpos_w(da, cf), dpos_w(db, cf)
            if ia: out.append(a)
            if ia != ib: out.append(lerp_in(a, b, da, db, cf) if ia else lerp_in(b, a, db, da, cf))
        poly = out
        if len(poly) < 3: return []
    poly = [[c24(x, cf) for x in v] for v in poly]
    return [(poly[0], poly[i], poly[i + 1]) for i in range(1, len(poly) - 1)]


def dpos_w(d, cf=CFMT): return (d >> (cf.W - 1)) == 0


def quick_accept(tri, gb, z0=0):
    """clip_near's trivial accept: every vertex certainly inside the seven planes, so clip() returns the triangle as it
    is. Per vertex: w >= 2^-7 from its sign and exponent; z zero, or finite with |z| <= w as magnitudes (z0: and not
    negative); |x| < 2^kx w and |y| < 2^ky w from the exponents, 2^kx the largest power of two inside the guard band on
    both sides. A line: its two ends and end 0 again."""
    ex = lambda v: (v >> FMT.M) & ((1 << FMT.E) - 1)
    sg = lambda v: v >> (FMT.W - 1)
    mag = lambda v: v & ((1 << (FMT.W - 1)) - 1)
    gxlo, gxhi, gylo, gyhi = gb
    if sg(gxhi) or ex(gxhi) == 0 or not sg(gxlo) or ex(gxlo) == 0: return False
    if sg(gyhi) or ex(gyhi) == 0 or not sg(gylo) or ex(gylo) == 0: return False
    kxe, kye = min(ex(gxhi), ex(gxlo)), min(ex(gyhi), ex(gylo))
    for v in tri:
        x, y, z, w = v[:4]
        if sg(w) or ex(w) < FMT.bias - 7: return False
        if ex(z) != 0 and (ex(z) == FMT.inf_exp or mag(z) > mag(w) or (z0 and sg(z))): return False
        if ex(x) != 0 and ex(x) + FMT.bias >= ex(w) + kxe: return False
        if ex(y) != 0 and ex(y) + FMT.bias >= ex(w) + kye: return False
    return True


def quick_planes(tri, gb, z0=0):
    """clip_near's cheap look at a triangle, per plane: (rej, need). need bit p clear: every vertex is CERTAINLY INSIDE
    plane p (its distance has the sign clear), so the prescan leaves the plane out; rej: every vertex is CERTAINLY
    OUTSIDE one of planes 0..2 (its distance has the sign set), so the triangle is dropped without a scan. The tests
    are quick_accept's, kept apart per plane: w >= 2^-7 (plane 0); with that, z zero, positive or (not z0) negative
    with |z| <= w (plane 1); z zero, negative or positive with |z| <= w (plane 2); the exponent rule of x (planes 3, 4)
    and of y (planes 5, 6). Outside: w finite and negative or below 2^-7's exponent (plane 0); plane 1 with z0: z
    finite, negative, not zero; without: z and w finite and either w negative (not zero) with z negative or zero, or
    z negative, at least 2^-7 in magnitude and larger than a w that is not negative; plane 2: w >= 2^-7 and z finite,
    positive, |z| > w."""
    ex = lambda v: (v >> FMT.M) & ((1 << FMT.E) - 1)
    sg = lambda v: v >> (FMT.W - 1)
    mag = lambda v: v & ((1 << (FMT.W - 1)) - 1)
    gxlo, gxhi, gylo, gyhi = gb
    gx_ok = not (sg(gxhi) or ex(gxhi) == 0 or not sg(gxlo) or ex(gxlo) == 0)
    gy_ok = not (sg(gyhi) or ex(gyhi) == 0 or not sg(gylo) or ex(gylo) == 0)
    kxe, kye = min(ex(gxhi), ex(gxlo)), min(ex(gyhi), ex(gylo))
    c = [[], [], [], [], []]; o = [[], [], []]
    for v in tri:
        x, y, z, w = v[:4]
        wok = not sg(w) and ex(w) >= FMT.bias - 7
        zz, zfin, zs, zle = ex(z) == 0, ex(z) != FMT.inf_exp, bool(sg(z)), mag(z) <= mag(w)
        wz, wfin, ws = ex(w) == 0, ex(w) != FMT.inf_exp, bool(sg(w))
        c[0].append(wok)
        c[1].append(wok and (zz or (zfin and (not zs or (not z0 and zle)))))
        c[2].append(wok and (zz or (zfin and (zs or zle))))
        c[3].append(wok and (ex(x) == 0 or ex(x) + FMT.bias < ex(w) + kxe))
        c[4].append(wok and (ex(y) == 0 or ex(y) + FMT.bias < ex(w) + kye))
        o[0].append(wfin and (ws or ex(w) < FMT.bias - 7))
        o[1].append(zfin and ((zs and not zz) if z0 else
                              (wfin and ((ws and not wz and (zs or zz)) or
                                         (zs and not zz and ex(z) >= FMT.bias - 7 and (not ws or wz) and not zle)))))
        o[2].append(wok and not zz and zfin and not zs and not zle)
    need = (0 if all(c[0]) else 1) | (0 if all(c[1]) else 2) | (0 if all(c[2]) else 4) | \
           (0 if gx_ok and all(c[3]) else 0x18) | (0 if gy_ok and all(c[4]) else 0x60)
    return any(all(k) for k in o), need


def check_quick_accept(n=60000, seed=4711):
    """quick_accept against clip(): a triangle it accepts must come out of clip() as one triangle, the input itself.
    Random vertices crowded around every bound of the rule — z within a few units in the last place of +-w, w around
    2^-7, x and y around the powers of two beside the guard band, zeros, numbers without an exponent, Inf, NaN — for
    both clip volumes and two viewports. quick_planes against the planes' distances on the same triangles and on ones
    with every vertex pushed to the same side of a plane: a plane it leaves out has no vertex outside, a triangle it
    drops has every vertex outside one of planes 0..2, and quick_accept is quick_planes needing no plane."""
    rng = random.Random(seed); top = (1 << (FMT.W - 1)) - 1; sgn = 1 << (FMT.W - 1); one = 1 << FMT.M
    gbs = [guard_consts([enc(640 * 8), enc(640 * 8), enc(480 * 8), enc(480 * 8)]),
           guard_consts([enc(1920 * 8), enc(1920 * 8), enc(1080 * 8), enc(1080 * 8)])]
    ex = lambda v: (v >> FMT.M) & ((1 << FMT.E) - 1)
    def beside(v, k=3): return max(0, min(top, (v & top) + rng.randint(-k, k)))
    def rnd_w():
        c = rng.randrange(12)
        if c == 0: return beside(WEPS) | (sgn if rng.randrange(8) == 0 else 0)
        if c == 1: return rng.choice([0, sgn, FMT.inf_exp << FMT.M, (FMT.inf_exp << FMT.M) | rng.getrandbits(FMT.M), rng.getrandbits(FMT.M)])
        if c == 2: return rng.getrandbits(FMT.W)
        return ((FMT.bias + rng.randint(-8, 10)) << FMT.M) | (rng.getrandbits(FMT.M) if rng.randrange(4) else rng.choice([0, one - 1, 1]))
    def rnd_z(w):
        c = rng.randrange(12); s = sgn if rng.randrange(3) == 0 else 0
        if c < 4: return s | beside(w)                                             # on either plane, or a few units from it
        if c < 8: return s | max(0, (w & top) - rng.randint(1, 3 * one))            # below w: the same exponent or one or two less
        if c == 8: return rng.choice([0, sgn, rng.getrandbits(FMT.M), sgn | rng.getrandbits(FMT.M)])
        if c == 9: return s | (FMT.inf_exp << FMT.M) | rng.choice([0, 0, rng.getrandbits(FMT.M)])
        return rng.getrandbits(FMT.W)
    def rnd_xy(w, ke):
        c = rng.randrange(10); s = sgn if rng.getrandbits(1) else 0
        e = ex(w) + ke - FMT.bias                                                   # the first exponent the rule refuses
        if c < 3: return s | (max(1, min(FMT.inf_exp, e - rng.randint(0, 1))) << FMT.M) | rng.choice([0, one - 1, rng.getrandbits(FMT.M)])
        if c < 8: return s | (max(0, ex(w) - rng.randint(0, 5)) << FMT.M) | rng.getrandbits(FMT.M)
        if c == 8: return rng.choice([0, sgn, rng.getrandbits(FMT.M)])
        return rng.getrandbits(FMT.W)
    acc = new = bad = 0
    nrej = [0, 0, 0]; nskip = [0] * NPLANE; npart = pbad = 0
    def side(tri, kxe, kye):
        """every vertex to the same side of one of planes 0..2 (or beside it): what the cheap look drops"""
        k = rng.randrange(4)
        num = lambda lo, hi: ((FMT.bias + rng.randint(lo, hi)) << FMT.M) | rng.choice([0, one - 1, rng.getrandbits(FMT.M)])
        for v in tri:
            if k == 0: v[3] = rng.choice([beside(WEPS), (FMT.bias + rng.randint(-20, -7)) << FMT.M | rng.getrandbits(FMT.M),
                                          sgn | rnd_w(), 0, sgn, rng.getrandbits(FMT.M)])
            elif k == 1 and rng.randrange(2):
                # before the near plane with a w that is negative, zero or tiny: behind the eye (both negative, down to the
                # smallest numbers), or a small w beside a negative z around 2^-7 and around w itself
                if rng.randrange(2):
                    v[3] = sgn | rng.choice([num(-30, 8), 1 << FMT.M, num(1 - FMT.bias, 3 - FMT.bias), 0, rng.getrandbits(FMT.M)])
                    v[2] = rng.choice([0, sgn, rng.getrandbits(FMT.M), sgn | num(-30, 8), sgn | (1 << FMT.M), sgn | num(1 - FMT.bias, 3 - FMT.bias)])
                else:
                    w = rng.choice([0, rng.getrandbits(FMT.M), num(-40, -6), num(1 - FMT.bias, 3 - FMT.bias), beside(WEPS)]); v[3] = w
                    v[2] = sgn | rng.choice([beside(WEPS), beside(w), num(-9, -5), min(top, (w & top) + rng.randint(1, 4 * one)), num(-3, 6)])
            else:
                w = ((FMT.bias + rng.randint(-6, 8)) << FMT.M) | rng.getrandbits(FMT.M); v[3] = w
                zm = rng.choice([min(top, w + rng.randint(0, 2)), min(top, w + rng.randint(1, 4 * one)), beside(w)])
                v[2] = (sgn if k == 1 else 0 if k == 2 else rng.choice([0, sgn])) | zm
                v[0], v[1] = rnd_xy(w, kxe), rnd_xy(w, kye)
    for i in range(n):
        gb = gbs[i & 1]; z0 = (i >> 1) & 1
        kxe, kye = min(ex(gb[0]), ex(gb[1])), min(ex(gb[2]), ex(gb[3]))
        tri = []
        for _ in range(3):
            w = rnd_w()
            tri.append([rnd_xy(w, kxe), rnd_xy(w, kye), rnd_z(w), w, rng.getrandbits(FMT.W)])
        if rng.randrange(3) == 0:                                                    # one awkward vertex, two easy ones
            for k in rng.sample(range(3), 2):
                w = ((FMT.bias + rng.randint(-2, 8)) << FMT.M) | rng.getrandbits(FMT.M)
                tri[k] = [rnd_xy(w, kxe) if rng.randrange(4) == 0 else 0, 0, max(0, w - rng.randint(0, one)), w, rng.getrandbits(FMT.W)]
        elif rng.randrange(3) == 0: side(tri, kxe, kye)
        # the cheap look against the distances of the three vertices to every plane
        rej, need = quick_planes(tri, gb, z0)
        gbw = [cw(g) for g in gb]; vw = [[cw(a) for a in v] for v in tri]
        out = [[not dpos_w(plane_dw(v, p, gbw, z0, CFMT)) for v in vw] for p in range(NPLANE)]
        wrong = [p for p in range(NPLANE) if not (need >> p) & 1 and any(out[p])]
        if rej and not any(all(out[p]) for p in range(3)): wrong.append(-1)
        if (need == 0) != quick_accept(tri, gb, z0): wrong.append(-2)
        if wrong:
            pbad += 1
            if pbad <= 5: print("  the cheap look is wrong (planes", wrong, "):", [[f"{a:06x}" for a in v[:4]] for v in tri], "z0", z0, "need", f"{need:02x}", "rej", rej)
        if rej:
            for p in range(3): nrej[p] += all(out[p])
        elif need:
            npart += need != 0x7F
            for p in range(NPLANE): nskip[p] += not (need >> p) & 1
        if not quick_accept(tri, gb, z0): continue
        acc += 1
        new += any(ex(v[2]) != 0 and ex(v[2]) >= ex(v[3]) for v in tri)             # z with w's exponent: the magnitude compare decided
        want = [tuple([c24(cw(a)) for a in v] for v in tri)]
        if clip(tri, gb, z0) != want:
            bad += 1
            if bad <= 5: print("  accepted, but clip() changes it:", [[f"{a:06x}" for a in v[:4]] for v in tri], "z0", z0)
    print(f"quick_accept vs clip(): {n} triangles, {acc} accepted ({new} of them by the magnitude compare of z),",
          "ok" if bad == 0 and new > 500 else f"{bad} WRONG" if bad else "too few accepted: the check is not testing the rule")
    thin = min(nrej) < 200 or min(nskip) < 200
    print(f"quick_planes vs the distances: dropped at once by plane 0 / 1 / 2: {nrej}; of the others {npart} scan fewer than seven planes",
          f"(left out per plane: {nskip}),", f"{pbad} WRONG" if pbad else "too few cases: the check is not testing the rule" if thin else "ok")
    return bad == 0 and new > 500 and pbad == 0 and not thin


def clip_line(va, vb, gb, z0=0, cf=CFMT):
    """a line segment against the seven planes (clip_near, its line mode): None when it lies outside one of them, else
    the (possibly moved) ends — end 0 stays end 0. FP24 in and out, the clip format between."""
    va = [cw(x, cf) for x in va]; vb = [cw(x, cf) for x in vb]
    gbw = [cw(g, cf) for g in gb]
    for p in range(NPLANE):
        da, db = plane_dw(va, p, gbw, z0, cf), plane_dw(vb, p, gbw, z0, cf)
        ia, ib = dpos_w(da, cf), dpos_w(db, cf)
        if not ia and not ib: return None
        if ia != ib:
            if ia: vb = lerp_in(va, vb, da, db, cf)
            else: va = lerp_in(vb, va, db, da, cf)
    return [c24(x, cf) for x in va], [c24(x, cf) for x in vb]


def point_in(v, z0=0): return all(dpos(plane_d(v, p, None, z0)) for p in range(NPLANE_PT))


def ftoi_sat18(bits):
    """float_cvt_f2i (OW 18): trunc toward 0, saturate to 18 bits; Inf / NaN -> 0 (the unsaturated window position of a point)"""
    r = fr.to_real(bits, FMT)
    v = int(r) if r is not None else 0
    return max(-131072, min(131071, v))


def vertex_setup(v, vp):
    """vtx_setup2: (sx, sy) in 1/16 pixel (signed 16 bits), zw window z = ndc_z * zs + zo (vp[4], vp[5]: the depth range
    (f - n) / 2, (n + f) / 2), iw = 1/w, reject (w <= 0); then the 18-bit window position before the saturation (points)"""
    x, y, z, w = v[:4]
    iw = rcp(w)
    ndcx, ndcy, ndcz = mul(x, iw), mul(y, iw), mul(z, iw)
    fx = fr.fround(madd(ndcx, vp[0], vp[1]), FMT, 3); fy = fr.fround(madd(ndcy, vp[2], vp[3]), FMT, 3)
    sx, sy = ftoi_sat16(fx), ftoi_sat16(fy)
    zw = madd(ndcz, vp[4], vp[5])
    reject = (w >> (FMT.W - 1)) == 1 or ((w >> FMT.M) & ((1 << FMT.E) - 1)) == 0
    return sx, sy, zw, iw, reject, ftoi_sat18(fx), ftoi_sat18(fy)


MAXPT = 64                                                       # the largest point size (pixels); the smallest is 1
MAXLW = 64                                                       # the widest line


def clampy(yq, lo, hi): return max(lo, min(hi - 1, yq >> 4))    # the pixel row of a 1/16 coordinate, clamped to lo .. hi - 1


def rect_of(st):
    """the draw's rectangle [x0, x1) x [y0, y1) in pixels: its scissor box cut to the target (VS_STATE words
    13 / 14), the whole target without one. Board B's scissor test masks everything outside it, so a primitive with no
    pixel in it is dropped and one that crosses it is binned only into the bands the rectangle covers; an empty rectangle
    drops everything"""
    x0, y0, x1, y1 = st.get('sc', (0, 0, st['wid'], st['hgt']))
    return x0, y0, min(x1, st['wid']), min(y1, st['hgt'])


def zc_hdr(zc):
    """the draw's coarse-depth flags (VS_STATE word 4 [28:25] = {INV, STRICT, CULL, OCC}) as the record header carries
    them (word 2 [15:13], a_setup.sv zc_enc): bit 0 = cull (CULL or OCC), bit 1 = OCC with bit 0, INV without it,
    bit 2 = STRICT with bit 0. INV wins over the others (a draw that may raise the depth is never culled)."""
    occ, cull, strict, inv = zc & 1, (zc >> 1) & 1, (zc >> 2) & 1, (zc >> 3) & 1
    if inv: return 2
    c = cull | occ
    return c | (occ << 1) | ((strict & c) << 2)


def hdr_rect(hdr, st):
    """the rectangle in the raster header's spare bits, for a_render's walk: x0 = word 1 [31:20], y0 = word 2 [31:20],
    y1 = {word 0 [7:0], word 2 [19:16]}, x1 = {word 7 [31:26], word 7 [15:10]}; the coarse-depth flags in word 2 [15:13]
    (zc_hdr)"""
    x0, y0, x1, y1 = rect_of(st)
    hdr[0] |= (y1 >> 4) & 0xFF
    hdr[1] |= x0 << 20
    hdr[2] |= (y0 << 20) | ((y1 & 0xF) << 16) | (zc_hdr(st.get('zc', 0)) << 13)
    hdr[7] |= ((x1 >> 6) << 26) | ((x1 & 0x3F) << 10)
    return hdr


def zq_append(tri, line=False):
    """the TRI item's depth-bound words w18..w21 (zq_tri.sv) after its steps: from R, z0, dz1, dz2 and A1 B1 A2 B2"""
    import zq_ref
    return tri + zq_ref.zq_words(tri[3], tri[4], tri[5], tri[6], tri[14], tri[15], tri[16], tri[17], line)


def point_setup(v, ps_row, st, tid):
    """A point: dropped if its centre is outside the clip volume's w, near or far plane (ES 2.0 §2.13: a point is
    discarded, never clipped) or if its square misses the target; the size = 2 RNE(8 gl_PointSize) in 1/16 pixel — EVEN,
    so the square's centre is the point's exact window position (§3.3) — clamped to [16, 16 MAXPT]
    (undefined sizes <= 0, NaN, Inf -> the minimum); the centre is the 18-bit window position BEFORE the 16-bit saturation
    (record words 5 / 6), so a point near the +-2048 px limit of a tall target is not moved; the square
    [x - size/2, x - size/2 + size) x [y - size/2, ..); gl_PointCoord s = (cx - xl) / size, t = (yt - cy) / size"""
    if not point_in(v, st.get('z0', 0)): return None
    sx, sy, zw, iw, reject, x18, y18 = vertex_setup(v, st['vp'])
    if reject: return None
    r = fr.to_real(ps_row[0], FMT)
    ps = 16 if (r is None or r <= 0) else max(16, min(16 * MAXPT, 2 * b_ref.rne_int(r * 8)))
    half = ps >> 1
    xl, yb = x18 - half, y18 - half
    rx0, ry0, rx1, ry1 = rect_of(st)
    if rx0 >= rx1 or ry0 >= ry1: return None
    if xl + ps <= 16 * rx0 or xl >= 16 * rx1 or yb + ps <= 16 * ry0 or yb >= 16 * ry1: return None
    lo, hi = clampy(yb, ry0, ry1) // NLOF(st), clampy(yb + ps - 1, ry0, ry1) // NLOF(st)
    vm = st['fsmask']
    R = rcp(enc(ps))
    tri = [(2 << 28) | (2 << 26) | (1 << 25) | (vm << 8), tid, st['draw_id'], R, zw, 0, 0, iw, 0, 0, 0, 0] \
        + [v & 0xFFFFFFFF for v in (0, 0, 16, 0, 0, -16)]
    tri = zq_append(tri)
    for i in range(8):
        if (vm >> i) & 1:
            f0 = [v[4 + 4 * i + c] for c in range(4)]
            tri += [(sum(f0[c] << (24 * c) for c in range(4)) >> (32 * k)) & 0xFFFFFFFF for k in range(10)]
    hdr = [(0xA << 28) | (2 << 26) | (1 << 25) | (vm << 8), tid, st['draw_id'], ps,
           ((sy & 0xFFFF) << 16) | (sx & 0xFFFF), x18 & 0xFFFFFFFF, y18 & 0xFFFFFFFF, (hi << 16) | lo]
    return lo, hi, hdr_rect(hdr, st) + tri


def line_setup(va, vb, st, tid):
    """A line segment a -> b: clipped against the w, near and far planes and the x / y guard band (an outside end moved
    onto the plane, every attribute lerped from the inside end; both outside -> dropped); then the setup of both ends, the squared length
    (1/256 pixel^2, the edge shift s), the record: R = rcp(i2f(len2 >> s)), the steps of e1 = (c - a) . (b - a) (A1 =
    16 dx, B1 = 16 dy, A0 / B0 their negations, e2 = 0), z along the segment, q0 / q1 = 1/w of the ends, the varyings
    f0 = a, D1 = b - a, D2 = 0; the line width (pixels) travels in the header for the rasterizer"""
    c = clip_line(va, vb, st['gb'], st.get('z0', 0))
    if c is None: return None
    va, vb = c
    Sa, Sb = vertex_setup(va, st['vp']), vertex_setup(vb, st['vp'])
    if Sa[4] or Sb[4]: return None
    (xa, ya), (xb, yb) = (Sa[0], Sa[1]), (Sb[0], Sb[1])
    dx, dy = xb - xa, yb - ya
    len2 = dx * dx + dy * dy
    if len2 == 0: return None
    lw = max(1, min(MAXLW, st['lw']))
    M = 16 * lw
    rx0, ry0, rx1, ry1 = rect_of(st)
    if rx0 >= rx1 or ry0 >= ry1: return None
    if max(xa, xb) < 16 * rx0 - M or min(xa, xb) >= 16 * rx1 + M or max(ya, yb) < 16 * ry0 - M or min(ya, yb) >= 16 * ry1 + M: return None
    lo = clampy(min(ya, yb) - 8 * (lw - 1), ry0, ry1) // NLOF(st)
    hi = min(ry1 - 1, clampy(max(ya, yb), ry0, ry1) + lw - 1) // NLOF(st)
    s = b_ref.edge_shift(len2)
    R = rcp(enc(len2 >> s))
    A1, B1 = (16 * dx) >> s, (16 * dy) >> s
    A0, B0 = (-16 * dx) >> s, (-16 * dy) >> s
    vm = st['fsmask']
    tri = [(2 << 28) | (1 << 26) | (1 << 25) | (vm << 8), tid, st['draw_id'], R, Sa[2], sub(Sb[2], Sa[2]), 0, Sa[3], Sb[3], 0, 0, 0] \
        + [v & 0xFFFFFFFF for v in (A0, B0, A1, B1, 0, 0)]
    tri = zq_append(tri, line=True)
    for i in range(8):
        if (vm >> i) & 1:
            f0 = [va[4 + 4 * i + c] for c in range(4)]
            D1 = [sub(vb[4 + 4 * i + c], f0[c]) for c in range(4)]
            v = sum(f0[c] << (24 * c) for c in range(4)) | sum(D1[c] << (96 + 24 * c) for c in range(4))
            tri += [(v >> (32 * k)) & 0xFFFFFFFF for k in range(10)]
    hdr = [(0xA << 28) | (1 << 26) | (1 << 25) | (lw << 18) | (s << 16) | (vm << 8), tid, st['draw_id'], (len2 >> s) & 0xFFFFFFFF,
           ((ya & 0xFFFF) << 16) | (xa & 0xFFFF), ((yb & 0xFFFF) << 16) | (xb & 0xFFFF), 0, (hi << 16) | lo]
    return lo, hi, hdr_rect(hdr, st) + tri


def tri_setup(verts, st, tid):
    """one clipped triangle -> None (dropped) or (band_lo, band_hi, record words)"""
    S = [vertex_setup(v, st['vp']) for v in verts]
    if any(s[4] for s in S): return None
    (x0, y0), (x1, y1), (x2, y2) = [(s[0], s[1]) for s in S]
    a2 = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
    if a2 == 0: return None
    front = int(a2 > 0) ^ st['front_cw']
    if (st['cull'] == 1 and not front) or (st['cull'] == 2 and front) or st['cull'] == 3: return None   # 3 = FRONT_AND_BACK
    xs, ys = [x0, x1, x2], [y0, y1, y2]
    # the pixel columns / rows whose CENTRE (16 c + 8 in 1/16 pixel) lies in the bounding box: only
    # those can hold a covered pixel, so a
    # triangle with none, or with none inside the target, is dropped, and the bands are those of the centre rows —
    # fewer visits in the render stream, the same pixels
    cx_lo, cx_hi = (min(xs) + 7) >> 4, (max(xs) - 8) >> 4
    cy_lo, cy_hi = (min(ys) + 7) >> 4, (max(ys) - 8) >> 4
    rx0, ry0, rx1, ry1 = rect_of(st)
    if rx0 >= rx1 or ry0 >= ry1: return None
    if cx_lo > cx_hi or cy_lo > cy_hi or cx_hi < rx0 or cx_lo >= rx1 or cy_hi < ry0 or cy_lo >= ry1: return None
    lo = max(ry0, cy_lo) // NLOF(st)
    hi = min(ry1 - 1, cy_hi) // NLOF(st)
    zw = [s[2] for s in S]; q = [s[3] for s in S]
    dz1, dz2 = sub(zw[1], zw[0]), sub(zw[2], zw[0])
    fdx1, fdy1, fdx2, fdy2 = enc(x1 - x0), enc(y1 - y0), enc(x2 - x0), enc(y2 - y0)
    r = rcp(enc(F(a2, 16)))                                      # i2f(a2) with the exponent lowered by 4
    dzdx = mul(sub(mul(dz1, fdy2), mul(dz2, fdy1)), r)
    dzdy = mul(sub(mul(dz2, fdx1), mul(dz1, fdx2)), r)
    # the rasterizer's integer edge values go out >> s (32 bits), R = rcp(i2f(a2 >> s)), the per-pixel steps >> s
    s, R, AB = b_ref.tri_edges([(F(x0, 16), F(y0, 16)), (F(x1, 16), F(y1, 16)), (F(x2, 16), F(y2, 16))])
    vm = st['fsmask']
    tri = [(2 << 28) | (front << 25) | (vm << 8), tid, st['draw_id'], R, zw[0], dz1, dz2, q[0], q[1], q[2], dzdx, dzdy] \
        + [v & 0xFFFFFFFF for v in AB]
    tri = zq_append(tri)
    for i in range(8):
        if (vm >> i) & 1:
            f0 = [verts[0][4 + 4 * i + c] for c in range(4)]
            D1 = [sub(verts[1][4 + 4 * i + c], f0[c]) for c in range(4)]
            D2 = [sub(verts[2][4 + 4 * i + c], f0[c]) for c in range(4)]
            v = sum(f0[c] << (24 * c) for c in range(4)) | sum(D1[c] << (96 + 24 * c) for c in range(4)) | \
                sum(D2[c] << (192 + 24 * c) for c in range(4))
            tri += [(v >> (32 * k)) & 0xFFFFFFFF for k in range(10)]
    hdr = [(0xA << 28) | (front << 25) | (s << 16) | (vm << 8), tid, st['draw_id'], (a2 >> s) & 0xFFFFFFFF,
           ((y0 & 0xFFFF) << 16) | (x0 & 0xFFFF), ((y1 & 0xFFFF) << 16) | (x1 & 0xFFFF), ((y2 & 0xFFFF) << 16) | (x2 & 0xFFFF),
           (hi << 16) | lo]
    return lo, hi, hdr_rect(hdr, st) + tri


def check_dz_grad(n=300):
    """b_ref.dz_grad (the B model's generator) against this model's formula on random triangles"""
    rng = random.Random(3); bad = 0
    for _ in range(n):
        P, a2, z, q, zs, ws = b_ref.rand_tri(rng)
        S = [(int(p[0] * 16), int(p[1] * 16)) for p in P]; (x0, y0), (x1, y1), (x2, y2) = S
        a2q = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        dz1, dz2 = sub(z[1], z[0]), sub(z[2], z[0]); r = rcp(enc(F(a2q, 16)))
        ex = mul(sub(mul(dz1, enc(y2 - y0)), mul(dz2, enc(y1 - y0))), r); ey = mul(sub(mul(dz2, enc(x1 - x0)), mul(dz1, enc(x2 - x0))), r)
        bad += b_ref.dz_grad(z, P, a2) != (ex, ey)
    print("dz_grad vs a_setup_ref:", "ok" if bad == 0 else f"{bad} of {n} differ")
    return bad == 0


def clip_vectors(nvar=8, n=40, z0=0):
    """tools/gen/clipnear_vectors.hex for sim/tb_clip_near.sv: triangles crossing the w, near and far planes (and none),
    each with its clip() result — 0 .. 4 triangles of 4 + nvar attributes; the format of float_ref.emit_clipnear"""
    rng = random.Random(777)
    hw = (FMT.W + 3) // 4
    def mkv(x, y, z, w, vb):
        return [enc(F(x).limit_denominator(1 << 14)), enc(F(y).limit_denominator(1 << 14)), enc(F(z).limit_denominator(1 << 14)),
                enc(F(w).limit_denominator(1 << 14))] + [enc(F(vb + 0.13 * k).limit_denominator(1 << 14)) for k in range(nvar)]
    tris = [[(0.2, 0.1, 0.0, 1.0, 0.5), (0.4, -0.3, 0.0, 2.0, 1.0), (0.1, 0.5, 0.0, -0.5, 1.5)],     # one vertex behind the eye (w plane)
            [(0.2, 0.1, 0.0, 1.0, 0.3), (0.4, -0.3, 0.0, -0.5, 0.7), (0.1, 0.5, 0.0, -1.0, 1.1)],    # two behind
            [(0.2, 0.1, 0.0, 1.0, 0.2), (0.4, -0.3, 0.0, 2.0, 0.6), (0.1, 0.5, 0.0, 1.5, 1.0)],      # all inside
            [(0.2, 0.1, -1.5, 1.0, 0.2), (0.4, -0.3, 0.5, 1.0, 0.6), (0.1, 0.5, 0.0, 1.0, 1.0)],     # one before the near plane
            [(0.2, 0.1, 1.5, 1.0, 0.2), (0.4, -0.3, 1.8, 1.0, 0.6), (0.1, 0.5, 0.0, 1.0, 1.0)],      # two beyond the far plane
            [(0.2, 0.1, -1.5, 1.0, 0.2), (0.4, -0.3, 1.5, 1.0, 0.6), (0.1, 0.5, 0.0, 1.0, 1.0)],     # near and far: 5 vertices
            [(0.2, 0.1, -1.5, 1.0, 0.2), (0.4, -0.3, 1.5, 1.0, 0.6), (0.1, 0.5, 0.0, -0.5, 1.0)],    # all three planes
            [(0.2, 0.1, 2.0, 1.0, 0.2), (0.4, -0.3, 1.5, 1.0, 0.6), (0.1, 0.5, 3.0, 1.0, 1.0)]]      # all beyond far: nothing
    for _ in range(n):
        tris.append([(rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(-3, 3), rng.choice([1, 1, 2, 0.5, -0.5, 0.004]), rng.uniform(0, 1))
                     for _ in range(3)])
    # the guard band (planes 3..6): the test viewport is 640 x 480, so its NDC bounds are about -7.4 .. 5.4 in x, -9.5 .. 7.5 in y
    gb = guard_consts([enc(640 * 8), enc(640 * 8), enc(480 * 8), enc(480 * 8)])
    tris += [[(0.2, 0.1, 0.0, 1.0, 0.5), (9.0, -0.3, 0.0, 1.0, 1.0), (0.1, 0.5, 0.0, 1.0, 1.5)],          # one vertex right of the band
             [(0.2, -12.0, 0.0, 1.0, 0.5), (0.4, 0.3, 0.0, 1.0, 1.0), (0.1, 0.5, -0.5, 0.5, 1.5)],        # one below (y), small w
             [(-9.0, 0.1, 0.0, 1.0, 0.5), (9.0, 0.3, 0.0, 1.0, 1.0), (0.1, 12.0, 0.0, 1.0, 1.5)],         # three sides: a hexagon
             [(0.2, 0.1, -1.5, 1.0, 0.2), (30.0, -0.3, 0.5, 1.0, 0.6), (0.1, 0.5, 0.0, -0.5, 1.0)],      # near + x + w planes
             [(20.0, 20.0, 0.0, 1.0, 0.2), (21.0, 20.0, 0.0, 1.0, 0.6), (20.0, 21.0, 0.0, 1.0, 1.0)]]     # entirely outside: nothing
    for _ in range(n):
        tris.append([(rng.uniform(-12, 12), rng.uniform(-12, 12), rng.uniform(-3, 3), rng.choice([1, 1, 2, 0.5, 0.25]), rng.uniform(0, 1))
                     for _ in range(3)])
    # vertices tens of thousands of times outside the view, the visible part a few units of an edge 2^19 long: the
    # clip format's work (planes that cut each other's intersections again; a sliver along the view's diagonal)
    tris += [[(0.0, 25776.4746, 0.0, 1.28882372, 0.2), (268361.031, 0.0, -268361.031, 13.4180517, 0.6), (-164292.984, 0.0, 164292.984, 8.2146492, 1.0)],
             [(2.48581982, 3.72872996, 0.0, 12.4290991, 0.2), (-247127.188, 0.0, -247127.188, 8.23757267, 0.6), (454209.156, 0.0, 454209.156, 15.1403055, 1.0)],
             [(-296358.5, -296358.5, 0.0, 14.8179, 0.2), (247388.0, 247388.0, 0.0, 12.3694, 0.6), (-179767.0, 0.0, -179767.0, 8.98835, 1.0)],
             [(-0.9, 25000.0, 100000.0, 1.0, 0.2), (-0.5, -25000.0, -100000.0, 1.0, 0.6), (-0.2, 25000.0, 100000.0, 1.0, 1.0)],
             [(0.0, 84000.0, 80000.0, 1.0, 0.2), (80000.0, -4000.0, 0.0, 1.0, 0.6), (0.0, -84000.0, -80000.0, 1.0, 1.0)],
             [(0.5, 0.5, 0.0, 1.0, 0.2), (0.9, 50000.0, -100000.0, 1.0, 0.6), (25000.0, 0.0, -100000.0, 1.0, 1.0)]]
    for _ in range(n):
        tris.append([(rng.choice([-1, 0, 1]) * 20000 * w + rng.uniform(-2, 2), rng.choice([-1, 0, 1]) * 20000 * w + rng.uniform(-2, 2),
                      rng.choice([-1, 0, 0, 1]) * 20000 * w, w, rng.uniform(0, 1)) for w in [rng.uniform(0.2, 16) for _ in range(3)]])
    cases = [([mkv(*v) for v in tri]) for tri in tris]
    # the depth of a perspective view, where z has w's exponent: a little below w (kind 0), on the far plane (1), one unit
    # in the last place beyond it (2), on the near plane (3), one unit before it (4), negative and inside (5); x and y
    # inside the view, or with the last exponent the trivial accept takes (6) and the first one it refuses (7). A generator
    # of its own, so the cases above stay as they were.
    r2 = random.Random(778); sgn = 1 << (FMT.W - 1); one = 1 << FMT.M
    ex = lambda q: (q >> FMT.M) & ((1 << FMT.E) - 1)
    kx, ky = min(ex(gb[0]), ex(gb[1])) - FMT.bias, min(ex(gb[2]), ex(gb[3])) - FMT.bias
    def deep(kind):
        w = ((FMT.bias + r2.randint(-3, 8)) << FMT.M) | r2.getrandbits(FMT.M)
        if w & (one - 1) == one - 1: w -= 1                                # (w + 1 below keeps w's exponent)
        z = [w - r2.randint(1, one // 4), w, w + 1, sgn | w, sgn | (w + 1), sgn | (w - r2.randint(1, one // 4))][kind if kind < 6 else 0]
        xy = []
        for k in (kx, ky):
            if kind == 6: xy.append((r2.getrandbits(1) << (FMT.W - 1)) | ((ex(w) + k - 1) << FMT.M) | r2.choice([one - 1, r2.getrandbits(FMT.M)]))
            elif kind == 7: xy.append((r2.getrandbits(1) << (FMT.W - 1)) | ((ex(w) + k) << FMT.M) | r2.choice([0, r2.getrandbits(FMT.M)]))
            else: xy.append((r2.getrandbits(1) << (FMT.W - 1)) | ((ex(w) - r2.randint(0, 4)) << FMT.M) | r2.getrandbits(FMT.M))
        return xy + [z, w] + [enc(F(r2.uniform(0, 1) + 0.13 * j).limit_denominator(1 << 14)) for j in range(nvar)]
    for kind in range(8):
        cases += [[deep(kind) for _ in range(3)] for _ in range(4)]         # every vertex of the kind
    cases += [[deep(r2.choice([0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7])) for _ in range(3)] for _ in range(n)]
    nacc = 0
    with open(f"{GEN}/clipnear_vectors{'_z0' if z0 else ''}.hex", 'w') as fh, open(f"{GEN}/clipnear_vectors{'_z0' if z0 else ''}_acc.hex", 'w') as fa:
        fh.write(f"{nvar}\n{len(cases)}\n" + " ".join(f"{q:0{hw}x}" for q in gb) + "\n")
        for V in cases:
            out = clip(V, gb, z0)
            for v in V: fh.write(" ".join(f"{q:0{hw}x}" for q in v) + "\n")
            fh.write(f"{len(out)}\n")
            for t3 in out:
                for v in t3: fh.write(" ".join(f"{q:0{hw}x}" for q in v) + "\n")
            qa = quick_accept(V, gb, z0); nacc += qa
            assert not qa or out == [tuple(V)], "the trivial accept takes a triangle clip() changes"
            rej, need = quick_planes(V, gb, z0)
            assert not rej or out == [], "the cheap look drops a triangle clip() keeps"
            fa.write(f"{int(qa)} {int(rej)} {need:02x}\n")                  # the trivial accept's verdict and the cheap look's (dropped, planes to scan) per case (tb_clip_near checks the RTL's)
    print(f"clipnear_vectors{'_z0' if z0 else ''}.hex: {len(cases)} triangles ({nacc} accepted at once), nvar {nvar}")
    # lines (the clipper's line mode): the two ends, then 0 (dropped) or 1 and the two ends clip_line() returns
    lines = [[(0.2, 0.1, 0.0, 1.0, 0.5), (0.4, -0.3, 0.0, 2.0, 1.0)],                                 # inside
             [(0.2, 0.1, 0.0, 1.0, 0.5), (0.4, -0.3, 0.0, -0.5, 1.0)],                                # end 1 behind the eye
             [(0.2, 0.1, 0.0, -1.0, 0.5), (0.4, -0.3, 0.0, 2.0, 1.0)],                                # end 0 behind the eye
             [(0.2, 0.1, -1.5, 1.0, 0.5), (0.4, -0.3, 1.5, 1.0, 1.0)],                                # near and far: both ends move
             [(0.2, 0.1, 2.0, 1.0, 0.5), (0.4, -0.3, 1.5, 1.0, 1.0)],                                 # beyond far: dropped
             [(-9.0, 0.1, 0.0, 1.0, 0.5), (9.0, 0.3, 0.0, 1.0, 1.0)],                                 # both ends outside the guard band, the middle inside
             [(0.2, -12.0, 0.0, 1.0, 0.5), (0.4, 12.0, 0.5, 1.0, 1.0)],
             [(20.0, 20.0, 0.0, 1.0, 0.5), (21.0, 20.0, 0.0, 1.0, 1.0)],                              # outside the band: dropped
             [(-41000.0, -40000.0, -1000000.0, 1.0, 0.5), (41000.0, 40000.0, 1000000.0, 1.0, 1.0)],   # eight pixels of a line 2^21 long
             [(41000.0, -40000.0, 1000000.0, 1.0, 0.5), (-41000.0, 40000.0, -1000000.0, 1.0, 1.0)],
             [(0.5, -40000.0, 100000.0, 1.0, 0.5), (0.5, 40000.0, -100000.0, 1.0, 1.0)],
             [(-0.5, 40000.0, 100000.0, 1.0, 0.5), (-0.5, -40000.0, -100000.0, 1.0, 1.0)]]
    for _ in range(n):
        lines.append([(rng.uniform(-12, 12), rng.uniform(-12, 12), rng.uniform(-3, 3), rng.choice([1, 1, 2, 0.5, -0.5, 0.004]), rng.uniform(0, 1))
                      for _ in range(2)])
    for _ in range(n):
        lines.append([(rng.choice([-1, 0, 1]) * 20000 * w + rng.uniform(-2, 2), rng.choice([-1, 0, 1]) * 20000 * w + rng.uniform(-2, 2),
                       rng.choice([-1, 0, 0, 1]) * 20000 * w, w, rng.uniform(0, 1)) for w in [rng.uniform(0.2, 16) for _ in range(2)]])
    lcases = [[mkv(*v) for v in ln] for ln in lines]
    lcases += [[deep(r2.choice([0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7])) for _ in range(2)] for _ in range(n)]   # z beside w, as the triangles above
    kept = nacc = 0
    with open(f"{GEN}/clipnear_lines{'_z0' if z0 else ''}.hex", 'w') as fh, open(f"{GEN}/clipnear_lines{'_z0' if z0 else ''}_acc.hex", 'w') as fa:
        fh.write(f"{nvar}\n{len(lcases)}\n" + " ".join(f"{q:0{hw}x}" for q in gb) + "\n")
        for V in lcases:
            out = clip_line(V[0], V[1], gb, z0)
            for v in V: fh.write(" ".join(f"{q:0{hw}x}" for q in v) + "\n")
            fh.write("0\n" if out is None else "1\n")
            if out is not None:
                kept += 1
                for v in out: fh.write(" ".join(f"{q:0{hw}x}" for q in v) + "\n")
            qa = quick_accept([V[0], V[1], V[0]], gb, z0); nacc += qa
            assert not qa or out == (V[0], V[1]), "the trivial accept takes a line clip_line() changes"
            rej, need = quick_planes([V[0], V[1], V[0]], gb, z0)
            assert not rej or out is None, "the cheap look drops a line clip_line() keeps"
            fa.write(f"{int(qa)} {int(rej)} {need:02x}\n")
    print(f"clipnear_lines{'_z0' if z0 else ''}.hex: {len(lcases)} lines, {kept} kept ({nacc} accepted at once)")


def wide_vectors(n=6000):
    """tools/gen/fpw_vectors.hex for sim/tb_float_w.sv: the clip format's adder and multiplier (float_addsub_w, float_mul_w)
    against float_ref's exact arithmetic — 'op a b result', op 0 a + b, 1 a - b, 2 a * b"""
    rng = random.Random(4242); cf = CFMT; sg = 1 << (cf.W - 1); hw = (cf.W + 3) // 4
    def rnd_any(): return rng.getrandbits(cf.W)
    def rnd_mid(spread=24):
        return (rng.getrandbits(1) << (cf.W - 1)) | ((cf.bias + rng.randint(-spread, spread)) << cf.M) | rng.getrandbits(cf.M)
    def few_bits(spread=24):                       # a short mantissa: products and sums that are exact or exact ties
        k = rng.randint(1, cf.M)
        return (rng.getrandbits(1) << (cf.W - 1)) | ((cf.bias + rng.randint(-spread, spread)) << cf.M) | (rng.getrandbits(k) << (cf.M - k))
    spec = [0, sg, cf.inf_exp << cf.M, sg | (cf.inf_exp << cf.M), fr.qnan(cf), 1 << cf.M, (cf.inf_exp - 1) << cf.M | ((1 << cf.M) - 1),
            cf.bias << cf.M, sg | (cf.bias << cf.M), (cf.bias << cf.M) | ((1 << cf.M) - 1), 5]
    rows = []
    for a in spec:
        for b in spec:
            for op in (0, 1, 2): rows.append((op, a, b))
    while len(rows) < n:
        k = rng.randrange(8); op = rng.randrange(3)
        if k == 0: a, b = rnd_any(), rnd_any()
        elif k == 1: a, b = rnd_mid(), rnd_mid(3)
        elif k == 2:                                # nearly equal magnitudes: the difference cancels to a few bits
            a = rnd_mid(); b = (a ^ rng.getrandbits(rng.randint(1, 12))) ^ (sg if rng.getrandbits(1) else 0); op = rng.randrange(2)
        elif k == 3:                                # exponents one apart: the subtraction's one-bit shift
            a = rnd_mid(); b = (a & ~(((1 << cf.E) - 1) << cf.M)) | ((((a >> cf.M) & ((1 << cf.E) - 1)) + rng.choice([-1, 1])) << cf.M)
            b ^= rng.getrandbits(4); op = rng.randrange(2)
        elif k == 4: a, b = few_bits(), few_bits()
        elif k == 5: a, b = rnd_mid(60), rnd_mid(60)                 # overflow and underflow
        elif k == 6: a, b = rnd_mid(), rnd_mid(cf.M + 6)             # far apart: the smaller one is the sticky bit alone
        else: a, b = few_bits(2), rnd_mid(2)
        rows.append((op, a & ((1 << cf.W) - 1), b & ((1 << cf.W) - 1)))
    with open(f"{GEN}/fpw_vectors.hex", 'w') as fh:
        fh.write(f"{len(rows)}\n")
        for op, a, b in rows:
            r = fr.fmul(a, b, cf) if op == 2 else fr.fadd(a, b ^ (sg if op == 1 else 0), cf)
            fh.write(f"{op} {a:0{hw}x} {b:0{hw}x} {r:0{hw}x}\n")
    print(f"fpw_vectors.hex: {len(rows)} operations of the clip format (mantissa {cf.M})")


def main():
    a = sys.argv[1:]
    if '--check' in a: sys.exit(0 if check_dz_grad() else 1)
    if '--acceptcheck' in a: sys.exit(0 if check_quick_accept() else 1)
    if '--clipvec' in a: clip_vectors(); clip_vectors(z0=1); wide_vectors(); return
    seed, mode, nv, nidx, indexed, u8, first, ioff, types, far = parse_args(a)
    d = build_draw(seed, mode, nv, nidx, indexed, u8, first, ioff, types, far=far, proj='--noproj' not in a)
    rng = random.Random(seed * 31 + 7)
    wid = int(a[a.index('--wid') + 1]) if '--wid' in a else 640
    hgt = int(a[a.index('--hgt') + 1]) if '--hgt' in a else 480
    dn, df = (F(a[a.index('--depth') + 1]), F(a[a.index('--depth') + 2])) if '--depth' in a else (F(0), F(1))   # glDepthRangef(n, f)
    st = dict(vp=[enc(wid * 8), enc(wid * 8), enc(hgt * 8), enc(hgt * 8),   # viewport in 1/16 pixel: ndc * w/2 * 16 + w/2 * 16
                  enc((df - dn) / 2), enc((dn + df) / 2)],                 # window z = ndc_z * (f - n) / 2 + (n + f) / 2
              cull=int(a[a.index('--cull') + 1]) if '--cull' in a else rng.choice([0, 0, 1, 2]),
              front_cw=1 if '--cw' in a else rng.randrange(2), draw_id=rng.randrange(1, 4096), wid=wid, hgt=hgt,
              fsmask=int(a[a.index('--fsmask') + 1], 16) if '--fsmask' in a else rng.choice([d['varmask'], d['varmask'], d['varmask'] & 0x25, 0x01]))
    st['lw'] = int(a[a.index('--lw') + 1]) if '--lw' in a else rng.choice([1, 1, 2, 3, 5])     # the line width (after the other state: earlier seeds unchanged)
    st['z0'] = int('--z0' in a)
    if st['z0']: st['vp'][4:6] = [enc(df - dn), enc(dn)]                                        # ndc_z in 0 .. 1: window z = n + ndc_z (f - n)
    st['gb'] = guard_consts(st['vp'])                                                          # the guard band's NDC bounds (VS_STATE words 9..12)
    # --sc x0 y0 x1 y1: the draw's rectangle, its scissor box (VS_STATE words 13 / 14: the 15-word form); without
    # it the command keeps its 13 words and board A takes the whole target. --scalt with --ndraw: the draws alternate, even
    # ones through the rectangle, odd ones without (both forms of the command, and the per-draw state queue)
    if '--sc' in a:
        k = a.index('--sc')
        st['sc'] = tuple(int(v) for v in a[k + 1:k + 5])
    # board A's coarse depth: --zc N = the draw's flags {INV 8, STRICT 4, CULL 2, OCC 1} (VS_STATE word 4 [28:25], the
    # records' header word 2 [15:13]); --zcd a,b,.. one per draw of --ndraw (cyclic); --lazy = VS_STATE word 4 bit 29 (TRI
    # items only in bands where a quad follows); --cz 'd16 ds cden csc cdepth' = the frame's depth as its FLUSH gives it
    # (as_<seed>_cz.hex with the lazy bit: a_raster_ref's culled stream, tb_a_render +CZ, b_ref aframe, whose ROP state then
    # keeps the promise the flags make)
    st['zc'] = int(a[a.index('--zc') + 1], 0) if '--zc' in a else 0
    zcd = [int(v, 0) for v in a[a.index('--zcd') + 1].split(',')] if '--zcd' in a else None
    if zcd: st['zc'] = zcd[0]
    st['lazy'] = int('--lazy' in a)
    # --ndraw N (draws overlap on A): the same draw N times back to back, each with its own MVP rows
    # (uniforms 0..3), draw id and cull mode — the record ids continue across the draws (one frame), the command stream
    # carries VS_UNIFORMS / VS_STATE / DRAW per draw; as_<seed>_state.mem / av_<seed>_expect.mem describe draw 0 alone
    ndraw = int(a[a.index('--ndraw') + 1]) if '--ndraw' in a else 1
    draws = [(d['params'], st)]
    drng = random.Random(seed * 101 + 5); fb = a_vtx_ref.fb
    for k in range(1, ndraw):
        pk = [[fb(0.45 + drng.uniform(-0.1, 0.1)), fb(drng.uniform(-0.1, 0.1)), fb(drng.uniform(-0.1, 0.1)), fb(drng.uniform(-0.2, 0.2))],
              [fb(drng.uniform(-0.1, 0.1)), fb(0.45 + drng.uniform(-0.1, 0.1)), fb(drng.uniform(-0.1, 0.1)), fb(drng.uniform(-0.2, 0.2))],
              [fb(drng.uniform(-0.1, 0.1)), fb(drng.uniform(-0.1, 0.1)), fb(0.4), fb(drng.uniform(-0.2, 0.2))],
              [fb(drng.uniform(-0.15, 0.15)), fb(drng.uniform(-0.15, 0.15)), fb(drng.uniform(-0.45, 0.3)), fb(1.0)]] + d['params'][4:]
        sk = dict(st); sk['draw_id'] = (st['draw_id'] + k) & 0x1FFF; sk['cull'] = drng.choice([0, 1, 2]); sk['front_cw'] = drng.randrange(2)
        if '--scalt' in a and (k & 1): sk.pop('sc', None)
        if zcd: sk['zc'] = zcd[k % len(zcd)]
        draws.append((pk, sk))
    recs = []; tid = 0; nclip = ndrop = 0
    for pk, sk in draws:
        res = d['res'] if pk is d['params'] else a_vtx_ref.run_vs(d['words'], d['attrs'], pk, d['uniq'], d['varmask'])
        for p in d['prims']:
            tri = []; psz = []
            for k in p:
                pos, var, ps = res[d['idx'][k]]
                tri.append(list(pos) + [var[i][c] for i in range(8) for c in range(4)]); psz.append(ps)
            if len(p) == 1: parts = [None]
            elif len(p) == 2: parts = [None]
            else:
                parts = clip(tri, sk['gb'], sk.get('z0', 0))
                if len(parts) != 1: nclip += 1
            for cv in parts:
                r = point_setup(tri[0], psz[0], sk, tid) if len(p) == 1 else line_setup(tri[0], tri[1], sk, tid) if len(p) == 2 else tri_setup(cv, sk, tid)
                if os.environ.get('A_SETUP_DEBUG'):
                    ws = [fr.to_real(v[3], FMT) for v in (cv if cv is not None else tri)]
                    zs_ = [fr.to_real(v[2], FMT) for v in (cv if cv is not None else tri)]
                    print(f"  prim {p} parts {len(parts)}: w {[float(w) if w is not None else None for w in ws]} z {[float(z) if z is not None else None for z in zs_]} -> "
                          f"{'dropped' if r is None else f'record {tid} bands {r[0]}..{r[1]}'}")
                if r is None: ndrop += 1; continue
                recs.append((tid,) + r); tid += 1
    tag = f"as_{seed}"
    with open(f"{GEN}/{tag}_state.mem", 'w') as f:                # {sy1, sx1, sy0, sx0 (12 bits each: draw 0's rectangle), gyhi, gylo, gxhi, gxlo, zo, zs, z0, lw[6:0], fsmask[7:0], hgt[11:0], wid[11:0], draw_id[12:0], front_cw, cull[1:0], syo, sys, sxo, sxs}
        rc = rect_of(st)
        v = (rc[3] << 332) | (rc[2] << 320) | (rc[1] << 308) | (rc[0] << 296) | \
            (st['gb'][3] << 272) | (st['gb'][2] << 248) | (st['gb'][1] << 224) | (st['gb'][0] << 200) | \
            (st['vp'][5] << 176) | (st['vp'][4] << 152) | \
            (st['z0'] << 151) | (st['lw'] << 144) | (st['fsmask'] << 136) | (hgt << 124) | (wid << 112) | (st['draw_id'] << 99) | (st['front_cw'] << 98) | (st['cull'] << 96) | \
            (st['vp'][3] << 72) | (st['vp'][2] << 48) | (st['vp'][1] << 24) | st['vp'][0]
        f.write(f"{v:086x}\n")                                       # 344 bits
    with open(f"{GEN}/{tag}_rec.hex", 'w') as f:
        for tid, lo, hi, words in recs:
            f.write(f"{tid:x} {lo:x} {hi:x} {len(words):x} " + " ".join(f"{w:08x}" for w in words) + "\n")
    write_cmds(tag, d, draws)
    czp = f"{GEN}/{tag}_cz.hex"
    if '--cz' in a: open(czp, 'w').write(" ".join(str(int(v, 0)) for v in a[a.index('--cz') + 1].split()) + f" {st['lazy']}\n")   # decimal
    elif os.path.exists(czp): os.remove(czp)
    print(f"{tag}: {len(d['prims'])} primitives (mode {d['mode']}) x {ndraw} draw(s) -> {len(recs)} records ({nclip} clipped to 0 / 2, {ndrop} dropped: degenerate / "
          f"culled / off-screen); cull {st['cull']} front_cw {st['front_cw']} fsmask {st['fsmask']:02x} lw {st['lw']} -> tools/gen/{tag}_*")


def write_cmds(tag, d, draws):
    """The same draw(s) as host commands for board A (fb_dispatch_a), as ingress-queue entries: a header
    burst {0x51, type, body bytes} | seq | 0.. then the body words in bursts -> tools/gen/as_<seed>_cmds.hex, one
    256-bit burst per line. FRAME_BEGIN, CREATE_BUFFER x4 (handles 1 VBO A, 2 VBO B, 3 indices, 4 program), VS_PROGRAM,
    VERTEX_ATTR x16, then per draw VS_UNIFORMS (the 4 MVP rows), VS_STATE, DRAW; FENCE."""
    T = dict(CREATE_BUFFER=0x10, FENCE=0x40, VS_PROGRAM=0x51, VS_UNIFORMS=0x52, VERTEX_ATTR=0x53, VS_STATE=0x54, DRAW=0x55, FRAME_BEGIN=0x56)
    bursts = []; seq = [0]
    def cmd(t, body):
        seq[0] += 1
        bursts.append([(0x51 << 24) | (T[t] << 16) | (4 * len(body)), seq[0], 0, 0, 0, 0, 0, 0])
        for k in range(0, len(body), 8): bursts.append(body[k:k + 8] + [0] * (8 - len(body[k:k + 8])))
    b = d['bases']
    cmd('FRAME_BEGIN', [0])
    for h, base, size in ((1, b['a'], 0x2000), (2, b['b'], 0x1000), (3, b['idx'], 0x1000), (4, b['prog'], 0x1000)):
        cmd('CREATE_BUFFER', [h, 4 * base, 4 * size])                  # {usage 0, handle}, base, size in bytes
    cmd('VS_PROGRAM', [4, 0, len(d['words'])])
    for i, (en, base, size, ty, nm, stride, off) in enumerate(d['desc']):        # base / stride / offset in bytes; type + normalized
        h = 0 if not en else (1 if base == 4 * b['a'] else 2)
        cmd('VERTEX_ATTR', [i | (en << 8) | (size << 16) | (ty << 20) | (nm << 24), h, stride, off] + list(d['consts'][i]))
    for params, st in draws:
        cmd('VS_UNIFORMS', [(4 << 16) | 0] + [c for i in range(4) for c in params[i]])
        cmd('VS_STATE', st['vp'][:4] + [st['cull'] | (st['front_cw'] << 8) | (st['lw'] << 9) | (st['fsmask'] << 16) | (st.get('z0', 0) << 24) |
                                        (st.get('zc', 0) << 25) | (st.get('lazy', 0) << 29), st['wid'] | (st['hgt'] << 16), st['draw_id']]
                        + st['vp'][4:] + st['gb']                              # words 7, 8: the depth range zs, zo; 9..12: the guard band
                        + ([st['sc'][0] | (st['sc'][1] << 16), st['sc'][2] | (st['sc'][3] << 16)] if 'sc' in st else []))   # 13, 14: the rectangle, when the draw has one
        cmd('DRAW', [d['mode'] | (int(d['indexed']) << 8) | (int(d['u8']) << 16), 3, d.get('ioff_bytes', 0), d['first'], d['nidx']])
    cmd('FENCE', [0x5EED])
    with open(f"{GEN}/{tag}_cmds.hex", 'w') as f:
        for bw in bursts: f.write(''.join(f"{bw[7 - k]:08x}" for k in range(8)) + "\n")


if __name__ == '__main__': main()
