#!/usr/bin/env python3
"""gen_qrmix.py — writes tests/fs2_qrmix.sasm: the fragment core's quarter-rate collectors under every way two or three
of them fill together.

A quarter-rate micro-op (SFU, SIN / COS, convert, IMUL) fills its class's collector a fixed number of cycles after its
start, so which collectors fill in the same cycle depends only on the classes and on the cycles between the starts. With
the SFU 13 and SIN / COS 9 cycles from the feed (shader_core_fs2 QR_SHORT; convert 2, IMUL 3) they fill together for
    SFU, SIN / COS 4 later
    SFU, IMUL 10 later / convert 11 later
    SIN / COS, IMUL 6 later / convert 7 later
    SFU, SIN / COS 4 later, IMUL 6 / convert 7 after that          (all three)
A collector that waits loses slot 0 to its class's next micro-op if that one started 4 cycles behind it: the shadow.
The program builds each case from one-component operations for the first classes and a WHOLE-vec4 operation for the
last one — its four micro-ops start exactly 4 cycles apart, each with its own argument, so the one that waits is
overwritten by a different value. The distance before the vec4 is swept with 0 .. N one-cycle MOVs (one warp does not
issue every cycle, so the sweep, not a count, hits the distances above). Then the same with a one-component operation
of a third class between, and a random mix of classes and distances.

Run it with one warp (tb_fs2 +QRSTAT shows the waits and shadow uses reached) and with more (the other warps'
operations move the distances; they run the same data, so only the one-warp run tells a wrong slot from a right one).
Golden: python3 tools/isa64.py fs2 tests/fs2_qrmix.sasm --exact-rcp; tb_fs2 with +TOL_8.
    python3 tools/gen_qrmix.py            (from the repository root)"""
import os, random

random.seed(20261125)
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
out = []
COMP = 'xyzw'
dst_i = 0
fil_i = 0
FSRC = (1, 5, 6)                       # float arguments: every lane and component its own value

def dreg():
    """the next destination register, r8 .. r29 in turn (reused long after its write)"""
    global dst_i
    r = 8 + dst_i % 22; dst_i += 1
    return r

def filler(n):
    """n one-cycle micro-ops on r30 / r31"""
    global fil_i
    for _ in range(n):
        r = 30 + (fil_i // 4) % 2; c = COMP[fil_i % 4]; fil_i += 1
        out.append(f"MOV    r{r}.{c}, r{random.choice(FSRC)}.{random.choice(COMP)}")

def arg(neg_ok, comp):
    s = f"r{random.choice(FSRC)}" + (f".{random.choice(COMP)}" if comp else "")
    return ('-' + s) if (neg_ok and random.random() < 0.3) else s

def qr(cls, vec=False):
    """one operation of the class: a single component (one micro-op) or the whole vec4 (four, 4 cycles apart)"""
    d = f"r{dreg()}" + ("" if vec else f".{random.choice(COMP)}")
    c = not vec
    if cls == 'SFU':
        op = random.choice(('RCP', 'RSQRT', 'LOG2', 'EXP2', 'SQRT', 'DIV', 'RSQM'))
        if op == 'DIV':    out.append(f"DIV    {d}, {arg(True, c)}, {arg(True, c)}")
        elif op == 'RSQM': out.append(f"RSQM   {d}, {arg(False, c)}, {arg(True, c)}")
        else:              out.append(f"{op:6s} {d}, {arg(op in ('RCP', 'EXP2'), c)}")
    elif cls == 'SC':
        out.append(f"{random.choice(('SIN', 'COS')):6s} {d}, {arg(True, c)}")
    elif cls == 'CVT':
        op = random.choice(('FLR', 'CEIL', 'TRUNC', 'RNDE', 'FTOI', 'ITOF'))
        out.append(f"{op:6s} {d}, " + (("r4" + (f".{random.choice(COMP)}" if c else "")) if op == 'ITOF' else arg(True, c)))
    else:
        out.append(f"IMUL   {d}, r4" + (f".{random.choice(COMP)}" if c else "") + ", r7" + (f".{random.choice(COMP)}" if c else ""))

def case(first, k, last, mid=None, k2=0):
    """the one-component operations of `first` back to back, k MOVs, (a one-component `mid`, k2 MOVs,) the vec4 `last`"""
    for c in first: qr(c)
    filler(k)
    if mid: qr(mid); filler(k2)
    qr(last, vec=True)
    filler(9)

out += ["LDV    r1, 8                         // per lane and component, 0.25 .. 3.25",
        "LDP    r2, 1                         // 0.75",
        "LDP    r3, 3                         // 1.25",
        "FTOI   r4, r1                        // integers for ITOF and IMUL",
        "MUL    r5, r1, r3",
        "ADD    r6, r1, r2",
        "FTOI   r7, r5"]
filler(24)
ncase = 0
out.append("// two classes: a one-component operation, 0 .. 12 MOVs, a vec4 of the other class")
for a, b in (('SFU', 'SC'), ('SFU', 'IMUL'), ('SFU', 'CVT'), ('SC', 'IMUL'), ('SC', 'CVT'), ('SC', 'SFU'), ('IMUL', 'CVT'), ('CVT', 'IMUL')):
    for k in range(13):
        case([a], k, b); ncase += 1
out.append("// three classes: SFU and SIN / COS one component each, 0 .. 8 MOVs, a vec4 of convert / IMUL / SIN-COS / SFU")
for b in ('IMUL', 'CVT', 'SC', 'SFU'):
    for k in range(9):
        case(['SFU', 'SC'], k, b); ncase += 1
out.append("// SFU, SIN / COS, a one-component convert / IMUL in the way, then a vec4 SIN / COS")
for m in ('IMUL', 'CVT'):
    for k in range(7):
        for k2 in (0, 2):
            case(['SFU', 'SC'], k, 'SC', mid=m, k2=k2); ncase += 1
out.append("// a random mix: one-component and vec4 operations of every class, 0 .. 9 MOVs between")
for _ in range(120):
    qr(random.choice(('SFU', 'SFU', 'SC', 'SC', 'CVT', 'IMUL')), vec=(random.random() < 0.35))
    filler(random.randrange(10))
filler(24)
out.append("END")

txt = ["// fs2_qrmix — the quarter-rate collectors under every way two or three of them fill together (written by",
       "// tools/gen_qrmix.py, which describes the cases): one-component SFU / SIN-COS / convert / IMUL operations, a swept",
       "// number of one-cycle MOVs, then a whole-vec4 operation whose four micro-ops start 4 cycles apart with different",
       "// arguments (the one that waits in its collector is overwritten by a different value: the shadow slot).",
       "// Golden: python3 tools/isa64.py fs2 tests/fs2_qrmix.sasm --exact-rcp; tb_fs2 with +TOL_8 (+QRSTAT: the waits and",
       "// shadow uses reached), at 1 warp and at 2, 4 and 8. The cases are placed for the core's QR_SHORT stage counts",
       "// (-Defines TB_QRSHORT); with the default ones the program is a plain mix of the four classes."]
n = sum(1 for l in out if not l.startswith('//'))
assert n <= 4095, n
with open(os.path.join(ROOT, 'tests', 'fs2_qrmix.sasm'), 'w', encoding='utf-8', newline='\n') as f:
    f.write('\n'.join(txt + out) + '\n')
print(f"tests/fs2_qrmix.sasm: {n} instructions, {ncase} placed cases")
