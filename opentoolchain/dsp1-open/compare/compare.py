"""compare.py REFERENCE OTHER: the words of two runs of trace.c. A block has 10 floats and 4
integers (transmit buffer); each column is judged against its own largest value in that part."""

import struct, sys

rd = lambda p: [int(l, 16) for l in open(p) if len(l.strip()) == 8]
flt = lambda x: struct.unpack(">f", struct.pack(">I", x))[0]
sgn = lambda x: x - (1 << 32) if x >> 31 else x
a, b = rd(sys.argv[1]), rd(sys.argv[2])
mark = lambda x: x >> 8 == 0xE00000
if len(a) != len(b):
    sys.exit(f"different lengths {len(a)} {len(b)}")
part, k, cols = 0, 0, {}
for x, y in zip(a, b):
    if mark(x) or mark(y):
        if x != y:
            sys.exit("markers differ")
        part, k = x & 255, 0
        continue
    c = 0 if part == 4 else k % 14
    v = (flt(x), flt(y)) if c < 10 else (sgn(x), sgn(y))
    cols.setdefault((part, c), []).append((*v, x == y))
    k += 1
bad = 0
for p in sorted({p for p, _ in cols}):
    cs = [v for (q, _), v in cols.items() if q == p]
    n = sum(map(len, cs))
    same = sum(e for c in cs for *_, e in c)
    worst = max(
        max(abs(x - y) for x, y, _ in c) / (max(abs(x) for x, *_ in c) or 1) for c in cs
    )
    bad += worst > 1e-5
    print(
        f"part {p}: {n} words, {same} identical, largest difference {worst:.2g} of the column's peak"
    )
sys.exit("DIFFERENT" if bad else 0)
