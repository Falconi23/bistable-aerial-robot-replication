"""
digitize_fig7d.py - Reconstruct the 3-D trajectory of Fig. 7(d) (Jia et al., T-MECH 2026)

Fig. 7(d) is a MATLAB 3-D plot of ONE forward->revolving trial. The trajectory
itself is not drawn: the figure shows its three orthogonal PROJECTIONS (dotted
curves) on the floor (z = 0), on the back wall (y = y_min) and on the side wall
(x = x_max), plus robot snapshots every 0.15 s (last interval 0.95 s).
No numeric data are published, so the trajectory is recovered from the picture:

  render: pdftoppm -r 600 -png -f 8 -l 8 -x 2000 -y 520 -W 2100 -H 1500 paper.pdf out
          -> figures/paper_originals/paper_fig7d.png

  1. CALIBRATION. The plot is an orthographic view, i.e. an affine map
         u = a x + b y + c z + d ,   v = e x + f y + g z + h .
     Its coefficients are fitted on the points where the grid lines meet the
     x, y, z axes (14 points, max residual 0.6 px); x_min comes out as -0.515 / -0.490
     from the u / v equations (consistency check).
  2. EXTRACTION. Dark "thick" pixels (3x3 dark neighbourhood: removes the 2-px glyph
     outlines), away from coloured wing fills, inside the projected floor / back-wall /
     side-wall polygons, minus hand-placed boxes on labels and leader lines.
  3. ORDERING. Each projected curve is chained from its t = 0 end with a direction-
     continuity rule (jumps over stretches hidden behind glyphs). The floor curve's
     dotted line, loop and final branch meet at one point, so they are separated
     geometrically and traced in their only consistent order.
  4. INVERSION. Floor pixel -> (x, y) with z = 0; back wall -> (x, z) with y = y_min;
     side wall -> (y, z) with x = x_max (all exact, given the calibration).
  5. FUSION. Floor and back wall are aligned on x, floor and side wall on y (monotone
     DTW); z is the average of both estimates weighted by how well each alignment is
     conditioned (|dx| and |dy| along the floor curve). |z_back - z_side| is reported.
  6. TIME. Glyph body centres (read by hand, displayed px) at t = 0, 0.15, ..., 1.50,
     2.45 s are matched to the nearest re-projected trajectory point; t is interpolated
     linearly in between (and extrapolated after the last glyph).

Checks (printed): the marker at t = 0.12 s is rebuilt from its floor and back-wall
projections (x agrees to 1 cm, re-projection within 3 px); re-projected trajectory vs
glyph centres: 1-9 px in forward flight, up to ~30 px during the tumble.

Usage:  python3 -I tools/digitize_fig7d.py figures/paper_originals/paper_fig7d.png data
"""
import csv
import math
import os
import sys
from collections import deque

from PIL import Image

S = 1.05   # displayed (2000-px preview) -> original (2100-px render) pixels

# ---------------------------------------------------------------- 1. calibration
X0, X1 = (138.88, 976.01), (1355.35, 1363.90)     # fitted axis lines (original px)
Y0, Y1 = (1353.64, 1361.36), (2016.06, 1118.16)
Z0, Z1 = (164.0, 312.0), (164.0, 985.0)
# grid-line crossings: (value, distance along the axis line in px)
XT = [(4, 151), (3, 399), (2, 649), (1, 897), (0, 1147)]
YT = [(2, 0.0), (1, 233.5), (0, 468), (-1, 702)]
ZT = [(2, 62), (1.5, 213), (1, 366), (0.5, 520), (0, 672)]


def along(P0, P1, s):
    L = math.hypot(P1[0] - P0[0], P1[1] - P0[1])
    return (P0[0] + (P1[0] - P0[0]) * s / L, P0[1] + (P1[1] - P0[1]) * s / L)


def lsq(A, b):
    n = len(A[0])
    M = [[sum(r[i] * r[j] for r in A) for j in range(n)] for i in range(n)]
    v = [sum(r[i] * bb for r, bb in zip(A, b)) for i in range(n)]
    for i in range(n):
        p = max(range(i, n), key=lambda r: abs(M[r][i]))
        M[i], M[p] = M[p], M[i]; v[i], v[p] = v[p], v[i]
        for r in range(n):
            if r != i:
                f = M[r][i] / M[i][i]
                M[r] = [a - f * c for a, c in zip(M[r], M[i])]; v[r] -= f * v[i]
    return [v[i] / M[i][i] for i in range(n)]


def calibrate():
    P = {}
    for comp in (0, 1):
        # unknowns a, b, c, d, Ey (= a x_min + d), Ez (= a x_z + b y_z + d)
        A, B = [], []
        for xv, s in XT: A.append([xv, 2, 0, 1, 0, 0]); B.append(along(X0, X1, s)[comp])
        for yv, s in YT: A.append([0, yv, 0, 0, 1, 0]); B.append(along(Y0, Y1, s)[comp])
        for zv, s in ZT: A.append([0, 0, zv, 0, 0, 1]); B.append(along(Z0, Z1, s)[comp])
        P[comp] = lsq(A, B)
    return P


P = calibrate()
XMIN = (P[0][4] - P[0][3]) / P[0][0]
XMAX = (X0[0] - P[0][1] * 2 - P[0][3]) / P[0][0]
YMIN, YMAX, ZMAX = -1.0, 2.0, 2.2


def proj(x, y, z):
    return (P[0][0]*x + P[0][1]*y + P[0][2]*z + P[0][3],
            P[1][0]*x + P[1][1]*y + P[1][2]*z + P[1][3])


def inv2(fix, val, u, v):
    """3-D point on the plane coord[fix] = val that projects to (u, v)"""
    i0, i1 = [i for i in range(3) if i != fix]
    a = [[P[0][i0], P[0][i1]], [P[1][i0], P[1][i1]]]
    ru = u - P[0][3] - P[0][fix] * val; rv = v - P[1][3] - P[1][fix] * val
    det = a[0][0] * a[1][1] - a[0][1] * a[1][0]
    out = [0.0] * 3; out[fix] = val
    out[i0] = (ru * a[1][1] - a[0][1] * rv) / det
    out[i1] = (a[0][0] * rv - ru * a[1][0]) / det
    return tuple(out)


# ---------------------------------------------------------------- 2. extraction
def polygon(pts3):
    return [proj(*p) for p in pts3]


FLOOR = polygon([(XMAX, YMAX, 0), (XMIN, YMAX, 0), (XMIN, YMIN, 0), (XMAX, YMIN, 0)])
BACK = polygon([(XMAX, YMIN, 0), (XMIN, YMIN, 0), (XMIN, YMIN, ZMAX), (XMAX, YMIN, ZMAX)])
SIDE = polygon([(XMAX, YMAX, 0), (XMAX, YMIN, 0), (XMAX, YMIN, ZMAX), (XMAX, YMAX, ZMAX)])

EXCL_D = [   # displayed px: labels, leader lines, legend, axis line, glyph strokes, 3-D marker
    (195, 100, 445, 165), (465, 125, 615, 235), (1175, 145, 1580, 205), (1010, 165, 1170, 235),
    (1560, 200, 1950, 360), (1680, 360, 1765, 515), (1510, 850, 1870, 960), (1550, 680, 1680, 860),
    (715, 1030, 1105, 1090), (805, 900, 895, 1030), (1135, 740, 1310, 805), (0, 1120, 400, 1370),
    (0, 40, 60, 110), (0, 0, 175, 1000), (566, 355, 760, 470), (590, 530, 640, 590),
    (690, 680, 750, 705), (620, 740, 780, 765), (700, 838, 740, 866), (1395, 590, 1470, 640),
    (820, 410, 860, 440), (1100, 510, 1185, 555), (1250, 545, 1330, 580), (1500, 650, 1575, 690),
]
EXCL = [(a * S, b * S, c * S, d * S) for a, b, c, d in EXCL_D]
DIM_SEG = [((a * S, b * S), (c * S, d * S)) for (a, b), (c, d) in
           [((1160, 742), (1330, 665)), ((1293, 795), (1460, 720)), ((1255, 705), (1390, 748))]]


def inside(pt, pg):
    x, y = pt; c = False
    for i in range(len(pg)):
        x1, y1 = pg[i]; x2, y2 = pg[i - 1]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def near_seg(p, s, tol=9):
    (x1, y1), (x2, y2) = s; x, y = p
    dx, dy = x2 - x1, y2 - y1
    t = max(0, min(1, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
    return (x - x1 - t * dx) ** 2 + (y - y1 - t * dy) ** 2 <= tol * tol


def extract(img_path):
    im = Image.open(img_path).convert('RGB'); px = im.load(); W, H = im.size
    dark = [[sum(px[x, y]) < 230 for x in range(W)] for y in range(H)]
    col = [[max(px[x, y]) - min(px[x, y]) > 60 for x in range(W)] for y in range(H)]
    keep = {'floor': [], 'back': [], 'side': []}
    for y in range(2, H - 2):
        for x in range(2, W - 2):
            if not dark[y][x]:
                continue
            if not all(dark[y + j][x + i] for i in (-1, 0, 1) for j in (-1, 0, 1)):
                continue
            if any(col[y + j][x + i] for i in range(-2, 3) for j in range(-2, 3)):
                continue
            if any(a <= x <= c and b <= y <= d for a, b, c, d in EXCL):
                continue
            if any(near_seg((x, y), s) for s in DIM_SEG):
                continue
            for name, pg in (('floor', FLOOR), ('back', BACK), ('side', SIDE)):
                if inside((x, y), pg):
                    keep[name].append((x, y)); break
    return keep


# ---------------------------------------------------------------- 3. ordering
def cells(pts, g=3):
    acc = {}
    for x, y in pts:
        a = acc.setdefault((x // g, y // g), [0, 0, 0]); a[0] += x; a[1] += y; a[2] += 1
    return [(a[0] / a[2], a[1] / a[2]) for a in acc.values()]


def chain(C, start, R=30, max_turn=110, R_far=60, turn_far=20, d0=None):
    used = [False] * len(C)
    i = min(range(len(C)), key=lambda k: math.dist(C[k], start))
    path = [C[i]]; used[i] = True
    near = [p for p in C if 2 < math.dist(p, C[i]) < 25]
    mx = sum(p[0] for p in near) / len(near) - C[i][0]; my = sum(p[1] for p in near) / len(near) - C[i][1]
    d = d0 if d0 is not None else (mx / math.hypot(mx, my), my / math.hypot(mx, my))

    def pick(cx, cy, Rmax, turn):
        best, bs = None, 1e18
        for k, (x, y) in enumerate(C):
            if used[k]:
                continue
            dx, dy = x - cx, y - cy; r = math.hypot(dx, dy)
            if r < 1e-9 or r > Rmax:
                continue
            cosang = (dx * d[0] + dy * d[1]) / r
            if cosang < math.cos(math.radians(turn)):
                continue
            score = r * (1 + 3 * (1 - cosang))
            if score < bs:
                best, bs = k, score
        return best

    while True:
        cx, cy = path[-1]
        best = pick(cx, cy, R, max_turn)
        if best is None:
            best = pick(cx, cy, R_far, turn_far)     # jump over a stretch hidden by a glyph
        if best is None:
            break
        x, y = C[best]; r = math.hypot(x - cx, y - cy)
        d = (0.3 * d[0] + 0.7 * (x - cx) / r, 0.3 * d[1] + 0.7 * (y - cy) / r)
        n = math.hypot(*d); d = (d[0] / n, d[1] / n)
        for k, q in enumerate(C):
            if not used[k] and math.dist(q, (x, y)) < 5.0:
                used[k] = True
        used[best] = True; path.append((x, y))
    return path


def two_way(C, start, end):
    f = chain(C, start); b = chain(C, end)[::-1]
    if math.dist(f[-1], end) < 15:
        return f
    if math.dist(b[0], start) < 15:
        return b
    j = min(range(len(b)), key=lambda k: math.dist(b[k], f[-1]))
    return f + b[j + 1:]


START_D = {'side': (557, 350), 'back': (1757, 575), 'floor': (1520, 1100)}
END_D = {'side': (300, 800), 'back': (1103, 735), 'floor': (612, 985)}


def order(keep):
    out = {}
    for name in ('back', 'side'):
        s, e = START_D[name], END_D[name]
        out[name] = two_way(cells(keep[name]), (s[0] * S, s[1] * S), (e[0] * S, e[1] * S))
    # floor: dotted line D -> loop L (top leftwards, bottom rightwards) -> final branch B
    C = cells(keep['floor'])
    yd = lambda x: 873 + (x - 735) * (893 - 873) / (840 - 735)
    yb = lambda x: 899 + (838 - x) * (985 - 899) / (838 - 612)

    def part(p):
        x, y = p[0] / S, p[1] / S
        if x < 836 and y > yb(x) - 5:
            return 'B'
        if x >= 845 or (x >= 735 and y <= yd(x) + 3):
            return 'D'
        return 'L'
    D = chain([p for p in C if part(p) == 'D'], (START_D['floor'][0] * S, START_D['floor'][1] * S))
    L = chain([p for p in C if part(p) == 'L'], (735 * S, 873 * S), d0=(-1.0, 0.0))
    B = chain([p for p in C if part(p) == 'B'], (838 * S, 899 * S), d0=(-0.93, 0.36))
    out['floor'] = D + L + B
    return out


# ---------------------------------------------------------------- 4-6. 3-D, fusion, time
def resample(pts, n):
    d = [0.0]
    for a, b in zip(pts, pts[1:]):
        d.append(d[-1] + math.dist(a, b))
    out, k = [], 0
    for i in range(n):
        s = d[-1] * i / (n - 1)
        while k < len(d) - 2 and d[k + 1] < s:
            k += 1
        f = (s - d[k]) / (d[k + 1] - d[k]) if d[k + 1] > d[k] else 0.0
        out.append(tuple(pts[k][c] + f * (pts[k + 1][c] - pts[k][c]) for c in range(len(pts[0]))))
    return out


def smooth_path(pts, step=2.0, sigma=3.0):
    """resample a pixel path every `step` px of arc length and apply a Gaussian
    filter (sigma in samples); end points are kept (mirrored padding)."""
    d = [0.0]
    for a, b in zip(pts, pts[1:]):
        d.append(d[-1] + math.dist(a, b))
    n = max(int(d[-1] / step), 2)
    q = resample(pts, n)
    h = int(3 * sigma)
    w = [math.exp(-0.5 * (k / sigma) ** 2) for k in range(-h, h + 1)]
    out = []
    for i in range(n):
        acc = [0.0, 0.0]; ws = 0.0
        for k, wk in zip(range(-h, h + 1), w):
            j = i + k
            if j < 0: p = (2 * q[0][0] - q[-j][0], 2 * q[0][1] - q[-j][1])
            elif j >= n: jj = 2 * (n - 1) - j; p = (2 * q[-1][0] - q[jj][0], 2 * q[-1][1] - q[jj][1])
            else: p = q[j]
            acc[0] += wk * p[0]; acc[1] += wk * p[1]; ws += wk
        out.append((acc[0] / ws, acc[1] / ws))
    return out


def dtw(a, b):
    n, m = len(a), len(b); INF = 1e18
    D = [[INF] * (m + 1) for _ in range(n + 1)]; D[0][0] = 0.0
    for i in range(1, n + 1):
        for j in range(1, m + 1):
            D[i][j] = abs(a[i - 1] - b[j - 1]) + min(D[i - 1][j], D[i][j - 1], D[i - 1][j - 1])
    i, j, match = n, m, {}
    while i > 0 and j > 0:
        match.setdefault(i - 1, []).append(j - 1)
        k = min((D[i - 1][j - 1], 0), (D[i - 1][j], 1), (D[i][j - 1], 2))[1]
        i, j = (i - 1, j - 1) if k == 0 else (i - 1, j) if k == 1 else (i, j - 1)
    return match


GLYPHS_D = [(1527, 663), (1413, 606), (1278, 558), (1133, 530), (975, 482), (832, 405),
            (725, 345), (636, 333), (609, 556), (697, 685), (740, 751), (725, 870)]
GLYPH_T = [0.15 * k for k in range(11)] + [1.50 + 0.95]
MARKER_D = {'point': (1440, 618), 'floor': (1514 / S, 1129 / S), 'back': (1760.8 / S, 558.5 / S)}


# ---------------------------------------------------------------- snapshot drawings
GLYPH_COL = {'right_wing': (217, 83, 25), 'left_wing': (0, 114, 189), 'tail': (237, 177, 32)}
LEGEND_D = (0, 1120, 400, 1370)


def components(mask, W, H, minsize):
    seen = bytearray(W * H); out = []
    for y in range(H):
        for x in range(W):
            if seen[y * W + x] or not mask(x, y):
                continue
            q = deque([(x, y)]); seen[y * W + x] = 1; pts = []
            while q:
                a, b = q.popleft(); pts.append((a, b))
                for c, e in ((a + 1, b), (a - 1, b), (a, b + 1), (a, b - 1)):
                    if 0 <= c < W and 0 <= e < H and not seen[e * W + c] and mask(c, e):
                        seen[e * W + c] = 1; q.append((c, e))
            if len(pts) >= minsize:
                out.append(pts)
    return out


def hull(pts):
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts
    cr = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def quad(poly):
    """reduce a convex polygon to 4 vertices, dropping the vertex that removes least area"""
    poly = list(poly)
    while len(poly) > 4:
        n = len(poly)
        area = lambda i: abs((poly[i][0] - poly[i - 1][0]) * (poly[(i + 1) % n][1] - poly[i - 1][1])
                             - (poly[(i + 1) % n][0] - poly[i - 1][0]) * (poly[i][1] - poly[i - 1][1]))
        del poly[min(range(n), key=area)]
    return poly


def grow(poly, r=1.5):
    cx = sum(p[0] for p in poly) / len(poly); cy = sum(p[1] for p in poly) / len(poly)
    out = []
    for x, y in poly:
        L = math.hypot(x - cx, y - cy) or 1.0
        out.append((x + r * (x - cx) / L, y + r * (y - cy) / L))
    return out


def extract_glyph_shapes(img_path, keep):
    """2-D shapes of the robot snapshots: coloured wing/tail patches, white body
    patches and black edge-on strokes, each assigned to the nearest snapshot."""
    im = Image.open(img_path).convert('RGB'); px = im.load(); W, H = im.size
    gc = [(gx * S, gy * S) for gx, gy in GLYPHS_D]
    lg = [c * S for c in LEGEND_D]
    in_legend = lambda x, y: lg[0] <= x <= lg[2] and lg[1] <= y <= lg[3]
    near_glyph = lambda x, y: min(math.dist((x, y), g) for g in gc) < 125
    shapes, claimed = [], set()

    def cls(c):
        best, bd = None, 70 ** 2
        for name, ref in GLYPH_COL.items():
            dd = sum((a - b) ** 2 for a, b in zip(c, ref))
            if dd < bd: best, bd = name, dd
        return best

    for name in GLYPH_COL:
        for pts in components(lambda x, y: cls(px[x, y]) == name and not in_legend(x, y), W, H, 12):
            claimed.update(pts)
            shapes.append((name, 'patch', grow(quad(hull(pts)))))
    # white bodies: small white regions closed by a dark outline, close to a snapshot
    white = lambda x, y: sum(px[x, y]) > 735 and near_glyph(x, y) and not in_legend(x, y)
    for pts in components(white, W, H, 20):
        xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
        if len(pts) > 4000 or max(xs) - min(xs) > 140 or max(ys) - min(ys) > 140:
            continue
        if any(a <= x <= c and b <= y <= d for x, y in pts[:1] for a, b, c, d in EXCL):
            continue
        # a body is a thin elongated rectangle; enclosed triangles between lines are not
        n = len(pts); mx = sum(xs) / n; my = sum(ys) / n
        sxx = sum((x - mx) ** 2 for x in xs) / n; syy = sum((y - my) ** 2 for y in ys) / n
        sxy = sum((x - mx) * (y - my) for x, y in pts) / n
        l1 = 0.5 * (sxx + syy) + math.sqrt(0.25 * (sxx - syy) ** 2 + sxy ** 2); l2 = sxx + syy - l1
        if math.sqrt(max(l2, 0)) > 6 or l1 < 6.25 * max(l2, 0.25):
            continue
        claimed.update(pts)
        shapes.append(('body', 'patch', grow(quad(hull(pts)), 2.5)))
    # edge-on parts: dark strokes near snapshots that are not outlines of the patches
    curve = set()
    for v in keep.values():
        for x, y in v:
            for i in (-3, 0, 3):
                for j in (-3, 0, 3):
                    curve.add((x + i, y + j))
    near_claimed = set()
    for x, y in claimed:
        for i in range(-4, 5):
            for j in range(-4, 5):
                near_claimed.add((x + i, y + j))
    dark = lambda x, y: (sum(px[x, y]) < 300 and near_glyph(x, y) and (x, y) not in curve
                         and (x, y) not in near_claimed and not in_legend(x, y)
                         and not any(a <= x <= c and b <= y <= d for a, b, c, d in EXCL_STROKE))
    for pts in components(dark, W, H, 25):
        n = len(pts); mx = sum(p[0] for p in pts) / n; my = sum(p[1] for p in pts) / n
        sxx = sum((p[0] - mx) ** 2 for p in pts) / n; syy = sum((p[1] - my) ** 2 for p in pts) / n
        sxy = sum((p[0] - mx) * (p[1] - my) for p in pts) / n
        lam = 0.5 * (sxx + syy) + math.sqrt(0.25 * (sxx - syy) ** 2 + sxy ** 2)
        lam2 = sxx + syy - lam
        if lam < 4 * max(lam2, 0.5):          # not elongated
            continue
        ang = 0.5 * math.atan2(2 * sxy, sxx - syy); ux, uy = math.cos(ang), math.sin(ang)
        proj1 = [(p[0] - mx) * ux + (p[1] - my) * uy for p in pts]
        shapes.append(('stroke', 'line', [(mx + min(proj1) * ux, my + min(proj1) * uy),
                                          (mx + max(proj1) * ux, my + max(proj1) * uy)]))
    # assign to the nearest snapshot
    out = []
    for name, kind, poly in shapes:
        cx = sum(p[0] for p in poly) / len(poly); cy = sum(p[1] for p in poly) / len(poly)
        k = min(range(len(gc)), key=lambda i: math.dist((cx, cy), gc[i]))
        if math.dist((cx, cy), gc[k]) < 140:
            out.append((k, name, kind, poly))
    return out


def lift(q, P3):
    """3-D point that projects to pixel q and lies on the plane through P3 normal to the view"""
    A = [P[0][:3], P[1][:3]]
    w = (A[0][1] * A[1][2] - A[0][2] * A[1][1], A[0][2] * A[1][0] - A[0][0] * A[1][2],
         A[0][0] * A[1][1] - A[0][1] * A[1][0])
    M3 = [A[0], A[1], list(w)]
    rhs = [q[0] - P[0][3], q[1] - P[1][3], sum(wi * pi for wi, pi in zip(w, P3))]
    return lsq(M3, rhs)


# unit vector pointing INTO the screen (null direction of the projection)
_w = (P[0][1] * P[1][2] - P[0][2] * P[1][1], P[0][2] * P[1][0] - P[0][0] * P[1][2],
      P[0][0] * P[1][1] - P[0][1] * P[1][0])
VIEW_IN = tuple(c / math.sqrt(sum(v * v for v in _w)) for c in _w)
LAYER = {'right_wing': 0.004, 'left_wing': 0.004, 'tail': 0.006, 'body': 0.008, 'stroke': 0.010}


# leader lines / dimension lines that run close to snapshots (displayed px), not part of them
EXCL_STROKE = [(a * S, b * S, c * S, d * S) for a, b, c, d in [
    (465, 125, 615, 235), (1550, 680, 1680, 860), (1135, 640, 1470, 805), (805, 900, 895, 1030)]]


# Labels and leader lines of the figure (displayed px). Because the replica uses the
# same view, they are mapped to 3-D points on the plane y = 0.5 and redrawn in place.
ANNOT_D = [
    ('text', 'transition', [(320, 130)]),
    ('text', 'flight trajectory', [(1375, 175)]),
    ('text', 'start of the|transformation|(t = 0.12s)', [(1755, 282)]),
    ('text', 'forward flight|(t=0)', [(1688, 905)]),
    ('text', 'revolving flight', [(910, 1062)]),
    ('text', '0.15 s', [(1222, 772)]),
    ('line', '', [(470, 133), (510, 133), (605, 228)]),
    ('line', '', [(1165, 175), (1115, 175), (1020, 230)]),
    ('line', '', [(1750, 365), (1750, 445), (1690, 505)]),
    ('line', '', [(1672, 855), (1672, 800), (1560, 690)]),
    ('line', '', [(885, 1025), (885, 985), (815, 915)]),
    ('line', '', [(1160, 742), (1330, 665)]),
    ('line', '', [(1293, 795), (1460, 720)]),
    ('arrow', '', [(1255, 705), (1390, 748)]),
]


def main(img_path, out_dir, N=500):
    keep = extract(img_path)
    paths = order(keep)
    paths = {k: smooth_path(v) for k, v in paths.items()}
    _im = Image.open(img_path).convert('RGB'); _px = _im.load()
    dark_px = lambda x, y: 0 <= x < _im.size[0] and 0 <= y < _im.size[1] and sum(_px[x, y]) < 300
    def ink_flags(name, pix_path):
        # 1 where the published figure has ink under the curve (dot, dash or solid stretch),
        # so the replica reproduces the paper's dot pattern and its occlusions exactly;
        # inside the hand-excluded boxes (labels, leader lines) the curve is assumed drawn
        out = []
        for x, y in pix_path:
            xi, yi = int(round(x)), int(round(y))
            hit = any(dark_px(xi + i, yi + j) for i in (-1, 0, 1) for j in (-1, 0, 1))
            boxed = any(a <= x <= c and b <= y <= d for a, b, c, d in EXCL)
            out.append(1 if (hit or boxed) else 0)
        return out
    ink = {k: ink_flags(k, v) for k, v in paths.items()}
    raw = {k: [inv2({'floor': 2, 'back': 1, 'side': 0}[k],
                    {'floor': 0.0, 'back': YMIN, 'side': XMAX}[k], u, v) for u, v in pp]
           for k, pp in paths.items()}
    F = resample([inv2(2, 0.0, u, v) for u, v in paths['floor']], N)
    B = resample([inv2(1, YMIN, u, v) for u, v in paths['back']], N)
    Sd = resample([inv2(0, XMAX, u, v) for u, v in paths['side']], N)
    mb = dtw([p[0] for p in F], [p[0] for p in B])
    ms = dtw([p[1] for p in F], [p[1] for p in Sd])
    traj = []
    for i, p in enumerate(F):
        zb = sum(B[j][2] for j in mb[i]) / len(mb[i])
        zs = sum(Sd[j][2] for j in ms[i]) / len(ms[i])
        a, b = F[max(i - 3, 0)], F[min(i + 3, N - 1)]
        wb, ws = abs(b[0] - a[0]) + 1e-6, abs(b[1] - a[1]) + 1e-6
        traj.append([p[0], p[1], (wb * zb + ws * zs) / (wb + ws), zb, zs])

    # time from the glyphs
    idx, dist, lo = [], [], 0
    for gx, gy in GLYPHS_D:
        g = (gx * S, gy * S)
        k = min(range(lo, N), key=lambda i: math.dist(proj(*traj[i][:3]), g))
        idx.append(k); dist.append(math.dist(proj(*traj[k][:3]), g)); lo = k
    t = [0.0] * N
    for i in range(N):
        if i <= idx[0]:
            t[i] = 0.0
        elif i >= idx[-1]:
            rate = (GLYPH_T[-1] - GLYPH_T[-2]) / (idx[-1] - idx[-2])
            t[i] = GLYPH_T[-1] + (i - idx[-1]) * rate
        else:
            k = max(j for j in range(len(idx)) if idx[j] <= i)
            t[i] = GLYPH_T[k] + (GLYPH_T[k + 1] - GLYPH_T[k]) * (i - idx[k]) / (idx[k + 1] - idx[k])

    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'fig7d_trajectory.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'x_m', 'y_m', 'z_m', 'z_from_back_wall', 'z_from_side_wall'])
        for ti, r in zip(t, traj):
            w.writerow([f'{ti:.4f}'] + [f'{v:.4f}' for v in r])
    # each projected curve keeps its own (smoothed) shape. Its time comes from the
    # snapshots: each snapshot is projected on the same wall, matched to the nearest
    # point of the curve (monotone search), and t is interpolated along arc length.
    def anchored_times(pts, cols):
        m = len(pts); a_idx, lo = [], 0
        for i in idx:
            g = (traj[i][cols[0]], traj[i][cols[1]])
            k = min(range(lo, m), key=lambda j: math.dist((pts[j][cols[0]], pts[j][cols[1]]), g))
            a_idx.append(k); lo = k
        a_idx[0] = 0
        out = [0.0] * m
        for j in range(m):
            if j >= a_idx[-1]:
                rate = (GLYPH_T[-1] - GLYPH_T[-2]) / max(a_idx[-1] - a_idx[-2], 1)
                out[j] = GLYPH_T[-1] + (j - a_idx[-1]) * rate
            else:
                k = max(q for q in range(len(a_idx)) if a_idx[q] <= j)
                k2 = k + 1
                while a_idx[k2] == a_idx[k]:
                    k2 += 1
                out[j] = GLYPH_T[k] + (GLYPH_T[k2] - GLYPH_T[k]) * (j - a_idx[k]) / (a_idx[k2] - a_idx[k])
        return out

    for name, cols in (('floor', (0, 1)), ('back', (0, 2)), ('side', (1, 2))):
        pts = raw[name]
        tt = anchored_times(pts, cols)
        with open(os.path.join(out_dir, f'fig7d_proj_{name}.csv'), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'xyz'[cols[0]] + '_m', 'xyz'[cols[1]] + '_m', 'ink'])
            for ti, p, ik in zip(tt, pts, ink[name]):
                w.writerow([f'{ti:.4f}', f'{p[cols[0]]:.4f}', f'{p[cols[1]]:.4f}', ik])
    with open(os.path.join(out_dir, 'fig7d_glyphs.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['k', 't_s', 'x_m', 'y_m', 'z_m', 'reprojection_error_px'])
        for k, (i, dd) in enumerate(zip(idx, dist)):
            w.writerow([k, f'{GLYPH_T[k]:.2f}'] + [f'{v:.4f}' for v in traj[i][:3]] + [f'{dd:.1f}'])

    shapes = extract_glyph_shapes(img_path, keep)
    with open(os.path.join(out_dir, 'fig7d_glyph_shapes.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['shape', 'snapshot', 'part', 'kind', 'x_m', 'y_m', 'z_m'])
        for sid, (k, name, kind, poly) in enumerate(shapes, 1):
            P3 = traj[idx[k]][:3]
            eps = LAYER[name]                       # coplanar parts: small offset towards the viewer
            for q in poly:
                X = [c - eps * v for c, v in zip(lift(q, P3), VIEW_IN)]
                w.writerow([sid, k, name, kind] + [f'{c:.4f}' for c in X])
    print(f'snapshot drawings: {len(shapes)} shapes ' +
          ' '.join(f'{nm}={sum(1 for s_ in shapes if s_[1] == nm)}' for nm in ('right_wing', 'left_wing', 'body', 'tail', 'stroke')))
    with open(os.path.join(out_dir, 'fig7d_annotations.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['id', 'type', 'text', 'x_m', 'y_m', 'z_m'])
        for k, (typ, txt, pts) in enumerate(ANNOT_D):
            for u, v in pts:
                q = inv2(1, 0.5, u * S, v * S)
                w.writerow([k + 1, typ, txt] + [f'{c:.4f}' for c in q])

    # checks
    dz = sorted(abs(r[3] - r[4]) for r in traj)
    mf = inv2(2, 0.0, *[c * S for c in MARKER_D['floor']])
    mbk = inv2(1, YMIN, *[c * S for c in MARKER_D['back']])
    m3 = (mf[0], mf[1], mbk[2]); q = proj(*m3)
    print(f'calibration: x_min = {XMIN:.3f}, x_max = {XMAX:.3f}')
    print(f'marker t=0.12 s: x from floor {mf[0]:.3f} / back wall {mbk[0]:.3f} m; '
          f'3-D ({m3[0]:.2f}, {m3[1]:.2f}, {m3[2]:.2f}) re-projects '
          f'{math.dist(q, [c * S for c in MARKER_D["point"]]):.1f} px from the drawn dot')
    print(f'|z_back - z_side|: median {dz[N // 2]:.3f} m, 90th pct {dz[int(0.9 * N)]:.3f} m')
    print('glyph re-projection error (px):', ' '.join(f'{d:.0f}' for d in dist))
    print(f'wrote {N} trajectory points and {len(idx)} glyphs to {out_dir}')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
