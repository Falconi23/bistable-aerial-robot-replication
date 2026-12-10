"""
digitize_fig7e.py - Extract the curves of Fig. 7(e) (Jia et al., T-MECH 2026)

The paper does not publish the raw data of the three forward->revolving
experiments, so they are recovered from the vector figure rendered at 600 dpi:

    pdftoppm -r 600 -png -f 8 -l 8 -x 2000 -y 2020 -W 2100 -H 830 paper.pdf out
    -> figures/paper_originals/paper_fig7e.png

Method
  1. Axes calibration on the plot frames (found as the long dark lines):
     position panel: cols 198..1008 -> t = 0..10 s, rows 68.5..673 -> 3..-1 m
     yaw-rate panel: cols 1190..2000 -> t = 0..10 s, rows 68.5..673 -> 20..-5 rad/s
  2. Every pixel is classified to the nearest MATLAB default colour
     (x/yaw = blue, y = yellow, z = red); per column the vertical runs of each
     colour are extracted.
  3. Runs are chained into 3 tracks (3 trials) by minimum-cost assignment against a
     linear prediction of each track, which carries tracks through crossings.

Limitation (declared): the three trials share the same colour, so where two
curves cross or overlap the trial identity of the following segment cannot be
recovered from the picture. The SET of curves is faithful; the labels
"trial 1/2/3" are not. Where a curve is hidden under another colour it is
bridged by a straight line (samples simply omitted). For the noisy yaw rate,
both ends of steep pixel runs are kept so the noise amplitude is preserved.
Output: long format  curve, t_s, value.

Usage:  python3 -I tools/digitize_fig7e.py figures/paper_originals/paper_fig7e.png data
"""
import csv
import itertools
import os
import sys

from PIL import Image

COLORS = {'blue': (0, 114, 189), 'yellow': (237, 177, 32), 'red': (217, 83, 25)}
OTHERS = [(255, 255, 255), (0, 0, 0), (128, 128, 128)]
PANELS = {
    'position': dict(c0=198, c1=1008, r0=68.5, r1=673.0, v0=3.0, v1=-1.0,
                     series={'x': 'blue', 'y': 'yellow', 'z': 'red'},
                     exclude=[(720, 940, 85, 165)],         # "x y z" legend text
                     max_jump=12, keep_extremes=False),
    'yaw':      dict(c0=1190, c1=2000, r0=68.5, r1=673.0, v0=20.0, v1=-5.0,
                     series={'yaw_rate': 'blue'}, exclude=[],
                     max_jump=120, keep_extremes=True),
}
N_TRACKS = 3


def classify(px, x, y):
    c = px[x, y]
    best, bd = None, 1e9
    for name, ref in list(COLORS.items()) + [(None, o) for o in OTHERS]:
        d = sum((a - b) ** 2 for a, b in zip(c, ref))
        if d < bd:
            best, bd = name, d
    return best if bd < 95 ** 2 else None


def column_runs(px, col, color, rmin, rmax, exclude):
    rows = [r for r in range(rmin, rmax)
            if classify(px, col, r) == color
            and not any(a <= col <= b and c <= r <= d for a, b, c, d in exclude)]
    runs, start, prev = [], None, None
    for r in rows:
        if start is None:
            start = prev = r
        elif r - prev <= 2:                 # tolerate 1-px anti-aliasing holes
            prev = r
        else:
            runs.append((start, prev)); start = prev = r
    if start is not None:
        runs.append((start, prev))
    return [(a, b) for a, b in runs if b - a >= 1]   # drop 1-px anti-aliasing fragments


def track(cols, runs_per_col, max_jump):
    """Chain runs into N_TRACKS tracks; returns dict col -> [run_k or None].
    An assignment farther than max_jump px from the prediction is rejected
    (the curve is hidden under another colour there) and later interpolated."""
    centres = {c: [(a + b) / 2 for a, b in runs_per_col[c]] for c in cols}
    # seed: the column where the 3 curves are most clearly separated
    def separation(c):
        y = sorted(centres[c])
        return min(b - a for a, b in zip(y, y[1:])) if len(y) == N_TRACKS else -1
    seed = max(range(len(cols)), key=lambda i: separation(cols[i]))

    def sweep(order):
        c0 = order[0]
        idx0 = sorted(range(N_TRACKS), key=lambda i: centres[c0][i])
        last = [centres[c0][i] for i in idx0]       # last accepted pixel row
        slope = [0.0] * N_TRACKS                    # px per column, from accepted samples
        gap = [0] * N_TRACKS                        # columns since last accepted sample
        out = {c0: [runs_per_col[c0][i] for i in idx0]}
        for c in order[1:]:
            # after a rejection the prediction is frozen (no extrapolation drift)
            pred = [last[k] + (slope[k] if gap[k] == 0 else 0.0) for k in range(N_TRACKS)]
            tol = [max_jump + 3 * gap[k] for k in range(N_TRACKS)]
            cand = centres[c]
            if not cand:
                out[c] = [None] * N_TRACKS
                gap = [g + 1 for g in gap]
                continue
            best, bcost = None, 1e18
            for assign in itertools.product(range(len(cand)), repeat=N_TRACKS):
                cost = sum(min(abs(pred[k] - cand[assign[k]]), tol[k]) for k in range(N_TRACKS))
                cost += 25 * (len(cand) - len(set(assign)))      # unused run
                cost += 4 * (N_TRACKS - len(set(assign)))        # shared run
                for k in range(N_TRACKS):                        # real curves rarely swap order
                    for l in range(k + 1, N_TRACKS):
                        before = last[k] - last[l]
                        after = cand[assign[k]] - cand[assign[l]]
                        if before * after < 0:
                            cost += 10
                if cost < bcost:
                    best, bcost = assign, cost
            row = []
            for k in range(N_TRACKS):
                y = cand[best[k]]
                if abs(y - pred[k]) > tol[k]:
                    row.append(None); gap[k] += 1
                else:
                    row.append(runs_per_col[c][best[k]])
                    slope[k] = 0.5 * slope[k] + 0.5 * (y - last[k]) / (gap[k] + 1)
                    last[k] = y; gap[k] = 0
            out[c] = row
        return out

    right = sweep(cols[seed:])
    left = sweep(cols[seed::-1])
    right.update(left)
    return right


def main(img_path, out_dir):
    im = Image.open(img_path).convert('RGB')
    px = im.load()
    os.makedirs(out_dir, exist_ok=True)
    for pname, P in PANELS.items():
        cols = list(range(int(P['c0']) + 3, int(P['c1']) - 2))
        rmin, rmax = int(P['r0']) + 3, int(P['r1']) - 2
        t_of = lambda c: (c - P['c0']) / (P['c1'] - P['c0']) * 10.0
        v_of = lambda r: P['v0'] + (r - P['r0']) / (P['r1'] - P['r0']) * (P['v1'] - P['v0'])
        for sname, color in P['series'].items():
            runs = {c: column_runs(px, c, color, rmin, rmax, P['exclude']) for c in cols}
            tr = track(cols, runs, P['max_jump'])
            path = os.path.join(out_dir, f'fig7e_{sname}.csv')
            n_gap = 0
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['curve', 't_s', 'value'])
                for k in range(N_TRACKS):
                    pts, prev = [], None          # (column, pixel row) samples
                    for c in cols:
                        run = tr[c][k]
                        if run is None:
                            n_gap += 1
                            continue
                        a, b = run
                        if P['keep_extremes'] and b - a > 6:
                            # steep segment: keep both ends, entering at the one nearer the previous sample
                            seq = (a, b) if prev is None or abs(a - prev) <= abs(b - prev) else (b, a)
                        else:
                            seq = ((a + b) / 2,)
                        for r in seq:
                            pts.append((c, r))
                        prev = seq[-1]
                    for c, r in pts:
                        w.writerow([k + 1, f'{t_of(c):.4f}', f'{v_of(r):.4f}'])
            print(f'{path}: {N_TRACKS} curves, {n_gap} hidden samples bridged by straight lines')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
