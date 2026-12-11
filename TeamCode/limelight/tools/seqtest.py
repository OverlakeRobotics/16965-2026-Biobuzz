"""Whole passes through the tracker and gate on the synthetic scene. python3 seqtest.py [-v]"""
import sys
import cv2
import numpy as np
import synth, harness

def run_pass(mod, sc, paths, hint, blur_per_px=0.5, keep=False):
    """paths: list of (color, [(cx, cy) per frame]). Returns llpython of the last frame (and frames)."""
    n = max(len(p[1]) for p in paths)
    out, frames = None, []
    for f in range(n):
        balls, speed = [], 0
        for color, pts in paths:
            if f < len(pts) and pts[f][0] > -900:
                cx, cy = pts[f]
                balls.append((color, cx, cy, synth.expected_r(mod, color, cy)))
                if f > 0 and pts[f - 1][0] > -900:
                    speed = max(speed, abs(pts[f][1] - pts[f - 1][1]))
        img, _ = sc.render(balls, blur_px=int(speed * blur_per_px))     # 8.33 ms exposure = half a 60 fps frame
        o, out, dets = harness.run(mod, img, hint=hint)
        if keep:
            frames.append(o)
    for _ in range(10):                                                  # empty frames so tracks finish
        o, out, dets = harness.run(mod, sc.bg, hint=hint)
    return out, frames

def line(cx, y0, y1, v, drift=0.0):
    n = int(abs(y1 - y0) / v) + 1
    return [(cx + drift * i, y0 + (y1 - y0) * i / max(n - 1, 1)) for i in range(n)]

def cases(mod):
    R = lambda c: synth.expected_r(mod, c, 300)
    cs = []
    for color in ('yellow', 'red', 'blue'):
        r = R(color)
        for cx in (177, 240, 306, 380, 435):
            for v in (12, 30, 60, 90):
                cs.append(('in  %s x=%d v=%d' % (color, cx, v), [(color, line(cx, 480 + r + 10, -r - 10, v))], 1, {color: (1, 0)}))
                cs.append(('out %s x=%d v=%d' % (color, cx, v), [(color, line(cx, -r - 10, 480 + r + 10, v))], -1, {color: (0, 1)}))
        # comes in to under the axle, sits, and goes back out the front: never past the gate
        cs.append(('touch %s' % color, [(color, line(306, 480 + r, 300, 20) + [(306, 300)] * 20 + line(306, 300, 480 + r + 10, 20))], 1, {color: (0, 0)}))
        # stationary under the axle
        cs.append(('still %s' % color, [(color, [(306, 243)] * 60)], 0, {color: (0, 0)}))
    ry, rr = R('yellow'), R('red')
    for v in (20, 45):
        cs.append(('two yellow side by side v=%d' % v, [('yellow', line(306 - ry, 480 + ry + 10, -ry - 10, v)), ('yellow', line(306 + ry, 480 + ry + 40, -ry - 10, v))], 1, {'yellow': (2, 0)}))
        cs.append(('yellow + red side by side v=%d' % v, [('yellow', line(150, 480 + ry + 10, -ry - 10, v)), ('red', line(150 + ry + rr, 480 + rr + 30, -rr - 10, v))], 1, {'yellow': (1, 0), 'red': (1, 0)}))
        cs.append(('red + blue side by side v=%d' % v, [('red', line(320 - rr, 480 + rr + 10, -rr - 10, v)), ('blue', line(320 + rr, 480 + rr + 25, -rr - 10, v))], 1, {'red': (1, 0), 'blue': (1, 0)}))
        cs.append(('three yellow single file v=%d' % v, [('yellow', [(-999, -999)] * (k * int(2.3 * ry / v)) + line(240, 480 + ry + 10, -ry - 10, v)) for k in range(3)], 1, {'yellow': (3, 0)}))
    return cs

def main(verbose=False, poses=synth.POSES):
    fails = 0; total = 0
    for pose in poses:
        sc = synth.Scene(pose)
        ref = harness.load()
        for name, paths, hint, want in cases(ref):
            mod = harness.load()
            paths = [(c, [p for p in pts]) for c, pts in paths]
            out, _ = run_pass(mod, sc, paths, hint)
            got = {'yellow': (int(out[1]), int(out[2])), 'red': (int(out[3]), int(out[4])), 'blue': (int(out[5]), int(out[6]))}
            ok = all(got[c] == want.get(c, (0, 0)) for c in got)
            total += 1; fails += not ok
            if verbose or not ok:
                print('%s pose %-2s %-34s want %s got %s' % ('ok  ' if ok else 'FAIL', pose, name, want, {c: g for c, g in got.items() if g != (0, 0) or c in want}))
    print('%d of %d passes counted wrong' % (fails, total))

if __name__ == '__main__':
    main('-v' in sys.argv)
