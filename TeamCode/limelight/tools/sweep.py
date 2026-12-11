"""Position sweep: one ball of each colour at every grid position, including mostly off-frame.
   python3 sweep.py [script path] -> table of detection rate and bounding error against visible fraction."""
import sys
import cv2
import numpy as np
import synth, harness

def sweep(script=harness.SCRIPT, colors=('yellow', 'red', 'blue'), step=32, rfacs=(0.95, 1.0, 1.05), blur=0, verbose=True, sheet=None, pose='t0'):
    sc = synth.Scene(pose); mod = harness.load(script)
    rows = []
    for color in colors:
        for rf in rfacs:
            for cy in range(-80, 561, step):
                for cx in range(-80, 721, step):
                    r = synth.expected_r(mod, color, float(cy)) * rf
                    balls = [(color, cx, cy, r)]
                    img, vis = sc.render(balls, blur_px=blur)
                    if vis[0] < 0.03:
                        continue
                    dets = synth.detect(mod, img)
                    res, extra = synth.match(balls, dets, mod)
                    rows.append((color, cx, cy, r, vis[0], res[0], extra, len(dets)))
    if verbose:
        report(rows)
    if sheet:
        bad = [x for x in rows if x[4] >= 0.10 and (x[5] is None or x[5][0] > 0.12 * x[3] or x[6] > 0)]
        bad = bad[::max(1, len(bad) // 24)][:24]
        ims, labs = [], []
        for (color, cx, cy, r, v, res, extra, nd) in bad:
            img, _ = sc.render([(color, cx, cy, r)], blur_px=blur)
            ims.append(synth.draw_truth(img, [(color, cx, cy, r)], synth.detect(mod, img), mod))
            labs.append('%s vis %.2f %s' % (color[0], v, 'MISS' if res is None else 'err %.0f' % res[0]))
        if ims:
            cv2.imwrite(sheet, harness.sheet(ims, cols=6, scale=0.33, labels=labs))
    return rows

def report(rows):
    print('%-7s %-10s %5s %6s %8s %8s %8s %8s %6s' % ('colour', 'visible', 'n', 'found', 'err med', 'err p90', 'err max', 'r err90', 'extra'))
    for color in sorted(set(r[0] for r in rows)):
        for lo, hi in ((0.03, 0.10), (0.10, 0.20), (0.20, 0.35), (0.35, 0.6), (0.6, 1.01)):
            sel = [r for r in rows if r[0] == color and lo <= r[4] < hi]
            if not sel:
                continue
            hit = [r[5] for r in sel if r[5] is not None]
            rad = np.array([r[3] for r in sel if r[5] is not None])
            e = np.array([h[0] for h in hit]) if hit else np.array([np.nan])
            re = np.abs(np.array([h[1] for h in hit])) if hit else np.array([np.nan])
            print('%-7s %4.2f-%4.2f %5d %5.0f%% %8.1f %8.1f %8.1f %7.0f%% %6d' % (color, lo, hi, len(sel), 100.0 * len(hit) / len(sel),
                  np.median(e), np.percentile(e, 90), e.max(), 100 * np.percentile(re, 90), sum(r[6] for r in sel)))

if __name__ == '__main__':
    sweep(sys.argv[1] if len(sys.argv) > 1 else harness.SCRIPT, sheet=sys.argv[2] if len(sys.argv) > 2 else None)
