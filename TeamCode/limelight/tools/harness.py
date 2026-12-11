"""Run the SnapScript off-camera on saved frames.

  load(path)            -> fresh module (fresh tracker state)
  run(mod, img, hint)   -> (overlay image, llpython list, dets) ; dets captured from _detect
  sheet(images, cols)   -> contact sheet
"""
import importlib.util
import os
import sys

import cv2
import numpy as np

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ball_counter_snapscript.py")


def load(path=SCRIPT):
    spec = importlib.util.spec_from_file_location("snap_%d" % id(object()), path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod._last_dets = []
    orig = mod._detect

    def wrapped(masks):
        d = orig(masks)
        mod._last_dets = d
        mod._last_masks = masks
        return d
    mod._detect = wrapped
    return mod


def run(mod, img, hint=0, token=0, draw=True):
    im = img.copy()
    _, out_img, out = mod.runPipeline(im, [hint, token, 0 if draw else 1, 0, 0, 0, 0, 0])
    return out_img, out, list(mod._last_dets)


def bright(img, g=0.4):
    return (255 * np.power(img / 255.0, g)).astype(np.uint8)


def mask_view(mod, img):
    """colour masks painted on a dim copy of the image (processing resolution, scaled back up)."""
    small = cv2.resize(img, (mod.W, mod.H), interpolation=cv2.INTER_AREA)
    m = mod._color_masks(cv2.cvtColor(small, cv2.COLOR_BGR2HSV))
    out = (small * 0.35).astype(np.uint8)
    for c in mod.COLORS:
        out[m[c] > 0] = mod.DRAW_BGR[c]
    occ = mod._state['occ_mask']
    if occ is not None:
        edge = cv2.morphologyEx(occ, cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
        out[edge > 0] = (255, 255, 255)
    return cv2.resize(out, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)


def sheet(images, cols=4, scale=0.5, labels=None):
    tiles = []
    for i, im in enumerate(images):
        t = cv2.resize(im, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        if labels:
            cv2.putText(t, str(labels[i]), (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3)
            cv2.putText(t, str(labels[i]), (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        tiles.append(t)
    h, w = tiles[0].shape[:2]
    while len(tiles) % cols:
        tiles.append(np.zeros((h, w, 3), np.uint8))
    rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
    return np.vstack(rows)


if __name__ == "__main__":
    mod = load()
    imgs, labels = [], []
    for p in sys.argv[2:]:
        img = cv2.imread(p)
        for _ in range(3):
            o, out, dets = run(mod, img)
        b = bright(img)
        run_b = b.copy()
        mod._draw(run_b, dets)
        imgs += [run_b, mask_view(mod, img)]
        labels += [p.split('/')[-1], 'masks  vis=%s ms=%.1f' % (out[7:10], out[14])]
        for d in dets:
            print(p.split('/')[-1], mod.COLORS[d['color']], 'centre (%.0f, %.0f) r %.0f score %d' % (d['u'], d['v'], d['r'], d['score']))
    cv2.imwrite(sys.argv[1], sheet(imgs, cols=2, scale=1.0, labels=labels))
