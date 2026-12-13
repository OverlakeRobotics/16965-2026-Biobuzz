"""Synthetic test bench built on the real camera frame.

The real snapshot (ball removed) is the background, the real axle and wheels are pasted back on top of
every synthetic ball, so clipping and occlusion are as on the robot and the true circle is known.
"""
import os

import cv2
import numpy as np

import harness

DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "frames") + os.sep   # real camera frames the scenes are built on
SNAP = DIR + "snap_probe.png"
BALL0 = (306.0, 243.0, 121.0)       # the real ball in SNAP

# True occluder outlines for the synthetic scene. Deliberately not read from the script, so a script with
# badly traced occluders is tested against the same scene.
TRUE_OCC = [
    [(0, 167), (640, 167), (640, 216), (0, 216)],                                   # intake axle
    [(257, 0), (356, 0), (356, 145), (350, 148), (350, 167), (346, 216), (344, 310), (344, 432),
     (283, 432), (283, 310), (276, 216), (267, 167), (267, 148), (257, 145)],       # centre wheel
    [(0, 0), (76, 0), (76, 118), (102, 122), (102, 160), (72, 216), (60, 260), (46, 300), (30, 350),
     (26, 450), (0, 450)],                                                          # left wheel
    [(640, 0), (532, 0), (532, 112), (508, 116), (508, 160), (528, 216), (545, 260), (580, 300),
     (592, 340), (596, 445), (640, 445)],                                           # right wheel
]

# sprite colours (OpenCV HSV). Yellow is measured from the real ball; red and blue are placeholders
# until real balls have been seen.
SPRITE_HS = {'yellow': (22, 252), 'red': (176, 225), 'blue': (110, 225)}
SPRITE_VSCALE = {'yellow': 1.0, 'red': 0.85, 'blue': 0.75}


def occ_mask():
    """exact occluders of the t=0 frame where the ball showed them: axle and centre wheel."""
    m = np.zeros((480, 640), np.uint8)
    cv2.fillPoly(m, [np.array(p, np.int32) for p in TRUE_OCC[:2]], 255)
    return m


def dark_occ(img, axle=(165, 217)):
    """true occluders of a real frame: the axle band, and everything dark (the black flaps) in the generous
    areas around the three wheels. The floor is V 34+, the flaps V 2-25."""
    v = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[..., 2], (0, 0), 1.5)
    zone = np.zeros((480, 640), bool)
    zone[:, :150] = True; zone[:, 245:365] = True; zone[:, 470:] = True
    m = (v < 26) & zone
    m = cv2.morphologyEx(m.astype(np.uint8) * 255, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
    m[axle[0]:axle[1] + 1, :] = True
    return m


def radial_v_profile(img):
    """median V of the real ball against r/R (10 bins), from its visible pixels."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    yel = cv2.inRange(hsv, (15, 200, 90), (30, 255, 255))
    ys, xs = np.nonzero(yel)
    rr = np.hypot(xs - BALL0[0], ys - BALL0[1]) / BALL0[2]
    keep = (rr <= 1.0) & (ys > 220)          # the lit part below the axle
    v = hsv[ys[keep], xs[keep], 2].astype(float)
    rr = rr[keep]
    prof = [np.median(v[(rr >= a) & (rr < a + 0.1)]) if np.any((rr >= a) & (rr < a + 0.1)) else np.nan
            for a in np.arange(0, 1.0, 0.1)]
    prof = np.array(prof)
    good = ~np.isnan(prof)
    return np.interp(np.arange(10), np.arange(10)[good], prof[good])


def empty_background(img):
    """the snapshot with the real ball painted out (pixels copied sideways from the same row)."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    yy, xx = np.mgrid[0:480, 0:640]
    ball = (np.hypot(xx - BALL0[0], yy - BALL0[1]) <= BALL0[2] + 6).astype(np.uint8) * 255
    ball[occ_mask() > 0] = 0
    out = img.copy()
    occ = occ_mask() > 0
    for y in range(480):
        xs = np.nonzero(ball[y])[0]
        if len(xs) == 0:
            continue
        for x in xs:
            step = -1 if x < BALL0[0] else 1
            sx = x
            # walk sideways to the first pixel that is neither ball nor occluder, then a bit further
            while 0 <= sx < 640 and (ball[y, sx] or occ[y, sx]):
                sx += step
            sx += step * (8 + (x * 7 + y * 13) % 40)
            sx = int(np.clip(sx, 0, 639))
            if occ[y, sx] or ball[y, sx]:
                sx = int(np.clip(x + step * 150, 0, 639))
            out[y, x] = img[y, sx]
    return out


POSES = ('t0', 'A', 'C')            # three rest angles of the flap wheels seen on the robot


class Scene:
    def __init__(self, pose='t0'):
        self.pose = pose
        ball_frame = cv2.imread(SNAP)
        self.vprof = radial_v_profile(ball_frame)
        if pose == 't0':
            self.snap = ball_frame
            self.bg = empty_background(ball_frame)
            self.occ = (occ_mask() > 0) | dark_occ(self.bg, axle=(167, 216))
        else:
            self.snap = cv2.imread(DIR + ('empty_a.png' if pose == 'A' else 'empty_c.png'))
            self.bg = self.snap.copy()
            self.occ = dark_occ(self.bg)
        self.rng = np.random.default_rng(7)

    def sprite_layer(self, color, cx, cy, r, blur_px=0, holes=True, vmul=1.0):
        """returns (bgr layer, alpha) for one ball, full frame size."""
        pad = int(r + blur_px + 4)
        x0, y0 = int(np.floor(cx)) - pad, int(np.floor(cy)) - pad
        size = 2 * pad + 1
        yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
        d = np.hypot(xx + x0 - cx, yy + y0 - cy) / r
        v = np.interp(np.clip(d, 0, 0.999) * 10, np.arange(10) + 0.5, self.vprof) * SPRITE_VSCALE[color] * vmul
        v = v + self.rng.normal(0, 5, v.shape)
        h, s = SPRITE_HS[color]
        hsv = np.dstack([np.full_like(v, h), np.full_like(v, s), np.clip(v, 0, 255)]).astype(np.uint8)
        if holes:
            for _ in range(4):
                a = self.rng.uniform(0, 2 * np.pi)
                rad = self.rng.uniform(0.2, 0.92) * r
                hx, hy = cx + rad * np.cos(a) - x0, cy + rad * np.sin(a) - y0
                ax = (int(0.075 * r), int(0.075 * r * max(0.25, np.sqrt(1 - (rad / r) ** 2))))
                cv2.ellipse(hsv, (int(hx), int(hy)), ax, np.degrees(a) + 90, 0, 360, (int(h * 0.7), 240, 60), -1)
        bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR).astype(np.float32)
        alpha = np.clip((1.0 - d) * r + 0.5, 0, 1).astype(np.float32)        # 1 px soft edge
        if blur_px > 0:                                                       # motion blur along the image rows
            k = np.zeros((blur_px, 1), np.float32) + 1.0 / blur_px
            bgr = cv2.filter2D(bgr * alpha[..., None], -1, k)
            alpha = cv2.filter2D(alpha, -1, k)
            bgr = bgr / np.maximum(alpha[..., None], 1e-3)
        layer = np.zeros((480, 640, 3), np.float32)
        full_a = np.zeros((480, 640), np.float32)
        xa, ya = max(x0, 0), max(y0, 0)
        xb, yb = min(x0 + size, 640), min(y0 + size, 480)
        if xa < xb and ya < yb:
            layer[ya:yb, xa:xb] = bgr[ya - y0:yb - y0, xa - x0:xb - x0]
            full_a[ya:yb, xa:xb] = alpha[ya - y0:yb - y0, xa - x0:xb - x0]
        return layer, full_a

    def render(self, balls, blur_px=0, holes=True, vmul=1.0):
        """balls: list of (color, cx, cy, r). Returns (image, visible fraction per ball)."""
        img = self.bg.astype(np.float32)
        owner = np.full((480, 640), -1, np.int32)
        for i, (color, cx, cy, r) in enumerate(balls):
            layer, a = self.sprite_layer(color, cx, cy, r, blur_px, holes, vmul)
            img = img * (1 - a[..., None]) + layer * a[..., None]
            owner[a > 0.5] = i
        img = np.clip(img, 0, 255).astype(np.uint8)
        img[self.occ] = self.snap[self.occ]
        owner[self.occ] = -1
        vis = [float(np.sum(owner == i)) / (np.pi * b[3] ** 2) for i, b in enumerate(balls)]
        return img, vis


def detect(mod, img):
    """single-frame detection with the script's own code path (no tracking)."""
    if mod._state['occ_mask'] is None:
        mod._build_masks()
    small = cv2.resize(img, (mod.W, mod.H), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    mod._frame_masks(hsv)
    return mod._detect(mod._color_masks(hsv))


def match(balls, dets, mod):
    """greedy match truth to detections of the same colour. Returns per-ball (err_px, r_err_frac) or None,
    and the number of unmatched (false) detections."""
    res, used = [], set()
    for (color, cx, cy, r) in balls:
        best = None
        for j, d in enumerate(dets):
            if j in used or mod.COLORS[d['color']] != color:
                continue
            e = np.hypot(d['u'] - cx, d['v'] - cy)
            if e < 0.6 * r and (best is None or e < best[1]):
                best = (j, e, (d['r'] - r) / r)
        if best is None:
            res.append(None)
        else:
            used.add(best[0])
            res.append((best[1], best[2]))
    return res, len(dets) - len(used)


def expected_r(mod, color, cy):
    kind = 'pollen' if color == 'yellow' else 'nectar'
    return 0.5 * float(mod._expected_diam_full(kind, mod._s_of_row(cy)))


def draw_truth(img, balls, dets, mod):
    out = harness.bright(img, 0.5)
    for (color, cx, cy, r) in balls:
        cv2.circle(out, (int(cx), int(cy)), int(r), (255, 255, 255), 1)
    for d in dets:
        cv2.circle(out, (int(d['u']), int(d['v'])), int(d['r']), mod.DRAW_BGR[mod.COLORS[d['color']]], 2)
        cv2.drawMarker(out, (int(d['u']), int(d['v'])), mod.DRAW_BGR[mod.COLORS[d['color']]], cv2.MARKER_CROSS, 10, 2)
    return out
