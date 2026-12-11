"""
BIOBUZZ intake ball counter - Limelight 3A Python (SnapScript) pipeline.

Put this in pipeline slot 0, pipeline type "Python". It finds POLLEN (yellow, 71 mm) and
NECTAR (red/blue, 91 mm) under the intake, tracks each ball frame to frame, and counts a ball
as INTAKED when its centre crosses the GATE row moving into the robot, and OUTTAKED when it
crosses back out (reverse intake). Counting runs at camera frame rate, on the camera, so the
robot loop speed does not matter.

What the camera sees (640x480, looking straight down on the intake from 207 mm above the tiles):
  * The robot FRONT is the BOTTOM of the image. Balls come in over the bottom edge, pass under the
    intake axle (a silver bar across the image at rows 163-218 from the top) and leave over the top
    edge, climbing the funnel.
  * Three flap wheels on the axle show as dark columns: one in the centre and one at each side.
    Their outline is different at every angle they stop at, so each has a zone it can cover. Between
    the zones are two lanes of floor about 150 px wide. A pollen ball is 244 px across and a nectar
    ball about 334, so a ball is never seen whole: it shows in one or both lanes, cut by the zones,
    the axle and often the frame edge, and near the gate sometimes with no rim in view at all.
  * So balls are found from what IS known: the ball's size at every row, where ball colour is seen,
    and where the floor is seen empty. See _find_balls.
  * GATE = the row a ball's centre crosses when it has been grabbed and is going up the funnel.

llrobot (from robot code, Limelight3A.updatePythonInputs):
  [0] intake direction: +1 intaking, -1 reversing, 0 stopped. Normal crossings never depend on it;
      it only settles balls hugging the funnel walls, which hide behind the outer wheels exactly
      at the gate. The camera keeps the last value, and sending is a web request that holds up the
      robot loop, so send it only when it changes.
  [1] reset token: change this number to zero all counters
  [2] debug overlay: 0 = draw (default), 1 = don't draw (saves a couple of ms)

llpython (to robot code, LLResult.getPythonOutput):
  [0] frame counter (heartbeat)
  [1] pollen in     [2] pollen out
  [3] red in        [4] red out
  [5] blue in       [6] blue out
  [7] pollen visible now   [8] red visible now   [9] blue visible now
  [10] balls currently inside the gate band
  [11] last event: +1 in / -1 out / 0 none   [12] last event colour 0=yellow 1=red 2=blue
  [13] frame number of last event
  [14] processing time (ms)
  [15] echo of reset token (robot can confirm the reset happened)
  [16] intake direction hint seen on the last event
  [17] number of "wrong-way" events (in while reversing, out while intaking) - tuning aid
"""
import cv2
import numpy as np
import time

# =====================================================================================
# CONFIG - values marked (TUNE) are filled in by the colour-tuning procedure.
# =====================================================================================
FULL_W, FULL_H = 640, 480
SCALE = 2                       # process at 320x240
FRONT_AT_TOP = False            # True: robot front = image row 0. On this robot the front is the BOTTOM of the image.

# HSV thresholds, OpenCV units (H 0-179, S 0-255, V 0-255).  (TUNE)
# YELLOW is set from the real ball (hue 16-26, sat 208-255, value 113-224 in normal room light). The floor
# and funnel overlap it in hue, so saturation keeps the funnel out (its squares are mostly under 200) and
# value keeps the dark floor out (35-60). Value 80 leaves room for the light dropping by a third.
# TODO: RED and BLUE are still the untuned defaults; no red or blue ball has been in front of the camera.
YELLOW_LO, YELLOW_HI = (15, 200, 80), (33, 255, 255)
RED_LO1, RED_HI1 = (0, 120, 60), (8, 255, 255)
RED_LO2, RED_HI2 = (170, 120, 60), (179, 255, 255)
BLUE_LO, BLUE_HI = (100, 130, 45), (126, 255, 255)
MIN_BLOB_FRAC = 0.04            # ignore colour blobs smaller than 4% of a ball's area (TUNE)

# Gate (full-res rows, measured from the robot-FRONT edge of the image, so 403 is row 77 from the top).
GATE_ROW = 403                  # ball centre just past the intake axle, on the start of the funnel  (TUNE)
GATE_HYST = 30                  # +-30 px band (~ +-8 mm of travel)

# Expected ball diameter (full-res px) against the centre's row measured from the front edge. Balls are
# the same size anywhere on the floor, then get closer to the camera (bigger) as they climb the funnel.
# POLLEN is measured on the robot: 243.5 px on the floor, and one hand-pushed pass up the funnel for the
# rest (the last point, past the top edge, is still the CAD value).  (TUNE: check with slow passes)
POLLEN_DIAM = [(-20, 244), (280, 244), (321, 248), (352, 260), (400, 277), (457, 285), (480, 287), (627, 336)]
# TODO: NECTAR has not been measured. This is the pollen table times 1.37, the size ratio the CAD gave.
NECTAR_DIAM = [(-20, 334), (280, 334), (321, 340), (352, 356), (400, 379), (457, 390), (480, 393), (627, 460)]
DIAM_TOL = 0.20                 # accept circle radius within +-20% of expected  (TUNE if needed)

# Occluders: the parts of the picture where a ball can be hidden, as polygons of image pixels (x, row from
# the TOP of the 640x480 image), traced on camera frames. They are the intake axle and the zones the three
# intake wheels sweep. The wheels have flaps, so their outline is different at every angle they stop at and
# a blur while they spin: each zone is everything its wheel was seen to cover. What is seen inside a zone
# is "unknown": ball colour there still counts for a ball, anything else says nothing.
OCCLUDER_POLYS = [
    [(0, 163), (640, 163), (640, 218), (0, 218)],                                              # intake axle
    [(250, 0), (358, 0), (358, 445), (250, 445)],                                              # centre wheel
    [(0, 0), (104, 0), (104, 70), (145, 70), (145, 163), (104, 163), (104, 462), (0, 462)],    # left wheel
    [(640, 0), (512, 0), (512, 70), (478, 70), (478, 163), (512, 163), (512, 462), (640, 462)],  # right wheel
]
OCCLUDER_SHIFT = (0, 0)         # (dx, dy) px nudge for all of them if the camera gets bumped  (TUNE)
OCCLUDER_GROW_PX = 2            # grow the occluder mask by this many processing px
# The flaps also reach a little outside their zones at some angles. They are black (value 2-25) and the
# floor is not (35-60, depending on the room light), so anything darker than this is "unknown" as well.
DARK_V = 26

# Tracking
MAX_MISSED = 6                  # frames a track may go unseen (wheel fins can hide a ball briefly)
MATCH_GATE_FRAC = 0.55          # max match distance as a fraction of the ball diameter
MIN_AGE_TO_COUNT = 2            # a track must be seen this many frames before it can count
# Finding balls
COARSE = 8                      # the first search for each ball runs at 1/COARSE of the processing size
EMPTY_WEIGHT = 2.0              # in that search, a visible pixel inside the circle that is NOT ball-coloured
                                # counts against it this many times as much as a ball-coloured one counts for it
EMPTY_CORE = 0.88               # ...but only in the inner part of the circle (this fraction of the radius), so
                                # a ball a little smaller than expected is not pushed off its true place
MIN_VISIBLE_FRAC = 0.05         # a ball needs at least this much of its disc seen as ball colour  (TUNE)
FILL_SAMPLES = 48               # points checked inside a circle
MAX_EMPTY_FRAC = 0.30           # a circle is thrown out if more than this much of what should be visible
                                # inside it is not ball-coloured (the wiffle holes and shadows stay under it)
MIN_RIM_FRAC = 0.07             # with at least this much of the rim seen clearly the circle is fitted to the rim
RIM_SEARCH = 28                 # the rim fit looks this far (processing px) around the coarse position
RIM_SCORE_PTS = 300             # ...ranking the positions on at most this many edge points
LATE_BIRTH_FAR_S = 527          # a ball first seen past the gate but before this row (from front) has
                                # no history -> decide by its direction of motion (wall-hugging balls
                                # hide behind the outer wheels until they are past the gate)
EARLY_BIRTH_NEAR_S = 187        # same idea for a ball first seen in front of the gate (only while reversing)
DECIDE_MOVE_PX = 12             # movement needed to decide an undecided track's direction
LOST_AT_GATE_PX = 60            # a track lost within this distance of the gate band while moving
                                # through it (and the intake hint agrees) counts as having crossed
GRAVE_FRAMES = 20               # a lost track can be re-attached to a new one this many frames later
MAX_BALLS_PER_BLOB = 5          # max balls of one colour fitted per frame (G407 allows control of 4)

# =====================================================================================
W, H = FULL_W // SCALE, FULL_H // SCALE
COLORS = ('yellow', 'red', 'blue')
DRAW_BGR = {'yellow': (0, 230, 255), 'red': (0, 0, 255), 'blue': (255, 80, 0)}

_state = {
    'frame': 0, 'next_id': 1, 'tracks': [],
    'cin': [0, 0, 0], 'cout': [0, 0, 0],
    'last_dir': 0, 'last_color': 0, 'last_frame': 0, 'last_hint': 0,
    'reset_token': None, 'wrong_way': 0,
    'occ_mask': None, 'valid_mask': None, 'known_mask': None, 'known_coarse': None, 'discs': {}, 'grave': [],
}


def _s_of_row(v_full):
    """distance from the robot-front edge of the image (full-res px)."""
    return v_full if FRONT_AT_TOP else (FULL_H - v_full)


_DIAM_TAB = {
    'pollen': (np.array([a for a, _ in POLLEN_DIAM], np.float64), np.array([b for _, b in POLLEN_DIAM], np.float64)),
    'nectar': (np.array([a for a, _ in NECTAR_DIAM], np.float64), np.array([b for _, b in NECTAR_DIAM], np.float64)),
}


def _expected_diam_full(kind, s_row):
    """expected ball diameter in full-res px. s_row may be one number or a numpy array."""
    xs, ys = _DIAM_TAB[kind]
    return np.interp(s_row, xs, ys)


def _occluder_polys_px(scale):
    """occluder polygons as integer pixel points, for an image 1/scale the size of the full one."""
    shift = np.array(OCCLUDER_SHIFT, np.float32)
    return [np.round((np.array(poly, np.float32) + shift) / scale).astype(np.int32) for poly in OCCLUDER_POLYS]


def _build_masks():
    """the parts that never change: occluder zones, and the discs for the coarse search."""
    occ = np.zeros((H, W), np.uint8)
    for poly in _occluder_polys_px(SCALE):             # one at a time: filled together, overlaps become holes
        cv2.fillPoly(occ, [poly], 255)
    if OCCLUDER_GROW_PX > 0:
        k = 2 * OCCLUDER_GROW_PX + 1
        occ = cv2.dilate(occ, np.ones((k, k), np.uint8))
    _state['occ_mask'] = occ
    # soft-edged discs for the coarse search, one pair per ball size, at the middle of that ball's
    # radius range: the whole disc, and its core
    for kind in _DIAM_TAB:
        rr = _radius(kind, np.arange(H))
        rc = 0.5 * (rr.min() + rr.max()) / COARSE
        n = int(np.ceil(rc)) + 1
        dist = np.hypot(*np.mgrid[-n:n + 1, -n:n + 1])
        _state['discs'][kind] = (np.clip(rc + 0.5 - dist, 0, 1).astype(np.float32),
                                 np.clip(EMPTY_CORE * rc + 0.5 - dist, 0, 1).astype(np.float32), n)


def _frame_masks(hsv):
    """the parts that change every frame: where a ball could be hidden right now."""
    hidden = cv2.bitwise_or(_state['occ_mask'], cv2.inRange(hsv[:, :, 2], 0, DARK_V - 1))
    known = hidden == 0                                # pixels where a ball would be seen if it was there
    _state['known_mask'] = known
    _state['known_coarse'] = cv2.resize(known.astype(np.float32), (W // COARSE, H // COARSE),
                                        interpolation=cv2.INTER_AREA)
    # outline points touching a hidden area or the frame border are not real ball edges
    invalid = cv2.dilate(hidden, np.ones((5, 5), np.uint8))
    invalid[:2, :] = 255; invalid[-2:, :] = 255; invalid[:, :2] = 255; invalid[:, -2:] = 255
    _state['valid_mask'] = invalid == 0


def _color_masks(hsv):
    k3 = np.ones((3, 3), np.uint8)
    m = {
        'yellow': cv2.inRange(hsv, YELLOW_LO, YELLOW_HI),
        'red': cv2.bitwise_or(cv2.inRange(hsv, RED_LO1, RED_HI1), cv2.inRange(hsv, RED_LO2, RED_HI2)),
        'blue': cv2.inRange(hsv, BLUE_LO, BLUE_HI),
    }
    for c in m:
        x = cv2.morphologyEx(m[c], cv2.MORPH_OPEN, k3)
        m[c] = cv2.morphologyEx(x, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    return m


# sample points spread evenly over a unit disc (sunflower pattern)
_DISC = np.array([[np.sqrt((i + 0.5) / FILL_SAMPLES) * np.cos(i * 2.399963),
                   np.sqrt((i + 0.5) / FILL_SAMPLES) * np.sin(i * 2.399963)] for i in range(FILL_SAMPLES)])


def _fill(cx, cy, r, ball):
    """How well the inside of each candidate circle agrees with the picture. Returns how many of its
    sample points are ball-coloured, and how many are not although a ball would be seen there (in the
    frame and not in an occluder zone)."""
    sx = np.rint(cx[:, None] + r[:, None] * _DISC[None, :, 0]).astype(np.int32)
    sy = np.rint(cy[:, None] + r[:, None] * _DISC[None, :, 1]).astype(np.int32)
    inside = (sx >= 0) & (sx < W) & (sy >= 0) & (sy < H)
    sx, sy = np.clip(sx, 0, W - 1), np.clip(sy, 0, H - 1)
    col = inside & ball[sy, sx]
    empty = inside & _state['known_mask'][sy, sx] & ~col
    return col.sum(1), empty.sum(1)


def _radius(kind, cy):
    """expected ball radius in processing px for a centre at processing row cy (number or array)."""
    return 0.5 * _expected_diam_full(kind, _s_of_row(cy * SCALE)) / SCALE


def _refine(px, py, cx, cy, r, kind):
    """Least-squares polish of one circle on the edge points near it. When enough of the way round is
    seen the radius is fitted too (inside the expected range); on a short arc the radius is not
    measurable, so it is held at the expected value and only the centre moves. Returns the circle and
    how many edge points ended up on its rim."""
    for band in (6.0, 4.0, 3.0, 3.0):
        d = np.hypot(px - cx, py - cy)
        inl = np.abs(d - r) < band
        if inl.sum() < 6:
            break
        qd = d[inl]
        ux, uy = (px[inl] - cx) / qd, (py[inl] - cy) / qd
        r_exp = float(_radius(kind, cy))
        twelfths = np.unique(np.floor((np.arctan2(uy, ux) + np.pi) * (6.0 / np.pi)).astype(np.int32)).size
        r_new = r_exp
        if twelfths >= 5:                              # 150 degrees or more of rim
            sol = np.linalg.lstsq(np.c_[ux, uy, np.ones(len(qd))], qd, rcond=None)[0]
            if r_exp * (1 - DIAM_TOL) <= sol[2] <= r_exp * (1 + DIAM_TOL):
                cx, cy, r = cx + sol[0], cy + sol[1], float(sol[2])
                continue
            r_new = float(np.clip(sol[2], r_exp * (1 - DIAM_TOL), r_exp * (1 + DIAM_TOL)))
        sol = np.linalg.lstsq(np.c_[ux, uy], qd - r_new, rcond=None)[0]
        cx, cy, r = cx + sol[0], cy + sol[1], r_new
    on_rim = int((np.abs(np.hypot(px - cx, py - cy) - r) < 2.0).sum())
    return float(cx), float(cy), float(r), on_rim


def _find_balls(ball, edge_pts, kind):
    """Finds the balls of one colour. ball is the colour mask as booleans, edge_pts are its outline points
    that are real ball edge (not cut by an occluder or the frame). Returns [(cx, cy, r, score)]; score is
    the number of edge points on the rim, or 0 when the circle comes from the coarse search alone.

    1. Coarse search. The ball's size is known, so every possible centre is scored by sliding a disc of
       that size over the picture: ball-coloured pixels inside the disc count for it, visible pixels that
       are not ball-coloured count against it, and pixels behind an occluder or outside the frame count
       for nothing. This works with no rim in view at all, which happens at the gate: a ball there is
       wider than the gap between two wheels and shows as a fully coloured gap.
    2. Rim fit. If enough real edge lies near that circle, the circle is fitted to it.
    The ball is then rubbed out of the coarse picture and the search repeats for the next one."""
    found = []
    px, py = edge_pts[:, 0].astype(np.float64), edge_pts[:, 1].astype(np.float64)
    disc, core, n = _state['discs'][kind]
    col = cv2.resize(ball.astype(np.float32), (W // COARSE, H // COARSE), interpolation=cv2.INTER_AREA)
    known = _state['known_coarse'].copy()
    min_score = MIN_VISIBLE_FRAC * float(disc.sum())
    for _ in range(MAX_BALLS_PER_BLOB):
        if float(col.sum()) < min_score:               # not enough colour left for another ball
            break
        pad = (n, n, n, n, cv2.BORDER_CONSTANT)
        score = cv2.filter2D(cv2.copyMakeBorder(col, *pad, value=0), -1, disc, borderType=cv2.BORDER_CONSTANT)
        score -= EMPTY_WEIGHT * cv2.filter2D(cv2.copyMakeBorder(known * (1.0 - col), *pad, value=0), -1, core,
                                             borderType=cv2.BORDER_CONSTANT)
        _, peak, _, (bx, by) = cv2.minMaxLoc(score)
        if peak < min_score:
            break
        # Several centres can explain the picture equally well (a fully coloured gap). Take the middle of
        # the ones next to the best that are about as good.
        x0, y0 = max(bx - 2, 0), max(by - 2, 0)
        win = score[y0:by + 3, x0:bx + 3]
        wgt = (win >= peak - 0.25 * min_score).astype(np.float32)
        yy, xx = np.mgrid[0:win.shape[0], 0:win.shape[1]]
        cx = (x0 + float((wgt * xx).sum() / wgt.sum()) - n + 0.5) * COARSE - 0.5
        cy = (y0 + float((wgt * yy).sum() / wgt.sum()) - n + 0.5) * COARSE - 0.5
        r = float(_radius(kind, cy))
        tries = [(cx, cy, r, 0)]                       # the coarse circle, used if the rim fit doesn't hold up
        if len(px) >= 10:
            fx, fy, fr, f_rim = _refine(px, py, cx, cy, r, kind)
            if f_rim < max(10, int(MIN_RIM_FRAC * 2 * np.pi * fr)):
                # No rim found from the coarse position, which can be off by a good part of a radius when
                # little of the ball shows. Try the positions around it, keep the one with the most real
                # edge on its rim, and fit again from there.
                g = np.arange(-RIM_SEARCH, RIM_SEARCH + 1, 4.0)
                gx, gy = [a.ravel() for a in np.meshgrid(cx + g, cy + g)]
                gr = _radius(kind, gy)
                gcol, gempty = _fill(gx, gy, gr, ball)
                step = 1 + (len(px) - 1) // RIM_SCORE_PTS
                sx, sy = px[::step], py[::step]
                near = (np.abs(np.hypot(sx[None, :] - gx[:, None], sy[None, :] - gy[:, None]) - gr[:, None]) < 2.5).sum(1)
                near[(gcol < 2) | (gempty > MAX_EMPTY_FRAC * (gcol + gempty))] = 0
                bi = int(np.argmax(near))
                fx, fy, fr, f_rim = _refine(px, py, gx[bi], gy[bi], gr[bi], kind)
            if f_rim >= max(10, int(MIN_RIM_FRAC * 2 * np.pi * fr)):
                tries.insert(0, (fx, fy, fr, f_rim))
        for cx, cy, r, on_rim in tries:
            ccol, cempty = _fill(np.array([cx]), np.array([cy]), np.array([r]), ball)
            if ccol[0] >= 2 and cempty[0] <= MAX_EMPTY_FRAC * (ccol[0] + cempty[0]):
                found.append((cx, cy, r, on_rim))
                break
        # rub this ball out so the next round finds another one (or nothing)
        centre = (int(round((cx + 0.5) / COARSE - 0.5)), int(round((cy + 0.5) / COARSE - 0.5)))
        cv2.circle(col, centre, int(np.ceil(1.1 * r / COARSE)), 0, -1)
        cv2.circle(known, centre, int(np.ceil(1.1 * r / COARSE)), 0, -1)
        keep = np.hypot(px - cx, py - cy) > r * 1.08
        px, py = px[keep], py[keep]
    return found


def _detect(masks):
    """Each colour is searched as a whole, so a ball cut in two by the intake axle band (two blobs)
    still becomes ONE circle."""
    dets = []
    valid = _state['valid_mask']
    for ci, c in enumerate(COLORS):
        kind = 'pollen' if c == 'yellow' else 'nectar'
        m = masks[c]
        r0 = 0.5 * _expected_diam_full(kind, 0) / SCALE
        min_area = MIN_BLOB_FRAC * np.pi * r0 ** 2
        if cv2.countNonZero(m) < min_area:             # this colour is not in view: skip the slow part
            continue
        n, lab, stats, _ = cv2.connectedComponentsWithStats(m)
        keep = np.zeros(n, bool)
        keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= min_area
        if not keep.any():
            continue
        ball = keep[lab]
        cs, _ = cv2.findContours(ball.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cont = np.vstack([cc[:, 0, :] for cc in cs])
        edge = cont[valid[cont[:, 1], cont[:, 0]]]
        for (cx, cy, r, score) in _find_balls(ball, edge, kind):
            dets.append({'color': ci, 'u': cx * SCALE, 'v': cy * SCALE, 'r': r * SCALE, 'score': score})
    return dets


def _update_tracks(dets, hint):
    tracks = _state['tracks']
    # predict
    for t in tracks:
        t['pu'] = t['u'] + t['du']; t['pv'] = t['v'] + t['dv']
    # greedy association, same colour only, nearest first
    pairs = []
    for ti, t in enumerate(tracks):
        for di, d in enumerate(dets):
            if d['color'] != t['color']:
                continue
            dist = np.hypot(d['u'] - t['pu'], d['v'] - t['pv'])
            if dist <= MATCH_GATE_FRAC * 2 * max(t['r'], d['r']):
                pairs.append((dist, ti, di))
    pairs.sort()
    used_t, used_d = set(), set()
    for dist, ti, di in pairs:
        if ti in used_t or di in used_d:
            continue
        used_t.add(ti); used_d.add(di)
        t, d = tracks[ti], dets[di]
        du, dv = d['u'] - t['u'], d['v'] - t['v']
        t['du'] = 0.6 * t['du'] + 0.4 * du; t['dv'] = 0.6 * t['dv'] + 0.4 * dv
        t['dv_obs'] = t['dv']                          # last velocity actually measured
        t['u'], t['v'], t['r'] = d['u'], d['v'], 0.7 * t['r'] + 0.3 * d['r']
        t['missed'] = 0; t['age'] += 1
    for ti, t in enumerate(tracks):
        if ti not in used_t:
            t['missed'] += 1
            t['u'], t['v'] = t['pu'], t['pv']        # coast through short occlusions
            t['du'] *= 0.7; t['dv'] *= 0.7
    for di, d in enumerate(dets):
        if di in used_d:
            continue
        s = _s_of_row(d['v'])
        # 1) continuation of a track lost a moment ago? -> inherit its side (the crossing logic then
        #    counts it if it went past the gate while unseen, and never counts it twice)
        side, best = None, None
        for g in _state['grave']:
            if g['color'] != d['color'] or _state['frame'] - g['frame'] > GRAVE_FRAMES:
                continue
            dist = np.hypot(g['u'] - d['u'], g['v'] - d['v'])
            if dist < 1.6 * d['r'] * 2 and (best is None or dist < best[0]):
                best = (dist, g)
        if best is not None:
            side = best[1]['side']
            _state['grave'].remove(best[1])
        elif GATE_ROW + GATE_HYST < s < LATE_BIRTH_FAR_S:
            side = 0                                   # undecided: first seen just past the gate
        elif EARLY_BIRTH_NEAR_S < s < GATE_ROW - GATE_HYST and hint == -1:
            side = 0                                   # undecided: first seen in front while reversing
        else:
            side = -1 if s < GATE_ROW else 1
        tracks.append({'id': _state['next_id'], 'color': d['color'], 'u': d['u'], 'v': d['v'],
                       'du': 0.0, 'dv': 0.0, 'r': d['r'], 'missed': 0, 'age': 1, 'side': side,
                       'birth_s': s})
        _state['next_id'] += 1
    # gate crossings (only on frames where the ball was actually seen)
    for t in tracks:
        if t['missed'] > 0 or t['age'] < MIN_AGE_TO_COUNT:
            continue
        s = _s_of_row(t['v'])
        if t['side'] == 0:                             # resolve undecided tracks by direction
            moved = s - t['birth_s']
            if abs(moved) < DECIDE_MOVE_PX:
                continue
            if t['birth_s'] > GATE_ROW:                # seen first past the gate
                t['side'] = -1 if (moved > 0 and hint != -1) else 1
            else:                                      # seen first in front, while reversing
                t['side'] = 1 if (moved < 0 and hint == -1) else -1
        new = t['side']
        if s > GATE_ROW + GATE_HYST: new = 1
        elif s < GATE_ROW - GATE_HYST: new = -1
        if new != t['side']:
            c = t['color']
            if new == 1:
                _state['cin'][c] += 1; ev = 1
            else:
                _state['cout'][c] += 1; ev = -1
            if hint != 0 and ev != hint:
                _state['wrong_way'] += 1
            _state['last_dir'], _state['last_color'] = ev, c
            _state['last_frame'], _state['last_hint'] = _state['frame'], hint
            t['side'] = new
    alive = []
    for t in tracks:
        if t['missed'] <= MAX_MISSED:
            alive.append(t)
            continue
        # lost at the gate while moving through it: wall-hugging balls vanish behind the outer
        # wheels exactly there. Trust it only if the intake direction agrees.
        dv_obs = t.get('dv_obs', 0.0)
        s_t = _s_of_row(t['v']); ds = dv_obs if FRONT_AT_TOP else -dv_obs
        near = abs(s_t - GATE_ROW) < GATE_HYST + LOST_AT_GATE_PX
        if near and t['age'] >= MIN_AGE_TO_COUNT:
            c = t['color']
            if t['side'] == 1 and ds < -0.5 and hint == -1:
                _state['cout'][c] += 1; t['side'] = -1
                _state['last_dir'], _state['last_color'] = -1, c
                _state['last_frame'], _state['last_hint'] = _state['frame'], hint
            elif t['side'] == -1 and ds > 0.5 and hint == 1:
                _state['cin'][c] += 1; t['side'] = 1
                _state['last_dir'], _state['last_color'] = 1, c
                _state['last_frame'], _state['last_hint'] = _state['frame'], hint
        if t['side'] != 0:
            _state['grave'].append({'color': t['color'], 'u': t['u'], 'v': t['v'],
                                    'side': t['side'], 'frame': _state['frame']})
    _state['tracks'] = alive
    _state['grave'] = [g for g in _state['grave'] if _state['frame'] - g['frame'] <= GRAVE_FRAMES]


def _draw(img, dets):
    gv = GATE_ROW if FRONT_AT_TOP else FULL_H - GATE_ROW
    for off, th in [(-GATE_HYST, 1), (0, 2), (GATE_HYST, 1)]:
        cv2.line(img, (0, int(gv + off)), (FULL_W, int(gv + off)), (0, 255, 0), th)
    cv2.polylines(img, _occluder_polys_px(1), True, (255, 255, 255), 1)
    for d in dets:
        cv2.circle(img, (int(d['u']), int(d['v'])), int(d['r']), DRAW_BGR[COLORS[d['color']]], 2)
    for t in _state['tracks']:
        if t['missed'] == 0:
            cv2.putText(img, str(t['id']), (int(t['u']) - 8, int(t['v']) + 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    c_in, c_out = _state['cin'], _state['cout']
    txt = 'IN Y%d R%d B%d  OUT Y%d R%d B%d' % (c_in[0], c_in[1], c_in[2], c_out[0], c_out[1], c_out[2])
    cv2.putText(img, txt, (8, FULL_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
    cv2.putText(img, txt, (8, FULL_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)


def runPipeline(image, llrobot):
    t0 = time.time()
    st = _state
    st['frame'] += 1
    if st['occ_mask'] is None:
        _build_masks()
    hint = int(round(llrobot[0])) if llrobot is not None and len(llrobot) > 0 else 0
    token = llrobot[1] if llrobot is not None and len(llrobot) > 1 else 0
    draw = not (llrobot is not None and len(llrobot) > 2 and llrobot[2] > 0.5)
    if st['reset_token'] is None:
        st['reset_token'] = token
    elif token != st['reset_token']:
        st['reset_token'] = token
        st['cin'] = [0, 0, 0]; st['cout'] = [0, 0, 0]; st['wrong_way'] = 0
        st['last_dir'] = st['last_color'] = st['last_frame'] = st['last_hint'] = 0

    small = cv2.resize(image, (W, H), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    _frame_masks(hsv)
    masks = _color_masks(hsv)
    dets = _detect(masks)
    _update_tracks(dets, hint)

    vis = [0, 0, 0]
    in_band = 0
    for t in st['tracks']:
        if t['missed'] == 0:
            vis[t['color']] += 1
            if abs(_s_of_row(t['v']) - GATE_ROW) <= GATE_HYST:
                in_band += 1
    if draw:
        _draw(image, dets)
    ms = (time.time() - t0) * 1000.0
    out = [float(st['frame']),
           st['cin'][0], st['cout'][0], st['cin'][1], st['cout'][1], st['cin'][2], st['cout'][2],
           vis[0], vis[1], vis[2], in_band,
           st['last_dir'], st['last_color'], st['last_frame'], ms,
           float(st['reset_token'] if st['reset_token'] is not None else 0), st['last_hint'],
           st['wrong_way']]
    # No contour is returned: the robot reads llpython only, and the Limelight would draw its own
    # box around one blob on top of the overlay.
    return np.array([[]]), image, [float(x) for x in out]
