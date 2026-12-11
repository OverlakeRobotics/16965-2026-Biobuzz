"""Record the camera stream to a folder until a stop file appears or the time runs out.

  python3 record.py <outdir> <max_seconds>

Saves every frame while the picture is changing, and one frame every 2 s while it is still.
Also logs llpython (PythonOut) about 10 times a second to pyout.jsonl. Touch <outdir>/STOP to end.
"""
import json
import os
import sys
import threading
import time
import urllib.request

import cv2
import numpy as np

import ll

out_dir, max_s = sys.argv[1], float(sys.argv[2])
os.makedirs(out_dir, exist_ok=True)
stop_file = os.path.join(out_dir, "STOP")
t_start = time.time()
done = threading.Event()


def poll():
    with open(os.path.join(out_dir, "pyout.jsonl"), "a") as f:
        while not done.is_set():
            try:
                f.write(json.dumps({"t": round(time.time() - t_start, 3), "py": ll.pyout()}) + "\n")
                f.flush()
            except Exception as e:
                f.write(json.dumps({"t": round(time.time() - t_start, 3), "err": str(e)}) + "\n")
            time.sleep(0.1)


threading.Thread(target=poll, daemon=True).start()
saved, last_small, last_save_t, n = 0, None, 0.0, 0
while time.time() - t_start < max_s and not os.path.exists(stop_file):
    try:
        r = urllib.request.urlopen(ll.STREAM + "/", timeout=8)
        buf = b""
        while time.time() - t_start < max_s and not os.path.exists(stop_file):
            chunk = r.read(16384)
            if not chunk:
                break
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                if a < 0 or b < 0:
                    break
                jpg, buf = buf[a:b + 2], buf[b + 2:]
                img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if img is None:
                    continue
                n += 1
                t = time.time() - t_start
                small = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (80, 60),
                                   interpolation=cv2.INTER_AREA).astype(np.int16)
                # lighting flicker moves bright areas by ~15, a ball moving in or out by 100+
                moving = last_small is None or np.mean(np.abs(small - last_small) > 30) > 0.004
                if moving or t - last_save_t > 2.0:
                    with open(os.path.join(out_dir, "f_%07.2f.jpg" % t), "wb") as f:
                        f.write(jpg)
                    saved += 1
                    last_small, last_save_t = small, t
        r.close()
    except Exception as e:
        print("stream error, reconnecting:", e, flush=True)
        time.sleep(0.5)
done.set()
print("recorded %d of %d frames in %.0f s to %s" % (saved, n, time.time() - t_start, out_dir), flush=True)
