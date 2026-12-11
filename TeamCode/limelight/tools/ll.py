"""Small helper for the Limelight local API. Usage: python3 ll.py <cmd> [args]"""
import json
import sys
import time
import urllib.request

import cv2
import numpy as np

HOST = "172.29.0.1"
API = "http://%s:5807" % HOST
STREAM = "http://%s:5800" % HOST


def get(path, timeout=5):
    with urllib.request.urlopen(API + path, timeout=timeout) as r:
        return r.read()


def post(path, body=b"", ctype="application/json", timeout=10):
    if isinstance(body, str):
        body = body.encode()
    req = urllib.request.Request(API + path, data=body, method="POST")
    req.add_header("Content-Type", ctype)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.status, r.read()


def results():
    return json.loads(get("/results"))


def pyout():
    return results().get("PythonOut", [])


def frames(n=1, timeout=8):
    """Read n JPEG frames from the MJPEG stream, decoded as BGR arrays."""
    out = []
    r = urllib.request.urlopen(STREAM + "/", timeout=timeout)
    buf = b""
    t0 = time.time()
    try:
        while len(out) < n and time.time() - t0 < timeout:
            buf += r.read(16384)
            while True:
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                if a < 0 or b < 0:
                    break
                jpg = buf[a:b + 2]
                buf = buf[b + 2:]
                img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    out.append(img)
                    if len(out) >= n:
                        break
    finally:
        r.close()
    return out


def grab(path, skip=2):
    f = frames(skip + 1)
    cv2.imwrite(path, f[-1])
    return f[-1]


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "grab":
        img = grab(sys.argv[2])
        print(img.shape)
    elif cmd == "py":
        print(pyout())
    elif cmd == "get":
        print(get(sys.argv[2]).decode()[:int(sys.argv[3]) if len(sys.argv) > 3 else 4000])
