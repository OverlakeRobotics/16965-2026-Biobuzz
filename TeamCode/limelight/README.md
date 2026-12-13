# Ball camera (Limelight 3A over the intake)

The camera counts the balls going in and out of the intake. The counting runs ON the camera, in a Python
script, so no ball is missed between robot loops. The robot side is `code/helpers/BallCounter`, which reads
the script's running totals.

Nothing in this folder is part of the robot app build. The camera keeps its own copy of the script, and it
can't be downloaded back, so this folder is the only source for it.

## What's here

- `ball_counter_snapscript.py`: the script in the camera's pipeline slot 0 (pipeline type "Python"). Its
  header lists what it sends (`llpython`) and reads (`llrobot`). `BallCounter` depends on those positions,
  so change both together.
- `pipeline0_settings.json`: slot 0's camera settings as read from the camera on 2026-12-09 (exposure 833,
  gain 18, red balance 1250, blue balance 1850, 640x480).
- `tools/`: for working on the script from a computer (Python 3 with `opencv-python` and `numpy`).
  - `ll.py`: the camera's API (read results, send inputs, grab a frame).
  - `record.py`: records the stream and the script's output to a folder.
  - `harness.py`: runs the script off the camera on saved frames.
  - `synth.py`, `sweep.py`, `seqtest.py`: test bench. Draws balls of known position onto the real frames in
    `tools/frames/` (behind the real axle and wheels) and checks what the script finds and counts.

## Putting the script on the camera

Plug the camera into a computer by USB. It is then at `172.29.0.1` (web UI on port 5801, stream on 5800).

```
cd TeamCode/limelight/tools
python3 seqtest.py        # should print "0 of 402 passes counted wrong"
curl -X POST -H "Content-Type: text/plain" --data-binary @../ball_counter_snapscript.py \
    "http://172.29.0.1:5807/upload-python?index=0"
python3 ll.py py          # the script's output; the first number (frame count) should keep going up
```

Don't change slots 4-7, the network settings or the firmware.

## Not tuned yet

Only POLLEN (yellow) has been tuned and tested on the robot. Still to do, each marked `TODO` or `(TUNE)` in
the script:

- RED and BLUE colour thresholds are untested defaults: no red or blue ball has been in front of the camera.
- The NECTAR ball size is an estimate scaled from pollen.
- `GATE_ROW`, the row where a ball counts as taken in, is not calibrated.
- No counting test has been run with the intake spinning.
