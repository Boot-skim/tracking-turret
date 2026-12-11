# Turret Eye — person/face tracking camera turret

A two-axis camera turret that finds a person (or a face), keeps them in frame, and
tries to make them as large as possible. The vision runs on a **Raspberry Pi 5 +
Hailo-8**; an **Arduino Uno + PCA9685** drives two **MG90S** servos over a plain-text
serial protocol.

Built as a capstone project. The final system is deliberately small: **one Python
file** for the tracker and **one Arduino sketch** for the firmware.

> **Demo video:** not in this repo yet. The raw footage shows classmates in the
> background, so a censored cut is pending. See [`media/README.md`](media/README.md).

---

## What it does

- Captures a **640×640** frame from the Pi camera.
- Runs a Hailo detector and picks the best target box.
- **Aims** with two rules:
  1. If the box is clipped by the **top, left or right** edge, step that way. If
     the box area grows, keep going; if it shrinks, step back and reverse.
  2. Otherwise, correct proportionally toward the centre, with a **30 px
     deadband** so the servos hold still instead of twitching.
- Lights a laser when locked (`L1`), turns it off when the target is lost (`L0`).
- **No homing.** Axes hold their last commanded angle forever. The start pose
  `P70 T45` is just an initial guess after boot.

Two detector modes:

| Mode | Model | Typical rate | Use |
|---|---|---|---|
| `person` (default) | YOLOv6n | ~20 fps | Reliable live demo |
| `face` | SCRFD-10G | ~1–2 fps | Face-specific tracking |

---

## Parts list

| Part | Qty | Role |
|---|---|---|
| Raspberry Pi 5 | 1 | Runs the camera pipeline and detector |
| Hailo-8 accelerator (M.2 / AI HAT) | 1 | Neural-network inference |
| Raspberry Pi Camera Module (IMX219) | 1 | 640×640 video |
| Arduino Uno (CH340 clone used here) | 1 | Real-time servo control + serial |
| PCA9685 16-channel PWM driver | 1 | 50 Hz servo pulses over I²C |
| MG90S micro servo | 2 | Pan and tilt axes |
| 5–6 V servo supply + bulk capacitor | 1 | Keeps servo current off the logic rail |
| 650 nm laser module | 1 | Aim indicator (optional) |
| 3D-printed MG90S turret bracket | 1 | Pan/tilt mechanism |
| USB-C PD supply (Pi), USB A–B cable (Arduino) | 1 each | Power + serial |

The printed parts, SCAD source and STLs are in [`code/mechanical/`](code/mechanical/).
The original kit is Printables model **3009713** ("MG90s Servo Turret").

### Wiring

| Signal | Connection |
|---|---|
| PCA9685 SDA / SCL | Arduino **A4 / A5**, 5 V, GND |
| Pan servo | PCA9685 **CH0** |
| Tilt servo | PCA9685 **CH1** |
| Laser | Arduino **D4** (through a transistor if the module draws >20 mA) |
| Pan/tilt pots (manual mode) | **A2 / A3** |
| Servo power | Separate **5–6 V** rail, **common ground** with the Arduino |

---

## How it works

```
Pi camera 640×640
      │
      ▼
Hailo detector (YOLOv6n person / SCRFD face)
      │  boxes + confidence
      ▼
Target filter
  score ≥ 0.55 · largest area · min area · aspect/height checks
  3-frame persistence · centre must be inside the frame
      │
      ▼
Aim controller
  1) clipped edge → 2° exploration step, keep if area grows, undo + reverse if not
  2) otherwise    → proportional centring, 30 px deadband
      │
      ▼
Serial 115200:  P<deg>  T<deg>  L1/L0
      │
      ▼
Arduino → PCA9685 → servos
```

### Serial protocol

| Command | Meaning |
|---|---|
| `P<deg>` | Pan absolute angle, `0..165` |
| `T<deg>` | Tilt absolute angle, `0..178` |
| `L1` / `L0` | Laser on / off |
| `A` | Telemetry: `A<tilt>,<pan>,AUTO` or `MAN` |
| `J` / `M` | Manual pot mode on / off (debug) |

The firmware slews toward the target angle in 2° steps every 15 ms (~130°/s) so
the servos do not slam.

### Direction signs

Servo direction depends on how the horns are mounted. This build runs with:

```
--pan-sign 1 --tilt-sign 1
```

If your turret turns **away** from the target, flip the relevant sign. The
tracker takes the signs as arguments, so this is a one-flag fix, not a rewire.

---

## Setup

### 1. Mechanical

Print the three STLs in `code/mechanical/stl/` (or use the Printables kit),
mount the two MG90S servos, and fit the camera to the tilt bracket.

### 2. Arduino

1. Install the **Adafruit PWM Servo Driver** library.
2. Open `code/firmware/turret_servo/turret_servo.ino`.
3. Select **Arduino Uno** and upload.
4. The firmware opens serial at **115200** baud and starts with all channels off
   (pulse-free). The first `P`/`T` command sets the pose.

### 3. Raspberry Pi

The tracker expects the [Hailo RPi examples](https://github.com/hailo-ai/hailo-rpi5-examples)
environment.

```bash
# on the Pi
git clone https://github.com/hailo-ai/hailo-rpi5-examples.git ~/hailo-rpi5-examples
cd ~/hailo-rpi5-examples && ./install.sh
source setup_env.sh

# copy the project files
cp code/turret_tracker.py ~/turret_tracker.py
cp code/scripts/*.sh ~/
chmod +x ~/*.sh
```

The launcher scripts assume the tracker is at `~/turret_tracker.py` and the Hailo
environment is at `~/hailo-rpi5-examples`.

### 4. Run

```bash
~/START_TURRET.sh          # start tracking + camera window
~/STOP_TURRET.sh           # stop
tail -5 /tmp/turret_live.log
```

`START_TURRET.sh` frees any zombie processes holding the camera/Hailo device,
then relaunches. The window title is **Turret Eye**.

### 5. Face mode (optional)

Face mode needs the SCRFD model and post-process library:

- `scrfd_10g.hef`
- `resources/json/scrfd.json`
- a matching `libscrfd` post-process `.so` (this build rebuilt it from the
  hailo-apps C++ source after an ABI mismatch)

Then:

```bash
python ~/turret_tracker.py --model face --pan-sign 1 --tilt-sign 1
```

Person mode is the recommended demo path because it runs roughly ten times faster.

---

## Repository layout

```
code/
  turret_tracker.py                 # the whole tracker
  firmware/turret_servo/            # final Arduino firmware (PCA9685, 115200)
  scripts/                          # start / stop / restart / launcher
  arduino/mg90s_stock_demo/         # stock kit demo (NOT the final firmware)
  mechanical/                       # SCAD source + printable STLs
media/
  turret_layout.svg
  board_diagram.html
  Turret_Eye_Presentation.pptx
```

---

## What went wrong (and what changed)

1. **Continuous-rotation pan servo could not hold an angle.**
   The first design used a continuous pan servo; it could only spin, not point.
   Switched both axes to positional MG90S servos and absolute `P`/`T` commands.
   This removed a whole class of control bugs.

2. **Pan feedback was reversed.**
   The tracker steered away from the subject. Direction was measured with two
   stills 30° apart and a fixed ceiling landmark; the sign flag was flipped.
   Lesson: never trust "left" and "right" labels — measure them.

3. **The person detector kept locking onto the table.**
   Wide, flat furniture boxes looked like people. Added an aspect-ratio filter
   (`height ≥ 0.75 × width`) plus a minimum box height, so only upright boxes
   count.

4. **Face post-processor would not load.**
   The prebuilt `libscrfd.so` did not match the installed Hailo ABI. Rebuilt it
   from the hailo-apps C++ source and installed it alongside the model.

5. **Face mode was too slow for a live demo (~1–2 fps).**
   Kept person mode as the default fallback; face mode remains available when
   the face is the point of the shot.

6. **The aim overshot and hunted.**
   Halved the centring gains (`0.5 → 0.25`) and the tilt step cap (`4° → 2°`).
   The turret now settles instead of swinging past the subject.

7. **Crashed Hailo processes held the devices.**
   Zombies kept `/dev/hailo0`, `/dev/video*` and `/dev/ttyUSB0` open, so the next
   start failed. The restart script now frees those devices by PID before
   launching.

8. **The Arduino rebooted every time serial opened.**
   Opening the USB port pulses DTR. The tracker waits 2.5 s for the bootloader,
   then sends the start pose twice.

9. **The generated deck was rejected by Keynote.**
   `python-pptx` wrote speaker notes without a `notesMasterIdLst` reference.
   PowerPoint tolerated it; Keynote called the file invalid. The generator now
   injects the missing reference before saving.

---

## Limits and next steps

- Pan travel is **0–165°**, not 360°. The original slip-ring concept was dropped
  for reliability; a full-rotation version would need a slip ring or a rotary
  connector.
- Face mode is slow compared with person mode.
- No automated tests for the coordinate/angle math yet.
- The demo video is withheld until the bystanders are censored.

---

## Acknowledgements

- [Hailo RPi5 examples](https://github.com/hailo-ai/hailo-rpi5-examples) — camera
  pipeline, HEF runtime and post-process examples.
- Adafruit PWM Servo Driver library.
- "MG90s Servo Turret" printable model (Printables **3009713**) for the bracket.
