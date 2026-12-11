#!/usr/bin/env python3
"""
turret_tracker.py — the whole tracking program (single file).

Hardware: two positional servos on an Arduino Uno (see turret_servo.ino).

Servo conventions (as wired and measured on this rig):
  P<deg>  pan  : increasing P turns the camera RIGHT (verify with --pan-sign)
  T<deg>  tilt : 0 = maximum DOWN, larger = UP
  L1 / L0 : laser on / off

Aim system:
  1. If the tracked box is clipped by an edge (top / left / right — the bottom
     is deliberately ignored, a table camera always crops feet), step toward
     that edge to reveal more of the target.
       * if the smoothed box area GROWS, keep going;
       * if it SHRINKS, step back a little and reverse that axis.
  2. If the box is fully inside the frame, apply a proportional correction
     toward the centre (deadband = no command, servos hold).
  3. No target -> laser off, servos hold their last aim.

Modes:
  --model face    scrfd_10g face boxes (Hailo)
  --model person  yolov6n person boxes (proven fallback)

Run (on the Pi):
  source ~/hailo-rpi5-examples/setup_env.sh
  python ~/turret_tracker.py --model person --pan-sign 1 --tilt-sign 1
"""
import argparse
import os
import threading
import time
from pathlib import Path

os.environ.setdefault("HAILO_ENV_FILE",
                      str(Path("~/hailo-rpi5-examples/.env").expanduser()))
os.chdir(os.path.expanduser("~/hailo-rpi5-examples"))

import serial  # noqa: E402
import gi  # noqa: E402

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402

import hailo  # noqa: E402
from hailo_apps.hailo_app_python.core.common.core import (  # noqa: E402
    get_default_parser, get_resource_path)
from hailo_apps.hailo_app_python.core.common.defines import (  # noqa: E402
    RESOURCES_JSON_DIR_NAME, RESOURCES_MODELS_DIR_NAME, RESOURCES_SO_DIR_NAME,
    SIMPLE_DETECTION_POSTPROCESS_FUNCTION)
from hailo_apps.hailo_app_python.core.common.installation_utils import (  # noqa: E402
    detect_hailo_arch)
from hailo_apps.hailo_app_python.core.gstreamer.gstreamer_app import (  # noqa: E402
    GStreamerApp, app_callback_class)
from hailo_apps.hailo_app_python.core.gstreamer.gstreamer_helper_pipelines import (  # noqa: E402
    SOURCE_PIPELINE, INFERENCE_PIPELINE, INFERENCE_PIPELINE_WRAPPER,
    USER_CALLBACK_PIPELINE, DISPLAY_PIPELINE)

# ---------------------------------------------------------------- tunables --
DEADBAND_PX = 30          # centre deadband (servos hold inside this)
PAN_GAIN = 0.25           # per-frame centring gain
TILT_GAIN = 0.25
TILT_STEP_DEG = 2         # max degrees per tilt centring correction
AREA_HYSTERESIS = 5e-4    # min smoothed-area delta that counts as real
EDGE_TOUCH = 0.02         # box within 2 % of an edge = clipped by the FOV
CLIP_STEP = 2             # degrees per area-exploration step
SETTLE_FRAMES = 3         # frames to wait after reversing (let area settle)

PAN_MIN_A, PAN_MAX_A = 0, 165      # servo absolute range (0 = max right)
TILT_MIN_A, TILT_MAX_A = 0, 178    # servo absolute range (0 = max down)
PAN_CENTER_A = 70                  # start-up mid-range (no home concept)
TILT_LEVEL_A = 45                  # start-up mid-range (no home concept)

SCORE_THR = 0.55
MIN_BOX_H = 0.15          # person mode: reject tiny "person" noise boxes
STABLE_FRAMES = 3         # person mode: consecutive consistent detections

FRAME_W, FRAME_H = 640, 640
FOV_H_DEG = 62.0
FOV_V_DEG = 43.0

# model -> (hef, post-processing .so, post-processing function, label)
# (env overrides let us probe alternative face post-processors without editing)
_FACE_SO = os.environ.get("TURRET_FACE_SO", "libscrfd.so")
_FACE_FUNC = os.environ.get("TURRET_FACE_FUNC", "scrfd_10g_letterbox")
_FACE_JSON = os.environ.get("TURRET_FACE_JSON", "scrfd.json")

MODELS = {
    "face": (
        "scrfd_10g.hef",
        _FACE_SO,
        _FACE_FUNC,
        "face",
    ),
    "person": (
        "yolov6n.hef",
        "libyolo_hailortpp_postprocess.so",
        SIMPLE_DETECTION_POSTPROCESS_FUNCTION,
        "person",
    ),
}

state = {
    "link": None,
    "args": None,
    "pan": PAN_CENTER_A,
    "tilt": TILT_LEVEL_A,
    "lost": 0,
    "last_print": 0.0,
    "cand_frames": 0,
    "cand_pos": None,
    "smooth_area": None,
    "area_before_move": None,
    "pending_axis": None,
    "last_delta": {"pan": 0, "tilt": 0},
    "explore": {"pan": 1, "tilt": 1},
    "cooldown": {"pan": 0, "tilt": 0},
    "wait": {"pan": 0, "tilt": 0},
}


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class SerialLink:
    """Serial command link to the Arduino (positional firmware)."""

    def __init__(self, port, baud=115200):
        self.ser = serial.Serial(port, baud, timeout=1.5)
        self.lock = threading.Lock()

    def send(self, line):
        with self.lock:
            self.ser.write((line + "\n").encode())

    def heartbeat(self):
        # Keeps the port reference alive; no periodic command is needed and
        # silence avoids fighting the tracker for the serial line.
        while True:
            time.sleep(5)


class UD(app_callback_class):
    pass


def _apply(axis, delta):
    """Move one axis by delta degrees, clamped, and send it."""
    st = state
    link = st["link"]
    if axis == "pan":
        lo, hi = PAN_MIN_A, PAN_MAX_A
    else:
        lo, hi = TILT_MIN_A, TILT_MAX_A
    new = int(round(clamp(st[axis] + delta, lo, hi)))
    old = st[axis]
    if new == old:
        return 0                      # already at the limit
    st[axis] = new
    if link:
        link.send(("P" if axis == "pan" else "T") + str(new))
    return new - old                  # actually applied delta


def _explore(axis, edge_delta):
    """Area exploration: apply edge_delta, undo + reverse if area shrinks."""
    st = state
    if st["cooldown"][axis] > 0:
        st["cooldown"][axis] -= 1
        return

    if st["pending_axis"] == axis and st["area_before_move"] is not None:
        if st["wait"][axis] > 0:
            st["wait"][axis] -= 1
            return
        if st["area_before_move"] - st["smooth_area"] > AREA_HYSTERESIS:
            _apply(axis, -st["last_delta"][axis])   # step back a little
            st["explore"][axis] *= -1               # reverse this axis
            st["cooldown"][axis] = SETTLE_FRAMES
            print(f"[aim] {axis} area shrank — stepped back and reversed",
                  flush=True)
            st["pending_axis"] = None
            st["area_before_move"] = None
            return

    moved = _apply(axis, edge_delta * st["explore"][axis])
    if moved == 0:
        st["explore"][axis] *= -1     # hit a limit: try the other way
        return
    st["last_delta"][axis] = moved

    st["pending_axis"] = axis
    st["area_before_move"] = st["smooth_area"]
    st["wait"][axis] = 2


def app_callback(pad, info, user_data):
    st = state
    a = st["args"]
    ud = user_data
    ud.increment()
    frame_id = ud.get_count()
    link = st["link"]

    buffer = info.get_buffer()
    if buffer is None:
        return Gst.PadProbeReturn.OK

    wanted = MODELS[a.model][3]
    best = None                      # (area, score, cx, cy, top, left, right)
    roi = hailo.get_roi_from_buffer(buffer)
    for det in roi.get_objects_typed(hailo.HAILO_DETECTION):
        if det.get_label() != wanted:
            continue
        score = det.get_confidence()
        if score < a.score:
            continue
        bb = det.get_bbox()
        ymin, xmin, ymax, xmax = bb.ymin(), bb.xmin(), bb.ymax(), bb.xmax()
        if a.model == "person" and (ymax - ymin) < MIN_BOX_H:
            continue
        if a.model == "person":
            h = ymax - ymin
            w = xmax - xmin
            if h < 0.75 * w:
                continue               # wide flat boxes are furniture, not people
        area = max(0.0, xmax - xmin) * max(0.0, ymax - ymin)
        if a.model == "face" and area < 0.004:
            continue                   # specks / false positives
        cx0 = (xmin + xmax) / 2.0
        cy0 = (ymin + ymax) / 2.0
        if not (-0.05 <= cx0 <= 1.05 and -0.05 <= cy0 <= 1.05):
            continue                   # box centre outside the frame
        if best is not None and area <= best[0]:
            continue
        best = (
            area,
            score,
            (xmin + xmax) / 2.0,
            (ymin + ymax) / 2.0,
            ymin <= EDGE_TOUCH,
            xmin <= EDGE_TOUCH,
            xmax >= 1.0 - EDGE_TOUCH,
        )

    # ---- persistence filter: trust stable detections ----------------------
    if best is not None:
        cx, cy = best[2], best[3]
        if st["cand_pos"] is not None:
            dist = ((cx - st["cand_pos"][0]) ** 2
                    + (cy - st["cand_pos"][1]) ** 2) ** 0.5
            st["cand_frames"] = (min(st["cand_frames"] + 1, 99)
                                 if dist < 0.12 else 1)
        else:
            st["cand_frames"] = 1
        st["cand_pos"] = (cx, cy)
        if st["cand_frames"] < STABLE_FRAMES:
            best = None
    else:
        st["cand_frames"] = max(0, st["cand_frames"] - 1)
        if st["cand_frames"] == 0:
            st["cand_pos"] = None

    if best is None:
        st["lost"] += 1
        if st["lost"] == 10 and link:
            link.send("L0")
            print("[track] LOST — laser off; servos hold their last aim",
                  flush=True)
        return Gst.PadProbeReturn.OK
    st["lost"] = 0

    area, score, cx, cy, top_t, left_t, right_t = best
    dx = (cx - 0.5) * FRAME_W
    dy = (cy - 0.5) * FRAME_H

    if st["smooth_area"] is None:
        st["smooth_area"] = area
    st["smooth_area"] = 0.6 * st["smooth_area"] + 0.4 * area

    # ---- 1) area exploration at any clipped edge --------------------------
    clipped = top_t or left_t or right_t
    if clipped and not a.no_explore:
        if top_t:
            # top clipped -> tilt up
            _explore("tilt", a.tilt_sign * CLIP_STEP)
        else:
            # left clipped -> turn left; right clipped -> turn right
            edge = -1 if left_t else 1
            _explore("pan", edge * a.pan_sign * CLIP_STEP)
    else:
        st["pending_axis"] = None
        st["area_before_move"] = None

        # ---- 2) proportional centring inside the frame --------------------
        if link and not a.no_pan and abs(dx) > DEADBAND_PX:
            err_deg = dx / FRAME_W * FOV_H_DEG
            _apply("pan", a.pan_sign * err_deg * PAN_GAIN)

        if link and abs(dy) > DEADBAND_PX:
            err_deg = dy / FRAME_H * FOV_V_DEG
            step = min(TILT_STEP_DEG, abs(err_deg) * TILT_GAIN)
            # dy > 0 = target below centre -> tilt down
            _apply("tilt", -a.tilt_sign * (1 if dy > 0 else -1) * step)

    if link:
        link.send("L1")               # locked -> laser on

    now = time.time()
    if now - st["last_print"] > 1.0:
        st["last_print"] = now
        print(f"[{frame_id}] {a.model} {score:.2f} cx={cx:.2f} cy={cy:.2f} "
              f"dx={dx:.0f} dy={dy:.0f} pan={st['pan']} tilt={st['tilt']}",
              flush=True)
    return Gst.PadProbeReturn.OK


class TurretTrackerApp(GStreamerApp):
    """Hailo detection pipeline, native 640×640 display."""

    def __init__(self, parser, user_data):
        super().__init__(parser, user_data)
        self.video_width = FRAME_W
        self.video_height = FRAME_H
        self.batch_size = 2

        model = state["args"].model
        hef, so, func, _label = MODELS[model]

        self.hef_path = self.options_menu.hef_path or get_resource_path(
            pipeline_name=None,
            resource_type=RESOURCES_MODELS_DIR_NAME,
            model=hef)
        if self.options_menu.arch:
            self.arch = self.options_menu.arch
        else:
            self.arch = detect_hailo_arch()
            if self.arch is None:
                raise ValueError("no Hailo architecture detected")

        self.post_process_so = (
            so if os.path.isabs(so) else
            get_resource_path(
                pipeline_name=None,
                resource_type=RESOURCES_SO_DIR_NAME,
                model=so))
        self.post_function_name = func

        if model == "person":
            self.labels_json = None
            self.thresholds_str = (
                "nms-score-threshold=0.3 "
                "nms-iou-threshold=0.45 "
                "output-format-type=HAILO_FORMAT_TYPE_FLOAT32")
        else:
            self.labels_json = (
                get_resource_path(
                    pipeline_name=None,
                    resource_type=RESOURCES_JSON_DIR_NAME,
                    model=_FACE_JSON)
                if _FACE_JSON else None)
            self.thresholds_str = (
                "output-format-type=HAILO_FORMAT_TYPE_FLOAT32")

        self.app_callback = app_callback
        self.create_pipeline()

    def get_pipeline_string(self):
        source = SOURCE_PIPELINE(
            video_source=self.video_source,
            video_width=self.video_width,
            video_height=self.video_height,
            frame_rate=self.frame_rate,
            sync=self.sync,
            no_webcam_compression=True)
        inference = INFERENCE_PIPELINE(
            hef_path=self.hef_path,
            post_process_so=self.post_process_so,
            post_function_name=self.post_function_name,
            batch_size=self.batch_size,
            config_json=self.labels_json,
            additional_params=self.thresholds_str)
        if state["args"].model == "face":
            # scrfd is a letterbox post-processor: the wrapper supplies the
            # letterbox crop metadata and scales boxes back to frame coords.
            inference = INFERENCE_PIPELINE_WRAPPER(inference)
        user_cb = USER_CALLBACK_PIPELINE()
        display = DISPLAY_PIPELINE(video_sink=self.video_sink,
                                   sync=self.sync, show_fps=self.show_fps)
        return f"{source} ! {inference} ! {user_cb} ! {display}"


def main():
    global SCORE_THR

    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--model", default="person", choices=("face", "person"))
    pre_args, _ = pre.parse_known_args()

    parser = get_default_parser()
    parser.set_defaults(input="rpi", arch=None, hef_path=None,
                        labels_json=None, title="Turret Eye")
    parser.add_argument("--model", default=pre_args.model,
                        choices=("face", "person"))
    parser.add_argument(
        "--serial",
        default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0")
    parser.add_argument("--no-serial", action="store_true")
    parser.add_argument("--no-pan", action="store_true",
                        help="tilt-only tracking (pan holds position)")
    parser.add_argument(
        "--pan-sign", type=int, default=1, choices=(1, -1),
        help="+1: increasing P turns the camera RIGHT; -1: increasing P "
             "turns it LEFT")
    parser.add_argument(
        "--tilt-sign", type=int, default=1, choices=(1, -1),
        help="+1: increasing T tilts the camera UP; -1: increasing T "
             "tilts it DOWN")
    parser.add_argument("--score", type=float, default=SCORE_THR)
    parser.add_argument("--no-explore", action="store_true",
                        help="disable edge exploration (stable demo: centre only)")
    parser.add_argument("--title", default="Turret Eye")

    a = parser.parse_args()
    state["args"] = a
    SCORE_THR = a.score

    if not a.no_serial:
        state["link"] = SerialLink(a.serial)
        threading.Thread(target=state["link"].heartbeat, daemon=True).start()
        # Opening the Uno's USB port pulses DTR and reboots it; wait for the
        # bootloader before sending the start pose, then repeat once.
        time.sleep(2.5)
        for _ in range(2):
            state["link"].send(f"P{state['pan']}")
            state["link"].send(f"T{state['tilt']}")
            time.sleep(0.25)
        print(f"[track] start pose P{state['pan']} T{state['tilt']}",
              flush=True)

    ud = UD()
    try:
        TurretTrackerApp(parser, ud).run()
    finally:
        if state["link"]:
            state["link"].send("L0")
            print("[track] shutdown — laser off; servos hold their last aim")


if __name__ == "__main__":
    main()
