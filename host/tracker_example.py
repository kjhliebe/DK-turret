#!/usr/bin/env python3
"""esp32-vision-turret — host-side tracker example.

Grabs a video stream (USB webcam, or the ESP32-CAM MJPEG stream), finds the
target centre in the frame, and streams pan/tilt angles to the firmware over
UDP in the "PAN,TILT" format the turret understands.

Two detection modes:

    color : HSV colour blob (default — quick to try, no model needed)
    yolo  : YOLOv8 ONNX model through cv2.dnn (class-agnostic, largest box)

Examples:

    # colour tracking from a USB webcam, turret at 192.168.0.42
    python tracker_example.py --source 0 --host 192.168.0.42

    # ESP32-CAM MJPEG stream + YOLO person/object detection
    python tracker_example.py --source http://192.168.0.50/stream \
        --mode yolo --yolo-model yolov8n.onnx

    # tune the colour range by eye (prints HSV under the cursor)
    python tracker_example.py --source 0 --pick-hsv

License: MIT
"""

from __future__ import annotations

import argparse
import math
import socket
import sys
import time

import cv2
import numpy as np

PAN_MIN, PAN_MAX = 0.0, 180.0
TILT_MIN, TILT_MAX = 30.0, 150.0
PAN_CENTER, TILT_CENTER = 90.0, 90.0


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def parse_hsv(text: str) -> tuple[np.ndarray, np.ndarray]:
    """'30,80,60,90,255,255' -> (lower, upper) HSV arrays."""
    parts = [int(p) for p in text.replace(" ", "").split(",")]
    if len(parts) != 6:
        raise argparse.ArgumentTypeError("expected H,S,V,H,S,V (6 numbers)")
    lower = np.array(parts[:3], dtype=np.uint8)
    upper = np.array(parts[3:], dtype=np.uint8)
    return lower, upper


class TurretLink:
    """Fire-and-forget UDP sender for 'PAN,TILT' lines."""

    def __init__(self, host: str, port: int, rate_hz: float = 20.0) -> None:
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.min_interval = 1.0 / rate_hz if rate_hz > 0 else 0.0
        self._last = 0.0
        self._last_payload = ""

    def send(self, pan: float, tilt: float, force: bool = False) -> bool:
        now = time.monotonic()
        if not force and now - self._last < self.min_interval:
            return False
        payload = f"P{pan:.0f},T{tilt:.0f}"
        if not force and payload == self._last_payload:
            return False
        self.sock.sendto(payload.encode("ascii"), self.addr)
        self._last = now
        self._last_payload = payload
        return True

    def send_raw(self, line: str) -> None:
        """Send an arbitrary command (used for LOCK)."""
        self.sock.sendto(line.encode("ascii"), self.addr)


# ---------------------------------------------------------------------------
# Detectors — each returns (cx, cy) in pixels, or None
# ---------------------------------------------------------------------------
class ColorDetector:
    def __init__(self, lower: np.ndarray, upper: np.ndarray, min_area: int = 800) -> None:
        self.lower = lower
        self.upper = upper
        self.min_area = min_area

    def __call__(self, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        biggest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(biggest) < self.min_area:
            return None
        m = cv2.moments(biggest)
        if m["m00"] == 0:
            return None
        return m["m10"] / m["m00"], m["m01"] / m["m00"]


class YoloDetector:
    """Minimal YOLOv8 ONNX decoder — largest detection wins."""

    def __init__(self, model_path: str, conf: float = 0.35, input_size: int = 640) -> None:
        self.net = cv2.dnn.readNetFromONNX(model_path)
        self.conf = conf
        self.input_size = input_size

    def __call__(self, frame):
        h, w = frame.shape[:2]
        blob = cv2.dnn.blobFromImage(
            frame, 1.0 / 255.0, (self.input_size, self.input_size),
            swapRB=True, crop=False,
        )
        self.net.setInput(blob)
        preds = self.net.forward()[0]

        # YOLOv8 exports (84, 8400); transpose to (8400, 84) if needed.
        if preds.shape[0] < preds.shape[1]:
            preds = preds.T

        boxes = preds[:, :4]
        scores = preds[:, 4:].max(axis=1)
        keep = scores >= self.conf
        if not np.any(keep):
            return None

        boxes = boxes[keep]
        scores = scores[keep]

        best = None
        best_area = 0.0
        sx, sy = w / self.input_size, h / self.input_size
        for (cx, cy, bw, bh), _score in zip(boxes, scores):
            area = float(bw * bh)
            if area > best_area:
                best_area = area
                best = (float(cx) * sx, float(cy) * sy)
        return best


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
def open_source(source: str):
    cap_src = int(source) if source.isdigit() else source
    cap = cv2.VideoCapture(cap_src)
    if not cap.isOpened():
        raise SystemExit(f"could not open video source: {source!r}")
    return cap


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--source", default="0",
                    help="camera index (0) or stream URL (http://<esp32-ip>/stream)")
    ap.add_argument("--host", default="192.168.0.42", help="turret IP or hostname")
    ap.add_argument("--port", type=int, default=4210, help="turret UDP port")
    ap.add_argument("--mode", choices=("color", "yolo"), default="color")
    ap.add_argument("--hsv", type=parse_hsv, default=parse_hsv("30,80,60,90,255,255"),
                    help="colour mode range: H,S,V,H,S,V")
    ap.add_argument("--min-area", type=int, default=800, help="colour blob min area (px)")
    ap.add_argument("--yolo-model", default="yolov8n.onnx")
    ap.add_argument("--hfov", type=float, default=60.0, help="camera horizontal FOV (deg)")
    ap.add_argument("--vfov", type=float, default=40.0, help="camera vertical FOV (deg)")
    ap.add_argument("--kp", type=float, default=0.45, help="proportional gain")
    ap.add_argument("--kd", type=float, default=0.10, help="derivative gain")
    ap.add_argument("--invert-pan", action="store_true",
                    help="flip pan direction if the servo is mounted mirrored")
    ap.add_argument("--invert-tilt", action="store_true",
                    help="flip tilt direction if the servo is mounted mirrored")
    ap.add_argument("--rate", type=float, default=20.0, help="UDP send rate (Hz)")
    ap.add_argument("--deadband", type=float, default=0.7,
                    help="ignore centre errors smaller than this (deg)")
    ap.add_argument("--auto-lock", type=float, default=0.0, metavar="SEC",
                    help="send LOCK once the target has been held this long "
                         "(0 = never, the turret stays in CAM_VERIFY_AIM)")
    ap.add_argument("--show", action="store_true", help="show the annotated preview window")
    ap.add_argument("--pick-hsv", action="store_true",
                    help="click in the preview to print the HSV value under the cursor")
    args = ap.parse_args(argv)

    detector = (
        ColorDetector(*args.hsv, min_area=args.min_area)
        if args.mode == "color"
        else YoloDetector(args.yolo_model)
    )
    link = TurretLink(args.host, args.port, rate_hz=args.rate)

    cap = open_source(args.source)
    pan, tilt = PAN_CENTER, TILT_CENTER
    prev_err_x = prev_err_y = 0.0
    last_seen = 0.0
    lock_since = 0.0
    sent = 0

    print(f"tracking mode={args.mode} -> udp {args.host}:{args.port} "
          f"(pan {PAN_MIN:.0f}-{PAN_MAX:.0f}, tilt {TILT_MIN:.0f}-{TILT_MAX:.0f})")
    print("press q in the preview window (or Ctrl+C) to stop")

    if args.pick_hsv and not args.show:
        args.show = True

    # Colour picker: click the preview to print the HSV triple under the cursor.
    picker = {"hsv": None}

    def on_mouse(event, x, y, _flags, _param):
        if event != cv2.EVENT_LBUTTONDOWN or picker["hsv"] is None:
            return
        img = picker["hsv"]
        yy = int(clamp(y, 0, img.shape[0] - 1))
        xx = int(clamp(x, 0, img.shape[1] - 1))
        h, s, v = (int(c) for c in img[yy, xx])
        print(f"\nHSV at ({xx},{yy}) = {h},{s},{v}")

    if args.pick_hsv:
        cv2.namedWindow("esp32-vision-turret")
        cv2.setMouseCallback("esp32-vision-turret", on_mouse)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("stream read failed", file=sys.stderr)
                time.sleep(0.2)
                continue

            h, w = frame.shape[:2]
            centre = detector(frame)
            err_x = err_y = 0.0

            if centre is not None:
                cx, cy = centre
                nx = (cx - w / 2.0) / (w / 2.0)          # -1 .. 1
                ny = (cy - h / 2.0) / (h / 2.0)
                err_x = nx * (args.hfov / 2.0)            # degrees off centre
                err_y = -ny * (args.vfov / 2.0)
                if args.invert_pan:
                    err_x = -err_x
                if args.invert_tilt:
                    err_y = -err_y

                if abs(err_x) > args.deadband or abs(err_y) > args.deadband:
                    d_x = err_x - prev_err_x
                    d_y = err_y - prev_err_y
                    pan = clamp(pan + args.kp * err_x + args.kd * d_x, PAN_MIN, PAN_MAX)
                    tilt = clamp(tilt + args.kp * err_y + args.kd * d_y, TILT_MIN, TILT_MAX)

                prev_err_x, prev_err_y = err_x, err_y
                last_seen = time.monotonic()
                if lock_since == 0.0:
                    lock_since = last_seen

                # After holding the target for --auto-lock seconds, tell the
                # turret the camera confirms the aim (stage 3 -> stage 4).
                if args.auto_lock > 0 and last_seen - lock_since >= args.auto_lock:
                    link.send_raw("LOCK")

                if link.send(pan, tilt):
                    sent += 1
                    print(f"\rpan={pan:6.1f}  tilt={tilt:6.1f}  err=({err_x:+5.1f},{err_y:+5.1f})"
                          f"  sent={sent}   ", end="", flush=True)
            else:
                lock_since = 0.0

            if args.show:
                vis = frame
                if args.pick_hsv:
                    picker["hsv"] = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
                cv2.drawMarker(vis, (w // 2, h // 2), (0, 255, 0), cv2.MARKER_CROSS, 24, 1)
                if centre is not None:
                    cv2.circle(vis, (int(centre[0]), int(centre[1])), 12, (0, 0, 255), 2)
                    cv2.line(vis, (w // 2, h // 2),
                             (int(centre[0]), int(centre[1])), (0, 200, 255), 1)
                age = time.monotonic() - last_seen if last_seen else 99
                cv2.putText(vis, f"pan {pan:.0f} tilt {tilt:.0f}  target {'-' if age > 0.5 else 'OK'}",
                            (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

                cv2.imshow("esp32-vision-turret", vis)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
