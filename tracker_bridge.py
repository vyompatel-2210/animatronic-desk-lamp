#!/usr/bin/env python3
"""
Vision bridge for the CS 362 animatronic lamp.

ESP32-CAM (MJPEG stream over Wi-Fi) -> this script (laptop, person detection) -> Node A (USB serial).

The "camera streams, laptop detects, serial command moves hardware" architecture follows
mmm1712/ESP32-CAM-AI-Object-Tracking (https://github.com/mmm1712/ESP32-CAM-AI-Object-Tracking).
The code below is our own implementation.

Packet sent to Node A (text, ~12 per second):   P,<seen 0|1>,<x -100..100>,<size 0..100>\n
    x    = horizontal offset of the person from the frame centre (negative = left)
    size = person height as a percent of the frame height (rough closeness)

Examples
    python tracker_bridge.py --stream http://192.168.1.50:81/stream --port COM3
    python tracker_bridge.py --stream http://192.168.1.50:81/stream --port /dev/ttyACM0 --detector yolo --show
    python tracker_bridge.py --simulate --port COM3          # fake person sweeping left/right, no camera needed
"""
import argparse
import math
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial  # pyserial
except ImportError:
    serial = None


def make_detector(kind, model_path):
    """Return detect(frame) -> (x, y, w, h) of the largest person/face, or None."""
    import cv2
    if kind == "face":
        cascade = cv2.CascadeClassifier(cv2.data.haarcascades + "haarcascade_frontalface_default.xml")

        def detect(frame):
            gray = cv2.equalizeHist(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            faces = cascade.detectMultiScale(gray, 1.2, 5, minSize=(30, 30))
            if len(faces) == 0:
                return None
            return tuple(max(faces, key=lambda f: f[2] * f[3]))
        return detect

    from ultralytics import YOLO  # pip install ultralytics
    net = YOLO(model_path)

    def detect(frame):
        res = net.predict(frame, classes=[0], conf=0.4, imgsz=320, verbose=False)[0]  # class 0 = person
        boxes = res.boxes.xyxy.cpu().numpy()
        if len(boxes) == 0:
            return None
        x1, y1, x2, y2 = max(boxes, key=lambda b: (b[2] - b[0]) * (b[3] - b[1]))
        return (int(x1), int(y1), int(x2 - x1), int(y2 - y1))
    return detect


ser_lock = threading.Lock()
PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "control.html")


def send(ser, line, quiet):
    with ser_lock:
        if ser is not None:
            ser.write(line.encode("ascii"))
    if not quiet:
        print(line.strip())


def start_control(port, lan, ser, quiet):
    """Serve control.html and forward its commands (M pose, G gesture, S sound, E emotion, R release) to Node A."""
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                data = open(PAGE, "rb").read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path != "/cmd":
                self.send_error(404)
                return
            n = int(self.headers.get("Content-Length", "0") or 0)
            line = self.rfile.read(min(n, 64)).decode("ascii", "ignore").strip()
            ok = ser is not None and (line in ("ARISE", "ARM") or re.fullmatch(r"[MGSER](,[A-Z0-9-]+)*", line) is not None)
            if ok:
                send(ser, line + "\n", quiet)
            self.send_response(200 if ok else 400)
            self.send_header("Content-Length", "0")
            self.end_headers()

    host = "0.0.0.0" if lan else "127.0.0.1"
    srv = ThreadingHTTPServer((host, port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print("control page: http://%s:%d  (%s)" % ("localhost" if not lan else "<this-laptop-ip>", port, "this laptop only" if not lan else "other devices on your WiFi can open it"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stream", help="ESP32-CAM stream URL, e.g. http://192.168.1.50:81/stream")
    ap.add_argument("--port", help="Node A serial port (COM3, /dev/ttyACM0, ...). Omit to only print packets.")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--detector", choices=["face", "yolo"], default="face",
                    help="face = OpenCV Haar (fast, close range); yolo = YOLOv8 person class (needs ultralytics)")
    ap.add_argument("--model", default="yolov8n.pt", help="YOLO weights (downloaded automatically the first time)")
    ap.add_argument("--rate", type=float, default=12.0, help="max packets per second")
    ap.add_argument("--show", action="store_true", help="show preview window (press q to quit)")
    ap.add_argument("--simulate", action="store_true", help="send a fake sweeping person, no camera needed")
    ap.add_argument("--quiet", action="store_true", help="do not print packets")
    ap.add_argument("--control", type=int, default=0, metavar="PORT", help="also serve the lamp control page on this port, e.g. 8000")
    ap.add_argument("--lan", action="store_true", help="let a phone on the same WiFi open the control page (default: this laptop only)")
    args = ap.parse_args()

    ser = None
    if args.port:
        if serial is None:
            sys.exit("pyserial missing: pip install pyserial")
        ser = serial.Serial(args.port, args.baud, timeout=0.01)
        time.sleep(2.0)  # opening the port resets the Arduino

    period = 1.0 / args.rate
    if args.control:
        start_control(args.control, args.lan, ser, args.quiet)
        if not args.stream and not args.simulate:
            print("control only (no camera). Ctrl+C to stop.")
            threading.Event().wait()

    if args.simulate:
        t0 = time.time()
        while True:
            t = time.time() - t0
            seen = 1 if (t % 20) < 14 else 0           # person present 14 s, absent 6 s
            x = int(70 * math.sin(t * 0.6))
            send(ser, "P,%d,%d,%d\n" % (seen, x if seen else 0, 45 if seen else 0), args.quiet)
            time.sleep(period)

    if not args.stream:
        sys.exit("give --stream URL (or use --simulate)")

    import cv2
    detect = make_detector(args.detector, args.model)
    cap = None
    smooth_x, last_send = 0.0, 0.0

    while True:
        if cap is None or not cap.isOpened():
            cap = cv2.VideoCapture(args.stream)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)         # small buffer = less lag (a fast, small stream tracks best)
            if not cap.isOpened():
                print("cannot open stream, retrying...")
                time.sleep(1.0)
                continue
        ok, frame = cap.read()
        if not ok:
            cap.release()
            cap = None
            send(ser, "P,0,0,0\n", args.quiet)
            continue

        box = detect(frame)
        fh, fw = frame.shape[:2]
        if box is not None:
            x, y, w, h = box
            raw_x = ((x + w / 2) - fw / 2) / (fw / 2) * 100.0
            smooth_x = 0.5 * smooth_x + 0.5 * raw_x      # light smoothing
            packet = "P,1,%d,%d\n" % (int(max(-100, min(100, smooth_x))), int(min(100, h / fh * 100)))
        else:
            packet = "P,0,0,0\n"

        now = time.time()
        if now - last_send >= period:
            last_send = now
            send(ser, packet, args.quiet)

        if args.show:
            if box is not None:
                cv2.rectangle(frame, (box[0], box[1]), (box[0] + box[2], box[1] + box[3]), (0, 255, 0), 2)
            cv2.imshow("lamp vision", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break

    cap.release()


if __name__ == "__main__":
    main()
