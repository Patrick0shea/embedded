#!/usr/bin/env python3
"""Web app for the car: live camera, car data and controls in a browser.

    # commands over Wi-Fi (the team's UDP protocol, docs/rc-link.org),
    # car data over USB:
    python3 host/app/server.py --car-ip 192.168.4.3 --port /dev/cu.usbserial-1140
    # everything over USB (text commands, no Wi-Fi needed on the car):
    python3 host/app/server.py --port /dev/cu.usbserial-1140
    python3 host/app/server.py --no-car          # camera and vision only

then open http://localhost:8000 on the laptop. A phone joined to the same
Wi-Fi (the camera's ELEGOO-... network) can open http://<laptop IP>:8000.

What runs where:

    camera (own Wi-Fi) --JPEG--> this server: find the chosen colour,
                                 draw the box, serve the video to the page
    browser page  <--/status, /video--  server  --rc_packet_t (UDP)----> FireBeetle
                  --/cmd, /pick------>          <--"T ..." telemetry---  (USB serial)

With --car-ip the commands go over Wi-Fi as rc_link packets (the car joins
the camera's ELEGOO-... network, set in main/rc_link.h); without it they go
over USB as the console's typed commands. Car data comes over USB either way.

Losing a link always ends in the car stopping:
  * commands stop     (USB unplugged, Wi-Fi dropped, laptop asleep) the car
                      stops itself after 0.5 s (firmware stale-command stop);
                      the page shows it and this server keeps retrying.
  * page closed       the server stops driving if the page has not polled
                      for 1.5 s.
  * camera lost       no target, so following sends stop; the server keeps
                      reconnecting to the camera.

The car links are SerialLink (USB) and WifiLink (UDP). The rest of the app
only calls drive(), stop(), send(), info(), close() and .connected.

Only one program can use the USB port: close `screen` / `idf.py monitor`
first. Needs only the Python packages follow.py already uses
(opencv-python, numpy, pyserial); the page loads nothing from the internet.
"""
import argparse
import collections
import json
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "camera"))
import view                                            # noqa: E402
from follow import ColourTarget, speed_for, steer      # noqa: E402
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
import rc_sender as rc                                 # noqa: E402  (wire format)

try:
    import serial                                      # pyserial
except ImportError:
    serial = None

CMD_HZ = 10.0            # drive commands per second (car stops after 0.5 s without)
PAGE_TIMEOUT_S = 1.5     # stop driving if the page stops polling for this long
HOLD_TIMEOUT_S = 0.35    # manual drive: page re-sends while a button is held
TARGET_MAX_AGE_S = 0.5   # older detections count as "target lost"
ECHO = re.compile(r"^(drive|stop|square|straight|go)\b")   # firmware echoes typed commands
JOINED = re.compile(r"joined (\S+), ip ([\d.]+), listening udp/(\d+)")   # rc_link.c log
REASONS = {"ok", "governed", "EBRAKE", "stale", "BUMPER", "calib"}
# Commands the page may send as-is (the firmware's own command language).
MISSION = re.compile(r"^(stop|square \d+(\.\d+)?( \d+(\.\d+)?)?|"
                     r"straight \d+(\.\d+)? \d+(\.\d+)?|go \d+(\.\d+)?)$")


def log_event(events, text):
    events.append((time.time(), text))
    print(text, flush=True)


def parse_telemetry(line):
    """'T t=1.20 ... free=0.42 stop=0.18 ok duty=+0.40/+0.41 ...' -> dict."""
    out = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
        elif tok in REASONS:
            out["reason"] = tok

    def num(s):
        try:
            return float(re.sub(r"[a-z]+$", "", s))
        except (TypeError, ValueError):
            return None

    def pair(s):
        a, _, b = (s or "").partition("/")
        return [num(a), num(b)]

    return {
        "t": num(out.get("t")), "mode": num(out.get("mode")), "leg": num(out.get("leg")),
        "v_req": pair(out.get("v"))[0], "v_allowed": pair(out.get("v"))[1],
        "v_est": num(out.get("est")), "yaw": num(out.get("yaw")),
        "free_m": num(out.get("free")), "stop_m": num(out.get("stop")),
        "reason": out.get("reason", "?"),
        "duty": pair(out.get("duty")), "ebrakes": num(out.get("ebrk")),
        "brake_lat_ms": num(out.get("lat")), "exec_us": num(out.get("exec")),
        "period_us": num(out.get("per")),
    }


# ---------------------------------------------------------------------------
# Link to the car over USB serial, reconnecting by itself. Carries the
# telemetry; also carries the commands when there is no Wi-Fi link.
# ---------------------------------------------------------------------------
class SerialLink:
    def __init__(self, port, events):
        self.port, self.events = port, events
        self.ser = None
        self.lock = threading.Lock()
        self.telemetry, self.t_rx = None, 0.0
        self.lines = collections.deque(maxlen=30)       # non-telemetry output
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _open(self):
        s = serial.serial_for_url(self.port, baudrate=115200, timeout=0.1, do_not_open=True)
        # The FireBeetle's USB chip wires DTR/RTS to the ESP32's reset and
        # boot pins; keep both released or opening the port resets the board.
        s.dtr = False
        s.rts = False
        s.open()
        return s

    def _loop(self):
        warned = False
        while self._run:
            try:
                ser = self._open()
            except (OSError, serial.SerialException) as e:
                if not warned:
                    log_event(self.events, f"car: cannot open {self.port} ({e}); retrying")
                    warned = True
                time.sleep(1.0)
                continue
            with self.lock:
                self.ser = ser
            warned = False
            log_event(self.events, f"car: connected on {self.port}")
            buf = b""
            try:
                while self._run:
                    buf += ser.read(256)
                    *lines, buf = buf.split(b"\n")
                    for raw in lines:
                        text = raw.decode(errors="ignore").strip()
                        i = text.find("T t=")   # may follow an echoed command
                        if i >= 0:
                            self.telemetry, self.t_rx = parse_telemetry(text[i:]), time.monotonic()
                        elif text and not ECHO.match(text):
                            self.lines.append(text)
                            j = JOINED.search(text)
                            if j:
                                log_event(self.events, f"car joined Wi-Fi {j.group(1)} "
                                          f"as {j.group(2)} (use --car-ip {j.group(2)})")
            except (OSError, serial.SerialException):
                pass
            with self.lock:
                self.ser = None
            try:
                ser.close()
            except Exception:
                pass
            if self._run:
                log_event(self.events, "car: USB link lost; the car stops by itself in 0.5 s")
                time.sleep(1.0)

    @property
    def connected(self):
        return self.ser is not None

    def send(self, text):
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.write((text + "\n").encode())
                return True
            except (OSError, serial.SerialException):
                return False      # the reader thread notices and reconnects

    def drive(self, speed, angle_deg):
        self.send(f"drive {speed:.2f} {angle_deg:.1f} rel")

    def stop(self):
        self.send("stop")

    def info(self):
        age = time.monotonic() - self.t_rx if self.t_rx else None
        return {"link": "connected" if self.connected else "disconnected",
                "via": "USB", "detail": self.port,
                "data_link": "connected" if self.connected else "disconnected",
                "data_age_s": age,
                "telemetry": self.telemetry if self.connected and age is not None
                             and age < 2.0 else None,
                "lines": list(self.lines)[-12:]}

    def close(self):
        self.stop()
        self._run = False
        time.sleep(0.15)


# ---------------------------------------------------------------------------
# Commands over Wi-Fi with the team's UDP protocol (main/rc_link.c,
# docs/rc-link.org). The packet layout comes from tools/rc_sender.py so the
# two senders cannot drift apart. UDP has no replies, so "connected" only
# means the laptop can send; whether packets arrive shows up in the
# telemetry (the car reports "stale" when they stop).
# ---------------------------------------------------------------------------
class WifiLink:
    MISSIONS = [   # console text -> (packet type, value, speed)
        (re.compile(r"^stop$"), lambda m: (rc.NAV_CMD_STOP, 0.0, 0.0)),
        (re.compile(r"^square ([\d.]+)(?: ([\d.]+))?$"),
         lambda m: (rc.NAV_CMD_MISSION_SQUARE, float(m[1]), float(m[2] or 0.3))),
        (re.compile(r"^straight ([\d.]+) ([\d.]+)$"),
         lambda m: (rc.NAV_CMD_DRIVE_STRAIGHT, float(m[1]), float(m[2]))),
        (re.compile(r"^go ([\d.]+)$"),
         lambda m: (rc.NAV_CMD_DRIVE_UNTIL_BLOCKED, 0.0, float(m[1]))),
    ]

    def __init__(self, ip, port, events, data=None):
        self.ip, self.port, self.events = ip, port, events
        self.data = data                   # SerialLink for telemetry, or None
        self.sender = rc.Sender(ip, port)
        self.lock = threading.Lock()
        self.ok, self.error = True, None
        # The car drops DRIVE packets whose seq is not newer than the last
        # packet it saw, and our seq starts again at 1 every run. A STOP
        # always gets through and resets the car's counter, so start with one.
        self._packet(rc.NAV_CMD_STOP)
        log_event(events, f"car: sending commands over Wi-Fi to {ip}:{port}")

    def _packet(self, kind, speed=0.0, heading=0.0, value=0.0):
        with self.lock:
            try:
                self.sender.send(kind, rc.HEADING_REL, speed, heading, value)
            except OSError as e:          # no route, network down, ...
                if self.ok:
                    log_event(self.events, f"car: Wi-Fi send failed ({e}); retrying")
                self.ok, self.error = False, str(e)
                return False
            if not self.ok:
                log_event(self.events, "car: Wi-Fi sending again")
            self.ok, self.error = True, None
            return True

    @property
    def connected(self):
        return self.ok

    def send(self, text):
        for pattern, build in self.MISSIONS:
            m = pattern.match(text)
            if m:
                kind, value, speed = build(m)
                return self._packet(kind, speed=speed, value=value)
        return False

    def drive(self, speed, angle_deg):
        self._packet(rc.NAV_CMD_DRIVE, speed=speed, heading=angle_deg)

    def stop(self):
        self._packet(rc.NAV_CMD_STOP)

    def info(self):
        d = self.data.info() if self.data else NoCar().info()
        d.update(link="connected" if self.ok else "disconnected", via="Wi-Fi",
                 detail=f"{self.ip}:{self.port}" + (f" ({self.error})" if self.error else ""))
        return d

    def close(self):
        self.stop()
        if self.data:
            self.data.close()


class NoCar:
    """Stand-in when running with --no-car."""
    connected = False
    def send(self, text): return False
    def drive(self, speed, angle_deg): pass
    def stop(self): pass
    def info(self): return {"link": "off", "via": None, "detail": None, "data_link": "off",
                            "data_age_s": None, "telemetry": None, "lines": []}
    def close(self): pass


# ---------------------------------------------------------------------------
# Camera: keep the newest frame, reconnect when it goes away.
# ---------------------------------------------------------------------------
class Camera:
    def __init__(self, user_url, host, events, on_frame):
        self.user_url, self.host, self.events = user_url, host, events
        self.on_frame = on_frame
        self.src, self.fps, self.size = None, 0.0, None
        threading.Thread(target=self._loop, daemon=True).start()

    def _reconnect(self):
        last = self.src
        if last is not None:                 # first try the address that worked
            if last.cap is None:
                if view.grab_snapshot(last.url) is not None:
                    return view.Source(last.url)
            else:
                cap = view.open_stream(last.url, timeout_s=2.0)
                if cap is not None:
                    return view.Source(last.url, cap)
        return view.connect(self.user_url, self.host)

    def _loop(self):
        misses, t_win, n_win = 0, time.monotonic(), 0
        while True:
            if self.src is None or misses >= 5:
                if self.src is not None:
                    log_event(self.events, "camera: video lost; reconnecting")
                    self.src.close()
                src = self._reconnect()
                if src is None:
                    self.src = None
                    self.fps = 0.0
                    time.sleep(1.0)
                    continue
                self.src, misses = src, 0
                log_event(self.events, f"camera: connected ({src.url})")
            frame = self.src.read()
            if frame is None:
                misses += 1
                time.sleep(0.2)
                continue
            misses = 0
            n_win += 1
            now = time.monotonic()
            if now - t_win >= 1.0:
                self.fps, t_win, n_win = n_win / (now - t_win), now, 0
            self.size = (frame.shape[1], frame.shape[0])
            self.on_frame(frame)

    @property
    def connected(self):
        return self.src is not None


# ---------------------------------------------------------------------------
# The app: tracking, 10 Hz drive loop, state shared with the HTTP handlers.
# ---------------------------------------------------------------------------
class App:
    def __init__(self, args, events):
        self.args, self.events = args, events
        self.lock = threading.Lock()
        self.mode = "idle"                 # idle | follow | manual
        self.speed = args.speed
        self.manual_angle, self.manual_t = 0.0, 0.0
        self.last_poll = time.monotonic()
        self.target = ColourTarget()
        self.target_rgb = None             # colour clicked, for the page's swatch
        self.hit, self.hit_t = None, 0.0   # (angle, speed, area)
        self.raw = None                    # newest camera frame, unannotated
        self.jpeg, self.jpeg_id = self._placeholder("waiting for camera..."), 0
        self.new_jpeg = threading.Condition()
        self.last_cmd = None               # what the drive loop sent last

        if args.no_car:
            self.car = NoCar()
        elif args.car_ip:
            data = SerialLink(args.port, events) if args.port else None
            self.car = WifiLink(args.car_ip, args.rc_port, events, data)
        else:
            self.car = SerialLink(args.port, events)
        self.cam = Camera(args.url, args.host, events, self._on_frame)
        threading.Thread(target=self._drive_loop, daemon=True).start()
        threading.Thread(target=self._camera_watch, daemon=True).start()

    # -- vision ------------------------------------------------------------
    @staticmethod
    def _placeholder(text):
        img = np.full((300, 400, 3), 40, np.uint8)
        cv2.putText(img, text, (20, 155), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
        return cv2.imencode(".jpg", img)[1].tobytes()

    def _publish(self, jpeg):
        with self.new_jpeg:
            self.jpeg, self.jpeg_id = jpeg, self.jpeg_id + 1
            self.new_jpeg.notify_all()

    def _camera_watch(self):
        """Show a placeholder while there is no camera."""
        shown = False
        while True:
            time.sleep(1.0)
            if not self.cam.connected and not shown:
                self._publish(self._placeholder("camera lost - reconnecting..."))
                shown = True
            elif self.cam.connected:
                shown = False

    def _on_frame(self, frame):
        self.raw = frame.copy()
        h, w = frame.shape[:2]
        found = self.target.find(frame)
        if found:
            cx, cy, area, (bx, by, bw, bh) = found
            angle = steer(cx, w, self.args.fov)
            speed = speed_for(area, self.speed, self.args.stop_area)
            with self.lock:
                self.hit, self.hit_t = (angle, speed, area), time.monotonic()
            cv2.rectangle(frame, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
            cv2.line(frame, (int(cx), 0), (int(cx), h), (0, 255, 0), 1)
        cv2.line(frame, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
        self._publish(cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes())

    def pick(self, fx, fy):
        frame = self.raw
        if frame is None:
            return {"ok": False, "error": "no camera picture yet"}
        h, w = frame.shape[:2]
        x = min(max(int(fx * w), 0), w - 1)
        y = min(max(int(fy * h), 0), h - 1)
        hue, sat, val = self.target.pick(frame, x, y)
        rgb = [int(c) for c in frame[y, x][::-1]]
        with self.lock:
            self.target_rgb = rgb
        log_event(self.events, f"target colour: hue {hue}, saturation {sat}")
        return {"ok": True, "hue": hue, "sat": sat, "val": val,
                "rgb": rgb,
                "warning": "that colour is quite grey; pick something strongly coloured"
                           if sat < 80 else None}

    # -- driving -----------------------------------------------------------
    def _set_mode(self, mode, why=None):
        if mode != self.mode:
            self.mode = mode
            log_event(self.events, f"mode: {mode}" + (f" ({why})" if why else ""))
            if mode == "idle":
                self.car.stop()
                self.last_cmd = "stop"

    def _drive_loop(self):
        period = 1.0 / CMD_HZ
        next_t = time.monotonic()
        while True:
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
            now = time.monotonic()
            with self.lock:
                if self.mode != "idle":
                    if now - self.last_poll > PAGE_TIMEOUT_S:
                        self._set_mode("idle", "page stopped responding")
                    elif not self.args.no_car and not self.car.connected:
                        self._set_mode("idle", "car link lost")
                if self.mode == "follow":
                    hit = self.hit if now - self.hit_t < TARGET_MAX_AGE_S else None
                    if hit and self.target.hue is not None:
                        angle, speed, _ = hit
                        self.car.drive(speed, angle)
                        self.last_cmd = f"drive {speed:.2f} {angle:+.1f} rel"
                    else:
                        self.car.stop()
                        self.last_cmd = "stop (no target)"
                elif self.mode == "manual":
                    if now - self.manual_t > HOLD_TIMEOUT_S:
                        self._set_mode("idle", "button released")
                        self.last_cmd = "stop"
                    else:
                        self.car.drive(self.speed, self.manual_angle)
                        self.last_cmd = f"drive {self.speed:.2f} {self.manual_angle:+.1f} rel"

    def command(self, body):
        """Handle one POST /cmd from the page."""
        action = body.get("action")
        with self.lock:
            if action == "stop":
                self.mode = "idle"            # always send, even if already idle
                self.car.stop()
                self.last_cmd = "stop"
                log_event(self.events, "STOP pressed")
            elif action == "follow":
                if body.get("on"):
                    if self.target.hue is None:
                        return {"ok": False, "error": "click the object in the video first"}
                    self._set_mode("follow")
                else:
                    self._set_mode("idle", "follow off")
            elif action == "manual":
                self.manual_angle = max(-60.0, min(60.0, float(body.get("angle", 0.0))))
                self.manual_t = time.monotonic()
                if self.mode != "manual":
                    self._set_mode("manual")
            elif action == "speed":
                self.speed = max(0.05, min(0.5, float(body.get("value", self.speed))))
            elif action == "clear":
                self.target.hue, self.target_rgb = None, None
                self.hit = None
                self._set_mode("idle", "colour cleared")
            elif action == "mission":
                text = str(body.get("text", "")).strip()
                if not MISSION.match(text):
                    return {"ok": False, "error": f"not a car command: {text!r}"}
                self._set_mode("idle")
                if not self.car.send(text):
                    return {"ok": False, "error": "car not connected"}
                self.last_cmd = text
                log_event(self.events, f"sent: {text}")
            else:
                return {"ok": False, "error": f"unknown action {action!r}"}
        return {"ok": True}

    def status(self):
        now = time.monotonic()
        with self.lock:
            self.last_poll = now
            hit = self.hit if now - self.hit_t < TARGET_MAX_AGE_S else None
            st = {
                "mode": self.mode, "speed": self.speed, "last_cmd": self.last_cmd,
                "target": {"hue": self.target.hue, "rgb": self.target_rgb,
                           "seen": hit is not None,
                           "angle": hit[0] if hit else None,
                           "speed": hit[1] if hit else None,
                           "area": hit[2] if hit else None},
            }
        st["camera"] = {"link": "connected" if self.cam.connected else "searching",
                        "url": self.cam.src.url if self.cam.src else None,
                        "fps": round(self.cam.fps, 1), "size": self.cam.size}
        st["car"] = self.car.info()
        st["events"] = [{"t": t, "text": x} for t, x in list(self.events)[-12:]]
        return st


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
def make_handler(app, page_path):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _body(self):
            n = int(self.headers.get("Content-Length") or 0)
            if n > 4096:
                return None
            try:
                return json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return None

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                with open(page_path, "rb") as f:
                    data = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif path == "/status":
                self._json(app.status())
            elif path == "/frame.jpg":
                data = app.jpeg
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif path == "/video":
                self._video()
            else:
                self.send_error(404)

        def _video(self):
            """MJPEG: one JPEG part per new frame, until the page goes away."""
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            seen = -1
            try:
                while True:
                    with app.new_jpeg:
                        app.new_jpeg.wait_for(lambda: app.jpeg_id != seen, timeout=2.0)
                        data, seen = app.jpeg, app.jpeg_id
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: %d\r\n\r\n" % len(data) + data + b"\r\n")
            except (BrokenPipeError, ConnectionResetError, OSError):
                return

        def do_POST(self):
            body = self._body()
            if body is None:
                return self._json({"ok": False, "error": "bad request"}, 400)
            if self.path == "/cmd":
                self._json(app.command(body))
            elif self.path == "/pick":
                try:
                    self._json(app.pick(float(body["x"]), float(body["y"])))
                except (KeyError, TypeError, ValueError):
                    self._json({"ok": False, "error": "need x and y"}, 400)
            else:
                self.send_error(404)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--car-ip", help="send commands over Wi-Fi to this car IP (printed on the "
                                     "car's console as 'joined ..., ip ...')")
    ap.add_argument("--rc-port", type=int, default=5005, help="car's UDP port (default %(default)s)")
    ap.add_argument("--port", help="FireBeetle serial port for car data (and for commands "
                                   "without --car-ip), e.g. /dev/cu.usbserial-1140")
    ap.add_argument("--no-car", action="store_true", help="camera and vision only")
    ap.add_argument("--host", default=view.DEFAULT_HOST, help="camera IP (default %(default)s)")
    ap.add_argument("--url", help="camera video address (default: find it)")
    ap.add_argument("--speed", type=float, default=0.20, help="starting speed, m/s")
    ap.add_argument("--fov", type=float, default=65.0, help="camera horizontal field of view, deg")
    ap.add_argument("--stop-area", type=float, default=0.25,
                    help="stop following when the object fills this fraction of the picture")
    ap.add_argument("--bind", default="0.0.0.0",
                    help="address to serve on (default: all, so a phone can connect; "
                         "127.0.0.1 = this laptop only)")
    ap.add_argument("--http-port", type=int, default=8000, help="web page port (default %(default)s)")
    args = ap.parse_args()

    if not args.no_car:
        if args.port and serial is None:
            print("pyserial is missing: pip install pyserial")
            return 1
        if not args.port and not args.car_ip:
            print("give the car's --car-ip (Wi-Fi) and/or --port (USB), or use --no-car")
            return 1

    events = collections.deque(maxlen=50)
    app = App(args, events)
    server = ThreadingHTTPServer((args.bind, args.http_port),
                                 make_handler(app, os.path.join(HERE, "index.html")))
    server.daemon_threads = True
    print(f"open http://localhost:{args.http_port} (Ctrl+C to quit)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        app.car.close()
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
