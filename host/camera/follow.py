#!/usr/bin/env python3
"""Make the car follow a coloured object seen by the ELEGOO camera.

Pipeline:  camera (its own Wi-Fi) -> this laptop finds the object
           -> "drive <speed> <angle> rel" to the FireBeetle over USB, 10x/s
The car's own safety layer still applies: the ultrasonic brakes it before
it hits anything, and if these commands stop for 0.5 s it stops by itself.

    python3 host/camera/follow.py --port /dev/cu.usbserial-1140
    python3 host/camera/follow.py --no-car        # vision only, no driving

In the window:
    click   choose the object's colour (click on the object)
    space   start / stop driving (starts stopped)
    c       clear the chosen colour        q   quit (sends stop)

Only one program can use the USB port: close `screen` / `idf.py monitor`
first. Needs: pip install opencv-python numpy pyserial
"""
import argparse
import math
import re
import sys
import threading
import time

import cv2
import numpy as np

from view import DEFAULT_HOST, connect

try:
    import serial                      # pyserial
except ImportError:
    serial = None

CMD_HZ = 10.0                          # commands per second (car stops after 0.5 s without)
TELEMETRY = re.compile(r"free=([\d.]+).*?\s(ok|governed|EBRAKE|stale|BUMPER|calib)\s")


# ---------------------------------------------------------------------------
# Link to the car. Mikey's messaging can replace this class: the rest of the
# script only calls drive(), stop() and status().
# ---------------------------------------------------------------------------
class CarLink:
    def __init__(self, port):
        self.ser = serial.serial_for_url(port, baudrate=115200, timeout=0.1,
                                         do_not_open=True)
        # The FireBeetle's USB chip wires DTR/RTS to the ESP32's reset and
        # boot pins. Opening the port with them asserted (pyserial's default)
        # resets the board or leaves it waiting in flashing mode, so the
        # firmware never runs. Keep both released.
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.free, self.reason = None, "?"
        self._run = True
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        """Keep the latest distance and safety state from the T lines."""
        buf = b""
        while self._run:
            buf += self.ser.read(256)
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                m = TELEMETRY.search(raw.decode(errors="ignore"))
                if m:
                    self.free, self.reason = float(m.group(1)), m.group(2)

    def _send(self, text):
        self.ser.write((text + "\n").encode())

    def drive(self, speed, angle_deg):
        self._send(f"drive {speed:.2f} {angle_deg:.1f} rel")

    def stop(self):
        self._send("stop")

    def status(self):
        return self.free, self.reason

    def close(self):
        self.stop()
        self._run = False
        time.sleep(0.1)
        self.ser.close()


class NoCar:
    """Stand-in when running with --no-car."""
    def drive(self, speed, angle_deg): pass
    def stop(self): pass
    def status(self): return None, "no car"
    def close(self): pass


# ---------------------------------------------------------------------------
# Vision: pick a colour by clicking, then find the biggest blob of it.
# ---------------------------------------------------------------------------
class ColourTarget:
    def __init__(self):
        self.hue = None                # OpenCV hue 0..179

    def pick(self, frame, x, y):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        patch = hsv[max(y - 3, 0):y + 4, max(x - 3, 0):x + 4].reshape(-1, 3)
        h, s, v = np.median(patch, axis=0)
        self.hue = int(h)
        print(f"target colour: hue {int(h)} (saturation {int(s)}, brightness {int(v)})")
        if s < 80:
            print("  warning: that colour is quite grey; a strongly coloured object works better")
        return int(h), int(s), int(v)

    def find(self, frame):
        """Return (cx, cy, area_fraction, bbox) of the biggest blob, or None."""
        if self.hue is None:
            return None
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lo, hi = self.hue - 10, self.hue + 10
        sv_lo, sv_hi = (80, 60), (255, 255)
        mask = cv2.inRange(hsv, (max(lo, 0), *sv_lo), (min(hi, 179), *sv_hi))
        if lo < 0:                     # hue wraps round at red
            mask |= cv2.inRange(hsv, (180 + lo, *sv_lo), (179, *sv_hi))
        if hi > 179:
            mask |= cv2.inRange(hsv, (0, *sv_lo), (hi - 180, *sv_hi))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        c = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c) / (frame.shape[0] * frame.shape[1])
        if area < 0.002:               # ignore specks
            return None
        x, y, w, h = cv2.boundingRect(c)
        return x + w / 2, y + h / 2, area, (x, y, w, h)


def steer(cx, width, fov_deg):
    """Angle of the target from straight ahead, degrees, + = left."""
    return -((cx - width / 2) / width) * fov_deg


def speed_for(area, base, stop_area):
    """Slow down as the object fills more of the picture; 0 when very close."""
    return max(0.0, base * (1.0 - area / stop_area))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="FireBeetle serial port, e.g. /dev/cu.usbserial-1140")
    ap.add_argument("--no-car", action="store_true", help="vision only, send nothing")
    ap.add_argument("--host", default=DEFAULT_HOST, help="camera IP (default %(default)s)")
    ap.add_argument("--url", help="camera video address (default: find it)")
    ap.add_argument("--speed", type=float, default=0.20, help="forward speed, m/s")
    ap.add_argument("--fov", type=float, default=65.0, help="camera horizontal field of view, deg")
    ap.add_argument("--stop-area", type=float, default=0.25,
                    help="stop when the object fills this fraction of the picture")
    args = ap.parse_args()

    if args.no_car:
        car = NoCar()
    else:
        if serial is None:
            print("pyserial is missing: pip install pyserial")
            return 1
        if not args.port:
            print("give the car's port, e.g. --port /dev/cu.usbserial-1140 (or use --no-car)")
            return 1
        car = CarLink(args.port)

    src = connect(args.url, args.host)
    if src is None:
        print("no camera video: is this laptop on the camera's Wi-Fi?")
        car.close()
        return 1

    target, driving = ColourTarget(), False
    last = {"frame": None}

    def on_click(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and last["frame"] is not None:
            target.pick(last["frame"], x, y)

    cv2.namedWindow("follow")
    cv2.setMouseCallback("follow", on_click)
    next_cmd = 0.0
    print("click the object to follow, then press space to start driving")

    try:
        while True:
            frame = src.read()
            if frame is None:
                continue
            last["frame"] = frame
            h, w = frame.shape[:2]
            hit = target.find(frame)
            now = time.monotonic()

            angle = speed = None
            if hit:
                cx, cy, area, (bx, by, bw, bh) = hit
                angle = steer(cx, w, args.fov)
                speed = speed_for(area, args.speed, args.stop_area)
                cv2.rectangle(frame, (bx, by), (bx + bw, by + bh), (0, 255, 0), 2)
                cv2.line(frame, (int(cx), 0), (int(cx), h), (0, 255, 0), 1)

            if now >= next_cmd:
                next_cmd = now + 1.0 / CMD_HZ
                if driving and hit:
                    car.drive(speed, angle)
                elif driving:
                    car.stop()          # lost it: stop and wait

            cv2.line(frame, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)
            free, reason = car.status()
            lines = [
                "DRIVING" if driving else "STOPPED (space to drive)",
                f"target {angle:+.0f} deg, speed {speed:.2f} m/s" if hit else
                ("no target" if target.hue is not None else "click the object"),
                f"car: free={free:.2f} m  {reason}" if free is not None else
                ("car: no data yet (is the firmware running? press RST)" if reason == "?"
                 else f"car: {reason}"),
            ]
            for i, text in enumerate(lines):
                cv2.putText(frame, text, (8, 24 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 0, 255) if i == 0 and driving else (0, 255, 0), 2)
            cv2.imshow("follow", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                driving = not driving
                if not driving:
                    car.stop()
                print("driving" if driving else "stopped")
            if key == ord("c"):
                target.hue = None
    except KeyboardInterrupt:
        pass
    finally:
        car.close()
        src.close()
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
