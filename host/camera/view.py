#!/usr/bin/env python3
"""Show the ELEGOO camera module's video on the laptop.

The camera module on the ELEGOO V4.0 car is its own ESP32 with its own Wi-Fi
access point (ELEGOO-...). Join that network first, then run:

    python3 host/camera/view.py                  # try the usual addresses
    python3 host/camera/view.py --url http://192.168.4.1:81/stream
    python3 host/camera/view.py --no-window --seconds 10   # just measure

It tries the stream addresses used by Espressif's camera example (which the
ELEGOO firmware is based on) and falls back to grabbing single JPEG frames.
While running: q quits, s saves a snapshot. On exit it prints the address
that worked, the frame size and the frame rate.

To estimate the camera-to-laptop delay: hold a phone running a stopwatch in
front of the camera, take a photo of phone + laptop screen together, and
compare the two times.

Needs: pip install opencv-python numpy (install while on normal internet,
before joining the camera's Wi-Fi, which has no internet).
"""
import argparse
import sys
import time
import urllib.request

import cv2
import numpy as np

DEFAULT_HOST = "192.168.4.1"      # the camera module's own access point


def stream_urls(host):
    return [f"http://{host}:81/stream", f"http://{host}/stream", f"http://{host}:81/"]


def snapshot_urls(host):
    return [f"http://{host}/capture", f"http://{host}:81/capture"]


def open_stream(url, timeout_s=5.0):
    """Open an MJPEG stream with OpenCV; return the capture or None."""
    cap = cv2.VideoCapture(url)
    if not cap.isOpened():
        return None
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        ok, frame = cap.read()
        if ok and frame is not None:
            return cap
    cap.release()
    return None


def grab_snapshot(url, timeout_s=3.0):
    """Fetch one JPEG frame over plain HTTP; return an image or None."""
    try:
        with urllib.request.urlopen(url, timeout=timeout_s) as r:
            data = r.read()
    except OSError:
        return None
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    return img


class Source:
    """Either a live MJPEG stream or repeated snapshots, behind one read()."""

    def __init__(self, url, cap=None):
        self.url, self.cap = url, cap

    def read(self):
        if self.cap is not None:
            ok, frame = self.cap.read()
            return frame if ok else None
        return grab_snapshot(self.url)

    def close(self):
        if self.cap is not None:
            self.cap.release()


def connect(user_url, host):
    """Find a working video source. Returns a Source or None."""
    candidates = [user_url] if user_url else stream_urls(host)
    for url in candidates:
        print(f"trying stream   {url} ...", flush=True)
        cap = open_stream(url)
        if cap is not None:
            return Source(url, cap)
    if user_url:
        return None
    for url in snapshot_urls(host):
        print(f"trying snapshot {url} ...", flush=True)
        if grab_snapshot(url) is not None:
            return Source(url)
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--url", help="video address to use instead of guessing")
    ap.add_argument("--host", default=DEFAULT_HOST, help="camera IP address (default %(default)s)")
    ap.add_argument("--no-window", action="store_true", help="measure only, no video window")
    ap.add_argument("--seconds", type=float, default=0, help="stop after this long (0 = until q)")
    args = ap.parse_args()

    src = connect(args.url, args.host)
    if src is None:
        print("\nNo video found. Check that:\n"
              "  - the camera's red LED is on (it needs the shield's 5 V)\n"
              "  - this laptop is joined to the camera's Wi-Fi (ELEGOO-...)\n"
              f"  - http://{args.host}/Test opens in a browser")
        return 1
    mode = "stream" if src.cap is not None else "snapshots"
    print(f"connected: {src.url} ({mode})")

    frames, t0, size, snaps = 0, time.monotonic(), None, 0
    try:
        while True:
            frame = src.read()
            if frame is None:
                print("lost the video; retrying ...", flush=True)
                time.sleep(0.5)
                continue
            frames += 1
            size = frame.shape[1], frame.shape[0]
            elapsed = time.monotonic() - t0
            fps = frames / elapsed if elapsed > 0 else 0.0
            if not args.no_window:
                cv2.putText(frame, f"{fps:4.1f} fps  {size[0]}x{size[1]}", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                cv2.imshow("ELEGOO camera", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("s"):
                    name = f"snapshot_{snaps:02d}.jpg"
                    cv2.imwrite(name, frame)
                    print(f"saved {name}")
                    snaps += 1
            if args.seconds and elapsed >= args.seconds:
                break
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        if not args.no_window:
            cv2.destroyAllWindows()

    elapsed = time.monotonic() - t0
    print(f"\n{frames} frames in {elapsed:.1f} s = {frames / max(elapsed, 1e-6):.1f} fps"
          f", size {size[0]}x{size[1]}" if size else "\nno frames received")
    print(f"address: {src.url} ({mode})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
