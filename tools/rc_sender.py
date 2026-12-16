#!/usr/bin/env python3
"""
Laptop-side remote control for the robot car.

Streams drive set-points to the car's RC task (main/rc_link.c) as fixed-size
UDP datagrams. The wire format must stay byte-for-byte in sync with
rc_packet_t in main/rc_link.h:

    struct __attribute__((packed)) {
        uint16_t magic;        // RC_MAGIC
        uint8_t  version;      // RC_VERSION
        uint8_t  type;         // nav_cmd_type_t
        uint8_t  mode;         // heading_mode_t
        uint32_t seq;          // monotonic
        int64_t  t_sent_us;    // sender timestamp
        float    speed;        // m/s
        float    heading_deg;  // degrees, + = left
        float    value;        // mission parameter
    }

The link is loss-tolerant: we just stream the current set-point at a fixed
rate. If this program stops, the car's stale-command safety (cmd_timeout_s)
stops it on its own within ~0.5 s.

The car sends its telemetry back to whoever last drove it (rc_link_send),
as plain text: a "T ..." status line at 5 Hz and a "CPU" table every 5 s.
The latest status line is shown above the set-point; CPU tables scroll.

Usage:
    ./rc_sender.py <car-ip> [--port 5005] [--rate 20]

Keys (streamed continuously, so holding a direction keeps driving):
    w / s   faster / slower   (forward is +)
    a / d   steer left / right (relative heading offset)
    x       straighten (heading offset -> 0)
    space   stop and hold
    g       drive until blocked (at current speed)
    q       quit (sends stop)
"""
import argparse
import select
import shutil
import socket
import struct
import sys
import termios
import time
import tty

# --- must match rc_link.h -------------------------------------------------
RC_MAGIC = 0x4352
RC_VERSION = 1
PACKET = struct.Struct("<HBBB I q f f f")  # 29 bytes, little-endian, packed

# nav_cmd_type_t
NAV_CMD_STOP = 0
NAV_CMD_DRIVE = 1
NAV_CMD_MISSION_SQUARE = 2
NAV_CMD_DRIVE_STRAIGHT = 3
NAV_CMD_DRIVE_UNTIL_BLOCKED = 4
# heading_mode_t
HEADING_ABS = 0
HEADING_REL = 1

# teleop limits / steps
SPEED_MAX = 0.6     # m/s
SPEED_STEP = 0.05
STEER_MAX = 45.0    # degrees
STEER_STEP = 10.0


class Sender:
    def __init__(self, host, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)  # telemetry is polled, never waited for
        self.dst = (host, port)
        self.seq = 0

    def send(self, cmd_type, mode, speed, heading_deg, value=0.0):
        self.seq += 1
        pkt = PACKET.pack(
            RC_MAGIC, RC_VERSION, cmd_type, mode,
            self.seq & 0xFFFFFFFF,
            time.monotonic_ns() // 1000,
            float(speed), float(heading_deg), float(value),
        )
        self.sock.sendto(pkt, self.dst)

    def receive(self):
        """Return the telemetry datagrams that have arrived, as text."""
        out = []
        while True:
            try:
                data, _ = self.sock.recvfrom(2048)
            except (BlockingIOError, ConnectionRefusedError):
                return out
            out.append(data.decode(errors="replace").rstrip())


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def read_key():
    """Return a pending keypress, or None if none is ready."""
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1)
    return None


def run(host, port, rate):
    sender = Sender(host, port)
    # The car drops DRIVE packets whose seq is not newer than the last one it
    # saw, and our seq restarts at 1 every run. A STOP always gets through and
    # resets the car's counter, so without this a second run would be ignored
    # until the car is reset.
    sender.send(NAV_CMD_STOP, HEADING_REL, 0.0, 0.0)
    period = 1.0 / rate
    speed = 0.0
    heading = 0.0  # relative steering offset, degrees
    drive_mode = NAV_CMD_DRIVE  # vs DRIVE_UNTIL_BLOCKED

    print(f"streaming to {host}:{port} at {rate} Hz. "
          "w/s speed, a/d steer, x straighten, space stop, g go, q quit.")
    print()  # the car's status line; the set-point line goes under it
    car, car_t = "", 0.0

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    try:
        next_t = time.monotonic()
        while True:
            key = read_key()
            if key is not None:
                if key == "q":
                    break
                elif key == "w":
                    speed = clamp(speed + SPEED_STEP, -SPEED_MAX, SPEED_MAX)
                elif key == "s":
                    speed = clamp(speed - SPEED_STEP, -SPEED_MAX, SPEED_MAX)
                elif key == "a":
                    heading = clamp(heading + STEER_STEP, -STEER_MAX, STEER_MAX)
                elif key == "d":
                    heading = clamp(heading - STEER_STEP, -STEER_MAX, STEER_MAX)
                elif key == "x":
                    heading = 0.0
                elif key == "g":
                    drive_mode = NAV_CMD_DRIVE_UNTIL_BLOCKED
                elif key == " ":
                    speed, heading, drive_mode = 0.0, 0.0, NAV_CMD_DRIVE
                    sender.send(NAV_CMD_STOP, HEADING_REL, 0.0, 0.0)

            # stream the current set-point (relative heading = steering offset)
            sender.send(drive_mode, HEADING_REL, speed, heading)

            for msg in sender.receive():
                if msg.startswith("T "):
                    car, car_t = msg, time.monotonic()
                else:  # CPU table: print it above the two live lines
                    sys.stdout.write("\r\033[K\033[F\033[K" + msg + "\n\n")
            if time.monotonic() - car_t > 1.0:
                car = "no telemetry (car not on Wi-Fi, or a firewall blocking UDP?)"

            # \033[F: cursor up a line, \033[K: clear to end of line. Trim the
            # status to the terminal width: a wrapped line breaks the redraw.
            width = shutil.get_terminal_size().columns - 1
            sys.stdout.write(
                f"\r\033[F\033[K{car[:width]}\n\033[K"
                f"speed {speed:+.2f} m/s  steer {heading:+5.0f} deg  "
                f"mode {'GO' if drive_mode == NAV_CMD_DRIVE_UNTIL_BLOCKED else 'drive'}")
            sys.stdout.flush()

            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        sender.send(NAV_CMD_STOP, HEADING_REL, 0.0, 0.0)
        print("\nstopped.")


def main():
    ap = argparse.ArgumentParser(description="Robot-car UDP remote control.")
    ap.add_argument("host", help="car IP address (printed on the car's console)")
    ap.add_argument("--port", type=int, default=5005, help="UDP port (default 5005)")
    ap.add_argument("--rate", type=float, default=20.0, help="send rate Hz (default 20)")
    args = ap.parse_args()
    try:
        run(args.host, args.port, args.rate)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
