#!/usr/bin/env python3
"""Host Xbox 360 (USB / 2.4GHz Wireless Receiver) + Keyboard UDP sender for OpenDuckMini v2.

Runs on the host Linux PC (pure Python stdlib, no pygame/X11 required) and sends
normalized gamepad state over UDP to `pi_virtual_gamepad.py` on the Raspberry Pi.

Features:
  - Auto-detects Linux `/dev/input/js*` (including Xbox 360 Wireless Receiver via `xpad`)
  - Uses kernel JSIOCGAXMAP / JSIOCGBTNMAP to map Xbox 360 axes/buttons accurately
    (fixes the Xbox 360 LT=axis2/RX=axis3/X=btn2/Y=btn3/LB=btn4 mismatch vs official Runtime v2)
  - Supports hot-plugging the Xbox 360 receiver at any time
  - Built-in terminal keyboard fallback (can run without a gamepad via `--keyboard`,
    or alongside the gamepad in auto mode):
      W/S   : Forward / Backward (ly)
      A/D   : Strafe Left / Right (lx)
      Q/E   : Turn Left / Right (rx)
      0 / X : Stop (zero sticks)
      Space : A button (Pause / Unpause walking)
      Y     : Y button (Toggle Head Control Mode)
      B     : B button (Sound)
      H     : X button (Projector)
      L     : Toggle LB (Fast walk 1.3x)
      Up/Dn : D-pad Up / Down (Phase frequency offset +/-0.05)
      Ctrl+C: Send neutral & quit
"""

import argparse
import array
import fcntl
import json
import os
import select
import signal
import socket
import struct
import sys
import termios
import time
import tty

# Linux joydev constants
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

JSIOCGAXES = 0x80016A11
JSIOCGBUTTONS = 0x80016A12
JSIOCGAXMAP = 0x80406A32    # uint8[64]
JSIOCGBTNMAP = 0x84006A34   # uint16[512]


def jsiocgname(length: int) -> int:
    return 0x80006A13 | (length << 16)


# Canonical Linux ABS_* codes (from <linux/input-event-codes.h>)
ABS_X = 0x00
ABS_Y = 0x01
ABS_Z = 0x02      # Xbox 360 Left Trigger (xpad)
ABS_RX = 0x03     # Xbox 360 Right Stick X
ABS_RY = 0x04     # Xbox 360 Right Stick Y
ABS_RZ = 0x05     # Xbox 360 Right Trigger (xpad)
ABS_GAS = 0x09    # Some BT controllers Right Trigger
ABS_BRAKE = 0x0A  # Some BT controllers Left Trigger
ABS_HAT0X = 0x10
ABS_HAT0Y = 0x11

# Canonical Linux BTN_* codes (xpad maps X->0x133, Y->0x134)
BTN_A = 0x130
BTN_B = 0x131
BTN_X = 0x133
BTN_Y = 0x134
BTN_TL = 0x136
BTN_TR = 0x137
BTN_DPAD_UP = 0x220
BTN_DPAD_DOWN = 0x221
BTN_DPAD_LEFT = 0x222
BTN_DPAD_RIGHT = 0x223


def apply_deadzone(val: float, dz: float) -> float:
    if abs(val) < dz:
        return 0.0
    sign = 1.0 if val > 0 else -1.0
    return sign * (abs(val) - dz) / (1.0 - dz)


class LinuxJoystick:
    """Non-blocking pure-Python reader for /dev/input/js* with auto axis/button mapping."""

    def __init__(self, device_path: str, deadzone: float = 0.08):
        self.path = device_path
        self.deadzone = deadzone
        self.fd = os.open(device_path, os.O_RDONLY | os.O_NONBLOCK)
        self.name = self._read_name()
        self.axis_map = self._read_axis_map()
        self.btn_map = self._read_btn_map()

        self.axes_raw: dict[int, float] = {}
        self.btns_raw: dict[int, bool] = {}

        # Drain initial JS_EVENT_INIT events
        self.poll()

    def _read_name(self) -> str:
        buf = array.array("B", [0] * 128)
        fcntl.ioctl(self.fd, jsiocgname(128), buf)
        return bytes(buf).split(b"\x00", 1)[0].decode("utf-8", errors="replace")

    def _read_axis_map(self) -> list[int]:
        n_buf = array.array("B", [0])
        fcntl.ioctl(self.fd, JSIOCGAXES, n_buf)
        n_axes = n_buf[0]
        m_buf = array.array("B", [0] * 64)
        fcntl.ioctl(self.fd, JSIOCGAXMAP, m_buf)
        return list(m_buf[:n_axes])

    def _read_btn_map(self) -> list[int]:
        n_buf = array.array("B", [0])
        fcntl.ioctl(self.fd, JSIOCGBUTTONS, n_buf)
        n_btns = n_buf[0]
        m_buf = array.array("H", [0] * 512)
        fcntl.ioctl(self.fd, JSIOCGBTNMAP, m_buf)
        return list(m_buf[:n_btns])

    def poll(self) -> bool:
        """Read all pending events. Returns False if device disconnected."""
        while True:
            try:
                data = os.read(self.fd, 8)
                if not data or len(data) < 8:
                    return False
            except BlockingIOError:
                return True
            except OSError:
                return False

            _ts, value, ev_type, number = struct.unpack("IhBB", data)
            base_type = ev_type & ~JS_EVENT_INIT
            if base_type == JS_EVENT_AXIS and number < len(self.axis_map):
                code = self.axis_map[number]
                self.axes_raw[code] = max(-1.0, min(1.0, value / 32767.0))
            elif base_type == JS_EVENT_BUTTON and number < len(self.btn_map):
                code = self.btn_map[number]
                self.btns_raw[code] = bool(value)

    def get_state(self) -> dict:
        lx = apply_deadzone(self.axes_raw.get(ABS_X, 0.0), self.deadzone)
        ly = apply_deadzone(self.axes_raw.get(ABS_Y, 0.0), self.deadzone)
        rx = apply_deadzone(self.axes_raw.get(ABS_RX, 0.0), self.deadzone)
        ry = apply_deadzone(self.axes_raw.get(ABS_RY, 0.0), self.deadzone)

        # Triggers: xpad uses ABS_Z (LT) and ABS_RZ (RT) in [-1.0, +1.0]
        if ABS_Z in self.axes_raw:
            lt = (self.axes_raw[ABS_Z] + 1.0) / 2.0
        elif ABS_BRAKE in self.axes_raw:
            lt = (self.axes_raw[ABS_BRAKE] + 1.0) / 2.0
        else:
            lt = 0.0

        if ABS_RZ in self.axes_raw:
            rt = (self.axes_raw[ABS_RZ] + 1.0) / 2.0
        elif ABS_GAS in self.axes_raw:
            rt = (self.axes_raw[ABS_GAS] + 1.0) / 2.0
        else:
            rt = 0.0

        # D-pad: either hat axes (ABS_HAT0X/Y) or digital buttons (Xbox 360 wireless uses BTN_DPAD_*)
        dpad_x = 0
        dpad_y = 0
        if self.btns_raw.get(BTN_DPAD_UP):
            dpad_y = 1
        elif self.btns_raw.get(BTN_DPAD_DOWN):
            dpad_y = -1
        elif ABS_HAT0Y in self.axes_raw:
            hy = self.axes_raw[ABS_HAT0Y]
            dpad_y = 1 if hy < -0.5 else (-1 if hy > 0.5 else 0)

        if self.btns_raw.get(BTN_DPAD_RIGHT):
            dpad_x = 1
        elif self.btns_raw.get(BTN_DPAD_LEFT):
            dpad_x = -1
        elif ABS_HAT0X in self.axes_raw:
            hx = self.axes_raw[ABS_HAT0X]
            dpad_x = 1 if hx > 0.5 else (-1 if hx < -0.5 else 0)

        return {
            "lx": round(lx, 4),
            "ly": round(ly, 4),
            "rx": round(rx, 4),
            "ry": round(ry, 4),
            "lt": round(max(0.0, min(1.0, lt)), 4),
            "rt": round(max(0.0, min(1.0, rt)), 4),
            "dpad_x": dpad_x,
            "dpad_y": dpad_y,
            "buttons": {
                "A": bool(self.btns_raw.get(BTN_A, False)),
                "B": bool(self.btns_raw.get(BTN_B, False)),
                "X": bool(self.btns_raw.get(BTN_X, False)),
                "Y": bool(self.btns_raw.get(BTN_Y, False)),
                "LB": bool(self.btns_raw.get(BTN_TL, False)),
                "RB": bool(self.btns_raw.get(BTN_TR, False)),
            },
        }

    def close(self) -> None:
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None


class KeyboardController:
    """Non-blocking terminal keyboard fallback controller."""

    def __init__(self, step: float = 0.5, pulse_sec: float = 0.14):
        self.step = step
        self.pulse_sec = pulse_sec
        self.lx = 0.0
        self.ly = 0.0
        self.rx = 0.0
        self.ry = 0.0
        self.lb_latch = False
        self.pulse_until: dict[str, float] = {}
        self.dpad_y = 0
        self.dpad_until = 0.0
        self._stdin_fd = sys.stdin.fileno() if sys.stdin.isatty() else None
        self._old_term = None
        if self._stdin_fd is not None:
            self._old_term = termios.tcgetattr(self._stdin_fd)
            tty.setcbreak(self._stdin_fd)

    def _clamp(self, v: float) -> float:
        return max(-1.0, min(1.0, round(v, 3)))

    def poll(self) -> bool:
        """Read pending keys. Returns False if user requested quit."""
        if self._stdin_fd is None:
            return True
        while select.select([self._stdin_fd], [], [], 0.0)[0]:
            ch = os.read(self._stdin_fd, 1)
            if not ch:
                return True
            if ch == b"\x03":  # Ctrl+C
                return False
            if ch == b"\x1b":  # Escape sequence (arrows)
                if select.select([self._stdin_fd], [], [], 0.01)[0]:
                    seq = os.read(self._stdin_fd, 2)
                    now = time.monotonic()
                    if seq == b"[A":  # Up arrow -> D-pad Up
                        self.dpad_y = 1
                        self.dpad_until = now + self.pulse_sec
                    elif seq == b"[B":  # Down arrow -> D-pad Down
                        self.dpad_y = -1
                        self.dpad_until = now + self.pulse_sec
                continue

            c = ch.decode("utf-8", errors="ignore").lower()
            now = time.monotonic()
            # Note raw stick sign convention: ly=-1 forward, lx=-1 left, rx=-1 CCW
            if c == "w":
                self.ly = self._clamp(self.ly - self.step)
            elif c == "s":
                self.ly = self._clamp(self.ly + self.step)
            elif c == "a":
                self.lx = self._clamp(self.lx - self.step)
            elif c == "d":
                self.lx = self._clamp(self.lx + self.step)
            elif c == "q":
                self.rx = self._clamp(self.rx - self.step)
            elif c == "e":
                self.rx = self._clamp(self.rx + self.step)
            elif c in ("0", "x"):
                self.lx = self.ly = self.rx = self.ry = 0.0
            elif c == " ":
                self.pulse_until["A"] = now + self.pulse_sec
            elif c == "b":
                self.pulse_until["B"] = now + self.pulse_sec
            elif c == "h":
                self.pulse_until["X"] = now + self.pulse_sec
            elif c == "y":
                self.pulse_until["Y"] = now + self.pulse_sec
            elif c == "l":
                self.lb_latch = not self.lb_latch
        return True

    def get_state(self) -> dict:
        now = time.monotonic()
        dpad_y = self.dpad_y if now < self.dpad_until else 0
        return {
            "lx": self.lx,
            "ly": self.ly,
            "rx": self.rx,
            "ry": self.ry,
            "lt": 0.0,
            "rt": 0.0,
            "dpad_x": 0,
            "dpad_y": dpad_y,
            "buttons": {
                "A": now < self.pulse_until.get("A", 0.0),
                "B": now < self.pulse_until.get("B", 0.0),
                "X": now < self.pulse_until.get("X", 0.0),
                "Y": now < self.pulse_until.get("Y", 0.0),
                "LB": self.lb_latch,
                "RB": False,
            },
        }

    def close(self) -> None:
        if self._stdin_fd is not None and self._old_term is not None:
            termios.tcsetattr(self._stdin_fd, termios.TCSADRAIN, self._old_term)
            self._old_term = None


def find_joystick(explicit_dev: str | None) -> str | None:
    if explicit_dev:
        return explicit_dev if os.path.exists(explicit_dev) else None
    for idx in range(8):
        path = f"/dev/input/js{idx}"
        if os.path.exists(path):
            return path
    return None


def neutral_state() -> dict:
    return {
        "lx": 0.0,
        "ly": 0.0,
        "rx": 0.0,
        "ry": 0.0,
        "lt": 0.0,
        "rt": 0.0,
        "dpad_x": 0,
        "dpad_y": 0,
        "buttons": {k: False for k in ("A", "B", "X", "Y", "LB", "RB")},
    }


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Send Xbox 360 / keyboard commands over UDP to Pi virtual gamepad"
    )
    parser.add_argument("--host", default=os.environ.get("OPENDUCK_PI_HOST", "duck.local").split("@")[-1],
                        help="Pi IP/hostname (default: $OPENDUCK_PI_HOST or duck.local)")
    parser.add_argument("--port", type=int, default=5555, help="Pi UDP port (default: 5555)")
    parser.add_argument("--device", default=None, help="Joystick device (default: auto /dev/input/js*)")
    parser.add_argument("--hz", type=float, default=25.0, help="Send rate in Hz (default: 25)")
    parser.add_argument("--deadzone", type=float, default=0.08, help="Stick deadzone (default: 0.08)")
    parser.add_argument("--keyboard", action="store_true", help="Force keyboard-only mode")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target = (args.host, args.port)

    running = True

    def handle_sig(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    js: LinuxJoystick | None = None
    kb = KeyboardController()
    last_scan = 0.0
    period = 1.0 / max(1.0, args.hz)

    print(
        f"[host_gamepad_sender] Target UDP {args.host}:{args.port} @ {args.hz:.0f}Hz\n"
        "  Keyboard: W/S=fwd/back  A/D=strafe  Q/E=yaw  0/X=stop  Space=A(Pause)  Y=HeadMode  L=LB(Fast)  Up/Dn=Dpad  Ctrl+C=Quit",
        flush=True,
    )

    try:
        while running:
            t0 = time.monotonic()

            if not args.keyboard and js is None and (t0 - last_scan) > 1.0:
                last_scan = t0
                dev = find_joystick(args.device)
                if dev:
                    try:
                        js = LinuxJoystick(dev, deadzone=args.deadzone)
                        print(
                            f"\n[host_gamepad_sender] Connected gamepad: {dev} ({js.name}) "
                            f"axes={len(js.axis_map)} btns={len(js.btn_map)}",
                            flush=True,
                        )
                    except OSError as exc:
                        print(f"\n[warn] Failed to open {dev}: {exc}", file=sys.stderr, flush=True)

            if not kb.poll():
                break

            if js is not None:
                if not js.poll():
                    print("\n[host_gamepad_sender] Gamepad disconnected -> fallback to keyboard", flush=True)
                    js.close()
                    js = None

            if js is not None:
                state = js.get_state()
                src = "XBOX360"
            else:
                state = kb.get_state()
                src = "KEYB   "

            payload = json.dumps(state, separators=(",", ":")).encode("utf-8")
            sock.sendto(payload, target)

            btns = "".join(k for k, v in state["buttons"].items() if v) or "-"
            sys.stdout.write(
                f"\r[{src}] fwd={-state['ly']:+.2f} lat={-state['lx']:+.2f} yaw={-state['rx']:+.2f} "
                f"LT={state['lt']:.2f} RT={state['rt']:.2f} dpad={state['dpad_y']:+d} btn={btns:<8}"
            )
            sys.stdout.flush()

            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)
    finally:
        # Send neutral packet twice before exit so Pi stops immediately
        neutral = json.dumps(neutral_state(), separators=(",", ":")).encode("utf-8")
        for _ in range(2):
            try:
                sock.sendto(neutral, target)
            except OSError:
                pass
        if js is not None:
            js.close()
        kb.close()
        sock.close()
        print("\n[host_gamepad_sender] Sent neutral & exited.", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
