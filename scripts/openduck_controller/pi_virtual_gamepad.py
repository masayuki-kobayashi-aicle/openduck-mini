#!/usr/bin/env python3
"""Virtual gamepad receiver for Raspberry Pi (OpenDuckMini v2).

Creates a Linux /dev/uinput virtual joystick whose axis/button/hat layout
matches `mini_bdx_runtime/xbox_controller.py` (unmodified Runtime v2):
  Axes:
    0 (ABS_X)  : l_x  (-32767..32767, neutral 0)
    1 (ABS_Y)  : l_y  (-32767..32767, neutral 0)
    2 (ABS_Z)  : r_x  (-32767..32767, neutral 0)
    3 (ABS_RX) : r_y  (-32767..32767, neutral 0)
    4 (ABS_RY) : rt   (-32767..32767, released -32767, pressed +32767)
    5 (ABS_RZ) : lt   (-32767..32767, released -32767, pressed +32767)
  Hat:
    0 (ABS_HAT0X, ABS_HAT0Y): -1..1 (ABS_HAT0Y=-1 -> pygame hat UP +1)
  Buttons:
    0 (BTN_A=0x130)  : A (Pause/Unpause)
    1 (BTN_B=0x131)  : B (Speaker)
    2 (BTN_C=0x132)  : unused gap (matches official xbox_controller.py)
    3 (BTN_X=0x133)  : X (Projector)
    4 (BTN_Y=0x134)  : Y (Head control mode toggle)
    5 (BTN_Z=0x135)  : unused gap (matches official xbox_controller.py)
    6 (BTN_TL=0x136) : LB (Fast walk 1.3x)
    7 (BTN_TR=0x137) : RB

Listens on UDP (default 0.0.0.0:5555) for JSON packets from
`host_gamepad_sender.py`. If no packet arrives within `--timeout` seconds,
all sticks/triggers/buttons automatically return to neutral (failsafe).
"""

import argparse
import fcntl
import json
import os
import select
import signal
import socket
import struct
import sys
import time

# Linux input event types
EV_SYN = 0x00
EV_KEY = 0x01
EV_ABS = 0x03
SYN_REPORT = 0x00

# Absolute axis codes (ordered 0..5 + hat)
ABS_X = 0x00   # axis 0 -> l_x
ABS_Y = 0x01   # axis 1 -> l_y
ABS_Z = 0x02   # axis 2 -> r_x
ABS_RX = 0x03  # axis 3 -> r_y
ABS_RY = 0x04  # axis 4 -> right_trigger
ABS_RZ = 0x05  # axis 5 -> left_trigger
ABS_HAT0X = 0x10
ABS_HAT0Y = 0x11

# Button codes (ordered 0..7 to match official xbox_controller.py indices)
BTN_A = 0x130   # button 0 -> A
BTN_B = 0x131   # button 1 -> B
BTN_C = 0x132   # button 2 -> gap
BTN_X = 0x133   # button 3 -> X
BTN_Y = 0x134   # button 4 -> Y
BTN_Z = 0x135   # button 5 -> gap
BTN_TL = 0x136  # button 6 -> LB
BTN_TR = 0x137  # button 7 -> RB

# uinput ioctl constants (Linux 64-bit aarch64 / x86_64)
UI_DEV_CREATE = 0x5501
UI_DEV_DESTROY = 0x5502
UI_DEV_SETUP = 0x405C5503     # _IOW('U', 3, struct uinput_setup [92B])
UI_ABS_SETUP = 0x401C5504     # _IOW('U', 4, struct uinput_abs_setup [28B])
UI_SET_EVBIT = 0x40045564     # _IOW('U', 100, int)
UI_SET_KEYBIT = 0x40045565    # _IOW('U', 101, int)
UI_SET_ABSBIT = 0x40045567    # _IOW('U', 103, int)

BUS_VIRTUAL = 0x06
AXIS_MIN = -32767
AXIS_MAX = 32767


def clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def float_to_stick(val: float) -> int:
    return int(round(clamp(val, -1.0, 1.0) * AXIS_MAX))


def float_to_trigger(val: float) -> int:
    # Input 0.0 (released) .. 1.0 (pressed) -> -32767 .. +32767
    norm = clamp(val, 0.0, 1.0) * 2.0 - 1.0
    return int(round(norm * AXIS_MAX))


class VirtualGamepad:
    """Pure-Python /dev/uinput virtual joystick matching OpenDuckMini v2."""

    BUTTON_MAP = {
        "A": BTN_A,
        "B": BTN_B,
        "X": BTN_X,
        "Y": BTN_Y,
        "LB": BTN_TL,
        "RB": BTN_TR,
    }

    def __init__(self, name: str = "OpenDuck Virtual Gamepad"):
        self.fd = os.open("/dev/uinput", os.O_WRONLY | os.O_NONBLOCK)
        self._btn_state = {k: 0 for k in self.BUTTON_MAP}
        self._setup_device(name)
        self.reset_neutral()

    def _setup_device(self, name: str) -> None:
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_KEY)
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_ABS)
        fcntl.ioctl(self.fd, UI_SET_EVBIT, EV_SYN)

        for btn in (BTN_A, BTN_B, BTN_C, BTN_X, BTN_Y, BTN_Z, BTN_TL, BTN_TR):
            fcntl.ioctl(self.fd, UI_SET_KEYBIT, btn)

        abs_specs = [
            (ABS_X, 0, AXIS_MIN, AXIS_MAX),
            (ABS_Y, 0, AXIS_MIN, AXIS_MAX),
            (ABS_Z, 0, AXIS_MIN, AXIS_MAX),
            (ABS_RX, 0, AXIS_MIN, AXIS_MAX),
            (ABS_RY, AXIS_MIN, AXIS_MIN, AXIS_MAX),
            (ABS_RZ, AXIS_MIN, AXIS_MIN, AXIS_MAX),
            (ABS_HAT0X, 0, -1, 1),
            (ABS_HAT0Y, 0, -1, 1),
        ]
        for code, init_val, lo, hi in abs_specs:
            fcntl.ioctl(self.fd, UI_SET_ABSBIT, code)
            # struct uinput_abs_setup { __u16 code; pad[2]; input_absinfo {6 * __s32} }
            abs_setup = struct.pack("H2x6i", code, init_val, lo, hi, 0, 0, 0)
            fcntl.ioctl(self.fd, UI_ABS_SETUP, abs_setup)

        name_bytes = name.encode("utf-8")[:79]
        # struct uinput_setup { input_id {4 * __u16}; char name[80]; __u32 ff_effects_max; }
        dev_setup = struct.pack("4H80sI", BUS_VIRTUAL, 0x1209, 0xD0CC, 1, name_bytes, 0)
        fcntl.ioctl(self.fd, UI_DEV_SETUP, dev_setup)
        fcntl.ioctl(self.fd, UI_DEV_CREATE)

    def _emit(self, ev_type: int, code: int, value: int) -> None:
        now = time.time()
        sec = int(now)
        usec = int((now - sec) * 1_000_000)
        ev = struct.pack("qqHHi", sec, usec, ev_type, code, int(value))
        os.write(self.fd, ev)

    def _sync(self) -> None:
        self._emit(EV_SYN, SYN_REPORT, 0)

    def apply_state(self, state: dict) -> None:
        # Sticks: expected in [-1.0, 1.0] (raw joystick convention:
        # lx: -1=left, +1=right; ly: -1=up/fwd, +1=down/back;
        # rx: -1=left/CCW, +1=right/CW; ry: -1=up, +1=down)
        self._emit(EV_ABS, ABS_X, float_to_stick(float(state.get("lx", 0.0))))
        self._emit(EV_ABS, ABS_Y, float_to_stick(float(state.get("ly", 0.0))))
        self._emit(EV_ABS, ABS_Z, float_to_stick(float(state.get("rx", 0.0))))
        self._emit(EV_ABS, ABS_RX, float_to_stick(float(state.get("ry", 0.0))))
        # Triggers: expected in [0.0, 1.0]
        self._emit(EV_ABS, ABS_RY, float_to_trigger(float(state.get("rt", 0.0))))
        self._emit(EV_ABS, ABS_RZ, float_to_trigger(float(state.get("lt", 0.0))))
        # D-pad: dpad_y = +1 (up), -1 (down), 0 (neutral) -> evdev ABS_HAT0Y is inverted (-1=up)
        dpad_x = int(clamp(int(state.get("dpad_x", 0)), -1, 1))
        dpad_y = int(clamp(int(state.get("dpad_y", 0)), -1, 1))
        self._emit(EV_ABS, ABS_HAT0X, dpad_x)
        self._emit(EV_ABS, ABS_HAT0Y, -dpad_y)

        buttons = state.get("buttons", {})
        for key, code in self.BUTTON_MAP.items():
            val = 1 if buttons.get(key, False) else 0
            if val != self._btn_state[key]:
                self._emit(EV_KEY, code, val)
                self._btn_state[key] = val

        self._sync()

    def reset_neutral(self) -> None:
        self.apply_state(
            {
                "lx": 0.0,
                "ly": 0.0,
                "rx": 0.0,
                "ry": 0.0,
                "lt": 0.0,
                "rt": 0.0,
                "dpad_x": 0,
                "dpad_y": 0,
                "buttons": {k: False for k in self.BUTTON_MAP},
            }
        )

    def close(self) -> None:
        if self.fd is not None:
            try:
                self.reset_neutral()
                fcntl.ioctl(self.fd, UI_DEV_DESTROY)
            except OSError:
                pass
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None


def main() -> int:
    parser = argparse.ArgumentParser(
        description="OpenDuckMini v2 Pi virtual gamepad UDP receiver (/dev/uinput)"
    )
    parser.add_argument("--bind", default="0.0.0.0", help="UDP bind address")
    parser.add_argument("--port", type=int, default=5555, help="UDP port (default: 5555)")
    parser.add_argument(
        "--timeout",
        type=float,
        default=0.5,
        help="Failsafe neutral timeout in seconds when packets stop (default: 0.5)",
    )
    parser.add_argument("--verbose", action="store_true", help="Log received packets")
    args = parser.parse_args()

    try:
        vpad = VirtualGamepad()
    except PermissionError:
        print(
            "ERROR: Cannot open /dev/uinput (permission denied). "
            "Add /etc/udev/rules.d/99-uinput.rules or run with sudo.",
            file=sys.stderr,
        )
        return 1

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((args.bind, args.port))
    sock.setblocking(False)

    running = True

    def handle_sig(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    print(
        f"[pi_virtual_gamepad] Ready: /dev/uinput created, listening UDP {args.bind}:{args.port} "
        f"(failsafe timeout={args.timeout}s)",
        flush=True,
    )

    last_rx = 0.0
    active = False
    peer = None

    try:
        while running:
            rlist, _, _ = select.select([sock], [], [], 0.05)
            now = time.monotonic()

            if rlist:
                # Drain buffered packets so we always apply the latest state
                latest_data = None
                while True:
                    try:
                        data, addr = sock.recvfrom(2048)
                        latest_data = data
                        peer = addr
                    except BlockingIOError:
                        break
                if latest_data is not None:
                    try:
                        state = json.loads(latest_data.decode("utf-8"))
                        if isinstance(state, dict):
                            vpad.apply_state(state)
                            if not active:
                                print(f"[pi_virtual_gamepad] Connected from {peer[0]}:{peer[1]}", flush=True)
                            active = True
                            last_rx = now
                            if args.verbose:
                                print(f"[rx] {state}", flush=True)
                    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                        if args.verbose:
                            print(f"[warn] bad packet: {exc}", file=sys.stderr, flush=True)

            if active and (now - last_rx) > args.timeout:
                vpad.reset_neutral()
                active = False
                print(
                    f"[pi_virtual_gamepad] Timeout ({args.timeout}s) -> FAILSAFE NEUTRAL",
                    flush=True,
                )
    finally:
        sock.close()
        vpad.close()
        print("[pi_virtual_gamepad] Stopped and destroyed virtual gamepad.", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
