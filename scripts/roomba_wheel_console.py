#!/usr/bin/env python3
"""ルンバ 622 車輪モジュール動作確認用のキー操作スクリプト（Linux / macOS）。

firmware/roomba_wheel_test/main.py を載せたマイコンに、USB シリアルで指令を送る。
キー: w/s = 前進/後退の速度を増減、a/d = 左/右へ旋回、スペース = 停止、q = 終了。
指令は 100 ms ごとに送り続ける（マイコン側は 500 ms 途切れると止まる）。
実機（モーター）を動かす。通電前の確認は docs/roomba-622.md の 2.7 を参照。
"""
import argparse
import select
import sys
import termios
import time
import tty

try:
    import serial
except ImportError:
    sys.exit("pyserial が必要です: pip install pyserial")

STEP = 10


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("port", help="例: /dev/ttyACM0")
    ap.add_argument("--max", type=int, default=100, help="速度の上限 0-255（既定 100）")
    args = ap.parse_args()

    ser = serial.Serial(args.port, 115200, timeout=0.05)
    ser.write(b"S\n")
    ser.write(("MAX %d\n" % max(0, min(255, args.max))).encode())
    speed = turn = 0
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    last = 0.0
    try:
        print("w/s: 速度  a/d: 旋回  space: 停止  q: 終了")
        while True:
            if select.select([sys.stdin], [], [], 0.02)[0]:
                k = sys.stdin.read(1)
                if k == "q":
                    break
                elif k == "w":
                    speed += STEP
                elif k == "s":
                    speed -= STEP
                elif k == "a":
                    turn -= STEP
                elif k == "d":
                    turn += STEP
                elif k == " ":
                    speed = turn = 0
            l, r = speed + turn, speed - turn
            now = time.time()
            if now - last >= 0.1:
                ser.write(("L %d R %d\n" % (l, r)).encode())
                last = now
                resp = ser.readline().decode(errors="replace").strip()
                print("\rL=%4d R=%4d  %-30s" % (l, r, resp), end="", flush=True)
    finally:
        ser.write(b"S\n")
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        ser.close()
        print("\n停止しました")


if __name__ == "__main__":
    main()
