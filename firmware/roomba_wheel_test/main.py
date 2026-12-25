# ルンバ 622 車輪モジュールの動作確認用ファームウェア（RP2040-Zero + MicroPython）。
# DRV8871 ×2 の IN1・IN2 を PWM で駆動する。USB シリアル（REPL と同じ口）で PC から指令する。
#
# 指令（1 行 1 コマンド）:
#   L <n> R <n>   左右の速度。範囲 -255〜255（正で前進。上限は MAX で制限される）
#   S             左右とも停止（コースト）
#   MAX <n>       速度の上限（0〜255）。起動時は 100
#   ?             状態を返す
# 返答は 1 行（"OK ..." または "ERR ..."）。
#
# 安全: 起動時は IN1=IN2=Low。WATCHDOG_MS の間コマンドが来なければ停止する。
# 速度の変化量は RAMP_STEP / 10 ms に制限する。停止（コースト）は、すぐに行う。
import sys
import time
import select
from machine import Pin, PWM, WDT

# ピン割り当て（配線を変えたらここを直す）
PIN_L_IN1, PIN_L_IN2 = 2, 3   # GP2, GP3 → 左 DRV8871 の IN1, IN2
PIN_R_IN1, PIN_R_IN2 = 4, 5   # GP4, GP5 → 右 DRV8871 の IN1, IN2

PWM_HZ = 20000       # 可聴域の外（仮定）
WATCHDOG_MS = 500    # コマンドが途切れたら止めるまでの時間
RAMP_STEP = 4        # 10 ms ごとの速度の最大変化量（0→255 まで約 0.64 秒）
TICK_MS = 10
DEFAULT_MAX = 100    # 初回テストの上限（約 40%）


class Motor:
    def __init__(self, p1, p2):
        self.a = PWM(Pin(p1, Pin.OUT, value=0), freq=PWM_HZ, duty_u16=0)
        self.b = PWM(Pin(p2, Pin.OUT, value=0), freq=PWM_HZ, duty_u16=0)
        self.speed = 0

    def set(self, v):
        self.speed = v
        duty = abs(v) * 65535 // 255
        if v > 0:      # IN1=PWM, IN2=Low: 正転
            self.b.duty_u16(0)
            self.a.duty_u16(duty)
        elif v < 0:    # IN1=Low, IN2=PWM: 逆転
            self.a.duty_u16(0)
            self.b.duty_u16(duty)
        else:          # 両方 Low: コースト
            self.a.duty_u16(0)
            self.b.duty_u16(0)


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def step_toward(cur, target):
    if target > cur:
        return min(cur + RAMP_STEP, target)
    return max(cur - RAMP_STEP, target)


left = Motor(PIN_L_IN1, PIN_L_IN2)
right = Motor(PIN_R_IN1, PIN_R_IN2)
target_l = target_r = 0
max_speed = DEFAULT_MAX
last_cmd = time.ticks_ms()
stopped_by_wd = False

poll = select.poll()
poll.register(sys.stdin, select.POLLIN)
buf = ""
wdt = WDT(timeout=2000)   # 本体が固まったら再起動（再起動後は停止状態から始まる）


def reply(s):
    sys.stdout.write(s + "\n")


def handle(line):
    global target_l, target_r, max_speed, last_cmd, stopped_by_wd
    t = line.split()
    if not t:
        return
    cmd = t[0].upper()
    try:
        if cmd == "L" and len(t) == 4 and t[2].upper() == "R":
            target_l = clamp(int(t[1]), -max_speed, max_speed)
            target_r = clamp(int(t[3]), -max_speed, max_speed)
            last_cmd = time.ticks_ms()
            stopped_by_wd = False
            reply("OK L %d R %d" % (target_l, target_r))
        elif cmd == "S":
            target_l = target_r = 0
            left.set(0)
            right.set(0)
            last_cmd = time.ticks_ms()
            reply("OK STOP")
        elif cmd == "MAX" and len(t) == 2:
            max_speed = clamp(int(t[1]), 0, 255)
            reply("OK MAX %d" % max_speed)
        elif cmd == "?":
            reply("OK L %d R %d MAX %d WD %d" % (left.speed, right.speed, max_speed, 1 if stopped_by_wd else 0))
        else:
            reply("ERR unknown")
    except ValueError:
        reply("ERR value")


next_tick = time.ticks_add(time.ticks_ms(), TICK_MS)
while True:
    wdt.feed()
    while poll.poll(0):
        ch = sys.stdin.read(1)
        if ch in ("\n", "\r"):
            handle(buf)
            buf = ""
        else:
            buf += ch
            if len(buf) > 64:
                buf = ""
    now = time.ticks_ms()
    if time.ticks_diff(now, last_cmd) > WATCHDOG_MS:
        if not stopped_by_wd and (left.speed or right.speed or target_l or target_r):
            stopped_by_wd = True
        target_l = target_r = 0
        left.set(0)     # ウォッチドッグ停止は、ランプなしでコースト
        right.set(0)
    elif time.ticks_diff(now, next_tick) >= 0:
        next_tick = time.ticks_add(next_tick, TICK_MS)
        left.set(step_toward(left.speed, target_l))
        right.set(step_toward(right.speed, target_r))
    time.sleep_ms(1)
