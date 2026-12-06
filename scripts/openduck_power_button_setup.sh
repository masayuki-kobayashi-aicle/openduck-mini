#!/usr/bin/env bash
# OpenDuckMini の Pi Zero 2 W に「シャットダウンボタン」を設定する（IMU は公式どおり I2C1=GPIO2/3）。
#
# 配線: 押している間だけ導通するスイッチを GPIO5 (Pin 29) と GND (Pin 30) の間に付ける。
#   押すと gpio-shutdown が KEY_POWER を発行し、logind が poweroff する。
#   GPIO5 は I2C(GPIO2/3)・UART(GPIO14/15)・足裏SW(GPIO22/27) と衝突しない。
# 起動はボタンでは行わない（電源の入れ直し）。停止中の起動は GPIO3 固定で、GPIO3 は IMU の SCL のため。
#
# 使い方（Pi 上で root）:  sudo bash openduck_power_button_setup.sh
# 反映には再起動が必要。再起動はこのスクリプトでは行わない。何度実行しても結果は同じ。
# 過去の試行（ダイオード方式・ソフトウェア I2C 方式）の設定が残っていれば取り除いて公式構成へ戻す。
#
# I2C 速度: BNO055 はクロックストレッチを使うが、Pi のハードウェア I2C はこれを正しく扱えず、
#   既定 100kHz では読み出し失敗・温度/キャリブ値の化けが出る。10〜50kHz に下げるのが定番の対策。
#   速度は環境変数 I2C_BAUDRATE で指定する（既定 50000）。
set -euo pipefail

I2C_BAUDRATE="${I2C_BAUDRATE:-50000}"

BEGIN="# >>> openduck shutdown button >>>"
END="# <<< openduck shutdown button <<<"
BLOCK="${BEGIN}
dtoverlay=gpio-shutdown,gpio_pin=5,active_low=1,gpio_pull=up,debounce=100
${END}"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "root で実行してください (sudo)" >&2
  exit 1
fi

CFG=""
for c in /boot/firmware/config.txt /boot/config.txt; do
  if [[ -f "$c" ]]; then CFG="$c"; break; fi
done
if [[ -z "$CFG" ]]; then
  echo "config.txt が見つかりません" >&2
  exit 1
fi

NEW="$(mktemp)"
trap 'rm -f "$NEW"' EXIT

# 旧ブロック／旧行を除去 → i2c_arm を公式の on へ → 末尾の空行を整えて新ブロックを追記
sed \
  -e '/^# >>> openduck /,/^# <<< openduck /d' \
  -e '/^# openduck power button (Pin 29/d' \
  -e '/^dtoverlay=gpio-shutdown/d' \
  -e '/^dtoverlay=i2c-gpio/d' \
  -e '/^gpio=23,24=pu$/d' \
  -e "s/^dtparam=i2c_arm=off\$/dtparam=i2c_arm=on,i2c_arm_baudrate=${I2C_BAUDRATE}/" \
  -e "s/^dtparam=i2c_arm=on\(,i2c_arm_baudrate=[0-9]*\)\?\$/dtparam=i2c_arm=on,i2c_arm_baudrate=${I2C_BAUDRATE}/" \
  "$CFG" | cat -s >"$NEW"
printf '\n%s\n' "$BLOCK" >>"$NEW"

if cmp -s "$CFG" "$NEW"; then
  echo "既に設定済みです（変更しません）"
  exit 0
fi

BACKUP="${CFG}.bak-$(date +%Y%m%d-%H%M%S)"
cp -p "$CFG" "$BACKUP"
cat "$NEW" >"$CFG"

echo "更新しました: $CFG（バックアップ: $BACKUP）"
grep -n -e '^dtparam=i2c_arm' -e '^dtoverlay=' "$CFG" || true
echo "再起動後の確認: grep -A3 shutdown_button /proc/bus/input/devices ; ls /dev/i2c-1"
