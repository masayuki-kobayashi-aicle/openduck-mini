#!/usr/bin/env bash
# OpenDuckMini の Pi 上に、仮想ゲームパッドと歩行プログラムの systemd ユニットを入れる。
#
#   openduck-gamepad.service  UDP(5555)で受けたリモコン入力を /dev/uinput の仮想ゲームパッドにする。
#                             無害（脚は動かさない）なので常に有効化する。
#   openduck-walk.service     公式 ONNX で歩行する。起動すると turn_on() でサーボにトルクがかかり立ち上がる。
#                             既定では有効化しない（ENABLE_WALK=1 のときだけ boot 時に自動起動する）。
#                             手動の開始/停止は `sudo systemctl start|stop openduck-walk`。
#
# 停止時の安全: 歩行サービスは SIGINT で止める（公式スクリプトの KeyboardInterrupt 経路を通す）。
#   そのあと ExecStopPost で必ず turn_off.py を走らせ、全サーボのトルクを切る。
#   クラッシュ・shutdown・`systemctl stop` のどれでも、サーボが力を入れたまま固まらない。
#
# 作業ディレクトリは $HOME にする。raw_imu.py が imu_calib_data.pkl を相対パスで読むため。
#
# 使い方（Pi 上で root）:  sudo bash openduck_autostart_setup.sh
#   環境変数: RUN_USER(既定 duck) / ONNX(既定 $HOME/models/BEST_WALK_ONNX_2.onnx) / ENABLE_WALK(既定 0)
# 何度実行しても結果は同じ。サービスの起動はこのスクリプトでは行わない（歩行は特に）。
set -euo pipefail

RUN_USER="${RUN_USER:-duck}"
HOME_DIR="$(getent passwd "$RUN_USER" | cut -d: -f6)"
ONNX="${ONNX:-${HOME_DIR}/models/BEST_WALK_ONNX_2.onnx}"
ENABLE_WALK="${ENABLE_WALK:-0}"

RUNTIME="${HOME_DIR}/Open_Duck_Mini_Runtime"
PY="${HOME_DIR}/venv-duck/bin/python"
UNIT_DIR=/etc/systemd/system

if [[ "$(id -u)" -ne 0 ]]; then
  echo "root で実行してください (sudo)" >&2
  exit 1
fi

for f in "$PY" "${RUNTIME}/scripts/v2_rl_walk_mujoco.py" "${RUNTIME}/scripts/turn_off.py" \
         "${HOME_DIR}/pi_virtual_gamepad.py" "$ONNX"; do
  if [[ ! -e "$f" ]]; then
    echo "見つかりません: $f" >&2
    exit 1
  fi
done

write_unit() {
  local name="$1" body
  body="$(cat)"
  if [[ -f "${UNIT_DIR}/${name}" ]] && [[ "$(cat "${UNIT_DIR}/${name}")" == "$body" ]]; then
    echo "変更なし: ${name}"
    return
  fi
  printf '%s\n' "$body" >"${UNIT_DIR}/${name}"
  echo "更新: ${UNIT_DIR}/${name}"
}

write_unit openduck-gamepad.service <<EOF
[Unit]
Description=OpenDuckMini virtual gamepad (UDP -> /dev/uinput)
After=network-online.target

[Service]
User=${RUN_USER}
WorkingDirectory=${HOME_DIR}
ExecStart=${PY} ${HOME_DIR}/pi_virtual_gamepad.py
Restart=on-failure
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

write_unit openduck-walk.service <<EOF
[Unit]
Description=OpenDuckMini RL walk (stops with servo torque OFF)
After=openduck-gamepad.service
Wants=openduck-gamepad.service

[Service]
User=${RUN_USER}
WorkingDirectory=${HOME_DIR}
ExecStart=${PY} ${RUNTIME}/scripts/v2_rl_walk_mujoco.py --onnx_model_path ${ONNX}
# 公式スクリプトは SIGINT(KeyboardInterrupt)でだけ後始末する。SIGTERM のままだと素通りで死ぬ。
KillSignal=SIGINT
TimeoutStopSec=10
# どう止まっても全サーボのトルクを切る（先頭の - は、これ自体が失敗しても停止処理を続ける）
ExecStopPost=-${PY} ${RUNTIME}/scripts/turn_off.py
# 異常終了のあと勝手に立ち上がって動かない
Restart=no

[Install]
WantedBy=multi-user.target
EOF

systemctl daemon-reload
systemctl enable openduck-gamepad.service
if [[ "$ENABLE_WALK" == "1" ]]; then
  systemctl enable openduck-walk.service
  echo "歩行サービスを boot 時の自動起動にしました"
else
  systemctl disable openduck-walk.service 2>/dev/null || true
  echo "歩行サービスは自動起動しません（手動: sudo systemctl start openduck-walk）"
fi
systemctl is-enabled openduck-gamepad.service openduck-walk.service || true
