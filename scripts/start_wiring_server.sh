#!/usr/bin/env bash
# この Mac で配線・較正サーバーを起動し、ブラウザで wiring.html を開く。
# 止めるときはこのウィンドウを閉じるか Ctrl+C。
set -uo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export OPENDUCK_PI_HOST="${OPENDUCK_PI_HOST:-duck@duck.local}"
# 鍵: 環境変数 → fetch_pi_key.sh が記録した「Pi に入れた鍵」→ Mac の既存の鍵 → ThinkPad から取得した鍵
KEY_RECORD="${HOME}/Library/Application Support/openduck/pi_ssh_key_path"
default_key="${HOME}/.ssh/id_ed25519_openduck_pi"
if [[ -s "${KEY_RECORD}" ]]; then
  default_key="$(head -n 1 "${KEY_RECORD}")"
elif [[ -f "${HOME}/.ssh/id_ed25519_openduck_mini" ]]; then
  default_key="${HOME}/.ssh/id_ed25519_openduck_mini"
fi
export OPENDUCK_SSH_KEY="${OPENDUCK_SSH_KEY:-${default_key}}"
FIRST_PORT="${OPENDUCK_PORT:-8088}"   # 8088 は Orca アプリが使うことがある。使用中なら次の番号へ進む
PORT_TRIES=20                          # 何番先まで空きを探すか
WAIT_SECONDS=15
PAGE="wiring.html"
PAGE_MARKER="OpenDuckMini"             # wiring.html の <title> に含まれる。自分のサーバーかの判定に使う
LOG_DIR="${HOME}/Library/Logs/openduck"
LOG_FILE="${LOG_DIR}/wiring_server_$(date +%Y%m%d_%H%M%S).log"
mkdir -p "${LOG_DIR}"

page_url() { printf 'http://127.0.0.1:%s/%s' "$1" "${PAGE}"; }

# そのポートで、このサーバー（wiring.html）が応答しているか
is_our_server() {
  # パイプ + grep -q は pipefail で curl の SIGPIPE を失敗と数えるので、いったん変数に受ける
  local body
  body="$(curl -fsS --noproxy '*' -m 2 "$(page_url "$1")" 2>/dev/null)" || return 1
  [[ "${body}" == *"${PAGE_MARKER}"* ]]
}

# そのポートを 127.0.0.1 で使えるか（他のアプリが待ち受けていないか）
is_port_free() {
  # サーバー（HTTPServer）と同じく SO_REUSEADDR を付け、TIME_WAIT だけのポートは空きと見る
  python3 -c 'import socket,sys; s=socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(("127.0.0.1", int(sys.argv[1]))); s.close()' "$1" 2>/dev/null
}

if [[ ! -f "${OPENDUCK_SSH_KEY}" ]]; then
  echo "SSH 鍵 ${OPENDUCK_SSH_KEY} がありません。先に fetch_pi_key.command を開いてください。"
  echo "（サーバーは起動しますが、Pi は操作できません）"
fi

PORT=""
for ((p = FIRST_PORT; p < FIRST_PORT + PORT_TRIES; p++)); do
  if is_our_server "${p}"; then
    echo "サーバーは既にポート ${p} で動いています。ブラウザを開きます: $(page_url "${p}")"
    open "$(page_url "${p}")"
    exit 0
  fi
  if is_port_free "${p}"; then PORT="${p}"; break; fi
  echo "ポート ${p} は他のアプリが使用中です。次の番号を試します。"
done
if [[ -z "${PORT}" ]]; then
  echo "ポート ${FIRST_PORT}〜$((FIRST_PORT + PORT_TRIES - 1)) に空きがありません。" | tee -a "${LOG_FILE}"
  exit 1
fi
URL="$(page_url "${PORT}")"

# サーバーが応答したらブラウザを開く（バックグラウンド）。サーバーが先に終わったら黙って止まる。
(
  for _ in $(seq "${WAIT_SECONDS}"); do
    if is_our_server "${PORT}"; then open "${URL}"; exit 0; fi
    sleep 1
  done
  echo "${WAIT_SECONDS} 秒待ってもサーバーが応答しません（${URL}）。ログ: ${LOG_FILE}"
) &
waiter_pid=$!

echo "Pi: ${OPENDUCK_PI_HOST} / 鍵: ${OPENDUCK_SSH_KEY}"
echo "URL: ${URL}"
echo "ログ: ${LOG_FILE}"
python3 "${REPO_DIR}/scripts/openduck_wiring_server.py" --port "${PORT}" 2>&1 | tee -a "${LOG_FILE}"
status=${PIPESTATUS[0]}
kill "${waiter_pid}" 2>/dev/null
exit "${status}"
