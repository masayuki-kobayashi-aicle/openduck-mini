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
PORT="${OPENDUCK_PORT:-8088}"
URL="http://127.0.0.1:${PORT}/wiring.html"
WAIT_SECONDS=15
LOG_DIR="${HOME}/Library/Logs/openduck"
LOG_FILE="${LOG_DIR}/wiring_server_$(date +%Y%m%d_%H%M%S).log"
mkdir -p "${LOG_DIR}"

if [[ ! -f "${OPENDUCK_SSH_KEY}" ]]; then
  echo "SSH 鍵 ${OPENDUCK_SSH_KEY} がありません。先に fetch_pi_key.command を開いてください。"
  echo "（サーバーは起動しますが、Pi は操作できません）"
fi

if curl -fsS -o /dev/null "${URL}" 2>/dev/null; then
  echo "サーバーは既に動いています。ブラウザを開きます: ${URL}"
  open "${URL}"
  exit 0
fi

# サーバーが応答したらブラウザを開く（バックグラウンド）
(
  for _ in $(seq "${WAIT_SECONDS}"); do
    if curl -fsS -o /dev/null "${URL}" 2>/dev/null; then open "${URL}"; exit 0; fi
    sleep 1
  done
  echo "${WAIT_SECONDS} 秒待ってもサーバーが応答しません。ログ: ${LOG_FILE}"
) &

echo "Pi: ${OPENDUCK_PI_HOST} / 鍵: ${OPENDUCK_SSH_KEY}"
echo "ログ: ${LOG_FILE}"
python3 "${REPO_DIR}/scripts/openduck_wiring_server.py" --port "${PORT}" 2>&1 | tee -a "${LOG_FILE}"
