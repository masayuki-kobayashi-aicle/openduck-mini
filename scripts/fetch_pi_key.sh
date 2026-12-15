#!/usr/bin/env bash
# この Mac から Pi（duck@duck.local）へ鍵だけで入れるようにする。
#   1. まず Mac に既にある鍵（id_ed25519_openduck_mini）で入れるか試す。
#   2. 入れないときは原因を分ける：(a) 名前解決できない (b) 鍵が Pi に未登録 (c) その他。
#   3. (b) のときだけ、ThinkPad（Tailscale）から id_ed25519_openduck_pi を取得して試し直す。
# 使えた鍵のパスを記録し、start_wiring_server.sh がそれを使う。結果はログに残す。
# 秘密鍵の中身は画面にもログにも出さない。
set -uo pipefail

PI_HOST="${OPENDUCK_PI_HOST:-duck@duck.local}"
SSH_DIR="${HOME}/.ssh"
MAC_KEY="${SSH_DIR}/id_ed25519_openduck_mini"            # Mac に既にある Pi 用の鍵
PI_KEY_NAME="id_ed25519_openduck_pi"                      # ThinkPad にある Pi 用の鍵
PI_KEY="${SSH_DIR}/${PI_KEY_NAME}"
SOURCE_HOST="${OPENDUCK_KEY_SOURCE:-thinkpad-x13}"  # 鍵を持っている ThinkPad（~/.ssh/config の Host 名。Tailscale 経由）
SOURCE_IDENTITY="${OPENDUCK_KEY_SOURCE_IDENTITY:-${SSH_DIR}/id_ed25519_thinkpad_x13}"
REMOTE_KEY_PATH=".ssh/${PI_KEY_NAME}"                     # ThinkPad のホームからの相対パス
CONNECT_TIMEOUT=10
STATE_DIR="${HOME}/Library/Application Support/openduck"
KEY_RECORD="${STATE_DIR}/pi_ssh_key_path"                 # 使えた鍵のパス（start_wiring_server.sh が読む）
LOG_DIR="${HOME}/Library/Logs/openduck"
LOG_FILE="${LOG_DIR}/fetch_pi_key_$(date +%Y%m%d_%H%M%S).log"

EXIT_OK=0
EXIT_FETCH_FAILED=1
EXIT_UNRESOLVED=2
EXIT_REJECTED=3
EXIT_OTHER=4

mkdir -p "${LOG_DIR}" "${STATE_DIR}"
umask 077
mkdir -p "${SSH_DIR}"
chmod 700 "${SSH_DIR}"

log() { printf '%s %s\n' "$(date '+%F %T')" "$*" | tee -a "${LOG_FILE}"; }
finish() { log "結果: $1"; log "ログ: ${LOG_FILE}"; exit "$2"; }

# 鍵で Pi に入れるか試す。戻り値: 0 成功 / 2 名前解決できない / 3 鍵が拒否された / 4 その他
try_pi() {
  local key="$1" err
  log "接続確認: ssh -o BatchMode=yes -i ${key} ${PI_HOST} true"
  err="$(ssh -o BatchMode=yes -o ConnectTimeout="${CONNECT_TIMEOUT}" \
    -o StrictHostKeyChecking=accept-new -o IdentitiesOnly=yes \
    -i "${key}" "${PI_HOST}" true 2>&1 >/dev/null)"
  local status=$?
  [[ -n "${err}" ]] && printf '%s\n' "${err}" >>"${LOG_FILE}"
  if [[ ${status} -eq 0 ]]; then return 0; fi
  if grep -q -i -e "could not resolve hostname" -e "nodename nor servname" <<<"${err}"; then return 2; fi
  if grep -q -i -e "permission denied" <<<"${err}"; then return 3; fi
  return 4
}

record_key() {
  printf '%s\n' "$1" >"${KEY_RECORD}"
  log "使う鍵を記録: ${KEY_RECORD} → $1"
}

report_failure() {
  case "$1" in
    2) log "(a) ${PI_HOST#*@} の名前解決ができない。Pi の電源と、Mac が Pi と同じ LAN にいるかを確認する。"
       finish "Pi への接続は未確認（名前解決できない）" "${EXIT_UNRESOLVED}" ;;
    3) log "(b) 鍵が Pi に登録されていない（Permission denied）。"
       finish "Pi が鍵を受け付けない" "${EXIT_REJECTED}" ;;
    *) log "(c) 名前解決・鍵以外の理由で入れない（タイムアウトなど）。上の ssh の出力を見る。"
       finish "Pi への接続は失敗（その他）" "${EXIT_OTHER}" ;;
  esac
}

fetch_pi_key_from_thinkpad() {
  local tmp="${PI_KEY}.download" source_opts=()
  log "ThinkPad から取得: ${SOURCE_HOST}:${REMOTE_KEY_PATH}"
  if [[ -f "${SOURCE_IDENTITY}" ]]; then
    source_opts=(-o IdentitiesOnly=yes -i "${SOURCE_IDENTITY}")
    log "ThinkPad への接続に使う鍵: ${SOURCE_IDENTITY}"
  fi
  if ! scp -q -o BatchMode=yes -o ConnectTimeout="${CONNECT_TIMEOUT}" -o StrictHostKeyChecking=accept-new \
      "${source_opts[@]}" "${SOURCE_HOST}:${REMOTE_KEY_PATH}" "${tmp}" 2>>"${LOG_FILE}"; then
    rm -f "${tmp}"
    log "ThinkPad から鍵を取得できなかった。Tailscale が両方で接続中か、ThinkPad がこの Mac の鍵を受け付けるかを確認する。"
    return 1
  fi
  chmod 600 "${tmp}"
  # 鍵として読めるか（公開鍵を導出できるか）だけ確かめる。中身は出さない。
  if ! ssh-keygen -y -P "" -f "${tmp}" >/dev/null 2>>"${LOG_FILE}"; then
    rm -f "${tmp}"
    log "取得したファイルがパスフレーズ無しの秘密鍵として読めない。"
    return 1
  fi
  mv -f "${tmp}" "${PI_KEY}"
  log "保存: ${PI_KEY}（権限 600）／指紋: $(ssh-keygen -l -f "${PI_KEY}" 2>/dev/null)"
}

# 1. Mac に既にある鍵で試す
if [[ -f "${MAC_KEY}" ]]; then
  try_pi "${MAC_KEY}"
  result=$?
  if [[ ${result} -eq 0 ]]; then
    record_key "${MAC_KEY}"
    finish "成功（Mac の既存の鍵で ${PI_HOST} に入れた。ThinkPad からの取得は不要）" "${EXIT_OK}"
  fi
  [[ ${result} -ne 3 ]] && report_failure "${result}"
  log "(b) Mac の既存の鍵 ${MAC_KEY} は Pi に登録されていない。ThinkPad の鍵を使う。"
else
  log "Mac に ${MAC_KEY} が無い。ThinkPad の鍵を使う。"
fi

# 2. ThinkPad の鍵（既に取得済みなら取り直すか聞く）
if [[ -f "${PI_KEY}" ]]; then
  read -r -n 1 -p "${PI_KEY} は既にあります。取り直しますか？ [y/N] " answer; echo
  if [[ "${answer}" == [yY] ]]; then
    fetch_pi_key_from_thinkpad || finish "失敗（ThinkPad から取得できない）" "${EXIT_FETCH_FAILED}"
  else
    log "既存の ${PI_KEY} を使う（取得は省略）"
  fi
else
  fetch_pi_key_from_thinkpad || finish "失敗（ThinkPad から取得できない）" "${EXIT_FETCH_FAILED}"
fi
chmod 600 "${PI_KEY}"

try_pi "${PI_KEY}"
result=$?
if [[ ${result} -eq 0 ]]; then
  record_key "${PI_KEY}"
  finish "成功（ThinkPad の鍵で ${PI_HOST} に入れた）" "${EXIT_OK}"
fi
report_failure "${result}"
