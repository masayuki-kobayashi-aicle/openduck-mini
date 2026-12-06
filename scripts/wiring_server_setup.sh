#!/usr/bin/env bash
# wiring / 吊るしテスト サーバー（openduck_wiring_server.py）を systemd ユーザーサービスとして自動起動する。
#   使い方:  bash scripts/wiring_server_setup.sh            # 導入（冪等）
#            bash scripts/wiring_server_setup.sh --uninstall # 削除
#   環境変数: REPO_DIR（既定: このスクリプトのあるリポジトリ）— サーバーを動かすリポジトリの場所
#            OPENDUCK_BIND（既定 127.0.0.1）— 待ち受けアドレス。他の PC から開くなら、信頼できる回線（VPN など）の IP を指定する
# ユーザーサービスなので sudo は不要。ただし再起動後にログインなしで起動するには linger が必要。
set -euo pipefail

[ "$(uname -s)" = "Linux" ] || { echo "Linux 専用です"; exit 0; }

REPO_DIR="${REPO_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
UNIT_NAME="openduck-wiring.service"
UNIT_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
UNIT_PATH="$UNIT_DIR/$UNIT_NAME"
BIND="${OPENDUCK_BIND:-127.0.0.1}"

if [ "${1:-}" = "--uninstall" ]; then
  systemctl --user disable --now "$UNIT_NAME" 2>/dev/null || true
  rm -f "$UNIT_PATH"
  systemctl --user daemon-reload
  echo "削除しました: $UNIT_PATH"
  exit 0
fi

[ -f "$REPO_DIR/scripts/openduck_wiring_server.py" ] || { echo "サーバーが見つかりません: $REPO_DIR/scripts/openduck_wiring_server.py"; exit 1; }
[ -d "$REPO_DIR/docs/openduck-mini" ] || { echo "配信ディレクトリがありません: $REPO_DIR/docs/openduck-mini"; exit 1; }

mkdir -p "$UNIT_DIR"
# 指定した IP（VPN など）が上がる前に起動すると bind に失敗して終了する → Restart=always で上がるまで再試行する
cat > "$UNIT_PATH" <<UNIT
[Unit]
Description=OpenDuckMini wiring / hang-test server (${BIND}:8088)

[Service]
WorkingDirectory=$REPO_DIR
ExecStart=/usr/bin/python3 $REPO_DIR/scripts/openduck_wiring_server.py --bind $BIND --directory $REPO_DIR/docs/openduck-mini
Restart=always
RestartSec=5
TimeoutStopSec=10

[Install]
WantedBy=default.target
UNIT

systemctl --user daemon-reload
systemctl --user enable --now "$UNIT_NAME"

if [ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null)" != "yes" ]; then
  echo "警告: linger が無効です。再起動後にログインするまでサーバーは起動しません。 'sudo loginctl enable-linger $USER' を実行してください。"
fi
echo "導入しました: $UNIT_PATH （$REPO_DIR）"
systemctl --user --no-pager status "$UNIT_NAME" | head -5
