#!/usr/bin/env bash
# ロボット側（Pi）の Runtime を、このリポジトリが固定している fork のコミットに揃える。
#
#   使い方（ホスト PC で）:
#     bash scripts/runtime_setup.sh            # 確認のみ（Pi を変更しない）。差を報告する
#     bash scripts/runtime_setup.sh --apply    # Pi の Runtime を固定コミットに揃える
#
#   固定コミット: このリポジトリのサブモジュール third_party/Open_Duck_Mini_Runtime が指すコミット。
#   環境変数（wiring サーバーと同じ）: OPENDUCK_PI_HOST（既定 duck@duck.local）/ OPENDUCK_SSH_KEY（既定 ~/.ssh/id_ed25519）
#            RUNTIME_DIR（Pi 上の Runtime の場所。既定 ~/Open_Duck_Mini_Runtime）
#            RUNTIME_URL（fork の URL。既定はサブモジュールの URL）
#
# --apply がすること: Runtime が無ければ fork を clone する。あれば fetch して固定コミットを checkout する。
# --apply がしないこと:
#   ・サービスの起動・停止・再起動（歩行中のコードを差し替えないよう、止めてから実行する）
#   ・サーボのトルクの操作、duck_config.json などの機体ごとの設定（校正値）の変更
#   ・Pi 上に未コミットの変更や未 push のコミットがあるとき（失われるので、中止する。先に回収する）
# 何度実行しても結果は同じ。実機に触れる作業なので、SAFETY.md に従う（歩行を止め、人が見ている所で行う）。
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SUB=third_party/Open_Duck_Mini_Runtime
PI_HOST="${OPENDUCK_PI_HOST:-duck@duck.local}"
SSH_KEY="${OPENDUCK_SSH_KEY:-$HOME/.ssh/id_ed25519}"
APPLY=0
case "${1:-}" in
  "") ;;
  --apply) APPLY=1 ;;
  -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
  *) echo "不明な引数: $1（--apply か、引数なし）" >&2; exit 2 ;;
esac

# 固定コミットと URL（サブモジュールから読む。ここに直書きしない）
PIN="$(git -C "$REPO_DIR" ls-tree HEAD "$SUB" | awk '{print $3}')"
URL_DEFAULT="$(git -C "$REPO_DIR" config -f .gitmodules --get "submodule.$SUB.url" 2>/dev/null || true)"
[ -z "$URL_DEFAULT" ] && URL_DEFAULT="$(git config -f "$REPO_DIR/.gitmodules" --get "submodule.$SUB.url")"
RUNTIME_URL="${RUNTIME_URL:-$URL_DEFAULT}"
RUNTIME_DIR="${RUNTIME_DIR:-\$HOME/Open_Duck_Mini_Runtime}"
[[ "$PIN" =~ ^[0-9a-f]{40}$ ]] || { echo "固定コミットを読めません（サブモジュールが無い？）: '$PIN'" >&2; exit 1; }

# Pi でコマンドを実行する。RUNNER を指定すると、ssh の代わりにそれを使う（テスト用）。
remote() {
  if [ -n "${RUNNER:-}" ]; then $RUNNER "$1"; else
    ssh -i "$SSH_KEY" -o BatchMode=yes -o ConnectTimeout=8 "$PI_HOST" "$1"; fi
}

echo "固定コミット : $PIN"
echo "fork         : $RUNTIME_URL"
echo "Pi の場所    : ${RUNTIME_DIR}（${PI_HOST}）"

STATE="$(remote "
d=\"$RUNTIME_DIR\"
if [ ! -d \"\$d/.git\" ]; then echo MISSING; exit 0; fi
cd \"\$d\" || exit 1
echo HEAD=\$(git rev-parse HEAD)
echo DIRTY=\$(git status --porcelain | wc -l)
echo AHEAD=\$(git log --oneline --branches --not --remotes 2>/dev/null | wc -l)
echo URL=\$(git remote get-url origin 2>/dev/null)
")"

if grep -q '^MISSING' <<<"$STATE"; then
  echo "状態: Runtime がありません → --apply で fork を clone して固定コミットにします"
  CUR=""
else
  CUR="$(sed -n 's/^HEAD=//p' <<<"$STATE")"; DIRTY="$(sed -n 's/^DIRTY=//p' <<<"$STATE")"
  AHEAD="$(sed -n 's/^AHEAD=//p' <<<"$STATE")"; PURL="$(sed -n 's/^URL=//p' <<<"$STATE")"
  echo "Pi の現在    : $CUR（origin: $PURL）"
  if [ "$CUR" = "$PIN" ] && [ "${DIRTY:-0}" = 0 ]; then echo "状態: 固定コミットと一致しています。何もしません"; exit 0; fi
  echo "状態: 一致していません（未コミットの変更 ${DIRTY} 件、未 push のコミット ${AHEAD} 件）"
  if [ "${DIRTY:-0}" != 0 ] || [ "${AHEAD:-0}" != 0 ]; then
    echo "      Pi 上に回収していない変更があります。--apply は中止します。先に fork へ回収してください" >&2
    [ "$APPLY" = 1 ] && exit 3
  fi
fi

if [ "$APPLY" != 1 ]; then echo "（確認のみ。変更するには --apply）"; exit 0; fi

remote "
set -e
d=\"$RUNTIME_DIR\"
if [ ! -d \"\$d/.git\" ]; then git clone '$RUNTIME_URL' \"\$d\"; fi
cd \"\$d\"
git fetch origin
git checkout --detach '$PIN'
echo OK \$(git rev-parse HEAD)
"
echo "完了。サービスは再起動していません。歩行サービスを使っているなら、止めてから、必要なら再起動してください"
