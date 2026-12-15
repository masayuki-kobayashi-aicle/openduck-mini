#!/usr/bin/env bash
# Finder でダブルクリックして実行する（中身は fetch_pi_key.sh）
"$(dirname "$0")/fetch_pi_key.sh"
status=$?
echo
read -r -n 1 -p "Enter で閉じます（終了コード ${status}）" _
echo
