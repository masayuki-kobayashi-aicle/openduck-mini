#!/usr/bin/env bash
# Finder でダブルクリックして実行する（中身は start_wiring_server.sh）
"$(dirname "$0")/start_wiring_server.sh"
status=$?
echo
read -r -n 1 -p "Enter で閉じます（終了コード ${status}）" _
echo
