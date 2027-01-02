# openduck-mini

[OpenDuck Mini](https://github.com/apirrone/Open_Duck_Mini)（小型の2足歩行ロボット）を、チームで動かして育てるためのリポジトリです。
実機の配線確認・サーボ校正・IMU 確認・吊るしテスト・姿勢確認・歩行確認を、ブラウザ画面（`wiring.html`）から行うためのツールと、その記録をまとめています。

*English: tools and notes for bringing up, calibrating and safely testing an Open Duck Mini v2 from a browser UI. Community project, not affiliated with the upstream author.*

> **実機を動かす前に [SAFETY.md](SAFETY.md) を読んでください。** サーボは通電中、手で動かすと壊れます。

## 何ができるか

| 画面（`wiring.html` のタブ） | 内容 |
|---|---|
| 配線図 | 公式 v2 と中古実機の配線、Pi の 40 ピン割り当て |
| サーボ応答チェック | 全 14 台の応答確認（読み取りのみ） |
| 校正 | 基準姿勢の取得、中点の確認 |
| IMU | BNO055 の向き判定とキャリブレーション |
| 吊るしテスト | 足を浮かせた状態で、歩行方策を安全に動かす |
| 姿勢確認 | 関節の可動範囲の自動測定。トルクは人の確認でのみ切る。手で動かした姿勢の記録は [docs/pose-records.md](docs/pose-records.md) |
| 歩行確認 | 方策を選んで歩かせ、記録を取る |

## 構成

```
ブラウザ ──HTTP──▶ ホスト PC: scripts/openduck_wiring_server.py ──SSH/UDP──▶ Raspberry Pi Zero 2 W（ロボット側）
                       │                                                      └ Open_Duck_Mini_Runtime + 本リポの controller
                       └ docs/openduck-mini/*.html を配信
```

- ロボット側（Pi）に、公式 Runtime が入っている必要があります。
- **歩行確認・吊るしテストは、公式 Runtime の修正が前提です**（IMU 異常時の保持など）。修正の内容と入れ方は [docs/runtime-modifications.md](docs/runtime-modifications.md) にあります。修正版は [fork の `openduck-mini-pi-sync` ブランチ](https://github.com/masayuki-kobayashi-aicle/Open_Duck_Mini_Runtime/tree/openduck-mini-pi-sync) です。公式 Runtime はライセンスが明示されていないため、修正コードそのものはこのリポジトリに含めていません。

## 使い方（ホスト PC）

```bash
export OPENDUCK_PI_HOST=duck@duck.local        # ロボットの ssh 先（user@host）
export OPENDUCK_SSH_KEY=~/.ssh/id_ed25519      # 鍵（パスフレーズなし、または ssh-agent）
python3 scripts/openduck_wiring_server.py      # 既定は 127.0.0.1:8088
# → http://127.0.0.1:8088/wiring.html
```

| 環境変数 | 既定値 | 意味 |
|---|---|---|
| `OPENDUCK_PI_HOST` | `duck@duck.local` | ロボット（Pi）の ssh 先 |
| `OPENDUCK_SSH_KEY` | `~/.ssh/id_ed25519` | ssh 秘密鍵 |
| `OPENDUCK_BIND` | `127.0.0.1` | サーバーの待ち受けアドレス |
| `OPENDUCK_NECK_PORT` | `/dev/ttyACM0` | 首・頭（ID 30–33）のシリアルポート。**既定は単一バス**（14 台が 1 枚の基板）。首・頭だけ別基板（GPIO UART）の旧配線は `/dev/serial0` を指定 |

**この HTTP サーバーには認証がありません。** サーボを動かす API を持つので、インターネットや信頼できないネットワークに出さないでください。他の PC から開くときは、VPN などの信頼できる回線の IP だけを `OPENDUCK_BIND` に指定します。

常時起動したい場合は `bash scripts/wiring_server_setup.sh`（systemd ユーザーサービス）を使います。

### Mac（Finder のダブルクリックだけで動かす）

1. `scripts/fetch_pi_key.command` をダブルクリックする。Mac の既存の鍵 `~/.ssh/id_ed25519_openduck_mini` で Pi に入れるか確かめ、鍵が Pi に未登録のときだけ ThinkPad（`~/.ssh/config` の `Host thinkpad-x13`、Tailscale 経由。`OPENDUCK_KEY_SOURCE` で変更可）から `~/.ssh/id_ed25519_openduck_pi` を取得する（権限 600）。入れた鍵のパスを `~/Library/Application Support/openduck/pi_ssh_key_path` に記録する。
2. `scripts/start_wiring_server.command` をダブルクリックする。記録した鍵でサーバーを起動し、`http://127.0.0.1:8088/wiring.html` をブラウザで開く。止めるときはウィンドウを閉じる。

ログは `~/Library/Logs/openduck/` に残る。`fetch_pi_key` の終了コードは 0 成功／1 ThinkPad から取得できない／2 `duck.local` の名前解決ができない／3 Pi が鍵を受け付けない／4 その他。

## テスト（実機なしで動く）

```bash
pip install -r requirements-dev.txt
python3 -m pytest -q scripts/test_openduck_*.py
```

## ドキュメント

- [docs/bom.md](docs/bom.md) — 現状の部品表（この実機）
- [docs/carrier-base/](docs/carrier-base/README.md) — duck を載せる小型台車の基本設計（レイアウト案）
- [docs/references.md](docs/references.md) — 参考リンク（ライセンスつき）
- [docs/runtime-modifications.md](docs/runtime-modifications.md) — 公式 Runtime への修正内容

## 参加するには

[CONTRIBUTING.md](CONTRIBUTING.md) を読んでください。実機を触る人は、必ず [SAFETY.md](SAFETY.md) に従ってください。

## ライセンス

[Apache License 2.0](LICENSE)。上流の著作物と、その扱いは [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) にあります。
