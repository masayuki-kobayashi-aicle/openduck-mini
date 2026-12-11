# 公式 Runtime への修正内容

`apirrone/Open_Duck_Mini_Runtime`（`v2` ブランチ）には、現時点でライセンスの記載がありません。このため、修正したコードはこのリポジトリに含めず、**何を・なぜ直したか**だけを書きます。
本リポジトリの `walk_tool.py` と `hang_test.py` は、下の修正 2・3 で追加される属性（`imu.is_healthy()`、`walk.imu_holding`）を使います。修正なしの Runtime では、歩行確認と吊るしテストは動きません。

## 修正版の入手方法

修正は、GitHub 上の fork に置いてあります。**ロボット側の Pi で、公式 Runtime の代わりに、次のブランチを入れてください。**

- `openduck-mini-pi-sync`（**最新。修正 1〜5 を含む**。このリポジトリのサブモジュールが指す）
- `openduck-mini-fixes`（修正 1〜3 だけ。上流 `v2` からの 3 コミット。この機体の ID の逆順マップを含まないので、この機体では動かない）

```bash
git clone -b openduck-mini-pi-sync https://github.com/masayuki-kobayashi-aicle/Open_Duck_Mini_Runtime.git
```

**このリポジトリからは、git サブモジュールで参照できます**（`third_party/Open_Duck_Mini_Runtime`）。サブモジュールは、fork の特定のコミットへのリンクで、コードのコピーではありません。このリポジトリのファイルには、fork のコードは入りません。

```bash
git clone --recurse-submodules https://github.com/masayuki-kobayashi-aicle/openduck-mini.git
# すでに clone 済みの場合
git submodule update --init
```

- 固定しているコミットは、`git submodule status` で確認できます。
- fork の更新を取り込むときは、`git submodule update --remote third_party/Open_Duck_Mini_Runtime` のあと、変わった参照をコミットします（上流の更新やバグ修正の取り込みも、同じ手順）。
- **Pi の Runtime を固定コミットに揃える:** `bash scripts/runtime_setup.sh`（確認のみ。Pi は変更しない）、`bash scripts/runtime_setup.sh --apply`（実行）。Runtime が無ければ fork を clone し、あれば固定コミットを checkout する。Pi 上に未コミットの変更や未 push のコミットがあるときは中止する。サービスの再起動、サーボのトルク、`duck_config.json` などの校正値は触らない。ssh 先と鍵は、wiring サーバーと同じ `OPENDUCK_PI_HOST`・`OPENDUCK_SSH_KEY`。
- ライセンスの扱いは変わりません。上流にライセンスが付くまで、サブモジュールの中身は、このリポジトリの Apache-2.0 の対象外です。

- fork は GitHub の仕組み（公開リポジトリの fork）で作ったもので、上流の履歴と著作者がそのまま残っています。上流にライセンスが付くまでは、fork にも別のライセンスを付けません。
- 本リポジトリ（Apache-2.0）は、この fork のコードを含みません。実行時に `mini_bdx_runtime` を import して使うだけです。
- 上流へ PR は出しません（上流ではコードの PR が長期間 merge されていないため）。必要な人は fork のブランチを使ってください。

## 1. 右脚の膝と足首の回転方向（`rustypot_position_hwi.py`）

- **症状**: この実機では、右脚の膝と足首だけ、サーボの回転方向が公式と逆だった。
- **原因**: 未特定（この中古実機の組み立てやサーボの向きの違いと推測）。股のピッチと左脚は公式どおりだった。
- **修正**: 関節ごとの符号テーブルを持ち、`right_knee` と `right_ankle` だけ -1 を掛けてから、オフセットを足して書き込む。
- **確認方法**: 保持試験（吊るしテスト）で、各関節を指令どおりの向きに動かして確かめた。
- **注意**: 機体ごとに違う可能性があるため、符号は設定で持つほうがよい。

## 2. IMU の自動復帰（`raw_imu.py`）

- **症状**: BNO055 との通信が途切れたり、リセットされたりすると、IMU が `None` または全ゼロを返し続け、歩行が崩れる。
- **原因**: リセット後の BNO055 は CONFIG モードに戻る。ライブラリはコンストラクタでしかモードを設定しないため、自力で復帰しない。
- **修正**:
  - 読み出しが連続10回失敗したら、BNO055 を作り直す（モード、軸の向き、保存済みキャリブレーションを復元）。
  - `None` や全ゼロの値は、失敗として数える。
  - `is_healthy(max_age=0.5)` を追加する。直近 0.5 秒以内に正常な値を受け取っていれば True。
  - 作り直しの回数（`reinit_count`）を持つ。

## 3. IMU 異常時は直前の姿勢を保持する（`scripts/v2_rl_walk_mujoco.py`）

- **症状**: 古い IMU 値で方策を回すと、誤った行動を出す。
- **修正**: `imu.is_healthy()` が False の間は、新しい行動を出さず、直前の目標関節角を送り続ける（トルクは ON のまま）。方策の履歴と歩行位相は進めないので、復帰後は保持前の続きから再開する。保持の開始・終了は `[IMU] unhealthy -> HOLD` と `[IMU] healthy again -> RESUME` のログで残す。
- **追加される属性**: `imu_holding`（保持中か）、`imu_hold_start`。`hang_test.py` と `walk_tool.py` が参照する。

## 4. 関節 ID の逆順マップ（`rustypot_position_hwi.py`）

- **症状**: この実機は、サーボの ID の並びが、公式と**逆順**。公式の ID のまま動かすと、別の関節に指令が行く。
- **確認方法**: 2026-11-28 に、GUI（`wiring.html` の「ラベル」）で、14 台すべてを ±10° 動かして対応を確定した。
- **対応表**（関節: この機体の ID。公式との違いに注意）:

| 部位 | 関節（上から順） → この機体の ID |
|---|---|
| 右脚（公式は 10〜14） | hip_yaw 14 / hip_roll 13 / hip_pitch 12 / knee 11 / ankle 10 |
| 左脚（公式は 20〜24） | hip_yaw 24 / hip_roll 23 / hip_pitch 22 / knee 21 / ankle 20 |
| 首・頭（公式は 30〜33） | neck_pitch 33 / head_pitch 32 / head_yaw 31 / head_roll 30 |

- **修正**: `HWI.joints` を、この表のとおりにする。あわせて、`set_position_all` が書く ID を、渡された関節のものにする。
- **注意**: サーボの ID を書き換えれば、公式の順に戻せるが、リスクが大きいので、していない。

## 5. 首・頭を脚と同じバスに載せる（`DualBusFeetechIO`、既定は単一バス）

- **背景**: この中古実機は、基板が 2 枚で、脚 10 台は USB（`/dev/ttyACM0`）、首・頭 4 台は GPIO UART（`/dev/serial0`）だった。公式 v2 は、基板 1 枚に 14 台。
- **修正**: `DualBusFeetechIO` が、ID 30〜33 を、別ポートに振り分けられるようにする。**`head_port` の既定は `None`（脚と同じポート）で、単一バス。** 旧配線（首だけ別基板）の機体は、`HWI(..., head_port="/dev/serial0")` を渡す。`scripts/check_voltage.py` も、`OPENDUCK_HEAD_PORT` で切り替える。
- **確認方法**: 2026-12-11 に、首・頭を ID 20↔33 の延長で、脚のバスに繋いだ。サーボ応答チェック（読み取りのみ）で、14 台が `/dev/ttyACM0` で応答した。**Runtime の動作（トルクを入れた吊るしテスト）は、未確認。**

## 参考: 修正内容

修正 1〜3 は、実機で見つけた不具合の修正です。修正 4・5 は、この機体の固有の事情（ID の逆順と、基板の構成）への対応で、上流には合いません。上流にライセンスが付いても、PR を出すかは別途判断します。
