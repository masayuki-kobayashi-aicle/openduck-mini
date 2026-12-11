# 公式 Runtime への修正内容

`apirrone/Open_Duck_Mini_Runtime`（`v2` ブランチ）には、現時点でライセンスの記載がありません。このため、修正したコードはこのリポジトリに含めず、**何を・なぜ直したか**だけを書きます。
本リポジトリの `walk_tool.py` と `hang_test.py` は、下の修正 2・3 で追加される属性（`imu.is_healthy()`、`walk.imu_holding`）を使います。修正なしの Runtime では、歩行確認と吊るしテストは動きません。

## 修正版の入手方法

修正は、GitHub 上の fork（`openduck-mini-fixes` ブランチ、上流 `v2` からの3コミット）に置いてあります。**ロボット側の Pi で、公式 Runtime の代わりにこのブランチを入れてください。**

```bash
git clone -b openduck-mini-fixes https://github.com/masayuki-kobayashi-aicle/Open_Duck_Mini_Runtime.git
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

## 参考: 3 件の修正内容

3 件とも、実機で見つけた不具合の修正です。上流にライセンスが付いても、PR を出すかは別途判断します。
