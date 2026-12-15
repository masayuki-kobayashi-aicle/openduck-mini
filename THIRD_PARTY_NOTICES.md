# Third-party notices

このリポジトリは、次の上流プロジェクトを参照しています。本リポジトリは非公式のコミュニティプロジェクトで、上流の作者とは関係ありません。

| 上流 | ライセンス | 本リポジトリでの扱い |
|---|---|---|
| [apirrone/Open_Duck_Mini](https://github.com/apirrone/Open_Duck_Mini)（機体・CAD・BOM） | Apache License 2.0 | 脚の寸法（`scripts/openduck_controller/leg_kinematics.py` は `v2` ブランチの `robot.xml` の寸法を使用）と、台車の移動シミュレーション（`scripts/openduck_sim/`）の機体データの出典。上流のファイル（`robot.xml`・STL）はコピーしていません。`scripts/openduck_sim/data/duck_v2_legs_back.json` は、そこから取り出した質量・重心・慣性・外形の数値（脚の関節を固定した姿勢のもの）で、取り出しの手順は `scripts/openduck_sim/extract_duck_inertials.py` にあります（上流 `v2` ブランチ b23317a 時点。Apache License 2.0 のため、出典と改変（数値の抽出・姿勢の固定）を明記）。 |
| [apirrone/Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime)（Pi 上の実行プログラム） | **ライセンスの記載なし**（2026-12-06 時点） | **コードは含めていません。** 本リポジトリのスクリプトは、実行時に `mini_bdx_runtime` を import して利用します。修正版は GitHub の [fork](https://github.com/masayuki-kobayashi-aicle/Open_Duck_Mini_Runtime/tree/openduck-mini-pi-sync)（上流の履歴を保持、ライセンスは上流と同じ未記載）に置き、本リポジトリには修正内容を文章でのみ記載しています。 |
| [apirrone/Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground)、[Open_Duck_reference_motion_generator](https://github.com/apirrone/Open_Duck_reference_motion_generator) | ライセンスの記載なし（2026-12-06 時点） | コードは含めていません。 |


## 上流のライセンスについて

Runtime などにライセンスがない間は、上流の著作権者の許諾がない限り、コードの再配布・改変物の公開ができません。LICENSE の追加は上流の [Issue #45](https://github.com/apirrone/Open_Duck_Mini_Runtime/issues/45) で既に求められています（本リポジトリからの重複依頼はしません。付いたらこの表を更新します）。上流の返事は待たず、fork（GitHub の規約が認める範囲）と、本リポジトリの自作コードだけで進めます。
