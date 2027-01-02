# Third-party notices

このリポジトリは、次の上流プロジェクトを参照しています。本リポジトリは非公式のコミュニティプロジェクトで、上流の作者とは関係ありません。

| 上流 | ライセンス | 本リポジトリでの扱い |
|---|---|---|
| [apirrone/Open_Duck_Mini](https://github.com/apirrone/Open_Duck_Mini)（機体・CAD・BOM） | Apache License 2.0 | 脚の寸法（`scripts/openduck_controller/leg_kinematics.py` は `v2` ブランチの `robot.xml` の寸法を使用）と、台車のレイアウト図（`scripts/carrier_base/`）の機体の外形・質量・重心の出典。上流のファイルはコピーしていません。`scripts/carrier_base/outlines.json` は、`v2` ブランチ（b23317a）の `robot.xml` と STL から、姿勢を固定して取り出した外形線と数値です（取り出しの手順は `scripts/carrier_base/extract_outlines.py`）。 |
| [apirrone/Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime)（Pi 上の実行プログラム） | **ライセンスの記載なし**（2026-12-06 時点） | **コードは含めていません。** 本リポジトリのスクリプトは、実行時に `mini_bdx_runtime` を import して利用します。修正版は GitHub の [fork](https://github.com/masayuki-kobayashi-aicle/Open_Duck_Mini_Runtime/tree/openduck-mini-pi-sync)（上流の履歴を保持、ライセンスは上流と同じ未記載）に置き、本リポジトリには修正内容を文章でのみ記載しています。 |
| [apirrone/Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground)、[Open_Duck_reference_motion_generator](https://github.com/apirrone/Open_Duck_reference_motion_generator) | ライセンスの記載なし（2026-12-06 時点） | コードは含めていません。 |


## 上流のライセンスについて

Runtime などにライセンスがない間は、上流の著作権者の許諾がない限り、コードの再配布・改変物の公開ができません。LICENSE の追加は上流の [Issue #45](https://github.com/apirrone/Open_Duck_Mini_Runtime/issues/45) で既に求められています（本リポジトリからの重複依頼はしません。付いたらこの表を更新します）。上流の返事は待たず、fork（GitHub の規約が認める範囲）と、本リポジトリの自作コードだけで進めます。
