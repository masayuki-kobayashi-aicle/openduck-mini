# 参考リンク

2026-12-06 に、リンク先の実在と、書かれている内容を確認したものだけを載せています。
**リンクのみで、中身（コード・モデル・画像）は本リポジトリにコピーしません。** ライセンスの欄を必ず確認してください。

## Open Duck Mini（ベース機体）

| 資料 | ライセンス | 使い道 |
|---|---|---|
| [apirrone/Open_Duck_Mini](https://github.com/apirrone/Open_Duck_Mini)（`v2`）: 機体・CAD・BOM・組み立てガイド | Apache-2.0 | 部品表と組み立ての一次情報 |
| [apirrone/Open_Duck_Mini_Runtime](https://github.com/apirrone/Open_Duck_Mini_Runtime)（`v2`）: Pi 上の実行プログラム | **未記載** | 本リポジトリのスクリプトの前提。修正は [docs/runtime-modifications.md](runtime-modifications.md) |
| [apirrone/Open_Duck_Playground](https://github.com/apirrone/Open_Duck_Playground): MuJoCo Playground での学習 | **未記載** | 自前学習（RL の Issue） |
| [Kev's Robots: Head, Body and Battery（ビルドガイド レッスン6）](https://www.kevsrobots.com/learn/open_duck_mini/06_head_body_and_battery.html) | 不明（解説サイト） | 胴体パネル（`body_middle_bottom`・`body_middle_top`・`body_front`）の閉じ方と、バッテリパック・Pi の収め方 |
| [seanmayer/open-duck-mini-build](https://github.com/seanmayer/open-duck-mini-build) | 未記載 | 標準パーツ（`body_back`・バッテリ蓋）の製作記録と、18650 ホルダー・2S BMS の写真。**`cad/modified-parts` は空で、背面パネルの改修記録ではない** |

## Microduck（比較の対象）

Microduck は、Open Duck Mini から生まれた製品（Pollen Robotics と Hugging Face）。ハード設計は公開されておらず、公開されているのは主にソフトウェアとシミュレーション用のモデル。Open Duck Mini とは、機体の大きさもコンピュータ（RK3566）も違う。

| 資料 | ライセンス | 使い道 |
|---|---|---|
| [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck): ロボット本体のソフトウェア | Apache-2.0 | 全体の構成の参考 |
| [pollen-robotics/microduck_rl](https://github.com/pollen-robotics/microduck_rl): RL の学習環境（mjlab） | ソフトは Apache-2.0。**3D モデル（`assets/*.stl`）は CC BY-NC-SA 4.0**（[LICENSE-MODELS.md](https://github.com/pollen-robotics/microduck_rl/blob/HEAD/LICENSE-MODELS.md)） | `power_support.stl`・`robot_walk.xml` で、バッテリの支えと機体の形を**見て確認する**。バッテリ電圧・電圧降下を学習環境に入れる考え方（README）。タスクの例（`docs/superpowers/specs/` のローラー・頭部制御・旋回など） |
| [CNX Software の紹介記事](https://www.cnx-software.com/2026/08/28/microduck-a-duck-like-biped-robot-designed-for-physical-ai-experimentation-and-fun/) | — | 仕様の一覧。電源は「2600 mAh の NP-F550 カメラ用バッテリ、約1時間」と書かれている |
| [The Next Web の記事](https://thenextweb.com/news/hugging-face-microduck-399-open-source-robot) | — | 着脱式の NP-F550 の記述。ソフトウェアのみオープンという記述 |
| [adammong/microduck-jetson-mount](https://github.com/adammong/microduck-jetson-mount): Microduck に Jetson とバッテリを外付けする CAD | **なし**（リンクのみ） | 外付けマウント、配線の収まり、ペイロードを MuJoCo に入れる例。**バッテリは NP-F550 ではなく 4S LiHV 850mAh（73 g）** で、重量・稼働時間の見積もり（約 447.6 g、22〜37 分）が載っている |

### 注意

- `microduck_rl` の 3D モデルは **非営利・同一条件での継承**の条件つき。Apache-2.0 の本リポジトリには、コピーも取り込みもしない。形や寸法は、見て確認し、**自分の機体で実測して**設計する。
- 「Microduck は胴体背面の下側にバッテリを付け、下端に約 40mm 突き出す」という説明は、上の資料のどれでも確認できなかった。**根拠にしない。** 重心は実測で決める（[Mech] Issue）。

## 未確認

| 資料 | 状況 |
|---|---|
| [MicroDuck, Taken Apart（Medium）](https://gnana70.medium.com/microduck-taken-apart-the-hardware-behind-a-tiny-walking-robot-5f6559cdcd9a) | 取得時に Cloudflare に拒否され（403）、内容を確認できていない。読んで内容を確認してから、この表に移す。 |

## 研究・事例

| 資料 | 使い道 |
|---|---|
| [EmoLo（engrXiv）](https://engrxiv.org/preprint/download/6741/11026/9353): Open Duck Mini V2 向けの感情的な歩行 | 歩行のバリエーション（RL の Issue） |
| [Coding a robot's personality: HRI with Open Duck Mini and Gemini Live（DEV）](https://dev.to/googleai/coding-a-robots-personality-hri-with-the-open-duck-mini-animations-vibe-coding-and-gemini-live-1hh9) | カメラ・言語モデルによる高レベル指令（Perception の Issue） |
