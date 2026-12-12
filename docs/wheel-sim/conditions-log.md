# シミュレーション条件の変更履歴

計算に使う数値（条件）を変えたときの記録。新しいものが下。現在の条件の表は [wheel-sim-acceptance.md](../wheel-sim-acceptance.md) の「シミュレーション条件」と、各結果ファイルの `conditions`（`acceptance.json` など）。
条件は `scripts/openduck_sim/sim_conditions.py`（定義）、サーボの出典は `scripts/openduck_sim/servo.py` の `SERVO_SOURCES` の 1 か所。

| 日付 | 項目 | 旧 → 新 | 理由 | 影響 |
|---|---|---|---|---|
| 2026-12-12 | 配置 D のバネの予荷重（キャスター 1 個の静荷重） | 5 N → **10 N**（仮定。バネ定数 1000 N/m・可動量などは変えない） | オーナーの決定。5N では、0.3 g の加減速で支えが浮く（B1・B2 が NG）ため | B1・B2・E1-2 は NG → OK。**C1・C2（5mm・10mm の敷居）は OK → NG（成功率 100% → 0%）**。詳細は [wheel-sim-acceptance.md](../wheel-sim-acceptance.md) の「予荷重 5N と 10N の比較」 |
| 2026-12-12 | サーボ 1:345（19 kg·cm、7.4V）の停動電流 | 2.7 A（仮定）→ **2.5 A**（出典あり: Waveshare ST3215 Servo 文書 https://docs.waveshare.com/ST3215_Servo） | オーナーが Web で出典を確認 | 電流の表示値だけ。配置 D の受け入れ試験は 1:191 を使うので、判定は変わらない |
| 2026-12-12 | サーボ 1:191（16 kg·cm）の停動トルク | 16 kg·cm のまま。**食い違いを記録**（販売ページ＝秋月 C044 は 27.4 kg·cm） | オーナーの 16 と販売ページの 27.4 が合わない | 16 を使う（安全側）。実物のラベルと仕様書（https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf）で要確認。27.4 なら、トルク不足の判定は緩む方向 |
| 2026-12-12 | サーボ 1:147 の仕様 | 変更なし。**出典なし（仮定）と明記** | 出典が見つからなかった | 判定に使う値ではない（受け入れ試験は 1:191） |
| 2026-12-12 | 条件の記録の仕組み | 新設（`sim_conditions.py`） | 再現のため。実行のたびに、条件・MuJoCo のバージョン・git ハッシュ・日時を、結果の JSON と Markdown に書く | 旧結果（予荷重 5N）は、同名の `*.conditions.json/.md` に、5N の条件を書いた（再実行はしていない。受け入れ試験だけは、5N で再実行した `acceptance-preload5N.json`） |
