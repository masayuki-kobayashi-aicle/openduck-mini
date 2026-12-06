# 参加するには

歓迎します。実機・シミュレーション・強化学習・表情・LLM 連携・遠隔操作・ハードなど、どの層からでも始められます。

## 始め方

1. Issue で「やりたいこと」を書く（既存の Issue に一言でも可）。
2. ブランチを切って作業し、PR を出す。`main` へ直接 push しない。
3. 実機に触れる変更は、[SAFETY.md](SAFETY.md) に従う。

## 開発環境

```bash
pip install -r requirements-dev.txt
python3 -m pytest -q scripts/test_openduck_*.py   # 実機なしで動く
```

- Python は型ヒントを付け、`black` で整形する。
- シェルは `set -euo pipefail`、冪等にする。
- コメントは「なぜ」が非自明なときだけ書く。
- 実機のホスト名・IP・鍵のパス・Wi-Fi 名など、環境固有の値は、コードや文書に直接書かない（環境変数か設定ファイルにする）。

## 書いてはいけないもの

- 秘密鍵、トークン、パスワード、自宅の IP や Wi-Fi 名
- ライセンスが明示されていない他人のコード（公式 Open_Duck_Mini_Runtime など）。修正は、文章で説明するか、上流への PR にする
- 実機の生データ（`hang-test-records/`、`walk-records/`）。必要なら、小さな見本だけ `examples/` に置く

## ライセンス

貢献したコードと文書は、このリポジトリと同じ [Apache License 2.0](LICENSE) で提供されます。
