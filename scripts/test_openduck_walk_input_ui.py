"""歩行確認タブ（wiring.html）の入力元の表示と警告のテスト。実機にもサーバーにも触れない。

入力元（walk_api._input）はサーバーのメモリにしかなく、サーバーを再起動すると「なし」に戻る。
画面が古い選択（画面リモコン）のまま POST /api/walk/pad を送り、409 で拒否されても何も出なかった。
- 画面の入力元の表示を GET /api/walk/status の input.source に合わせ、食い違ったら警告する
- /api/walk/pad が 409 のとき、目立つ警告を出す
- 方策の開始の確認に、入力元が「なし」なら入力 0 で動くことを書く

実行: python3 -m pytest -q scripts/test_openduck_walk_input_ui.py
純粋関数（<input-advice> の範囲）は node で実行して確かめる。node が無い環境では飛ばす。
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import unittest
from pathlib import Path

HTML = Path(__file__).resolve().parent.parent / "docs" / "openduck-mini" / "wiring.html"
NODE = shutil.which("node")
NODE_TIMEOUT_SEC = 20


def walk_script() -> str:
    text = HTML.read_text(encoding="utf-8")
    start = text.index('const root = document.getElementById("walk-host")')
    return text[start: text.index("window.walkTab", start)]


def advice_block() -> str:
    m = re.search(r"// <input-advice>.*?\n(.*?)// </input-advice>", walk_script(), re.S)
    if m is None:
        raise AssertionError("<input-advice> の範囲が見つからない")
    return m.group(1)


def run_node(expr: str):
    """<input-advice> の関数を読み込み、expr の値を JSON で返す。"""
    src = advice_block() + f"\nprocess.stdout.write(JSON.stringify({expr}));\n"
    proc = subprocess.run([NODE, "-e", src], capture_output=True, text=True, timeout=NODE_TIMEOUT_SEC, check=False)
    if proc.returncode != 0:
        raise AssertionError(proc.stderr)
    return json.loads(proc.stdout)


@unittest.skipIf(NODE is None, "node が無い")
class InputAdvice(unittest.TestCase):
    def test_restart_back_to_none_is_reported(self):
        # 画面は「画面リモコン」を選んだつもり、サーバーは再起動で「なし」
        adv = run_node('inputAdvice("none", "screen")')
        self.assertEqual(adv["source"], "none")
        self.assertFalse(adv["padEnabled"])
        self.assertIn("画面リモコン", adv["changed"])
        self.assertIn("選び直して", adv["changed"])
        self.assertIn("無効", adv["padState"])

    def test_first_load_follows_server_without_warning(self):
        for source in ("none", "screen", "controller"):
            adv = run_node(f'inputAdvice("{source}", null)')
            self.assertEqual(adv["source"], source)
            self.assertEqual(adv["changed"], "")
            self.assertEqual(adv["padEnabled"], source == "screen")

    def test_same_value_no_warning(self):
        adv = run_node('inputAdvice("screen", "screen")')
        self.assertTrue(adv["padEnabled"])
        self.assertEqual(adv["changed"], "")

    def test_unknown_or_missing_source_is_treated_as_none(self):
        for expr in ('inputAdvice(undefined, null)', 'inputAdvice("bogus", null)', 'inputAdvice("__proto__", null)'):
            self.assertEqual(run_node(expr)["source"], "none")

    def test_pad_rejected_text(self):
        self.assertIn("「なし」", run_node('padRejectedText("none")'))
        generic = run_node("padRejectedText(null)")
        self.assertIn("画面リモコンを有効にする", generic)
        self.assertNotIn("サーバーの入力元", generic)

    def test_start_warning_when_input_is_none(self):
        self.assertIn("入力 0", run_node('startInputWarning("none")'))
        self.assertIn("入力 0", run_node("startInputWarning(null)"))
        self.assertNotIn("⚠", run_node('startInputWarning("screen")'))


class WalkTabWiring(unittest.TestCase):
    """純粋関数が画面に繋がっているかの静的な確認。"""

    def setUp(self):
        self.js = walk_script()
        self.html = HTML.read_text(encoding="utf-8")

    def test_alert_and_pad_state_elements_exist(self):
        self.assertIn('id="input-alert" role="alert"', self.html)
        self.assertIn('id="pad-state"', self.html)

    def test_render_syncs_input_from_status(self):
        self.assertIn("applyInput(inp.source)", self.js)
        self.assertNotIn('const names = { none: "なし"', self.js)  # 古い表示だけのコードが残っていない

    def test_pad_409_shows_alert_and_resyncs(self):
        m = re.search(r'const send = \(\) => api\("POST", "/api/walk/pad".*?\n  \}\);', self.js, re.S)
        self.assertIsNotNone(m)
        body = m.group(0)
        self.assertIn("HTTP_CONFLICT", body)
        self.assertIn("showInputAlert(padRejectedText(", body)
        self.assertIn('api("GET", "/api/walk/status")', body)

    def test_api_error_carries_http_status(self):
        self.assertIn("err.status = res.status", self.js)

    def test_start_confirm_mentions_input(self):
        self.assertIn("startInputWarning(knownSource)", self.js)


if __name__ == "__main__":
    unittest.main()
