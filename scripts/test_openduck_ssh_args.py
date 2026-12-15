"""run_pi_python が ssh に渡す引数が、リモートのシェルを通っても壊れないことのテスト（ssh は mock）。"""
import json
import os
import shlex
import subprocess
import sys

sys.path.insert(0, os.path.dirname(__file__))

import openduck_wiring_server as m  # noqa: E402


def _remote_argv(monkeypatch, args):
    """run_pi_python を呼び、リモートのシェルが受け取る python3 以降の引数を再現して返す。"""
    captured = {}

    def fake_run(cmd, **kwargs):
        captured["cmd"] = cmd
        return subprocess.CompletedProcess(cmd, 0, stdout='{"ok": true}\n', stderr="")

    monkeypatch.setattr(m.subprocess, "run", fake_run)
    res = m.run_pi_python("print(1)", args=args)
    assert res == {"ok": True}
    cmd = captured["cmd"]
    remote = cmd[cmd.index(m.PI_HOST) + 1:]
    # ssh はリモートの引数を空白で連結し、リモートのシェルが分割し直す
    return shlex.split(" ".join(remote))[2:]  # python3 と "-" を除く


def test_json_arg_roundtrip(monkeypatch):
    payload = json.dumps({"left_hip_yaw": 0.12, "neck pitch": -0.3, "note": "a'b \"c\" $HOME"})
    got = _remote_argv(monkeypatch, [payload])
    assert got == [payload]
    assert json.loads(got[0]) == json.loads(payload)


def test_plain_args_unchanged(monkeypatch):
    args = ["1", "-0.5", "3", "true", "left_knee"]
    assert _remote_argv(monkeypatch, args) == args


def test_no_args(monkeypatch):
    assert _remote_argv(monkeypatch, None) == []


def test_remote_python_path_keeps_tilde(monkeypatch):
    captured = {}

    def fake_run(cmd, **kwargs):
        captured["cmd"] = cmd
        return subprocess.CompletedProcess(cmd, 0, stdout='{"ok": true}\n', stderr="")

    monkeypatch.setattr(m.subprocess, "run", fake_run)
    m.run_pi_python("print(1)", args=['{"a": 1}'])
    assert "~/venv-duck/bin/python3" in captured["cmd"]
