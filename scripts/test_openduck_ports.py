"""首・頭（ID 30–33）のシリアルポートの切り替え（単一バス / 旧配線）のテスト。"""
import importlib
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))


def _load(neck_port=None):
    if neck_port is None:
        os.environ.pop("OPENDUCK_NECK_PORT", None)
    else:
        os.environ["OPENDUCK_NECK_PORT"] = neck_port
    import openduck_wiring_server as m
    return importlib.reload(m)


def _scripts(m):
    return [m.PING_REMOTE_SCRIPT, m.WIGGLE_REMOTE_SCRIPT, m.CALIB_CENTER_HW_REMOTE_SCRIPT]


def test_default_is_single_bus():
    m = _load()
    for s in _scripts(m):
        assert "serial0" not in s
        assert "__NECK_PORT__" not in s and "__LEG_PORT__" not in s
        assert "/dev/ttyACM0" in s


def test_legacy_dual_bus_by_env():
    m = _load("/dev/serial0")
    try:
        for s in _scripts(m):
            assert "/dev/serial0" in s
            assert "__NECK_PORT__" not in s and "__LEG_PORT__" not in s
        assert '("/dev/serial0", [30,31,32,33])' in m.PING_REMOTE_SCRIPT
    finally:
        _load()
