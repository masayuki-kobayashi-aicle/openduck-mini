"""重いケース（受け入れ試験の全組み合わせ・感度）は `--runslow` を付けたときだけ走らせる。"""

import pytest


def pytest_addoption(parser):
    parser.addoption(
        "--runslow",
        action="store_true",
        default=False,
        help="重いテスト（@pytest.mark.slow）も走らせる",
    )


def pytest_configure(config):
    config.addinivalue_line("markers", "slow: 重いテスト（--runslow で走らせる）")


def pytest_collection_modifyitems(config, items):
    if config.getoption("--runslow"):
        return
    skip = pytest.mark.skip(reason="重いテスト。--runslow で走らせる")
    for item in items:
        if "slow" in item.keywords:
            item.add_marker(skip)
