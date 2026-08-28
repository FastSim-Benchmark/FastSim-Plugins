from __future__ import annotations

from pathlib import Path

import pytest

from fastsim_plugin_tui import (
    FASTSIM_HTTP_COMPAT,
    FASTSIM_REALTIME_COMPAT,
    FASTSIM_SERVER_TESTED_WITH,
    __version__,
)
from fastsim_plugin_tui.cli import _token, build_parser


def test_cli_version_and_connection_options() -> None:
    args = build_parser().parse_args(
        ["--url", "http://host:9000", "--connect", "--transport", "compatibility-poll", "--poll-interval", "1"]
    )
    assert args.url == "http://host:9000"
    assert args.connect is True
    assert args.poll_interval == 1.0
    assert args.transport == "compatibility-poll"


def test_release_and_protocol_contracts_are_current(capsys: pytest.CaptureFixture[str]) -> None:
    assert __version__ == "0.1.2"
    assert FASTSIM_SERVER_TESTED_WITH == "0.7.6"
    assert FASTSIM_HTTP_COMPAT == "fastsim-http/1"
    assert FASTSIM_REALTIME_COMPAT == "fastsim-realtime/1"

    with pytest.raises(SystemExit) as captured:
        build_parser().parse_args(["--version"])
    assert captured.value.code == 0
    assert capsys.readouterr().out.strip() == "fastsim-tui 0.1.2"


def test_token_file_is_trimmed_and_must_be_nonempty(tmp_path: Path) -> None:
    token = tmp_path / "token"
    token.write_text("secret\n", encoding="utf-8")
    assert _token(None, token) == "secret"
    token.write_text("\n", encoding="utf-8")
    with pytest.raises(ValueError, match="empty"):
        _token(None, token)
