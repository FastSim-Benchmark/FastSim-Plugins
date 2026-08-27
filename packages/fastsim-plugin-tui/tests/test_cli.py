from __future__ import annotations

from pathlib import Path

import pytest

from fastsim_plugin_tui.cli import _token, build_parser


def test_cli_version_and_connection_options() -> None:
    args = build_parser().parse_args(
        ["--url", "http://host:9000", "--connect", "--transport", "compatibility-poll", "--poll-interval", "1"]
    )
    assert args.url == "http://host:9000"
    assert args.connect is True
    assert args.poll_interval == 1.0
    assert args.transport == "compatibility-poll"


def test_token_file_is_trimmed_and_must_be_nonempty(tmp_path: Path) -> None:
    token = tmp_path / "token"
    token.write_text("secret\n", encoding="utf-8")
    assert _token(None, token) == "secret"
    token.write_text("\n", encoding="utf-8")
    with pytest.raises(ValueError, match="empty"):
        _token(None, token)
