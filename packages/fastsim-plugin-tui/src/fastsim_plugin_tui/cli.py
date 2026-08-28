"""Console entry point for the independent FastSim TUI."""

from __future__ import annotations

import argparse
import os
from collections.abc import Sequence
from pathlib import Path

from pydantic import SecretStr, ValidationError

from . import __version__
from .app import FastSimTui
from .config import ClientConfig


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="fastsim-tui",
        description="Independent Textual workstation for FastSim HTTP and realtime protocols",
    )
    parser.add_argument("--url", default=os.environ.get("FASTSIM_SERVER_URL", "http://127.0.0.1:8000"))
    token_group = parser.add_mutually_exclusive_group()
    token_group.add_argument("--token", default=os.environ.get("FASTSIM_SERVER_TOKEN"))
    token_group.add_argument("--token-file", type=Path)
    parser.add_argument("--connect", action="store_true", help="connect immediately after the UI mounts")
    parser.add_argument("--timeout", type=float, default=3.0, help="request timeout in seconds")
    parser.add_argument(
        "--transport",
        choices=("realtime", "compatibility-poll"),
        default="realtime",
        help="realtime is the default; compatibility-poll must be selected explicitly",
    )
    parser.add_argument("--realtime-origin", help="exact HTTP(S) Origin allowed by a remote Server")
    parser.add_argument("--camera-format", choices=("jpeg", "png"), default="jpeg")
    parser.add_argument(
        "--poll-interval",
        type=float,
        default=0.5,
        help="telemetry interval used only by explicit compatibility-poll mode",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        token = _token(args.token, args.token_file)
        config = ClientConfig(
            base_url=args.url,
            token=SecretStr(token) if token else None,
            request_timeout_s=args.timeout,
            connect_timeout_s=min(2.0, args.timeout),
            poll_interval_s=args.poll_interval,
            transport_mode=args.transport.replace("-", "_"),
            realtime_origin=args.realtime_origin,
            camera_format=args.camera_format,
        )
    except (OSError, UnicodeDecodeError, ValueError, ValidationError) as exc:
        build_parser().error(str(exc))
    FastSimTui(config, auto_connect=args.connect).run()
    return 0


def _token(value: str | None, path: Path | None) -> str | None:
    if path is None:
        return value
    payload = path.read_text(encoding="utf-8").strip()
    if not payload:
        raise ValueError("token file is empty")
    if "\n" in payload or "\r" in payload:
        raise ValueError("token file must contain exactly one token")
    return payload


__all__ = ("build_parser", "main")
