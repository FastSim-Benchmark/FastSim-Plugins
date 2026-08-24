"""Single-worker command line launcher for FastSim HTTP v1."""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path

from .application import create_http_app
from .contract import ServerSettings, is_loopback_host, read_token_file


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="fastsim-server",
        description="Serve one immutable FastSim Run over fastsim-http/1.",
    )
    parser.add_argument("config", type=Path, help="FastSim Run YAML, JSON, or TOML path")
    parser.add_argument("--lock", type=Path, default=None, help="optional immutable Run lock path")
    parser.add_argument("--host", default="127.0.0.1", help="listener address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8000, help="listener port (default: 8000)")
    parser.add_argument(
        "--token-file",
        type=Path,
        default=None,
        help="private bearer-token file; required for a non-loopback listener",
    )
    parser.add_argument(
        "--tls-cert-file",
        type=Path,
        default=None,
        help="TLS certificate chain; required with --tls-key-file for a non-loopback listener",
    )
    parser.add_argument(
        "--tls-key-file",
        type=Path,
        default=None,
        help="TLS private key; required with --tls-cert-file for a non-loopback listener",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="optional FastSim application operation timeout in seconds",
    )
    parser.add_argument(
        "--authority",
        choices=("exclusive", "operator", "background", "read_only"),
        default="exclusive",
        help="finite application authority mode (default: exclusive)",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    token: str | None = None
    if args.token_file is not None:
        try:
            token = read_token_file(args.token_file)
        except (OSError, UnicodeError, ValueError) as exc:
            parser.error(f"cannot use token file: {exc}")
    if (args.tls_cert_file is None) != (args.tls_key_file is None):
        parser.error("--tls-cert-file and --tls-key-file must be provided together")
    if not is_loopback_host(args.host) and args.tls_cert_file is None:
        parser.error("a non-loopback bind requires TLS certificate and key files")
    try:
        settings = ServerSettings(host=args.host, port=args.port, bearer_token=token)
    except ValueError as exc:
        parser.error(str(exc))

    try:
        import fastsim
    except ImportError:
        parser.error("FastSim is not installed in this Python environment")
    try:
        import uvicorn
    except ImportError:
        parser.error("Uvicorn is not installed in this Python environment")

    application_factory = getattr(fastsim, "app", None)
    if not callable(application_factory):
        parser.error("this FastSim installation does not provide fastsim.app")
    application = application_factory(
        args.config,
        lock=args.lock,
        timeout=args.timeout,
        authority=args.authority,
    )
    api = create_http_app(application, settings=settings)
    uvicorn.run(
        api,
        host=settings.host,
        port=settings.port,
        workers=1,
        reload=False,
        proxy_headers=False,
        server_header=False,
        access_log=True,
        ssl_certfile=None if args.tls_cert_file is None else str(args.tls_cert_file),
        ssl_keyfile=None if args.tls_key_file is None else str(args.tls_key_file),
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ("build_parser", "main")
