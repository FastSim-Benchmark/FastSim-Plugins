"""Single-worker command line launcher for FastSim HTTP v1."""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path

from .application import create_http_app
from .contract import ServerSettings, is_loopback_host, read_token_file, validate_private_key_file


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
        "--browser-origin",
        action="append",
        default=[],
        metavar="ORIGIN",
        help=(
            "exact static Web Client origin allowed by CORS; repeat for multiple origins "
            "(default: browser cross-origin access disabled)"
        ),
    )
    parser.add_argument(
        "--token-file",
        type=Path,
        default=None,
        help="private RFC 6750 b64token file; required for a non-loopback listener",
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
    parser.add_argument(
        "--planning-reads",
        action="store_true",
        help="enable scene, frame, and planning-geometry publication for HTTP reads",
    )
    parser.add_argument(
        "--max-in-flight-requests",
        type=int,
        default=256,
        help="bounded concurrent HTTP requests (default: 256; maximum: 10000)",
    )
    parser.add_argument(
        "--control-timeout",
        type=float,
        default=None,
        help="HTTP control-operation deadline; defaults to --timeout or 3600 seconds",
    )
    parser.add_argument(
        "--application-open-timeout",
        type=float,
        default=None,
        help="FastSim application-open deadline; defaults to --timeout or 120 seconds",
    )
    parser.add_argument(
        "--query-timeout",
        type=float,
        default=None,
        help="HTTP read/query deadline; defaults to --timeout or 30 seconds",
    )
    parser.add_argument(
        "--body-read-timeout",
        type=float,
        default=10.0,
        help="deadline for receiving one HTTP request body (default: 10 seconds)",
    )
    parser.add_argument(
        "--max-buffered-body-bytes",
        type=int,
        default=32 * 1024 * 1024,
        help="global buffered request-body budget (default: 32 MiB)",
    )
    parser.add_argument(
        "--max-binary-requests",
        type=int,
        default=4,
        help="concurrent camera, fluid, or geometry byte reads (default: 4)",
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
    if args.tls_key_file is not None:
        try:
            validate_private_key_file(args.tls_key_file)
        except (OSError, ValueError) as exc:
            parser.error(f"cannot use TLS key file: {exc}")
    inherited_timeout = args.timeout
    control_timeout = (
        args.control_timeout
        if args.control_timeout is not None
        else 3600.0
        if inherited_timeout is None
        else min(inherited_timeout, 86_400.0)
    )
    query_timeout = (
        args.query_timeout
        if args.query_timeout is not None
        else 30.0
        if inherited_timeout is None
        else min(inherited_timeout, 3600.0)
    )
    application_open_timeout = (
        args.application_open_timeout
        if args.application_open_timeout is not None
        else 120.0
        if inherited_timeout is None
        else min(inherited_timeout, 3600.0)
    )
    facade_timeout = application_open_timeout
    if inherited_timeout is not None:
        facade_timeout = min(inherited_timeout, application_open_timeout)
    try:
        settings = ServerSettings(
            host=args.host,
            port=args.port,
            bearer_token=token,
            browser_origins=tuple(args.browser_origin),
            max_in_flight_requests=args.max_in_flight_requests,
            max_buffered_body_bytes=args.max_buffered_body_bytes,
            max_binary_requests=args.max_binary_requests,
            application_open_timeout_s=application_open_timeout,
            control_timeout_s=control_timeout,
            query_timeout_s=query_timeout,
            body_read_timeout_s=args.body_read_timeout,
            planning_reads_enabled=args.planning_reads,
        )
    except (TypeError, ValueError) as exc:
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
        timeout=facade_timeout,
        authority=args.authority,
        planning_reads=args.planning_reads,
    )
    api = create_http_app(application, settings=settings)
    try:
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
    except KeyboardInterrupt:
        # Isaac Sim 6.0 pins Uvicorn 0.29, which can propagate Ctrl+C after
        # completing ASGI lifespan cleanup.  Exit conventionally without a
        # misleading Python traceback.
        return 130
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ("build_parser", "main")
