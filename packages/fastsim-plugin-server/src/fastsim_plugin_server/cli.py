"""Single-worker command line launcher for FastSim HTTP v1."""

from __future__ import annotations

import argparse
from collections.abc import Sequence
from pathlib import Path
from typing import cast

from fastsim.config.model_services import parse_model_service_arguments
from fastsim.plan import ExecutionPlan

from .application import create_http_app
from .artifacts import prepare_generation_directory
from .contract import (
    FastSimApplicationProtocol,
    LaunchMaterial,
    LaunchRoot,
    ServerSettings,
    is_loopback_host,
    is_private_http_host,
    read_token_file,
    validate_private_key_file,
)
from .studio_auth import StudioGrantVerifier, read_studio_trust_file


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="fastsim-server",
        description="Serve one FastSim Run slot over fastsim-http/1.",
    )
    parser.add_argument("config", nargs="?", type=Path, help="optional initial FastSim Run YAML, JSON, or TOML path")
    parser.add_argument("--lock", type=Path, default=None, help="optional immutable Run lock path")
    parser.add_argument(
        "--model-service", action="append", default=[], metavar="[NAME=]URL",
        help="model endpoint binding for initial and later Runs; repeat for multiple model plugin instances",
    )
    parser.add_argument(
        "--model-token-env", action="append", default=[], metavar="[NAME=]ENV",
        help="environment variable name containing the corresponding model service token",
    )
    parser.add_argument(
        "--launch-root",
        action="append",
        default=[],
        metavar="ALIAS=/ABS/PATH",
        help="operator-authorized root for browser-selected Run paths; repeat for multiple roots",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=None,
        help="trusted absolute directory for generation-isolated Run artifacts",
    )
    parser.add_argument("--host", default="127.0.0.1", help="listener address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8000, help="listener port (default: 8000)")
    parser.add_argument(
        "--trusted-host",
        action="append",
        default=[],
        metavar="HOST",
        help=(
            "exact public request host accepted by browser security checks; repeat for multiple hosts "
            "(required for browser access through a wildcard listener)"
        ),
    )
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
        help="private RFC 6750 b64token file; non-loopback requires this or --studio-trust-file",
    )
    parser.add_argument(
        "--studio-trust-file", type=Path, default=None,
        help="absolute local fastsim-studio-trust/1 JSON with pinned Studio Ed25519 public keys",
    )
    parser.add_argument(
        "--allow-private-http", action="store_true",
        help="allow HTTP/WS on an explicit private IP bind; authentication remains required",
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
        "--shutdown-timeout",
        type=float,
        default=10.0,
        help="deadline for draining and closing a Run, including native planning (default: 10 seconds)",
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
    parser.add_argument(
        "--media-mode",
        choices=("webrtc", "snapshot", "auto"),
        default="auto",
        help="camera transport: require WebRTC, explicit snapshots, or warned automatic fallback (default: auto)",
    )
    parser.add_argument(
        "--quiet-access-log",
        action="store_true",
        help="disable Uvicorn's per-request access log; structured Server logs remain available",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        model_services = parse_model_service_arguments(args.model_service, args.model_token_env)
    except (TypeError, ValueError) as exc:
        parser.error(str(exc))
    if args.lock is not None and model_services:
        parser.error("model service overrides cannot be used with an immutable Run lock")
    if args.lock is not None and args.config is None:
        parser.error("--lock requires the positional Run configuration")
    try:
        launch_roots = tuple(_parse_launch_root(value) for value in args.launch_root)
    except (OSError, TypeError, ValueError) as exc:
        parser.error(f"cannot use launch root: {exc}")
    token: str | None = None
    studio_trust = None
    if args.studio_trust_file is not None:
        try:
            studio_trust = read_studio_trust_file(args.studio_trust_file)
            StudioGrantVerifier(studio_trust)
        except (OSError, TypeError, ValueError) as exc:
            parser.error(f"cannot use Studio trust file: {exc}")
    if args.token_file is not None:
        try:
            token = read_token_file(args.token_file)
        except (OSError, UnicodeError, ValueError) as exc:
            parser.error(f"cannot use token file: {exc}")
    if (args.tls_cert_file is None) != (args.tls_key_file is None):
        parser.error("--tls-cert-file and --tls-key-file must be provided together")
    private_http = args.allow_private_http and is_private_http_host(args.host)
    if not is_loopback_host(args.host) and args.tls_cert_file is None and not private_http:
        parser.error("a non-loopback bind requires TLS or --allow-private-http with a concrete private IP")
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
            allow_private_http=args.allow_private_http,
            studio_grant_trust=studio_trust,
            browser_origins=tuple(args.browser_origin),
            trusted_hosts=tuple(args.trusted_host),
            max_in_flight_requests=args.max_in_flight_requests,
            max_buffered_body_bytes=args.max_buffered_body_bytes,
            max_binary_requests=args.max_binary_requests,
            application_open_timeout_s=application_open_timeout,
            control_timeout_s=control_timeout,
            query_timeout_s=query_timeout,
            body_read_timeout_s=args.body_read_timeout,
            shutdown_timeout_s=args.shutdown_timeout,
            planning_reads_enabled=args.planning_reads,
            launch_roots=launch_roots,
            run_output_root=args.output_root,
            media_mode=args.media_mode,
            quiet_access_log=args.quiet_access_log,
        )
    except (TypeError, ValueError) as exc:
        parser.error(str(exc))

    try:
        from .media import MediaDependencyError, select_media_transport

        select_media_transport(settings.media_mode)
    except MediaDependencyError as exc:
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

    def build_application(material: LaunchMaterial) -> FastSimApplicationProtocol:
        planning_reads = (
            args.planning_reads
            if material.planning_reads_enabled is None
            else material.planning_reads_enabled
        )

        def from_plan(plan: ExecutionPlan) -> FastSimApplicationProtocol:
            output_policy = material.output_policy
            if output_policy is None:
                return cast(
                    FastSimApplicationProtocol,
                    fastsim.application_plan(
                        plan,
                        authority=args.authority,
                        timeout=facade_timeout,
                        planning_reads=planning_reads,
                    ),
                )
            application_type = getattr(fastsim, "FastSimApplication", None)
            if not callable(application_type):
                raise RuntimeError("this FastSim installation does not provide FastSimApplication")
            return cast(
                FastSimApplicationProtocol,
                application_type(
                    plan,
                    authority=args.authority,
                    timeout=facade_timeout,
                    planning_reads=planning_reads,
                    output_policy=output_policy,
                ),
            )

        compile_options: dict[str, object] = (
            {"launch_profile_override": material.launch_profile} if material.launch_profile is not None else {}
        )
        if material.model_services:
            if material.lock_path is not None:
                raise ValueError("model service overrides cannot be used with an immutable Run lock")
            compile_options["model_services"] = material.model_services
        if material.asset_project_path is not None:
            from fastsim.config import load_project

            context = load_project(material.config_path, project_file=material.asset_project_path)
            return from_plan(context.compiler().compile_file(material.config_path, **compile_options).execution_plan)
        if material.isolated_upload:
            from fastsim.assets import ResourceResolver
            from fastsim.config import ComponentRegistry, ConfigCompiler

            assert material.staging_dir is not None
            resolver = ResourceResolver(
                trusted_roots=[material.staging_dir],
                cache_dir=material.staging_dir / ".fastsim-cache",
            )
            registry = ComponentRegistry()
            registry.load_installed_packages(resolver=resolver)
            compiled = ConfigCompiler(registry, resolver).compile_file(material.config_path, **compile_options)
            return from_plan(compiled.execution_plan)
        if material.config_text is not None and material.lock_path is None:
            from fastsim.config import infer_config_format, load_config_text, load_project

            source_base = material.source_base or material.config_path.parent
            context = load_project(source_base)
            parsed = load_config_text(
                material.config_text,
                config_format=infer_config_format(material.config_path),
                source=str(material.config_path),
            )
            compiled = context.compiler().compile_mapping(
                parsed.data,
                source=str(material.config_path),
                source_base=source_base,
                **compile_options,
            )
            return from_plan(compiled.execution_plan)
        if material.output_policy is not None or material.model_services:
            from fastsim.config import load_project

            context = load_project(material.config_path)
            compiler = context.compiler()
            compiled = (
                compiler.compile_file(material.config_path, **compile_options)
                if material.lock_path is None
                else compiler.compile_locked(material.config_path, material.lock_path, **compile_options)
            )
            return from_plan(compiled.execution_plan)
        return cast(
            FastSimApplicationProtocol,
            application_factory(
                material.config_path,
                lock=material.lock_path,
                timeout=facade_timeout,
                authority=args.authority,
                planning_reads=planning_reads,
                **({"launch_profile": material.launch_profile} if material.launch_profile is not None else {}),
            ),
        )

    application = None
    initial_output_policy = None
    if args.config is not None:
        material = LaunchMaterial(args.config, lock_path=args.lock, model_services=model_services)
        if settings.run_output_root is not None:
            output_directory = prepare_generation_directory(settings, 1)
            assert output_directory is not None
            from fastsim.api.output import RunOutputPolicy

            artifact_limit = settings.max_run_artifact_bytes
            initial_output_policy = RunOutputPolicy(
                output_directory,
                max_primary_bytes=artifact_limit,
                max_derived_bytes=artifact_limit,
                max_total_bytes=artifact_limit,
            )
            material = LaunchMaterial(
                args.config,
                lock_path=args.lock,
                run_output_root=output_directory,
                output_policy=initial_output_policy,
                model_services=model_services,
            )
        try:
            application = build_application(material)
        except BaseException:
            if initial_output_policy is not None:
                initial_output_policy.close()
            raise
    replaceable_factory = build_application if args.config is None or launch_roots else None
    api = create_http_app(
        application,
        settings=settings,
        application_factory=replaceable_factory,
        initial_output_policy=initial_output_policy,
        **({"model_service_defaults": model_services} if model_services else {}),
    )
    try:
        uvicorn.run(
            api,
            host=settings.host,
            port=settings.port,
            workers=1,
            reload=False,
            proxy_headers=False,
            server_header=False,
            access_log=not settings.quiet_access_log,
            ssl_certfile=None if args.tls_cert_file is None else str(args.tls_cert_file),
            ssl_keyfile=None if args.tls_key_file is None else str(args.tls_key_file),
        )
    except KeyboardInterrupt:
        # Isaac Sim 6.0 pins Uvicorn 0.29, which can propagate Ctrl+C after
        # completing ASGI lifespan cleanup.  Exit conventionally without a
        # misleading Python traceback.
        return 130
    finally:
        if initial_output_policy is not None:
            initial_output_policy.close()
    return 0


def _parse_launch_root(value: str) -> LaunchRoot:
    if type(value) is not str or value.count("=") != 1:
        raise ValueError("launch root must use ALIAS=/ABS/PATH")
    alias, raw_path = value.split("=", 1)
    candidate = Path(raw_path)
    if not candidate.is_absolute():
        raise ValueError("launch root path must be absolute")
    resolved = candidate.resolve(strict=True)
    if not resolved.is_dir():
        raise ValueError("launch root path must be an existing directory")
    return LaunchRoot(alias, resolved)


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ("build_parser", "main")
