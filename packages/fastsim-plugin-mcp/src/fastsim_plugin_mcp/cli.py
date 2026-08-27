"""Console entry point for the stdio-only FastSim MCP gateway."""

from __future__ import annotations

import argparse
import io
import json
import os
import shutil
import subprocess
import sys
from collections.abc import Sequence
from pathlib import Path
from typing import Any, cast

import anyio
from mcp import Client
from mcp.server.stdio import stdio_server

from . import __version__
from .audit import AuditTrail
from .client import (
    DEFAULT_IMAGE_LIMIT_BYTES,
    DEFAULT_JSON_LIMIT_BYTES,
    FastSimClientError,
    FastSimHttpClient,
    HttpClientSettings,
)
from .server import create_mcp_server

_DEFAULT_URL = "http://127.0.0.1:8000"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="fastsim-mcp",
        description="Run a bounded MCP stdio gateway for a separately hosted fastsim-http/1 Server.",
        epilog=(
            "Beginner commands:\n"
            "  fastsim-mcp setup    register the gateway with an Agent client\n"
            "  fastsim-mcp doctor   check the gateway and FastSim Server\n\n"
            "With no command, fastsim-mcp serves MCP over stdio for the configured Agent client."
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--url",
        default=os.environ.get("FASTSIM_HTTP_URL", _DEFAULT_URL),
        help="FastSim HTTP origin (env: FASTSIM_HTTP_URL; default: http://127.0.0.1:8000)",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=_environment_number("FASTSIM_MCP_TIMEOUT", 15.0),
        help="per-request HTTP timeout in seconds (0.1..120; env: FASTSIM_MCP_TIMEOUT)",
    )
    parser.add_argument(
        "--max-json-bytes",
        type=int,
        default=_environment_integer("FASTSIM_MCP_MAX_JSON_BYTES", DEFAULT_JSON_LIMIT_BYTES),
        help="maximum buffered JSON response bytes (env: FASTSIM_MCP_MAX_JSON_BYTES)",
    )
    parser.add_argument(
        "--max-image-bytes",
        type=int,
        default=_environment_integer("FASTSIM_MCP_MAX_IMAGE_BYTES", DEFAULT_IMAGE_LIMIT_BYTES),
        help="maximum buffered camera PNG bytes (env: FASTSIM_MCP_MAX_IMAGE_BYTES)",
    )
    parser.add_argument(
        "--audit-log",
        type=Path,
        default=_environment_path("FASTSIM_MCP_AUDIT_LOG"),
        metavar="ABSOLUTE_PATH",
        help="append mutation JSONL to this absolute path; default is stderr (env: FASTSIM_MCP_AUDIT_LOG)",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    return parser


def main(argv: Sequence[str] | None = None) -> None:
    arguments = list(sys.argv[1:] if argv is None else argv)
    if arguments and arguments[0] == "setup":
        _run_setup(arguments[1:])
        return
    if arguments and arguments[0] == "doctor":
        _run_doctor(arguments[1:])
        return
    parser = build_parser()
    args = parser.parse_args(arguments)
    token = os.environ.get("FASTSIM_HTTP_TOKEN") or None
    try:
        settings = HttpClientSettings(
            base_url=args.url,
            bearer_token=token,
            timeout_s=args.timeout,
            max_json_bytes=args.max_json_bytes,
            max_image_bytes=args.max_image_bytes,
        )
        audit = AuditTrail(args.audit_log)
    except (OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    anyio.run(_serve_stdio, settings, audit)


def _setup_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="fastsim-mcp setup",
        description="Register FastSim MCP with a supported Agent client or print a generic configuration.",
    )
    parser.add_argument(
        "--client",
        choices=("auto", "codex", "json"),
        default="auto",
        help="Agent client to configure; auto uses Codex when available, otherwise prints JSON",
    )
    parser.add_argument("--name", default="fastsim", help="MCP server name (default: fastsim)")
    parser.add_argument(
        "--url",
        default=os.environ.get("FASTSIM_HTTP_URL", _DEFAULT_URL),
        help="FastSim Server URL (default: http://127.0.0.1:8000)",
    )
    parser.add_argument(
        "--audit-log",
        type=Path,
        default=None,
        metavar="PATH",
        help="mutation audit file; default: the FastSim user-state directory",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="replace a different existing MCP entry with the same name",
    )
    return parser


def _doctor_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="fastsim-mcp doctor",
        description="Check the FastSim MCP installation and its configured HTTP Server.",
    )
    parser.add_argument(
        "--url",
        default=os.environ.get("FASTSIM_HTTP_URL", _DEFAULT_URL),
        help="FastSim Server URL (default: http://127.0.0.1:8000)",
    )
    parser.add_argument("--timeout", type=float, default=3.0, help="connection timeout in seconds (default: 3)")
    parser.add_argument("--name", default="fastsim", help="Codex MCP entry to inspect (default: fastsim)")
    parser.add_argument(
        "--no-client-check",
        action="store_true",
        help="skip checking whether Codex has a usable FastSim MCP entry",
    )
    return parser


def _run_setup(argv: Sequence[str]) -> None:
    parser = _setup_parser()
    args = parser.parse_args(argv)
    try:
        settings = HttpClientSettings(base_url=args.url)
        audit_path = _setup_audit_path(args.audit_log)
    except (OSError, TypeError, ValueError) as exc:
        parser.error(str(exc))

    command = _gateway_command()
    environment = {
        "FASTSIM_HTTP_URL": settings.base_url,
        "FASTSIM_MCP_AUDIT_LOG": str(audit_path),
    }
    client = args.client
    if client == "auto":
        client = "codex" if shutil.which("codex") is not None else "json"
    if client == "json":
        print(json.dumps(_generic_config(args.name, command, environment), indent=2, ensure_ascii=False))
        print("\nStart FastSim with: fastsim-server run.yaml", file=sys.stderr)
        return
    changed = _configure_codex(parser, name=args.name, command=command, environment=environment, force=args.force)
    if changed:
        print(f"FastSim MCP is configured as {args.name!r} for Codex.")
    else:
        print(f"FastSim MCP is already configured as {args.name!r} for Codex.")
    print("Start a Run with: fastsim-server run.yaml")
    print("Then restart Codex and ask it to inspect the current FastSim Run.")


def _run_doctor(argv: Sequence[str]) -> None:
    parser = _doctor_parser()
    args = parser.parse_args(argv)
    try:
        settings = HttpClientSettings(
            base_url=args.url,
            bearer_token=os.environ.get("FASTSIM_HTTP_TOKEN") or None,
            timeout_s=args.timeout,
        )
    except (TypeError, ValueError) as exc:
        parser.error(str(exc))
    try:
        tool_count, result = anyio.run(_doctor_gateway_and_http, settings)
    except Exception as exc:
        client_error = _find_client_error(exc)
        if client_error is not None:
            print(f"[FAIL] {settings.base_url}: {client_error.code}: {client_error.message}")
            if client_error.code == "fastsim_unavailable":
                print("       Start the Server with: fastsim-server run.yaml")
        else:
            detail = str(exc).strip() or "no detail"
            print(f"[FAIL] Gateway check: {type(exc).__name__}: {detail[:512]}")
        raise SystemExit(1) from None
    print(f"[PASS] FastSim MCP {__version__} loaded {tool_count} tool schemas")
    audit_path = _setup_audit_path(_environment_path("FASTSIM_MCP_AUDIT_LOG"))
    if not os.access(audit_path.parent, os.W_OK) or (audit_path.exists() and not os.access(audit_path, os.W_OK)):
        print(f"[FAIL] Audit log is not writable: {audit_path}")
        raise SystemExit(1)
    print(f"[PASS] Audit log is writable: {audit_path}")
    print(f"[PASS] Server reachable at {settings.base_url}")
    print(f"[PASS] Protocol {result['api_version']}")
    print(f"[PASS] Authority {result.get('authority', 'unknown')}")
    client_status = "SKIP"
    if not args.no_client_check:
        registration = _codex_registration(
            args.name,
            command=_gateway_command(),
            environment={
                "FASTSIM_HTTP_URL": settings.base_url,
                "FASTSIM_MCP_AUDIT_LOG": str(audit_path),
            },
        )
        client_status = registration[0]
        print(f"[{client_status}] {registration[1]}")
        if client_status == "WARN":
            print("FastSim MCP gateway and Server are healthy, but Codex is not ready.")
            raise SystemExit(1)
    if client_status == "PASS":
        print("FastSim MCP is ready for Codex.")
    else:
        print("FastSim MCP gateway and Server are ready.")


def _find_client_error(error: BaseException) -> FastSimClientError | None:
    if isinstance(error, FastSimClientError):
        return error
    if isinstance(error, BaseExceptionGroup):
        for nested in error.exceptions:
            found = _find_client_error(nested)
            if found is not None:
                return found
    return None


async def _doctor_gateway_and_http(settings: HttpClientSettings) -> tuple[int, dict[str, object]]:
    client = FastSimHttpClient(settings)
    server = create_mcp_server(client, audit=AuditTrail(stream=io.StringIO()))
    async with client, Client(server) as session:
        listing = await session.list_tools()
        if not listing.tools:
            raise RuntimeError("MCP tools/list returned no tools")
        if len({tool.name for tool in listing.tools}) != len(listing.tools):
            raise RuntimeError("MCP tools/list returned duplicate tool names")
        await client.request_json("GET", "/health/live")
        await client.ensure_protocol()
        return len(listing.tools), await client.capabilities()


def _setup_audit_path(value: Path | None) -> Path:
    if value is None:
        state_home = os.environ.get("XDG_STATE_HOME")
        root = Path(state_home).expanduser() if state_home else Path.home() / ".local" / "state"
        value = root / "fastsim" / "mcp-audit.jsonl"
    value = value.expanduser().resolve()
    value.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    return value


def _gateway_command() -> list[str]:
    invoked = Path(sys.argv[0]).expanduser()
    if invoked.name == "fastsim-mcp" and invoked.is_file():
        return [str(invoked.absolute())]
    executable = shutil.which("fastsim-mcp")
    if executable is not None:
        return [str(Path(executable).absolute())]
    return [str(Path(sys.executable).absolute()), "-m", "fastsim_plugin_mcp"]


def _generic_config(name: str, command: list[str], environment: dict[str, str]) -> dict[str, object]:
    return {
        "mcpServers": {
            name: {
                "command": command[0],
                "args": command[1:],
                "env": environment,
            }
        }
    }


def _configure_codex(
    parser: argparse.ArgumentParser,
    *,
    name: str,
    command: list[str],
    environment: dict[str, str],
    force: bool,
) -> bool:
    codex = shutil.which("codex")
    if codex is None:
        parser.error("Codex CLI is not installed; use --client json to print a generic configuration")
    existing = subprocess.run(
        [codex, "mcp", "get", name, "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    current: Any = None
    if existing.returncode == 0:
        try:
            current = json.loads(existing.stdout)
        except json.JSONDecodeError:
            parser.error("Codex returned an invalid MCP entry; no configuration was changed")
        if _codex_entry_matches(current, command, environment):
            return False
        if not force:
            parser.error(f"Codex already has a different MCP entry named {name!r}; rerun with --force to replace it")
        previous = _codex_stdio_entry(current)
        if previous is None:
            parser.error("the existing Codex MCP entry is not a restorable stdio entry; no configuration was changed")
        removed = subprocess.run([codex, "mcp", "remove", name], check=False, capture_output=True, text=True)
        if removed.returncode != 0:
            parser.error(_command_error("could not remove the existing Codex MCP entry", removed))
    elif "No MCP server named" not in f"{existing.stdout}\n{existing.stderr}":
        parser.error(_command_error("could not inspect the current Codex MCP configuration", existing))

    added = _codex_add(codex, name=name, command=command, environment=environment)
    if added.returncode != 0:
        message = _command_error("could not register FastSim MCP with Codex", added)
        if current is not None:
            previous = _codex_stdio_entry(current)
            assert previous is not None
            restored = _codex_add(codex, name=name, command=previous[0], environment=previous[1])
            if restored.returncode == 0:
                message = f"{message}; the previous entry was restored"
            else:
                message = f"{message}; restoring the previous entry also failed"
        parser.error(message)
    return True


def _codex_add(
    codex: str,
    *,
    name: str,
    command: list[str],
    environment: dict[str, str],
) -> subprocess.CompletedProcess[str]:
    add = [codex, "mcp", "add", name]
    for key, value in sorted(environment.items()):
        add.extend(("--env", f"{key}={value}"))
    add.extend(("--", *command))
    return subprocess.run(add, check=False, capture_output=True, text=True)


def _codex_entry_matches(value: Any, command: list[str], environment: dict[str, str]) -> bool:
    if not isinstance(value, dict):
        return False
    transport = value.get("transport")
    if not isinstance(transport, dict) or transport.get("type") != "stdio":
        return False
    return (
        transport.get("command") == command[0]
        and transport.get("args") == command[1:]
        and transport.get("env") == environment
    )


def _codex_stdio_entry(value: Any) -> tuple[list[str], dict[str, str]] | None:
    if not isinstance(value, dict):
        return None
    transport = value.get("transport")
    if not isinstance(transport, dict) or transport.get("type") != "stdio":
        return None
    command = transport.get("command")
    arguments = transport.get("args")
    environment = transport.get("env")
    valid_arguments = isinstance(arguments, list) and all(isinstance(item, str) for item in arguments)
    if not isinstance(command, str) or not valid_arguments:
        return None
    valid_environment = isinstance(environment, dict) and all(
        isinstance(key, str) and isinstance(value, str) for key, value in environment.items()
    )
    if not valid_environment:
        return None
    normalized_arguments = cast(list[str], arguments)
    normalized_environment = cast(dict[str, str], environment)
    return [command, *normalized_arguments], dict(normalized_environment)


def _codex_registration(
    name: str,
    *,
    command: list[str],
    environment: dict[str, str],
) -> tuple[str, str]:
    codex = shutil.which("codex")
    if codex is None:
        return "INFO", "Codex CLI is not installed; another MCP client may be used"
    result = subprocess.run(
        [codex, "mcp", "get", name, "--json"],
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        if "No MCP server named" in f"{result.stdout}\n{result.stderr}":
            return "WARN", f"Codex has no MCP entry named {name!r}; run: fastsim-mcp setup"
        return "WARN", _command_error("Codex MCP registration could not be inspected", result)
    try:
        entry = json.loads(result.stdout)
    except json.JSONDecodeError:
        return "WARN", "Codex returned an invalid MCP entry; rerun: fastsim-mcp setup --force"
    stdio = _codex_stdio_entry(entry)
    if stdio is None:
        return "WARN", f"Codex entry {name!r} is not a valid stdio entry; rerun setup with --force"
    configured_command = Path(stdio[0][0]).expanduser()
    if not configured_command.is_file() or not os.access(configured_command, os.X_OK):
        return "WARN", f"Codex entry {name!r} points to a missing gateway; rerun: fastsim-mcp setup --force"
    expected_command = Path(command[0]).expanduser()
    try:
        same_executable = configured_command.resolve(strict=True) == expected_command.resolve(strict=True)
    except OSError:
        same_executable = False
    if not same_executable or stdio[0][1:] != command[1:] or stdio[1] != environment:
        return "WARN", f"Codex entry {name!r} does not match this gateway; rerun: fastsim-mcp setup --force"
    return "PASS", f"Codex MCP entry {name!r} uses {configured_command}"


def _command_error(prefix: str, result: subprocess.CompletedProcess[str]) -> str:
    detail = (result.stderr or result.stdout).strip().splitlines()
    return f"{prefix}: {detail[-1] if detail else 'command failed'}"


async def _serve_stdio(settings: HttpClientSettings, audit: AuditTrail) -> None:
    client = FastSimHttpClient(settings)
    server = create_mcp_server(client, audit=audit)
    async with client, stdio_server() as (read_stream, write_stream):
        await server.run(
            read_stream,
            write_stream,
            server.create_initialization_options(),
        )


def _environment_number(name: str, default: float) -> float | str:
    value = os.environ.get(name)
    if value is None:
        return default
    try:
        return float(value)
    except ValueError:
        return value


def _environment_integer(name: str, default: int) -> int | str:
    value = os.environ.get(name)
    if value is None:
        return default
    try:
        return int(value)
    except ValueError:
        return value


def _environment_path(name: str) -> Path | None:
    value = os.environ.get(name)
    return None if not value else Path(value)


__all__ = ("build_parser", "main")
