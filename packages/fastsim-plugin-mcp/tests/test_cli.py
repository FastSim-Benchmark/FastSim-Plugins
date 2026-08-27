from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any

import pytest

from fastsim_plugin_mcp import cli
from fastsim_plugin_mcp.cli import build_parser, main


def test_cli_defaults_to_stdio_loopback_without_token_argument() -> None:
    parser = build_parser()
    args = parser.parse_args([])
    assert args.url == "http://127.0.0.1:8000"
    assert args.timeout == 15.0
    assert "token" not in {action.dest for action in parser._actions}
    assert "fastsim-mcp setup" in parser.format_help()
    assert "fastsim-mcp doctor" in parser.format_help()


def test_cli_rejects_invalid_origin_before_starting_stdio() -> None:
    with pytest.raises(SystemExit) as caught:
        main(["--url", "file:///tmp/socket"])
    assert caught.value.code == 2


def test_setup_json_prints_one_ready_to_paste_configuration(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(cli, "_gateway_command", lambda: ["/opt/fastsim/bin/fastsim-mcp"])

    main(["setup", "--client", "json"])

    captured = capsys.readouterr()
    value = json.loads(captured.out)
    entry = value["mcpServers"]["fastsim"]
    assert entry["command"] == "/opt/fastsim/bin/fastsim-mcp"
    assert entry["args"] == []
    assert entry["env"]["FASTSIM_HTTP_URL"] == "http://127.0.0.1:8000"
    assert entry["env"]["FASTSIM_MCP_AUDIT_LOG"] == str(
        (tmp_path / "state" / "fastsim" / "mcp-audit.jsonl").resolve()
    )
    assert "fastsim-server run.yaml" in captured.err


def test_setup_auto_configures_codex_without_exposing_protocol_options(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    captured: dict[str, object] = {}
    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(cli, "_gateway_command", lambda: ["/opt/fastsim/bin/fastsim-mcp"])
    monkeypatch.setattr(shutil, "which", lambda name: "/usr/bin/codex" if name == "codex" else None)

    def configure(
        _parser: Any,
        *,
        name: str,
        command: list[str],
        environment: dict[str, str],
        force: bool,
    ) -> bool:
        captured.update(name=name, command=command, environment=environment, force=force)
        return True

    monkeypatch.setattr(cli, "_configure_codex", configure)
    main(["setup"])

    assert captured["name"] == "fastsim"
    assert captured["command"] == ["/opt/fastsim/bin/fastsim-mcp"]
    assert captured["force"] is False
    environment = captured["environment"]
    assert isinstance(environment, dict)
    assert set(environment) == {"FASTSIM_HTTP_URL", "FASTSIM_MCP_AUDIT_LOG"}
    assert "configured" in capsys.readouterr().out


def test_gateway_command_keeps_the_isolated_environment_entrypoint(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    entrypoint = tmp_path / "isolated" / "bin" / "fastsim-mcp"
    entrypoint.parent.mkdir(parents=True)
    entrypoint.write_text("#!/bin/sh\n", encoding="utf-8")
    entrypoint.chmod(0o755)
    monkeypatch.setattr(sys, "argv", [str(entrypoint), "setup"])

    assert cli._gateway_command() == [str(entrypoint)]


def test_doctor_reports_a_short_success_summary(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    async def doctor(_settings: Any) -> tuple[int, dict[str, object]]:
        return 25, {"api_version": "fastsim-http/1", "authority": "operator"}

    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(cli, "_doctor_gateway_and_http", doctor)
    main(["doctor", "--no-client-check"])

    output = capsys.readouterr().out
    assert "[PASS] FastSim MCP 0.1.0 loaded 25 tool schemas" in output
    assert "[PASS] Audit log is writable" in output
    assert "[PASS] Protocol fastsim-http/1" in output
    assert "[PASS] Authority operator" in output
    assert "gateway and Server are ready" in output


def test_doctor_fails_when_codex_registration_is_not_ready(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    async def doctor(_settings: Any) -> tuple[int, dict[str, object]]:
        return 25, {"api_version": "fastsim-http/1", "authority": "operator"}

    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(cli, "_doctor_gateway_and_http", doctor)
    monkeypatch.setattr(
        cli,
        "_codex_registration",
        lambda _name, **_kwargs: ("WARN", "Codex entry is missing; run: fastsim-mcp setup"),
    )

    with pytest.raises(SystemExit) as caught:
        main(["doctor"])

    assert caught.value.code == 1
    output = capsys.readouterr().out
    assert "[WARN] Codex entry is missing" in output
    assert "Codex is not ready" in output
    assert "FastSim MCP is ready for Codex" not in output


def test_doctor_does_not_claim_codex_ready_when_cli_is_unavailable(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
) -> None:
    async def doctor(_settings: Any) -> tuple[int, dict[str, object]]:
        return 25, {"api_version": "fastsim-http/1", "authority": "operator"}

    monkeypatch.setenv("XDG_STATE_HOME", str(tmp_path / "state"))
    monkeypatch.setattr(cli, "_doctor_gateway_and_http", doctor)
    monkeypatch.setattr(
        cli,
        "_codex_registration",
        lambda _name, **_kwargs: ("INFO", "Codex CLI is not installed; another MCP client may be used"),
    )

    main(["doctor"])

    output = capsys.readouterr().out
    assert "[INFO] Codex CLI is not installed" in output
    assert "gateway and Server are ready" in output
    assert "FastSim MCP is ready for Codex" not in output


def test_codex_registration_rejects_an_unrelated_executable(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    gateway = tmp_path / "mcp" / "bin" / "fastsim-mcp"
    gateway.parent.mkdir(parents=True)
    gateway.write_text("#!/bin/sh\n", encoding="utf-8")
    gateway.chmod(0o755)
    configured = {
        "transport": {
            "type": "stdio",
            "command": "/bin/true",
            "args": [],
            "env": {
                "FASTSIM_HTTP_URL": "http://127.0.0.1:8000",
                "FASTSIM_MCP_AUDIT_LOG": "/tmp/fastsim-mcp-audit.jsonl",
            },
        }
    }

    monkeypatch.setattr(shutil, "which", lambda _name: "/usr/bin/codex")
    monkeypatch.setattr(
        subprocess,
        "run",
        lambda command, **_kwargs: subprocess.CompletedProcess(
            command,
            0,
            stdout=json.dumps(configured),
            stderr="",
        ),
    )

    status, message = cli._codex_registration(
        "fastsim",
        command=[str(gateway)],
        environment={
            "FASTSIM_HTTP_URL": "http://127.0.0.1:8000",
            "FASTSIM_MCP_AUDIT_LOG": "/tmp/fastsim-mcp-audit.jsonl",
        },
    )

    assert status == "WARN"
    assert "does not match this gateway" in message


def test_codex_force_restores_the_previous_entry_when_replacement_fails(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    previous = {
        "transport": {
            "type": "stdio",
            "command": "/old/fastsim-mcp",
            "args": ["--timeout", "5"],
            "env": {"FASTSIM_HTTP_URL": "http://127.0.0.1:9000"},
        }
    }
    calls: list[list[str]] = []

    def run(command: list[str], **_kwargs: Any) -> subprocess.CompletedProcess[str]:
        calls.append(command)
        if command[1:4] == ["mcp", "get", "fastsim"]:
            return subprocess.CompletedProcess(command, 0, stdout=json.dumps(previous), stderr="")
        if command[1:4] == ["mcp", "remove", "fastsim"]:
            return subprocess.CompletedProcess(command, 0, stdout="", stderr="")
        if "/new/fastsim-mcp" in command:
            return subprocess.CompletedProcess(command, 1, stdout="", stderr="new add failed")
        return subprocess.CompletedProcess(command, 0, stdout="", stderr="")

    monkeypatch.setattr(shutil, "which", lambda _name: "/usr/bin/codex")
    monkeypatch.setattr(subprocess, "run", run)
    with pytest.raises(SystemExit) as caught:
        cli._configure_codex(
            cli._setup_parser(),
            name="fastsim",
            command=["/new/fastsim-mcp"],
            environment={"FASTSIM_HTTP_URL": "http://127.0.0.1:8000"},
            force=True,
        )
    assert caught.value.code == 2
    assert any("/old/fastsim-mcp" in command for command in calls)


def test_codex_setup_does_not_treat_an_inspection_failure_as_missing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: list[list[str]] = []

    def run(command: list[str], **_kwargs: Any) -> subprocess.CompletedProcess[str]:
        calls.append(command)
        return subprocess.CompletedProcess(command, 1, stdout="", stderr="permission denied")

    monkeypatch.setattr(shutil, "which", lambda _name: "/usr/bin/codex")
    monkeypatch.setattr(subprocess, "run", run)
    with pytest.raises(SystemExit) as caught:
        cli._configure_codex(
            cli._setup_parser(),
            name="fastsim",
            command=["/new/fastsim-mcp"],
            environment={},
            force=False,
        )
    assert caught.value.code == 2
    assert len(calls) == 1
