from __future__ import annotations

import sys
import tomllib
from pathlib import Path
from types import SimpleNamespace

import pytest

from fastsim_plugin_server import __version__
from fastsim_plugin_server.cli import build_parser, main
from fastsim_plugin_server.contract import LaunchMaterial, read_token_file
from fastsim_plugin_server.launch import LaunchSourceStore
from fastsim_plugin_server.models import ServerPathLaunchSource


def test_public_version_matches_package_metadata() -> None:
    project = tomllib.loads((Path(__file__).parents[1] / "pyproject.toml").read_text(encoding="utf-8"))
    assert __version__ == project["project"]["version"] == "0.8.5"
    assert "fastsim>=0.1.0a19,<0.2" in project["project"]["dependencies"]


def test_cli_has_no_workers_reload_or_inline_token_options() -> None:
    help_text = build_parser().format_help()
    assert "--workers" not in help_text
    assert "--reload" not in help_text
    assert "--token " not in help_text
    assert "--token-file" in help_text
    assert "--tls-cert-file" in help_text
    assert "--tls-key-file" in help_text
    assert "--browser-origin" in help_text
    assert "--trusted-host" in help_text
    assert "--planning-reads" in help_text
    assert "--max-in-flight-requests" in help_text
    assert "--control-timeout" in help_text
    assert "--application-open-timeout" in help_text
    assert "--query-timeout" in help_text
    assert "--shutdown-timeout" in help_text
    assert "--body-read-timeout" in help_text
    assert "--max-buffered-body-bytes" in help_text
    assert "--max-binary-requests" in help_text
    assert "--launch-root" in help_text
    assert "--output-root" in help_text


def test_cli_output_root_builds_one_generation_scoped_policy(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    project = tmp_path / ".fastsim"
    project.mkdir()
    (project / "project.yaml").write_text(
        "schema: fastsim-project/1\ninstalled_packages: true\n",
        encoding="utf-8",
    )
    config = tmp_path / "run.yaml"
    config.write_text(
        """schema: fastsim/2
name: server-output-test
backend: pybullet
runtime: {physics_hz: 60, control_hz: 60, seed: 1}
scenario: {scene: {}}
""",
        encoding="utf-8",
    )
    output_root = tmp_path / "outputs"
    output_root.mkdir()
    captured: dict[str, object] = {}
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *args, **kwargs: None))

    def create_api(app: object, settings: object, **kwargs: object) -> object:
        captured["http"] = (app, settings, kwargs)
        return object()

    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", create_api)
    assert main([str(config), "--output-root", str(output_root)]) == 0
    application, settings, options = captured["http"]
    assert application is not None
    assert settings.run_output_root == output_root.resolve()
    policy = options["initial_output_policy"]
    assert policy is not None
    assert policy.closed is True
    generation_directories = list(output_root.glob(".fastsim-server-*/generation-1"))
    assert len(generation_directories) == 1


def test_cli_can_start_an_idle_persistent_server_with_launch_roots(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    captured: dict[str, object] = {}
    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=lambda *args, **kwargs: object()))
    monkeypatch.setitem(
        sys.modules,
        "uvicorn",
        SimpleNamespace(run=lambda api, **kwargs: captured.update(api=api, uvicorn=kwargs)),
    )

    def create_api(app: object, settings: object, **kwargs: object) -> object:
        captured["http"] = (app, settings, kwargs)
        return object()

    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", create_api)
    assert main(["--launch-root", f"examples={tmp_path}"]) == 0
    initial, settings, options = captured["http"]
    assert initial is None
    assert settings.launch_roots[0].alias == "examples"
    assert settings.launch_roots[0].path == tmp_path.resolve()
    assert callable(options["application_factory"])


def test_dynamic_application_factory_uses_run_planning_read_mode(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    captured: dict[str, object] = {}

    def application_factory(path: Path, **kwargs: object) -> object:
        captured["application"] = (path, kwargs)
        return object()

    def create_api(app: object, settings: object, **kwargs: object) -> object:
        captured["http"] = (app, settings, kwargs)
        return object()

    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=application_factory))
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *args, **kwargs: None))
    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", create_api)

    assert main(["--launch-root", f"examples={tmp_path}"]) == 0
    factory = captured["http"][2]["application_factory"]
    factory(LaunchMaterial(config, planning_reads_enabled=True))
    _, application_options = captured["application"]
    assert application_options["planning_reads"] is True


def test_cli_rejects_lock_without_positional_config() -> None:
    with pytest.raises(SystemExit) as caught:
        main(["--lock", "/tmp/run.lock.yaml"])
    assert caught.value.code == 2


def test_positional_run_becomes_replaceable_only_with_explicit_launch_root(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    captured: dict[str, object] = {}
    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=lambda *args, **kwargs: object()))
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *args, **kwargs: None))

    def create_api(app: object, settings: object, **kwargs: object) -> object:
        captured["http"] = (app, settings, kwargs)
        return object()

    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", create_api)
    assert main([str(config), "--launch-root", f"examples={tmp_path}"]) == 0
    _, _, options = captured["http"]
    assert callable(options["application_factory"])


def test_cli_factory_compiles_a_real_isolated_upload(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    captured: dict[str, object] = {}
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *args, **kwargs: None))

    def create_api(app: object, settings: object, **kwargs: object) -> object:
        captured["http"] = (app, settings, kwargs)
        return object()

    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", create_api)
    assert main([]) == 0
    _, _, options = captured["http"]
    factory = options["application_factory"]
    assert callable(factory)
    staging = tmp_path / "upload"
    staging.mkdir()
    config = staging / "run.yaml"
    config.write_text(
        """schema: fastsim/2
name: isolated-upload-test
backend: pybullet
runtime: {physics_hz: 60, control_hz: 60, seed: 1}
scenario: {scene: {}}
""",
        encoding="utf-8",
    )
    application = factory(LaunchMaterial(config, staging_dir=staging, isolated_upload=True))
    assert application.scenario is not None
    assert callable(application.prepare)


def test_cli_factory_compiles_a_real_server_path_project(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    project = tmp_path / ".fastsim"
    project.mkdir()
    (project / "project.yaml").write_text(
        "schema: fastsim-project/1\ninstalled_packages: true\n",
        encoding="utf-8",
    )
    config = tmp_path / "run.yaml"
    config.write_text(
        """schema: fastsim/2
name: server-path-test
backend: pybullet
runtime: {physics_hz: 60, control_hz: 60, seed: 2}
scenario: {scene: {}}
""",
        encoding="utf-8",
    )
    captured: dict[str, object] = {}
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *args, **kwargs: None))

    def create_api(app: object, settings: object, **kwargs: object) -> object:
        captured["http"] = (app, settings, kwargs)
        return object()

    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", create_api)
    assert main(["--launch-root", f"project={tmp_path}"]) == 0
    _, settings, options = captured["http"]
    factory = options["application_factory"]
    assert callable(factory)
    store = LaunchSourceStore(settings)
    material = store.prepare(ServerPathLaunchSource(kind="server_path", root="project", config="run.yaml")).material
    try:
        application = factory(material)
        assert application.scenario is not None
        assert callable(application.prepare)
    finally:
        store.release(material)
        store.close()


@pytest.mark.parametrize("value", ("missing-separator", "demo=relative", "bad.alias=/tmp"))
def test_cli_rejects_invalid_launch_roots(value: str) -> None:
    with pytest.raises(SystemExit) as caught:
        main(["--launch-root", value])
    assert caught.value.code == 2


def test_token_file_must_be_private_and_bounded(tmp_path: Path) -> None:
    token_file = tmp_path / "server.token"
    token_file.write_text("x" * 32, encoding="utf-8")
    token_file.chmod(0o600)
    assert read_token_file(token_file) == "x" * 32
    token_file.chmod(0o644)
    with pytest.raises(ValueError, match="group or other"):
        read_token_file(token_file)
    token_file.chmod(0o600)
    link = tmp_path / "server-link.token"
    link.symlink_to(token_file)
    with pytest.raises(OSError):
        read_token_file(link)


@pytest.mark.parametrize(
    "token",
    (
        "令" * 32,
        "x" * 31 + "\x00",
        "x" * 31 + "\x1f",
        "x" * 31 + "$",
        "x" * 30 + "=x",
        " " + "x" * 32,
    ),
)
def test_token_file_rejects_values_that_cannot_be_an_authorization_b64token(
    tmp_path: Path,
    token: str,
) -> None:
    token_file = tmp_path / "invalid.token"
    token_file.write_text(token, encoding="utf-8")
    token_file.chmod(0o600)
    with pytest.raises(ValueError, match="RFC 6750"):
        read_token_file(token_file)


def test_token_file_accepts_a_conventional_terminal_newline(tmp_path: Path) -> None:
    token_file = tmp_path / "server.token"
    token_file.write_text("A" * 31 + "=\n", encoding="utf-8")
    token_file.chmod(0o600)
    assert read_token_file(token_file) == "A" * 31 + "="


def test_cli_forces_single_worker_and_safe_uvicorn_flags(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    application = object()
    captured: dict[str, object] = {}

    def application_factory(path: Path, **kwargs: object) -> object:
        captured["application"] = (path, kwargs)
        return application

    def uvicorn_run(api: object, **kwargs: object) -> None:
        captured["uvicorn"] = (api, kwargs)

    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=application_factory))
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=uvicorn_run))
    monkeypatch.setattr(
        "fastsim_plugin_server.cli.create_http_app",
        lambda app, settings, **kwargs: (app, settings, kwargs),
    )

    assert main([str(config), "--timeout", "7.5"]) == 0
    served_api, kwargs = captured["uvicorn"]
    assert kwargs["host"] == "127.0.0.1"
    assert kwargs["workers"] == 1
    assert kwargs["reload"] is False
    assert kwargs["proxy_headers"] is False
    assert kwargs["server_header"] is False
    assert kwargs["ssl_certfile"] is None
    assert kwargs["ssl_keyfile"] is None
    _, application_kwargs = captured["application"]
    assert application_kwargs["authority"] == "exclusive"
    assert application_kwargs["planning_reads"] is False
    assert application_kwargs["timeout"] == 7.5
    _, settings, server_options = served_api
    assert server_options["application_factory"] is None
    assert settings.planning_reads_enabled is False
    assert settings.max_in_flight_requests == 256
    assert settings.application_open_timeout_s == 7.5
    assert settings.control_timeout_s == 7.5
    assert settings.query_timeout_s == 7.5
    assert settings.body_read_timeout_s == 10.0
    assert settings.max_body_bytes == 4 * 1024 * 1024
    assert settings.max_buffered_body_bytes == 32 * 1024 * 1024
    assert settings.max_binary_requests == 4


def test_cli_forwards_planning_reads_and_request_capacity_to_both_layers(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    application = object()
    captured: dict[str, object] = {}

    def application_factory(path: Path, **kwargs: object) -> object:
        captured["application"] = (path, kwargs)
        return application

    def create_api(app: object, settings: object, **kwargs: object) -> object:
        captured["http"] = (app, settings, kwargs)
        return object()

    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=application_factory))
    monkeypatch.setitem(
        sys.modules,
        "uvicorn",
        SimpleNamespace(run=lambda api, **kwargs: captured.update(uvicorn_api=api, uvicorn_kwargs=kwargs)),
    )
    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", create_api)

    assert (
        main(
            [
                str(config),
                "--planning-reads",
                "--max-in-flight-requests",
                "17",
                "--timeout",
                "12.5",
                "--control-timeout",
                "4.5",
                "--application-open-timeout",
                "2.0",
                "--query-timeout",
                "3.5",
                "--body-read-timeout",
                "2.5",
                "--shutdown-timeout",
                "60",
                "--max-buffered-body-bytes",
                str(8 * 1024 * 1024),
                "--max-binary-requests",
                "3",
                "--browser-origin",
                "http://127.0.0.1:4173",
                "--browser-origin",
                "https://console.example",
                "--trusted-host",
                "API.EXAMPLE",
                "--trusted-host",
                "127.0.0.1",
            ]
        )
        == 0
    )
    application_path, application_kwargs = captured["application"]
    assert application_path == config
    assert application_kwargs["planning_reads"] is True
    assert application_kwargs["timeout"] == 2.0
    http_application, settings, server_options = captured["http"]
    assert http_application is application
    assert server_options["application_factory"] is None
    assert settings.planning_reads_enabled is True
    assert settings.max_in_flight_requests == 17
    assert settings.application_open_timeout_s == 2.0
    assert settings.control_timeout_s == 4.5
    assert settings.query_timeout_s == 3.5
    assert settings.body_read_timeout_s == 2.5
    assert settings.shutdown_timeout_s == 60.0
    assert settings.max_buffered_body_bytes == 8 * 1024 * 1024
    assert settings.max_binary_requests == 3
    assert settings.browser_origins == ("http://127.0.0.1:4173", "https://console.example")
    assert settings.trusted_hosts == ("api.example", "127.0.0.1")


@pytest.mark.parametrize(
    ("arguments", "expected_timeout"),
    (
        ((), 120.0),
        (("--application-open-timeout", "45"), 45.0),
        (("--timeout", "30", "--application-open-timeout", "45"), 30.0),
        (("--timeout", "60", "--application-open-timeout", "45"), 45.0),
    ),
)
def test_cli_always_passes_a_finite_facade_timeout_bounded_by_application_open(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    arguments: tuple[str, ...],
    expected_timeout: float,
) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    captured: dict[str, object] = {}

    def application_factory(path: Path, **kwargs: object) -> object:
        captured["application"] = (path, kwargs)
        return object()

    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=application_factory))
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *args, **kwargs: None))
    monkeypatch.setattr(
        "fastsim_plugin_server.cli.create_http_app",
        lambda app, settings, **kwargs: (app, settings, kwargs),
    )

    assert main([str(config), *arguments]) == 0
    _, application_kwargs = captured["application"]
    assert application_kwargs["timeout"] == expected_timeout


@pytest.mark.parametrize("value", ("0", "10001"))
def test_cli_rejects_request_capacity_outside_the_hard_bound(tmp_path: Path, value: str) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    with pytest.raises(SystemExit) as caught:
        main([str(config), "--max-in-flight-requests", value])
    assert caught.value.code == 2


@pytest.mark.parametrize(
    "origin",
    ("*", "null", "http://console.example", "https://console.example/path"),
)
def test_cli_rejects_unsafe_browser_origins(tmp_path: Path, origin: str) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    with pytest.raises(SystemExit) as caught:
        main([str(config), "--browser-origin", origin])
    assert caught.value.code == 2


@pytest.mark.parametrize(
    "host",
    ("0.0.0.0", "::", "https://api.example", "api.example:8443"),
)
def test_cli_rejects_unsafe_trusted_hosts(tmp_path: Path, host: str) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    with pytest.raises(SystemExit) as caught:
        main([str(config), "--trusted-host", host])
    assert caught.value.code == 2


def test_cli_rejects_non_loopback_without_token(tmp_path: Path) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    with pytest.raises(SystemExit) as caught:
        main([str(config), "--host", "0.0.0.0"])
    assert caught.value.code == 2


def test_cli_requires_paired_tls_files(tmp_path: Path) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    with pytest.raises(SystemExit) as caught:
        main([str(config), "--tls-cert-file", str(tmp_path / "server.crt")])
    assert caught.value.code == 2


def test_cli_non_loopback_passes_token_and_tls_to_single_worker(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    token = tmp_path / "server.token"
    token.write_text("x" * 32, encoding="utf-8")
    token.chmod(0o600)
    certificate = tmp_path / "server.crt"
    certificate.write_text("test certificate", encoding="utf-8")
    certificate.chmod(0o644)
    key = tmp_path / "server.key"
    key.write_text("test private key", encoding="utf-8")
    key.chmod(0o600)
    captured: dict[str, object] = {}

    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=lambda *args, **kwargs: object()))
    monkeypatch.setitem(
        sys.modules,
        "uvicorn",
        SimpleNamespace(run=lambda api, **kwargs: captured.update(uvicorn_api=api, **kwargs)),
    )
    monkeypatch.setattr(
        "fastsim_plugin_server.cli.create_http_app",
        lambda app, settings, **kwargs: (app, settings, kwargs),
    )

    assert (
        main(
            [
                str(config),
                "--host",
                "0.0.0.0",
                "--trusted-host",
                "127.0.0.1",
                "--token-file",
                str(token),
                "--tls-cert-file",
                str(certificate),
                "--tls-key-file",
                str(key),
            ]
        )
        == 0
    )
    assert captured["host"] == "0.0.0.0"
    assert captured["ssl_certfile"] == str(certificate)
    assert captured["ssl_keyfile"] == str(key)
    assert captured["workers"] == 1
    _, settings, server_options = captured["uvicorn_api"]
    assert settings.bearer_token == "x" * 32
    assert settings.trusted_hosts == ("127.0.0.1",)
    assert server_options["application_factory"] is None


def test_cli_rejects_insecure_or_symlinked_tls_private_keys(tmp_path: Path) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")
    certificate = tmp_path / "server.crt"
    certificate.write_text("test certificate", encoding="utf-8")
    key = tmp_path / "server.key"
    key.write_text("test private key", encoding="utf-8")
    key.chmod(0o644)

    with pytest.raises(SystemExit) as insecure:
        main(
            [
                str(config),
                "--tls-cert-file",
                str(certificate),
                "--tls-key-file",
                str(key),
            ]
        )
    assert insecure.value.code == 2

    key.chmod(0o600)
    link = tmp_path / "server-link.key"
    link.symlink_to(key)
    with pytest.raises(SystemExit) as symlinked:
        main(
            [
                str(config),
                "--tls-cert-file",
                str(certificate),
                "--tls-key-file",
                str(link),
            ]
        )
    assert symlinked.value.code == 2


def test_cli_handles_uvicorn_029_keyboard_interrupt_without_traceback(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: test\n", encoding="utf-8")

    def interrupted_run(_api: object, **_kwargs: object) -> None:
        raise KeyboardInterrupt

    monkeypatch.setitem(sys.modules, "fastsim", SimpleNamespace(app=lambda *args, **kwargs: object()))
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=interrupted_run))
    monkeypatch.setattr(
        "fastsim_plugin_server.cli.create_http_app",
        lambda app, settings, **kwargs: (app, settings, kwargs),
    )

    assert main([str(config)]) == 130


@pytest.mark.parametrize("value", ["0", "0.09", "300.1", "nan", "inf"])
def test_cli_rejects_invalid_shutdown_deadline(value: str) -> None:
    with pytest.raises(SystemExit) as failure:
        main(["--shutdown-timeout", value])
    assert failure.value.code == 2


def test_shutdown_deadline_preserves_default_and_explicit_range() -> None:
    parser = build_parser()
    assert parser.parse_args([]).shutdown_timeout == 10.0
    assert parser.parse_args(["--shutdown-timeout", "60"]).shutdown_timeout == 60.0


def test_cli_model_binding_initial_and_dynamic_compiler_paths(monkeypatch, tmp_path) -> None:
    import fastsim
    import fastsim.config

    captured = {}
    compiled = []
    config = tmp_path / "run.yaml"
    config.write_text("schema: fastsim/2\n")

    class Compiler:
        def compile_file(self, path, **kwargs):
            compiled.append(("file", path, kwargs))
            return SimpleNamespace(execution_plan="compiled-plan")

        def compile_mapping(self, data, **kwargs):
            compiled.append(("mapping", data, kwargs))
            return SimpleNamespace(execution_plan="compiled-plan")

    monkeypatch.setattr(fastsim.config, "load_project", lambda *a, **k: SimpleNamespace(compiler=Compiler))
    monkeypatch.setattr(fastsim, "application_plan", lambda plan, **kwargs: (plan, kwargs))
    monkeypatch.setattr(
        "fastsim_plugin_server.cli.create_http_app",
        lambda app, **kwargs: captured.update(application=app, **kwargs),
    )
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *a, **k: None))
    assert main([
        str(config), "--launch-root", f"demo={tmp_path}", "--media-mode", "snapshot",
        "--model-service", "grasp=model.local:9000", "--model-token-env", "grasp=GRASP_TOKEN",
    ]) == 0
    expected = {"grasp": {"endpoint": "http://model.local:9000", "token_env": "GRASP_TOKEN"}}
    assert compiled[0][2]["model_services"] == expected
    assert captured["model_service_defaults"] == expected
    factory = captured["application_factory"]
    override = {"grasp": {"endpoint": "http://new.local:9001"}}
    factory(LaunchMaterial(config, config_text=config.read_text(), model_services=override))
    assert compiled[-1][0] == "mapping"
    assert compiled[-1][2]["model_services"] == override
    assert config.read_text() == "schema: fastsim/2\n"


def test_cli_model_binding_lock_and_invalid_url_fail_before_start(tmp_path, capsys) -> None:
    config = tmp_path / "run.yaml"
    config.write_text("schema: fastsim/2\n")
    with pytest.raises(SystemExit) as error:
        main([str(config), "--lock", str(tmp_path / "lock.yaml"), "--model-service", "localhost:9000"])
    assert error.value.code == 2
    assert "immutable" in capsys.readouterr().err
    with pytest.raises(SystemExit) as error:
        main(["--model-service", "https://user:secret@model.local:9000"])
    assert error.value.code == 2
    assert "secret" not in capsys.readouterr().err
