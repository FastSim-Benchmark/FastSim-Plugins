from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "examples" / "quickstart" / "run.yaml"
ROBOT_INDEX = ROOT / "examples" / "quickstart" / "robot-index.yaml"
MODEL_INDEX = ROOT / "packages" / "fastsim-plugin-model" / "src" / "fastsim_plugin_model" / "catalog" / "index.yaml"
MODEL_REFERENCE_INDEX = (
    ROOT
    / "packages"
    / "fastsim-model-reference-remote"
    / "src"
    / "fastsim_model_reference_remote"
    / "catalog"
    / "index.yaml"
)
SOURCE_PROJECT = ROOT / "examples" / "quickstart" / "source-project.yaml"


def _cli(*arguments: str) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-m", "fastsim", *arguments],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=True,
    )


def _json_cli(*arguments: str) -> dict[str, object]:
    return json.loads(_cli(*arguments).stdout)


def _source_registry_arguments() -> tuple[str, ...]:
    return (
        "--project",
        str(SOURCE_PROJECT),
        "--registry",
        str(ROBOT_INDEX),
        "--registry",
        str(MODEL_INDEX),
        "--registry",
        str(MODEL_REFERENCE_INDEX),
        "--offline",
        "--json",
    )


def test_readmes_use_only_the_current_cli_command_tree() -> None:
    top = _cli("--help").stdout
    config = _cli("config", "--help").stdout
    plugins = _cli("plugins", "--help").stdout
    run = _cli("run", "--help").stdout

    assert "{doctor,config,plugins,run}" in top
    assert "{validate,expand,materialize,explain,diff,lock,verify-lock,convert}" in config
    assert "{list,inspect,diagnose}" in plugins
    for option in ("--lock", "--duration", "--timeout", "--project", "--registry", "--offline", "--backend", "--json"):
        assert option in run

    required_commands = (
        "fastsim doctor --json",
        "fastsim config validate",
        "fastsim config expand",
        "fastsim config explain",
        "fastsim config diff",
        "fastsim config materialize",
        "fastsim config convert",
        "fastsim config lock",
        "fastsim config verify-lock",
        "fastsim plugins list",
        "fastsim plugins inspect",
        "fastsim plugins diagnose",
        "fastsim run",
    )
    for readme in (ROOT / "README.md", ROOT / "README.zh-CN.md"):
        text = readme.read_text(encoding="utf-8")
        for command in required_commands:
            assert command in text
        fenced_commands = "\n".join(re.findall(r"```[^\n]*\n(.*?)```", text, flags=re.DOTALL))
        assert "fastsim config compile" not in fenced_commands


def test_documented_quickstart_compiles_inspects_and_locks(tmp_path: Path) -> None:
    common = _source_registry_arguments()
    validated = _json_cli("config", "validate", str(RUN), *common)
    assert validated["ok"] is True
    assert validated["backend"] == "pybullet"

    expanded = _json_cli("config", "expand", str(RUN), *common)
    assert expanded["schema"] == "fastsim-effective/2"
    assert expanded["plugins"]["policy"]["bindings"] == {"robot": "robots.robot"}  # type: ignore[index]
    assert expanded["plugins"]["policy"]["config"]["scheduling"]["horizon_frames"] == 40  # type: ignore[index]

    listed = _json_cli("plugins", "list", str(RUN), *common)
    assert listed["ok"] is True
    assert listed["plugins"][0]["component"]["identity"] == "plugin://fastsim/model"  # type: ignore[index]

    inspected = _json_cli("plugins", "inspect", str(RUN), "policy", *common)
    assert inspected["plugin"]["instance"] == "policy"  # type: ignore[index]

    lock = tmp_path / "run.lock.yaml"
    locked = _json_cli("config", "lock", str(RUN), "--output", str(lock), *common)
    assert locked["ok"] is True
    verified = _json_cli("config", "verify-lock", str(lock), *common)
    assert verified["valid"] is True
    assert verified["problems"] == []


def test_local_markdown_links_resolve() -> None:
    markdown_files = tuple(sorted(ROOT.glob("*.md"))) + tuple(sorted((ROOT / "docs").glob("*.md")))
    failures: list[str] = []
    for document in markdown_files:
        text = document.read_text(encoding="utf-8")
        for target in re.findall(r"\[[^]]+\]\(([^)]+)\)", text):
            if target.startswith(("http://", "https://", "#")):
                continue
            relative = target.partition("#")[0]
            if relative and not (document.parent / relative).resolve().exists():
                failures.append(f"{document.relative_to(ROOT)} -> {target}")
    assert failures == []
