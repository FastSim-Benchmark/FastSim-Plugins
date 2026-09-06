from __future__ import annotations

import re
from pathlib import Path

import yaml
from fastsim.plan import freeze

from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.task.result import Ok

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_documented_behavior_is_the_canonical_flat_graph() -> None:
    guide = (PROJECT_ROOT / "docs/interfaces/integration-guide.md").read_text(encoding="utf-8")
    match = re.search(
        r"<!-- contract-example:behavior:start -->\s*```yaml\n(.*?)\n```\s*"
        r"<!-- contract-example:behavior:end -->",
        guide,
        flags=re.DOTALL,
    )
    assert match is not None
    fragment = yaml.safe_load(match.group(1))
    behavior = fragment["scenario"]["behavior"]
    assert tuple(behavior) == ("task",)
    assert isinstance(admit_behavior_task(freeze(behavior), task_name="mission"), Ok)


def test_authoritative_docs_expose_no_legacy_task_layer() -> None:
    paths = (
        PROJECT_ROOT / "README.md",
        PROJECT_ROOT / "README.zh-CN.md",
        PROJECT_ROOT / "docs/interfaces/fastsim-plugin.md",
        PROJECT_ROOT / "docs/reference/configuration.md",
        PROJECT_ROOT / "examples/scenario.yaml",
    )
    text = "\n".join(path.read_text(encoding="utf-8") for path in paths)
    for forbidden in (
        "behaviour:",
        "fastsim-plugin/1",
        "scenario.plugin:",
    ):
        assert forbidden not in text
    assert re.search(r"^\s+actions:", text, flags=re.MULTILINE) is None
