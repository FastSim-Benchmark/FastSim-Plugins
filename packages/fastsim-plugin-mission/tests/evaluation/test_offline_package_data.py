"""The default 1e evaluator rules must work from an installed wheel."""

import json
import os
import subprocess
import sys
from pathlib import Path

from fastsim_plugin_mission.evaluation.offline import DEFAULT_CONFIG_RESOURCE, _read_config

PACKAGE_ROOT = Path(__file__).resolve().parents[2]
BUTTON = "CoffeeMachine003_Button03_PrismaticJoint"


def test_default_rules_match_the_editable_example_and_explicit_config_wins(tmp_path):
    example = PACKAGE_ROOT / "examples/stages/1e-progress.yaml"
    default, ref = _read_config(None)
    explicit, explicit_ref = _read_config(example)
    assert default == explicit
    assert ref == DEFAULT_CONFIG_RESOURCE
    assert explicit_ref == str(example)

    override = tmp_path / "override.yaml"
    override.write_text("evaluation: {schema: custom}\n", encoding="utf-8")
    custom, custom_ref = _read_config(override)
    assert custom == {"evaluation": {"schema": "custom"}}
    assert custom_ref == str(override)


def test_installed_wheel_runs_offline_evaluation_with_packaged_default(tmp_path):
    wheel_dir = tmp_path / "wheels"
    wheel_dir.mkdir()
    subprocess.run(
        [sys.executable, "-m", "build", "--wheel", "--no-isolation", "--outdir", str(wheel_dir)],
        cwd=PACKAGE_ROOT,
        check=True,
        capture_output=True,
        text=True,
    )
    wheel = next(wheel_dir.glob("fastsim_plugin_mission-*.whl"))
    installed = tmp_path / "installed"
    subprocess.run(
        [sys.executable, "-m", "pip", "install", "--no-deps", "--no-index", "--target", str(installed), str(wheel)],
        check=True,
        capture_output=True,
        text=True,
    )

    trace = tmp_path / "trace"
    trace.mkdir()
    catalog = {
        "content_sha256": "a" * 64,
        "entities": [{"entity_id": entity} for entity in ("objects.mug", "robots.g2", "articulations.coffee_machine")],
        "articulations": [
            {
                "entity_id": "articulations.coffee_machine",
                "joints": [{"authored_name": BUTTON, "joint_id": "button", "position_unit": "m"}],
            }
        ],
        "links": [],
    }
    (trace / "scene_catalog.json").write_text(json.dumps(catalog), encoding="utf-8")
    (trace / "native_states.jsonl").write_text(
        json.dumps({"run_id": "wheel-default-test", "sim_tick": 1, "link_states": []}) + "\n", encoding="utf-8"
    )

    def state(xyz):
        return {
            "pose": {"position": xyz, "orientation_xyzw": [0, 0, 0, 1]},
            "linear_velocity_m_s": [0, 0, 0],
        }

    frames = [
        {
            "step": step,
            "dt": 0.02,
            "captured_monotonic_ns": step,
            "attachments": [],
            "entities": [
                {"path": "/objects/mug", "state": state([2, 0, 0])},
                {"path": "/articulations/coffee_machine", "state": state([0, 0, 0])},
            ],
            "articulations": [
                {"path": "/articulations/coffee_machine", "joint_names": [BUTTON], "positions": [0]}
            ],
        }
        for step in (1, 2)
    ]
    (trace / "physics_steps.jsonl").write_text(
        "".join(json.dumps(frame) + "\n" for frame in frames), encoding="utf-8"
    )
    output = tmp_path / "evaluation.json"
    code = """
import json
from pathlib import Path
import sys, os
sys.path[:0] = json.loads(os.environ["FASTSIM_WHEEL_TEST_DEPENDENCY_PATH"])
installed, trace, output = map(Path, sys.argv[1:])
# Prefer the built wheel even if an editable-install bootstrap adjusts sys.path.
sys.path.insert(0, str(installed))
from fastsim_plugin_mission.evaluation import offline
assert Path(offline.__file__).is_relative_to(installed)
offline.evaluate_recording(trace, output)
report = json.loads(output.read_text(encoding='utf-8'))
assert report['config'] == offline.DEFAULT_CONFIG_RESOURCE
assert report['runs'][0]['samples'] == 2
"""
    env = os.environ.copy()
    env["PYTHONPATH"] = str(installed)
    # Bypass host sitecustomize import guards while retaining dependency paths.
    # The child still asserts that the evaluated package comes from the wheel.
    env["FASTSIM_WHEEL_TEST_DEPENDENCY_PATH"] = json.dumps(sys.path)
    subprocess.run(
        [sys.executable, "-S", "-c", code, str(installed), str(trace), str(output)],
        cwd=tmp_path,
        env=env,
        check=True,
        capture_output=True,
        text=True,
    )
    assert output.exists()
    assert output.with_name("evaluation-report.md").exists()
