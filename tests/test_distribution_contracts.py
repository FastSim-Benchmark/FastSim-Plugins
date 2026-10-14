from __future__ import annotations

import hashlib
import tomllib
from dataclasses import dataclass
from pathlib import Path

import pytest
from fastsim.assets import ResourceResolver
from fastsim.config import ComponentRegistry, ConfigCompiler
from fastsim.plan import thaw
from fastsim.plugins import PLUGIN_API_VERSION, run_plugin_conformance
from fastsim_control_source_conformance import InstalledControlSourceSpec, make_control_source_binding
from fastsim_plugin_mission.factory import plugin_factory as mission_factory
from fastsim_plugin_model.factory import plugin_factory as model_factory
from fastsim_plugin_teleop.factory import plugin_factory as teleop_factory

ROOT = Path(__file__).resolve().parents[1]

DISTRIBUTION_RELEASES = {
    "fastsim-control-producer-kit": "0.2.8",
    "fastsim-control-source-conformance": "0.1.8",
    "fastsim-control-source-spi": "0.1.0",
    "fastsim-kinematics-solver-portable": "0.1.0",
    "fastsim-kinematics-solver-spi": "0.1.0",
    "fastsim-model-adapter-spi": "0.1.0",
    "fastsim-model-reference-remote": "0.1.9",
    "fastsim-model-transport-spi": "0.1.0",
    "fastsim-plugin-interactive-debug": "0.1.3",
    "fastsim-plugin-mcp": "0.2.3",
    "fastsim-plugin-mission": "0.1.15",
    "fastsim-plugin-model": "0.2.9",
    "fastsim-plugin-record": "0.3.8",
    "fastsim-plugin-replay": "0.2.15",
    "fastsim-plugin-server": "0.8.4",
    "fastsim-plugin-teleop": "0.2.8",
    "fastsim-plugin-tui": "0.1.2",
    "fastsim-plugin-visualizer": "0.1.0",
    "fastsim-recording-format": "0.3.0",
    "fastsim-teleop-driver-spi": "0.1.0",
    "fastsim-teleop-capture-glove": "0.1.0",
    "fastsim-teleop-mapping-spi": "0.1.0",
    "fastsim-teleop-virtual-reference": "0.1.8",
}


@dataclass(frozen=True)
class RuntimePackage:
    directory: str
    module: str
    manifest: str
    plugin_id: str
    distribution: str
    entry_point: str
    entry_point_value: str
    factory: object
    version: str = "0.1.0"
    fastsim_requirement: str = "fastsim==0.1.0a20"
    required_services: tuple[str, ...] = ("control", "control.targets")
    scenario_behavior: dict[str, object] | None = None
    expected_config: dict[str, object] | None = None
    configuration_catalog: str | None = None
    configuration_preset: str | None = None
    configuration_params: dict[str, object] | None = None
    direct_conformance: bool = True

    @property
    def root(self) -> Path:
        return ROOT / "packages" / self.directory

    @property
    def manifest_path(self) -> Path:
        return self.root / "src" / self.module / "catalog" / self.manifest

    @property
    def index_path(self) -> Path:
        return self.manifest_path.with_name("index.yaml")


RUNTIME_PACKAGES = (
    RuntimePackage(
        "fastsim-plugin-mission",
        "fastsim_plugin_mission",
        "mission.yaml",
        "plugin://fastsim/mission",
        "fastsim-plugin-mission",
        "fastsim.mission",
        "fastsim_plugin_mission.factory:plugin_factory",
        mission_factory,
        "0.1.15",
        "fastsim>=0.1.0a21,<0.2",
        (
            "control",
            "control.targets",
            "event.publish",
            "planning.capture",
            "run.lifecycle",
            "scenario.read",
            "visualization",
        ),
        {
            "task": [
                {
                    "name": "close",
                    "type": "grasp",
                    "robot": "arm",
                    "motions": {
                        "close": {
                            "kind": "joints",
                            "arm": "arm",
                            "joints": {"joint1": 0.0, "joint2": 0.0},
                        }
                    },
                }
            ]
        },
        {
            "motion_duration_s": 0.1,
            "motion_timeout_s": 30.0,
            "solvers": {},
            "world_capture": {"enabled": False, "geometry": False},
            "postprocess": {
                "position_tolerance_m": 0.001,
                "position_tolerance_rad": 0.05,
            },
        },
        direct_conformance=False,
    ),
    RuntimePackage(
        "fastsim-plugin-model",
        "fastsim_plugin_model",
        "model.yaml",
        "plugin://fastsim/model",
        "fastsim-plugin-model",
        "fastsim.model",
        "fastsim_plugin_model.factory:plugin_factory",
        model_factory,
        "0.2.9",
        "fastsim>=0.1.0a15,<0.2",
        configuration_catalog=("fastsim-model-reference-remote/src/fastsim_model_reference_remote/catalog/index.yaml"),
        configuration_preset="model-preset://fastsim/reference-droid",
        configuration_params={"endpoint": "tcp://127.0.0.1:9000"},
        direct_conformance=False,
    ),
    RuntimePackage(
        "fastsim-plugin-teleop",
        "fastsim_plugin_teleop",
        "teleop.yaml",
        "plugin://fastsim/teleop",
        "fastsim-plugin-teleop",
        "fastsim.teleop",
        "fastsim_plugin_teleop.factory:plugin_factory",
        teleop_factory,
        "0.2.8",
        "fastsim>=0.1.0a15,<0.2",
        ("control", "control.targets", "event.publish"),
        configuration_catalog=(
            "fastsim-teleop-virtual-reference/src/fastsim_teleop_virtual_reference/catalog/index.yaml"
        ),
        configuration_preset="teleop-preset://fastsim/reference-droid",
        direct_conformance=False,
    ),
)


def test_repository_root_is_not_an_aggregate_distribution() -> None:
    expected = set(DISTRIBUTION_RELEASES)
    actual = {path.parent.name for path in (ROOT / "packages").glob("*/pyproject.toml")}
    assert actual == expected
    assert len(actual) == 23
    root_configuration = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert "project" not in root_configuration
    assert "build-system" not in root_configuration


def test_distribution_versions_and_readme_inventories_are_current() -> None:
    actual = {}
    for path in (ROOT / "packages").glob("*/pyproject.toml"):
        project = tomllib.loads(path.read_text(encoding="utf-8"))["project"]
        actual[project["name"]] = project["version"]
    assert actual == DISTRIBUTION_RELEASES

    for path in (ROOT / "README.md", ROOT / "README.zh-CN.md"):
        text = path.read_text(encoding="utf-8")
        for distribution, version in DISTRIBUTION_RELEASES.items():
            assert f"| `{distribution}` | `{version}` |" in text, path
        removed_distribution = "fastsim-plugin-" + "liquid"
        assert removed_distribution not in text, path


def test_removed_liquid_distribution_has_no_current_release_entry_point() -> None:
    removed_distribution = "fastsim-plugin-" + "liquid"
    assert not (ROOT / "packages" / removed_distribution).exists()
    root_pyproject = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    assert f"packages/{removed_distribution}/src" not in root_pyproject


def test_minimal_template_tracks_current_public_release_matrix() -> None:
    expected_dependencies = [
        "fastsim==0.1.0a20",
        "fastsim-control-producer-kit==0.2.8",
    ]
    template = tomllib.loads((ROOT / "templates" / "minimal-control-plugin" / "pyproject.toml").read_text())
    assert template["project"]["dependencies"] == expected_dependencies

    for path in (
        ROOT / "README.md",
        ROOT / "README.zh-CN.md",
        ROOT / "docs" / "adding-a-plugin.md",
        ROOT / "docs" / "adding-a-plugin.zh-CN.md",
        ROOT / "templates" / "minimal-control-plugin" / "README.md",
    ):
        text = path.read_text(encoding="utf-8")
        assert "0.1.0a20" in text, path
        assert "0.2.8" in text, path
        assert "fastsim==0.1.0a12" not in text, path
        assert "fastsim-control-producer-kit==0.2.6" not in text, path

    for path in (
        ROOT / "docs" / "adding-a-plugin.md",
        ROOT / "docs" / "adding-a-plugin.zh-CN.md",
    ):
        text = path.read_text(encoding="utf-8")
        for requirement in expected_dependencies:
            assert f'"{requirement}"' in text, path


def _manifest_sha256(package: RuntimePackage) -> str:
    return hashlib.sha256(package.manifest_path.read_bytes()).hexdigest()


@pytest.mark.parametrize("package", RUNTIME_PACKAGES, ids=lambda item: item.distribution)
def test_runtime_pyproject_has_exact_two_fastsim_entry_points(package: RuntimePackage) -> None:
    metadata = tomllib.loads((package.root / "pyproject.toml").read_text(encoding="utf-8"))
    project = metadata["project"]
    assert project["name"] == package.distribution
    assert project["version"] == package.version
    assert project["license"] == "LicenseRef-Pending"
    assert package.fastsim_requirement in project["dependencies"]
    entry_points = project["entry-points"]
    assert entry_points == {
        "fastsim.components": {
            package.entry_point: f"{package.module}.catalog:component_index",
        },
        "fastsim.plugins": {
            package.entry_point: package.entry_point_value,
        },
    }


@pytest.mark.parametrize(
    "directory",
    (
        "fastsim-control-producer-kit",
        "fastsim-control-source-spi",
        "fastsim-control-source-conformance",
        "fastsim-kinematics-solver-spi",
        "fastsim-model-adapter-spi",
        "fastsim-model-transport-spi",
        "fastsim-recording-format",
        "fastsim-teleop-driver-spi",
        "fastsim-teleop-mapping-spi",
    ),
)
def test_non_runtime_distributions_publish_no_fastsim_entry_points(directory: str) -> None:
    metadata = tomllib.loads((ROOT / "packages" / directory / "pyproject.toml").read_text(encoding="utf-8"))
    assert "entry-points" not in metadata["project"]
    assert "scripts" not in metadata["project"]


def test_repository_has_no_cli_distribution_or_aggregate_cli_entry_point() -> None:
    assert not (ROOT / "packages" / "fastsim-plugin-cli").exists()
    for pyproject in (ROOT / "packages").glob("*/pyproject.toml"):
        metadata = tomllib.loads(pyproject.read_text(encoding="utf-8"))
        scripts = metadata["project"].get("scripts", {})
        if pyproject.parent.name == "fastsim-plugin-server":
            assert scripts == {"fastsim-server": "fastsim_plugin_server.cli:main"}
        elif pyproject.parent.name == "fastsim-model-reference-remote":
            assert scripts == {"fastsim-reference-model-service": "fastsim_model_reference_remote.service:main"}
        elif pyproject.parent.name == "fastsim-plugin-mcp":
            assert scripts == {"fastsim-mcp": "fastsim_plugin_mcp.cli:main"}
        elif pyproject.parent.name == "fastsim-plugin-tui":
            assert scripts == {"fastsim-tui": "fastsim_plugin_tui.cli:main"}
        else:
            assert scripts == {}
        assert "fastsim-plugin-cli" not in pyproject.read_text(encoding="utf-8")


def test_reference_control_sources_publish_spi_and_static_component_entry_points() -> None:
    model = tomllib.loads(
        (ROOT / "packages" / "fastsim-model-reference-remote" / "pyproject.toml").read_text(encoding="utf-8")
    )["project"]
    assert model["entry-points"] == {
        "fastsim.model_adapters": {
            "model-adapter://fastsim/reference-joint": ("fastsim_model_reference_remote.adapter:adapter_factory")
        },
        "fastsim.model_transports": {
            "model-transport://fastsim/reference-tcp": ("fastsim_model_reference_remote.transport:transport_factory")
        },
        "fastsim.components": {
            "fastsim.model-reference-remote": "fastsim_model_reference_remote.catalog:component_index"
        },
    }
    teleop = tomllib.loads(
        (ROOT / "packages" / "fastsim-teleop-virtual-reference" / "pyproject.toml").read_text(encoding="utf-8")
    )["project"]
    assert teleop["entry-points"] == {
        "fastsim.teleop_drivers": {
            "fastsim.virtual": "fastsim_teleop_virtual_reference:driver_factory",
        },
        "fastsim.teleop_mappings": {
            "fastsim.joint_axes_pose": "fastsim_teleop_virtual_reference:mapping_factory",
        },
        "fastsim.components": {
            "fastsim.teleop-virtual-reference": "fastsim_teleop_virtual_reference.catalog:component_index",
        },
    }


def test_portable_kinematics_solver_publishes_only_its_solver_factory() -> None:
    metadata = tomllib.loads(
        (ROOT / "packages" / "fastsim-kinematics-solver-portable" / "pyproject.toml").read_text(encoding="utf-8")
    )["project"]
    assert metadata["dependencies"] == [
        "fastsim-kinematics-solver-spi==0.1.0",
        "numpy>=1.26,<3",
    ]
    assert metadata["entry-points"] == {
        "fastsim.kinematics_solvers": {
            "kinematics-solver://fastsim/portable": ("fastsim_kinematics_solver_portable:solver_factory")
        }
    }


def test_server_distribution_tracks_the_public_application_contract() -> None:
    metadata = tomllib.loads(
        (ROOT / "packages" / "fastsim-plugin-server" / "pyproject.toml").read_text(encoding="utf-8")
    )["project"]
    assert metadata["name"] == "fastsim-plugin-server"
    assert metadata["version"] == "0.8.4"
    assert "fastsim>=0.1.0a19,<0.2" in metadata["dependencies"]
    assert "fastapi>=0.115,<1" in metadata["dependencies"]


def test_companion_interface_distributions_track_the_current_server_contract() -> None:
    mcp = tomllib.loads((ROOT / "packages" / "fastsim-plugin-mcp" / "pyproject.toml").read_text(encoding="utf-8"))[
        "project"
    ]
    assert mcp["version"] == "0.2.3"
    assert mcp["scripts"] == {"fastsim-mcp": "fastsim_plugin_mcp.cli:main"}
    assert not any(requirement.startswith("fastsim") for requirement in mcp["dependencies"])

    tui = tomllib.loads((ROOT / "packages" / "fastsim-plugin-tui" / "pyproject.toml").read_text(encoding="utf-8"))[
        "project"
    ]
    assert tui["version"] == "0.1.2"
    assert tui["scripts"] == {"fastsim-tui": "fastsim_plugin_tui.cli:main"}
    assert not any(requirement.startswith("fastsim") for requirement in tui["dependencies"])


def test_interactive_debug_distribution_tracks_the_public_application_contract() -> None:
    metadata = tomllib.loads(
        (ROOT / "packages" / "fastsim-plugin-interactive-debug" / "pyproject.toml").read_text(encoding="utf-8")
    )["project"]
    assert metadata["name"] == "fastsim-plugin-interactive-debug"
    assert metadata["version"] == "0.1.3"
    assert metadata["dependencies"] == ["fastsim>=0.1.0a15,<0.2"]
    assert metadata["entry-points"] == {
        "fastsim.components": {
            "fastsim.interactive-debug": "fastsim_plugin_interactive_debug.catalog:component_index",
        },
        "fastsim.plugins": {
            "fastsim.interactive-debug": "fastsim_plugin_interactive_debug.factory:plugin_factory",
        },
    }


@pytest.mark.parametrize("package", RUNTIME_PACKAGES, ids=lambda item: item.distribution)
def test_catalog_digest_and_manifest_runtime_provenance_are_exact(package: RuntimePackage, tmp_path: Path) -> None:
    index_text = package.index_path.read_text(encoding="utf-8")
    assert _manifest_sha256(package) in index_text
    resolver = ResourceResolver(
        trusted_roots=[package.index_path.parent],
        cache_dir=tmp_path / "cache",
        offline=True,
    )
    registry = ComponentRegistry()
    registry.load_index(package.index_path, resolver=resolver, provider=package.distribution)
    manifest = registry.resolve(package.plugin_id, "pybullet").manifest
    runtime = thaw(manifest.semantics)["plugin"]["runtime"]
    assert runtime == {
        "api_version": PLUGIN_API_VERSION,
        "distribution": package.distribution,
        "distribution_version": package.version,
        "entry_point": package.entry_point,
        "value": package.entry_point_value,
    }


@pytest.mark.parametrize("package", RUNTIME_PACKAGES, ids=lambda item: item.distribution)
def test_manifest_v2_compiles_dynamic_bindings_and_discovered_control(package: RuntimePackage, tmp_path: Path) -> None:
    trusted_roots = [package.index_path.parent, tmp_path]
    configuration_index: Path | None = None
    if package.configuration_catalog is not None:
        configuration_index = ROOT / "packages" / package.configuration_catalog
        trusted_roots.append(configuration_index.parent)
    resolver = ResourceResolver(
        trusted_roots=trusted_roots,
        cache_dir=tmp_path / "cache",
        offline=True,
    )
    registry = ComponentRegistry()
    registry.load_index(package.index_path, resolver=resolver, provider=package.distribution)
    if configuration_index is not None:
        registry.load_index(
            configuration_index,
            resolver=resolver,
            provider=configuration_index.parents[3].name,
        )
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": "robot://test-arm",
            "version": "1.0.0",
            "kind": "robot",
            "semantics": {
                "groups": {"arm": ["joint1", "joint2"]},
                "joint_units": {"joint1": "rad", "joint2": "rad"},
                "joints": ["joint1", "joint2"],
                "links": ["base", "tool"],
            },
            "variants": {"*": {}},
        },
        stable=True,
    )
    robot_alias = "robot" if package.configuration_preset is not None else "arm"
    scenario: dict[str, object] = {"scene": {"robots": {robot_alias: {"use": "robot://test-arm"}}}}
    if package.scenario_behavior is not None:
        scenario["behavior"] = package.scenario_behavior
    plugin_authoring: dict[str, object] = {"use": package.plugin_id}
    if package.configuration_preset is not None:
        plugin_config: dict[str, object] = {"preset": package.configuration_preset}
        if package.configuration_params is not None:
            plugin_config["params"] = package.configuration_params
        plugin_authoring["config"] = plugin_config
    compiled = ConfigCompiler(registry, resolver).compile_mapping(
        {
            "schema": "fastsim/2",
            "name": "package-contract",
            "backend": "pybullet",
            "scenario": scenario,
            "control": {"precedence": ["source"]},
            "plugins": {"source": plugin_authoring},
        }
    )
    plugin = thaw(compiled.effective)["plugins"]["source"]
    assert plugin["bindings"] == {robot_alias: f"robots.{robot_alias}"}
    assert plugin["access"]["control"] == {robot_alias: ["arm"]}
    assert plugin["access"]["services"] == list(package.required_services)
    if package.configuration_preset is None:
        assert plugin["access"]["observe"] == [
            "robot.joint_position",
            "robot.joint_velocity",
        ]
        assert plugin["config"] == (package.expected_config or {})
    else:
        assert plugin["access"]["observe"] == ["robot.joint_position"]
        assert plugin["configuration"]["preset"]["identity"] == package.configuration_preset
        assert plugin["config"]


def test_mission_manifest_compiles_inline_navigation_solver(tmp_path: Path) -> None:
    package = RUNTIME_PACKAGES[0]
    resolver = ResourceResolver(
        trusted_roots=[package.index_path.parent, tmp_path],
        cache_dir=tmp_path / "cache",
        offline=True,
    )
    registry = ComponentRegistry()
    registry.load_index(package.index_path, resolver=resolver, provider=package.distribution)
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": "robot://test-mobile",
            "version": "1.0.0",
            "kind": "robot",
            "semantics": {"groups": {"base": ["x", "y", "yaw"]}, "joints": ["x", "y", "yaw"]},
            "variants": {"*": {}},
        },
        stable=True,
    )
    compiled = ConfigCompiler(registry, resolver).compile_mapping(
        {
            "schema": "fastsim/2",
            "name": "mission-navigation-config",
            "backend": "pybullet",
            "scenario": {
                "scene": {"robots": {"mobile": {"use": "robot://test-mobile"}}},
                "behavior": package.scenario_behavior,
            },
            "control": {"precedence": ["mission"]},
            "plugins": {
                "mission": {
                    "use": package.plugin_id,
                    "config": {
                        "solvers": {
                            "navigation": {
                                "backend": "fastsim_navigation",
                                "role": "navigation",
                                "config": {},
                            }
                        }
                    },
                }
            },
        }
    )

    config = thaw(compiled.effective)["plugins"]["mission"]["config"]
    assert config["solvers"]["navigation"] == {
        "backend": "fastsim_navigation",
        "role": "navigation",
        "config": {},
    }


def test_helper_distributions_pin_the_current_fastsim_contract() -> None:
    expected = {
        "fastsim-control-producer-kit": ["fastsim>=0.1.0a15,<0.2"],
        "fastsim-control-source-conformance": ["fastsim>=0.1.0a15,<0.2"],
    }
    for directory, dependencies in expected.items():
        metadata = tomllib.loads((ROOT / "packages" / directory / "pyproject.toml").read_text(encoding="utf-8"))
        assert metadata["project"]["dependencies"] == dependencies


def test_control_package_release_line_is_exact_and_internally_consistent() -> None:
    expected = {
        "fastsim-control-producer-kit": ("0.2.8", ["fastsim>=0.1.0a15,<0.2"]),
        "fastsim-control-source-conformance": ("0.1.8", ["fastsim>=0.1.0a15,<0.2"]),
        "fastsim-plugin-mission": (
            "0.1.15",
            ["fastsim>=0.1.0a21,<0.2", "fastsim-control-producer-kit>=0.2.8,<0.3", "PyYAML>=6.0,<7"],
        ),
        "fastsim-plugin-model": (
            "0.2.9",
            [
                "fastsim>=0.1.0a15,<0.2",
                "fastsim-control-producer-kit>=0.2.7,<0.3",
                "fastsim-control-source-spi>=0.1.0,<0.2",
                "fastsim-model-adapter-spi>=0.1.0,<0.2",
                "fastsim-model-transport-spi>=0.1.0,<0.2",
            ],
        ),
        "fastsim-plugin-teleop": (
            "0.2.8",
            [
                "fastsim>=0.1.0a15,<0.2",
                "fastsim-control-producer-kit>=0.2.7,<0.3",
                "fastsim-control-source-spi>=0.1.0,<0.2",
                "fastsim-teleop-driver-spi>=0.1.0,<0.2",
                "fastsim-teleop-mapping-spi>=0.1.0,<0.2",
            ],
        ),
        "fastsim-model-reference-remote": (
            "0.1.9",
            [
                "fastsim-control-source-spi==0.1.0",
                "fastsim-model-adapter-spi==0.1.0",
                "fastsim-model-transport-spi==0.1.0",
            ],
        ),
        "fastsim-teleop-virtual-reference": (
            "0.1.8",
            [
                "fastsim-control-source-spi==0.1.0",
                "fastsim-teleop-driver-spi==0.1.0",
                "fastsim-teleop-mapping-spi==0.1.0",
            ],
        ),
    }
    for directory, (version, dependencies) in expected.items():
        metadata = tomllib.loads((ROOT / "packages" / directory / "pyproject.toml").read_text(encoding="utf-8"))
        assert metadata["project"]["version"] == version
        assert metadata["project"]["dependencies"] == dependencies


@pytest.mark.parametrize(
    ("directory", "module", "stable", "history"),
    (
        (
            "fastsim-plugin-mission",
            "fastsim_plugin_mission",
            "0.1.15",
            (
                "0.1.2",
                "0.1.3",
                "0.1.4",
                "0.1.5",
                "0.1.6",
                "0.1.7",
                "0.1.8",
                "0.1.9",
                "0.1.10",
                "0.1.11",
                "0.1.12",
                "0.1.13",
                "0.1.14",
            ),
        ),
        (
            "fastsim-plugin-model",
            "fastsim_plugin_model",
            "0.2.9",
            ("0.1.0", "0.2.0", "0.2.1", "0.2.2", "0.2.3", "0.2.4", "0.2.5", "0.2.6", "0.2.7", "0.2.8"),
        ),
        (
            "fastsim-plugin-teleop",
            "fastsim_plugin_teleop",
            "0.2.8",
            ("0.1.0", "0.2.0", "0.2.1", "0.2.2", "0.2.3", "0.2.4", "0.2.5", "0.2.6", "0.2.7"),
        ),
    ),
)
def test_runtime_catalog_preserves_history(
    directory: str,
    module: str,
    stable: str,
    history: tuple[str, ...],
) -> None:
    index = ROOT / "packages" / directory / "src" / module / "catalog" / "index.yaml"
    text = index.read_text(encoding="utf-8")
    assert f"stable: {stable}" in text
    for version in (*history, stable):
        assert f"      {version}:" in text


@pytest.mark.parametrize(
    "package",
    tuple(package for package in RUNTIME_PACKAGES if package.direct_conformance),
    ids=lambda item: item.distribution,
)
def test_minimal_runtime_factory_passes_public_direct_conformance(package: RuntimePackage) -> None:
    spec = InstalledControlSourceSpec(
        plugin_id=package.plugin_id,
        plugin_version=package.version,
        distribution=package.distribution,
        distribution_version=package.version,
        entry_point=package.entry_point,
        entry_point_value=package.entry_point_value,
    )
    binding = make_control_source_binding(spec, manifest_sha256=_manifest_sha256(package))
    report = run_plugin_conformance(package.factory(), binding=binding)
    assert report.passed, report.to_json()
    assert len(report.results) == 17
