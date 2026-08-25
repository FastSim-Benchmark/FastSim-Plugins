from __future__ import annotations

from collections.abc import Mapping
from itertools import pairwise
from pathlib import Path

from fastsim.assets import ResourceResolver
from fastsim.config import ComponentRegistry, ConfigCompiler, load_config_file
from fastsim.plan import thaw
from fastsim.plugins import PluginBinding
from fastsim_model_adapter_spi import model_adapter_capability_digest
from fastsim_model_reference_remote import adapter_factory, transport_factory
from fastsim_model_transport_spi import model_transport_capability_digest
from fastsim_plugin_model.config import ModelHostConfig
from fastsim_plugin_teleop.config import parse_config as parse_teleop_config
from fastsim_teleop_virtual_reference import driver_factory, mapping_factory

ROOT = Path(__file__).resolve().parents[1]

_CATALOGS = (
    "fastsim-plugin-model/src/fastsim_plugin_model/catalog/index.yaml",
    "fastsim-model-reference-remote/src/fastsim_model_reference_remote/catalog/index.yaml",
    "fastsim-plugin-teleop/src/fastsim_plugin_teleop/catalog/index.yaml",
    "fastsim-teleop-virtual-reference/src/fastsim_teleop_virtual_reference/catalog/index.yaml",
)


def _catalog(relative: str) -> Path:
    return ROOT / "packages" / relative


def _compiler(tmp_path: Path) -> ConfigCompiler:
    indexes = tuple(_catalog(relative) for relative in _CATALOGS)
    resolver = ResourceResolver(
        trusted_roots=[*(index.parent for index in indexes), tmp_path],
        cache_dir=tmp_path / "cache",
        offline=True,
    )
    registry = ComponentRegistry()
    for index in indexes:
        registry.load_index(index, resolver=resolver, provider=index.parents[3].name)
    joints = [f"joint_{index}" for index in range(13)]
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": "robot://test/droid",
            "version": "1.0.0",
            "kind": "robot",
            "semantics": {
                "groups": {"arm": joints[:7], "gripper": joints[7:]},
                "joint_units": {joint: "rad" for joint in joints},
                "joints": joints,
                "links": ["base", "tool"],
            },
            "variants": {"*": {}},
        },
        stable=True,
    )
    return ConfigCompiler(registry, resolver)


def _run(plugin: str, preset: str, *, params: dict[str, object] | None = None) -> dict[str, object]:
    config: dict[str, object] = {"preset": preset}
    if params is not None:
        config["params"] = params
    return {
        "schema": "fastsim/2",
        "name": f"reference-{plugin}",
        "backend": "isaaclab",
        "scenario": {"scene": {"robots": {"robot": {"use": "robot://test/droid"}}}},
        "plugins": {plugin: {"use": f"plugin://fastsim/{plugin}", "config": config}},
    }


def _plain(value: object) -> object:
    if isinstance(value, Mapping):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_plain(item) for item in value]
    return value


def test_model_reference_preset_compiles_to_exact_runtime_locks(tmp_path: Path) -> None:
    compiler = _compiler(tmp_path)
    compiled = compiler.compile_mapping(
        _run(
            "model",
            "model-preset://fastsim/reference-droid",
            params={"endpoint": "tcp://127.0.0.1:9444", "max_requests": 2},
        )
    )
    plugin = thaw(compiled.execution_plan.plugins)["model"]
    binding = PluginBinding.from_plan(compiled.execution_plan, "model")
    config = ModelHostConfig.from_mapping(binding.config)

    assert plugin["requirements"]["observation_channels"] == ["robot.joint_position"]
    assert plugin["bindings"] == {"robot": "robots.robot"}
    assert plugin["access"]["control"] == {"robot": ["arm", "gripper"]}
    assert config.transport.config["endpoint"] == "tcp://127.0.0.1:9444"
    assert config.policy.config["joint_indices"] == (0, 1, 2, 3, 4, 5, 6)
    assert config.scheduling.trigger_after_applied_frames == 20
    assert config.scheduling.horizon_frames == 40
    assert config.scheduling.max_requests == 2
    assert not hasattr(binding, "configuration")

    adapter = adapter_factory().descriptor
    transport = transport_factory().descriptor
    assert config.policy.capability_digest == model_adapter_capability_digest(adapter)
    assert config.transport.capability_digest == model_transport_capability_digest(transport)
    assert compiler.verify_lock(compiled.write_lock(tmp_path / "model.lock.yaml")).valid


def test_teleop_reference_preset_compiles_full_fake_device_safety_script(tmp_path: Path) -> None:
    compiler = _compiler(tmp_path)
    compiled = compiler.compile_mapping(_run("teleop", "teleop-preset://fastsim/reference-droid"))
    plugin = thaw(compiled.execution_plan.plugins)["teleop"]
    binding = PluginBinding.from_plan(compiled.execution_plan, "teleop")
    config = parse_teleop_config(binding.config)

    assert plugin["requirements"]["observation_channels"] == ["robot.joint_position"]
    assert plugin["bindings"] == {"robot": "robots.robot"}
    assert config.observation_channels == ("robot.joint_position",)
    assert config.mapping.config["joint_indices"] == (0, 1, 2, 3, 4, 5, 6)
    frames = config.device.config["frames"]
    assert isinstance(frames, tuple) and len(frames) == 19
    assert any(frame["connected"] is False for frame in frames)  # type: ignore[index]
    assert any(
        current["connection_epoch"] == previous["connection_epoch"]  # type: ignore[index]
        and current["sequence"] < previous["sequence"]  # type: ignore[index]
        for previous, current in pairwise(frames)
    )
    assert max(float(frame["delay_s"]) for frame in frames) > config.watchdog_s  # type: ignore[index]

    driver = driver_factory().descriptor
    mapping = mapping_factory().descriptor
    assert config.device.capability_digest == driver.computed_capability_digest
    assert config.mapping.capability_digest == mapping.computed_capability_digest
    assert compiler.verify_lock(compiled.write_lock(tmp_path / "teleop.lock.yaml")).valid


def test_reference_catalog_config_schemas_equal_the_runtime_descriptors() -> None:
    cases = (
        (
            _catalog("fastsim-model-reference-remote/src/fastsim_model_reference_remote/catalog/adapter.yaml"),
            adapter_factory().descriptor.config_schema,
        ),
        (
            _catalog("fastsim-model-reference-remote/src/fastsim_model_reference_remote/catalog/transport.yaml"),
            transport_factory().descriptor.config_schema,
        ),
        (
            _catalog("fastsim-teleop-virtual-reference/src/fastsim_teleop_virtual_reference/catalog/driver.yaml"),
            driver_factory().descriptor.config_schema,
        ),
        (
            _catalog("fastsim-teleop-virtual-reference/src/fastsim_teleop_virtual_reference/catalog/mapping.yaml"),
            mapping_factory().descriptor.config_schema,
        ),
    )
    for manifest_path, descriptor_schema in cases:
        manifest = load_config_file(manifest_path).data
        assert _plain(manifest["config_schema"]) == _plain(descriptor_schema)


def test_reference_presets_materialize_to_explicit_beginner_editable_config(tmp_path: Path) -> None:
    compiler = _compiler(tmp_path)
    for plugin, preset, params in (
        ("model", "model-preset://fastsim/reference-droid", {"endpoint": "tcp://127.0.0.1:9555"}),
        ("teleop", "teleop-preset://fastsim/reference-droid", None),
    ):
        materialized = compiler.materialize_mapping(_run(plugin, preset, params=params))
        plugin_config = materialized["plugins"][plugin]["config"]  # type: ignore[index]
        assert "preset" not in plugin_config
        assert "params" not in plugin_config
        expected = {"policy", "transport"} if plugin == "model" else {"device", "mapping"}
        assert expected <= set(plugin_config)
        for component_name in expected:
            assert set(plugin_config[component_name]) == {"use", "config"}
