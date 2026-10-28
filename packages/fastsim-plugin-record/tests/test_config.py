from __future__ import annotations

import hashlib
from pathlib import Path

import pytest
from fastsim.assets import ResourceResolver
from fastsim.config import ComponentRegistry, ConfigCompileError, ConfigCompiler
from fastsim.config.codecs import load_config_file
from fastsim.config.registry import ComponentManifest
from fastsim.plan import thaw

from fastsim_plugin_record.catalog import component_index
from fastsim_plugin_record.config import RecordConfig, RecordConfigurationError
from fastsim_plugin_record.model import LaneName, OverloadPolicy


def defaults() -> dict[str, object]:
    return {
        "integrity": "structural",
        "output": {"name": "auto"},
        "streams": {
            "lifecycle": True,
            "events": True,
            "control": True,
            "observations": {"mode": "all_numeric", "include": {}},
            "cameras": {},
            "render_state": {"enabled": False, "rate_hz": 30.0},
        },
        "queues": {
            "critical": {"max_items": 4096, "max_bytes": 67_108_864, "overload": "fail_run"},
            "numeric": {"max_items": 2048, "max_bytes": 268_435_456, "overload": "fail_run"},
            "media": {"max_items": 64, "max_bytes": 536_870_912, "overload": "fail_run"},
        },
        "batching": {"max_items": 256, "max_bytes": 16_777_216, "max_sim_duration_s": 1.0},
        "finalize": {"requested_timeout_s": 60, "preserve_incomplete": True, "postprocessors": {}},
    }


def test_frozen_manifest_defaults_project_to_runtime_config() -> None:
    config = RecordConfig.from_mapping(defaults())
    assert config.output_name == "auto"
    assert config.integrity == "structural"
    assert config.streams.observation_mode == "all_numeric"
    assert config.queues[LaneName.CRITICAL].overload is OverloadPolicy.FAIL_RUN
    assert config.finalize.requested_timeout_s == 60.0
    assert config.streams.render_state.enabled is False
    assert config.streams.render_state.rate_hz == 30.0
    assert config.streams.geometry.enabled is False
    assert config.streams.geometry.rate_hz == 30.0


@pytest.mark.parametrize("rate_hz", [True, 0, -1, 240.1, float("nan"), "30"])
def test_render_state_rate_has_a_finite_240_hz_hard_cap(rate_hz: object) -> None:
    value = defaults()
    streams = value["streams"]
    assert isinstance(streams, dict)
    streams["render_state"] = {"enabled": True, "rate_hz": rate_hz}

    with pytest.raises(RecordConfigurationError, match=r"render_state\.rate_hz"):
        RecordConfig.from_mapping(value)


def test_camera_encoding_defaults_to_jpeg_quality_92_and_png_rejects_quality() -> None:
    value = defaults()
    streams = value["streams"]
    assert isinstance(streams, dict)
    camera = {
        "rgb": "sensors.overview.camera.rgb",
        "intrinsics": "sensors.overview.camera.intrinsics",
        "translation": "sensors.overview.camera.extrinsics.translation",
        "quaternion_xyzw": "sensors.overview.camera.extrinsics.quaternion_xyzw",
        "required": True,
        "every_n_samples": 1,
    }
    streams["cameras"] = {"overview": camera}
    config = RecordConfig.from_mapping(value)
    assert config.streams.cameras["overview"].encoding == "jpeg"
    assert config.streams.cameras["overview"].quality == 92

    camera["encoding"] = "png"
    camera["quality"] = 92
    with pytest.raises(RecordConfigurationError, match="valid only for jpeg"):
        RecordConfig.from_mapping(value)


@pytest.mark.parametrize(("encoding", "quality"), [("webp", None), ("jpeg", 0), ("jpeg", 101)])
def test_camera_encoding_rejects_unknown_codec_or_invalid_quality(encoding: str, quality: int | None) -> None:
    value = defaults()
    streams = value["streams"]
    assert isinstance(streams, dict)
    camera: dict[str, object] = {
        "rgb": "sensors.overview.camera.rgb",
        "intrinsics": "sensors.overview.camera.intrinsics",
        "translation": "sensors.overview.camera.extrinsics.translation",
        "quaternion_xyzw": "sensors.overview.camera.extrinsics.quaternion_xyzw",
        "required": True,
        "every_n_samples": 1,
        "encoding": encoding,
    }
    if quality is not None:
        camera["quality"] = quality
    streams["cameras"] = {"overview": camera}
    with pytest.raises(RecordConfigurationError):
        RecordConfig.from_mapping(value)


def test_runtime_config_rejects_unknown_or_missing_fields() -> None:
    value = defaults()
    value["unknown"] = True
    with pytest.raises(RecordConfigurationError, match="invalid fields"):
        RecordConfig.from_mapping(value)


@pytest.mark.parametrize("integrity", ["structural", "fast", "strong"])
def test_integrity_profiles_are_explicit_and_structural_is_default(integrity: str) -> None:
    value = defaults()
    value["integrity"] = integrity
    assert RecordConfig.from_mapping(value).integrity == integrity

    value.pop("integrity")
    assert RecordConfig.from_mapping(value).integrity == "structural"


def test_unknown_integrity_profile_is_rejected() -> None:
    value = defaults()
    value["integrity"] = "maximum-security"
    with pytest.raises(RecordConfigurationError, match="structural, fast, or strong"):
        RecordConfig.from_mapping(value)


def test_lossy_numeric_queue_is_rejected_for_all_numeric_required_demand() -> None:
    value = defaults()
    queues = value["queues"]
    assert isinstance(queues, dict)
    numeric = queues["numeric"]
    assert isinstance(numeric, dict)
    numeric["overload"] = "drop_oldest"
    with pytest.raises(RecordConfigurationError, match="required streams"):
        RecordConfig.from_mapping(value)


def test_lossy_optional_explicit_numeric_and_camera_streams_are_valid() -> None:
    value = defaults()
    streams = value["streams"]
    assert isinstance(streams, dict)
    streams["observations"] = {
        "mode": "explicit",
        "include": {"joints": {"channel": "robot.joints", "required": False, "every_n_samples": 1}},
    }
    streams["cameras"] = {
        "overview": {
            "rgb": "sensors.overview.camera.rgb",
            "intrinsics": "sensors.overview.camera.intrinsics",
            "translation": "sensors.overview.camera.extrinsics.translation",
            "quaternion_xyzw": "sensors.overview.camera.extrinsics.quaternion_xyzw",
            "required": False,
            "every_n_samples": 1,
        }
    }
    queues = value["queues"]
    assert isinstance(queues, dict)
    for name in ("numeric", "media"):
        queue = queues[name]
        assert isinstance(queue, dict)
        queue["overload"] = "drop_newest"
    config = RecordConfig.from_mapping(value)
    assert config.queues[LaneName.NUMERIC].overload is OverloadPolicy.DROP_NEWEST


def test_catalog_index_digest_matches_record_manifest() -> None:
    index_path = component_index()
    manifest_path = index_path.with_name("record.yaml")
    previous_manifest_0311_path = index_path.with_name("record-0.3.11.yaml")
    previous_release_manifest_path = index_path.with_name("record-0.3.10.yaml")
    previous_current_manifest_path = index_path.with_name("record-0.3.9.yaml")
    latest_stable_manifest_path = index_path.with_name("record-0.3.6.yaml")
    previous_stable_manifest_path = index_path.with_name("record-0.3.5.yaml")
    a14_archive_manifest_path = index_path.with_name("record-0.3.4.yaml")
    a13_archive_manifest_path = index_path.with_name("record-0.3.3.yaml")
    a12_archive_manifest_path = index_path.with_name("record-0.3.2.yaml")
    a11_archive_manifest_path = index_path.with_name("record-0.3.1.yaml")
    a10_archive_manifest_path = index_path.with_name("record-0.3.0.yaml")
    latest_archive_manifest_path = index_path.with_name("record-0.2.3.yaml")
    previous_archive_manifest_path = index_path.with_name("record-0.2.2.yaml")
    previous_manifest_path = index_path.with_name("record-0.2.1.yaml")
    earlier_manifest_path = index_path.with_name("record-0.2.0.yaml")
    legacy_manifest_path = index_path.with_name("record-0.1.0.yaml")
    digest = hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    previous_digest_0311 = hashlib.sha256(previous_manifest_0311_path.read_bytes()).hexdigest()
    previous_release_digest = hashlib.sha256(previous_release_manifest_path.read_bytes()).hexdigest()
    previous_current_digest = hashlib.sha256(previous_current_manifest_path.read_bytes()).hexdigest()
    latest_stable_digest = hashlib.sha256(latest_stable_manifest_path.read_bytes()).hexdigest()
    previous_stable_digest = hashlib.sha256(previous_stable_manifest_path.read_bytes()).hexdigest()
    a14_archive_digest = hashlib.sha256(a14_archive_manifest_path.read_bytes()).hexdigest()
    a13_archive_digest = hashlib.sha256(a13_archive_manifest_path.read_bytes()).hexdigest()
    a12_archive_digest = hashlib.sha256(a12_archive_manifest_path.read_bytes()).hexdigest()
    a11_archive_digest = hashlib.sha256(a11_archive_manifest_path.read_bytes()).hexdigest()
    a10_archive_digest = hashlib.sha256(a10_archive_manifest_path.read_bytes()).hexdigest()
    latest_archive_digest = hashlib.sha256(latest_archive_manifest_path.read_bytes()).hexdigest()
    previous_archive_digest = hashlib.sha256(previous_archive_manifest_path.read_bytes()).hexdigest()
    previous_digest = hashlib.sha256(previous_manifest_path.read_bytes()).hexdigest()
    earlier_digest = hashlib.sha256(earlier_manifest_path.read_bytes()).hexdigest()
    legacy_digest = hashlib.sha256(legacy_manifest_path.read_bytes()).hexdigest()
    assert digest == "6a966dd41f26f2a05c77cb5c75990cd6023d475d9f683d8441596f7cfc2fd958"
    archived_0312 = manifest_path.with_name("record-0.3.12.yaml")
    assert hashlib.sha256(archived_0312.read_bytes()).hexdigest() == "f4f478e2e9955c9aa310f058719ec711c4c5ca0a591c8aae2cb58156c2478b45"
    assert previous_digest_0311 == "1528a52ea7d00af88cbb65c147ccb8e4253ef3637241035365c507e35e1ad7cc"
    assert previous_release_digest == "fe89eb97c791936906dd7f760ee8b0c6ddb703451794c357f216ba9dcf19ee9c"
    assert previous_current_digest == "4f4269b17d9822409dcec08a01c74567d7eb65dae7e23b4381617169c5babab7"
    assert latest_stable_digest == "00864b971aab1b58868f494b6bb74500daf2de3ca9342088a3b756adeb3149f0"
    assert previous_stable_digest == "70a0b533fd9539ba87986ec0aba8e1c165196eac3b094ac0fdc611c10d2b0d30"
    assert a14_archive_digest == "ab7ad9d11222b006d118e6f8e531c4dce197eef57eec432067df29cee69d8bf2"
    assert a13_archive_digest == "542ee1236cd6310653ce612415713b96901252d3534b2fd981447e6475853ea1"
    assert a12_archive_digest == "3003a04101f7939d65c0ad23ee98170f9142279c3393dcaa79575d7419f13a0f"
    assert a11_archive_digest == "f45db3018b1be5e2aff0bac4a8a35028622ecdd6b167bc2973f5e38d7bddddca"
    assert a10_archive_digest == "4b26942e3c7710584d19e9132ec2d9eb4d98574a3326d0d4e62e54e281080eb6"
    assert latest_archive_digest == "4acd1f606527f6636436221810846f77dba609cc95b5459660edd0ad49d04725"
    assert previous_archive_digest == "6d51ea53fafd8aa729ae36cf264769f48e5436bf73d5d42920e4841421f4d2a7"
    assert previous_digest == "ae7a54787f7174e59e62c6c4aeea7143ca2e2ea1db01d965863198c71f5023f7"
    assert earlier_digest == "9ec82b6987f4197b7f1c7b5d78ab87c1915578211bfbaf3311e1d9cbb8cd0ec9"
    assert legacy_digest == "d1e8bfc4fb876e5c3283bb8584e52b5d222371bbc1718b9f162dd58acc4367d9"
    index_text = index_path.read_text(encoding="utf-8")
    assert "plugin://fastsim/record" in index_text
    assert digest in index_text
    assert previous_digest_0311 in index_text
    assert previous_release_digest in index_text
    assert previous_current_digest in index_text
    assert latest_stable_digest in index_text
    assert previous_stable_digest in index_text
    assert a14_archive_digest in index_text
    assert a13_archive_digest in index_text
    assert a12_archive_digest in index_text
    assert a11_archive_digest in index_text
    assert a10_archive_digest in index_text
    assert latest_archive_digest in index_text
    assert previous_archive_digest in index_text
    assert previous_digest in index_text
    assert earlier_digest in index_text
    assert legacy_digest in index_text
    assert "stable: 0.3.26" in index_text
    assert "record-0.1.0.yaml" in index_text
    assert "record-0.2.0.yaml" in index_text
    assert "record-0.2.1.yaml" in index_text
    assert "record-0.2.2.yaml" in index_text
    assert "record-0.2.3.yaml" in index_text
    assert "record-0.3.0.yaml" in index_text
    assert "record-0.3.1.yaml" in index_text
    assert "record-0.3.2.yaml" in index_text
    assert "record-0.3.3.yaml" in index_text
    assert "record-0.3.4.yaml" in index_text
    assert "record-0.3.5.yaml" in index_text
    assert "record-0.3.6.yaml" in index_text
    assert "record-0.3.7.yaml" in index_text
    assert "record-0.3.8.yaml" in index_text
    assert "record-0.3.9.yaml" in index_text
    assert "record-0.3.11.yaml" in index_text
    assert "record-0.3.10.yaml" in index_text


def test_catalog_is_exact_data_consumer_with_frozen_service_set() -> None:
    manifest_path = component_index().with_name("record.yaml").resolve()
    text = manifest_path.read_text(encoding="utf-8")
    assert "role: data_consumer" in text
    for service in ("control.audit", "event.subscribe", "run.lifecycle", "run.manifest", "run.output"):
        assert f"- {service}" in text
    assert all(name in text for name in ("fluid.audit", "media", "observations"))
    parsed = load_config_file(manifest_path)
    manifest = ComponentManifest.from_mapping(
        parsed.data,
        source=manifest_path.as_uri(),
        provider="fastsim-plugin-record",
    )
    plugin = manifest.semantics["plugin"]
    assert plugin["recording_sources"] == (
        "control.audit",
        "event.subscribe",
        "fluid.audit",
        "media",
        "observations",
        "run.lifecycle",
        {
            "service": "render.state.capture",
            "when": {
                "any": (
                    {"equals": True, "path": "streams.geometry.enabled"},
                    {"equals": True, "path": "streams.render_state.enabled"},
                )
            },
        },
    )
    assert {"service": "scene.geometry", "when": {"equals": True, "path": "streams.geometry.enabled"}} in plugin[
        "services"
    ]["required"]


@pytest.mark.parametrize(
    "config",
    [
        {"streams": {"lifecycle": False}},
        {"streams": {"events": False}},
        {"streams": {"control": False}},
        {"finalize": {"preserve_incomplete": False}},
        {"finalize": {"postprocessors": {"upload": {"kind": "upload"}}}},
    ],
)
def test_catalog_rejects_options_that_prepare_cannot_honor(tmp_path: Path, config: dict[str, object]) -> None:
    index = component_index().resolve()
    resolver = ResourceResolver(
        trusted_roots=(index.parent, tmp_path),
        cache_dir=tmp_path / "cache",
        offline=True,
    )
    registry = ComponentRegistry()
    registry.load_index(index, resolver=resolver, provider="fastsim-plugin-record")

    with pytest.raises(ConfigCompileError):
        ConfigCompiler(registry, resolver).compile_mapping(
            {
                "schema": "fastsim/2",
                "name": "record-schema-rejection",
                "backend": "mujoco",
                "scenario": {"scene": {}},
                "plugins": {
                    "record": {
                        "use": "plugin://fastsim/record",
                        "config": config,
                    }
                },
            }
        )


def test_catalog_compiles_as_the_explicit_ordered_capture_owner(tmp_path: Path) -> None:
    index = component_index().resolve()
    cache = tmp_path.joinpath("cache")
    resolver = ResourceResolver(
        trusted_roots=(index.parent, tmp_path),
        cache_dir=cache,
        offline=True,
    )
    registry = ComponentRegistry()
    registry.load_index(index, resolver=resolver, provider="fastsim-plugin-record")
    registry.register(
        {
            "schema": "fastsim-component/1",
            "id": "sensor://example/overview",
            "version": "1.0.0",
            "kind": "sensor",
            "semantics": {
                "channels": {
                    "camera.extrinsics.quaternion_xyzw": {
                        "dtype": "float64",
                        "frame": "world",
                        "schema": "sensor.camera.extrinsics-quaternion-xyzw@1",
                        "shape": [4],
                        "unit": "1",
                    },
                    "camera.extrinsics.translation": {
                        "dtype": "float64",
                        "frame": "world",
                        "schema": "sensor.camera.extrinsics-translation@1",
                        "shape": [3],
                        "unit": "m",
                    },
                    "camera.intrinsics": {
                        "dtype": "float64",
                        "frame": "sensor",
                        "schema": "sensor.camera.intrinsics@1",
                        "shape": [3, 3],
                        "unit": "pixel",
                    },
                    "camera.rgb": {
                        "dtype": "uint8",
                        "frame": "sensor",
                        "media": True,
                        "schema": "sensor.camera.rgb@1",
                        "shape": [2, 3, 3],
                        "unit": "pixel",
                    },
                }
            },
            "variants": {"*": {}},
        },
        stable=True,
    )
    compiled = ConfigCompiler(registry, resolver).compile_mapping(
        {
            "schema": "fastsim/2",
            "name": "record-capture-owner",
            "backend": "mujoco",
            "scenario": {"scene": {"sensors": {"overview": {"use": "sensor://example/overview"}}}},
            "plugins": {
                "record": {
                    "use": "plugin://fastsim/record",
                    "config": {
                        "streams": {
                            "observations": {"mode": "none"},
                            "cameras": {
                                "overview": {
                                    "rgb": "sensors.overview.camera.rgb",
                                    "intrinsics": "sensors.overview.camera.intrinsics",
                                    "translation": "sensors.overview.camera.extrinsics.translation",
                                    "quaternion_xyzw": "sensors.overview.camera.extrinsics.quaternion_xyzw",
                                    "required": True,
                                    "every_n_samples": 1,
                                }
                            },
                        }
                    },
                }
            },
        }
    )
    record = thaw(compiled.execution_plan.plugins)["record"]
    assert record["requirements"]["recording_sources"] == [
        "control.audit",
        "event.subscribe",
        "observations",
        "run.lifecycle",
    ]
    without_observations = ConfigCompiler(registry, resolver).compile_mapping(
        {
            "schema": "fastsim/2",
            "name": "record-capture-owner-without-observations",
            "backend": "mujoco",
            "scenario": {"scene": {"sensors": {"overview": {"use": "sensor://example/overview"}}}},
            "plugins": {
                "record": {
                    "use": "plugin://fastsim/record",
                    "config": {
                        "streams": {
                            "observations": {"mode": "none"},
                            "cameras": {},
                            "render_state": {"enabled": True},
                        }
                    },
                }
            },
        }
    )
    record_without_observations = thaw(without_observations.execution_plan.plugins)["record"]
    assert record_without_observations["requirements"]["recording_sources"] == [
        "control.audit",
        "event.subscribe",
        "render.state.capture",
        "run.lifecycle",
    ]
    assert "render.state.capture" in record_without_observations["requirements"]["services"]

    with_geometry = ConfigCompiler(registry, resolver).compile_mapping(
        {
            "schema": "fastsim/2",
            "name": "record-capture-owner-with-geometry",
            "backend": "mujoco",
            "scenario": {"scene": {}},
            "plugins": {
                "record": {
                    "use": "plugin://fastsim/record",
                    "config": {
                        "streams": {
                            "observations": {"mode": "none"},
                            "geometry": {"enabled": True},
                        }
                    },
                }
            },
        }
    )
    geometry_record = thaw(with_geometry.execution_plan.plugins)["record"]
    assert "scene.geometry" in geometry_record["requirements"]["services"]
    assert "render.state.capture" in geometry_record["requirements"]["services"]
    assert "render.state.capture" in geometry_record["requirements"]["recording_sources"]
