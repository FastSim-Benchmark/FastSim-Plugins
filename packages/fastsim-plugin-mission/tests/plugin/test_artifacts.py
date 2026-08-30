from __future__ import annotations

import hashlib
import tomllib
from pathlib import Path

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_plugin_manifest_declares_the_deployment_boundary() -> None:
    manifest = yaml.safe_load(
        (PROJECT_ROOT / "src" / "fastsim_plugin_mission" / "catalog" / "mission.yaml").read_text(encoding="utf-8")
    )

    assert manifest["schema"] == "fastsim-component/2"
    assert manifest["id"] == "plugin://fastsim/mission"
    assert manifest["version"] == "0.1.9"
    assert manifest["semantics"]["plugin"]["role"] == "control_producer"
    runtime = manifest["semantics"]["plugin"]["runtime"]
    assert runtime["distribution"] == "fastsim-plugin-mission"
    assert runtime["entry_point"] == "fastsim.mission"
    assert runtime["value"] == "fastsim_plugin_mission.factory:plugin_factory"
    assert "floor" not in manifest["config_schema"]["properties"]


def test_distribution_publishes_navigation_extra_and_only_core_entry_points() -> None:
    project = tomllib.loads((PROJECT_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert project["project"]["version"] == "0.1.9"
    assert project["project"]["dependencies"] == [
        "fastsim>=0.1.0a19,<0.2",
        "fastsim-control-producer-kit>=0.2.8,<0.3",
        "PyYAML>=6.0,<7",
    ]
    assert project["project"]["optional-dependencies"]["navigation"] == ["fastsim-navigation>=0.1.3,<0.2"]
    assert set(project["project"]["entry-points"]) == {
        "fastsim.components",
        "fastsim.plugins",
    }


def test_catalog_preserves_released_manifests_and_publishes_0_1_9() -> None:
    catalog = PROJECT_ROOT / "src" / "fastsim_plugin_mission" / "catalog"
    legacy_digest = hashlib.sha256((catalog / "mission-0.1.2.yaml").read_bytes()).hexdigest()
    previous_digest = hashlib.sha256((catalog / "mission-0.1.3.yaml").read_bytes()).hexdigest()
    prior_archive_digest = hashlib.sha256((catalog / "mission-0.1.4.yaml").read_bytes()).hexdigest()
    latest_archive_digest = hashlib.sha256((catalog / "mission-0.1.5.yaml").read_bytes()).hexdigest()
    a10_archive_digest = hashlib.sha256((catalog / "mission-0.1.6.yaml").read_bytes()).hexdigest()
    a11_archive_digest = hashlib.sha256((catalog / "mission-0.1.7.yaml").read_bytes()).hexdigest()
    a12_archive_digest = hashlib.sha256((catalog / "mission-0.1.8.yaml").read_bytes()).hexdigest()
    current_digest = hashlib.sha256((catalog / "mission.yaml").read_bytes()).hexdigest()
    assert legacy_digest == "8b09e8b5458ecaa4bd0e3f18a290d3efb229bf34fab12ed1cced2198d355f673"
    assert previous_digest == "c3c895ca1a40c32d1a51dc0f634262254316e3cb77d2a1d40283ee5b8c5f0902"
    assert prior_archive_digest == "82501a10e1ac115954a3e6fc0181ce3d997d3092ac113cb2a0d1c84743cd534b"
    assert latest_archive_digest == "c43f9f58cf21eb9db49cab8ac0775bbc3606684f0e3491f17695f6ae11d164d0"
    assert a10_archive_digest == "d8934d12593db74e84ceeee6753a858b263f908571c2bdc0338cc1ab3362ef00"
    assert a11_archive_digest == "91ea3473190074a361e827b28121e32c0b9150fbcd09b52661675482d94752b0"
    assert a12_archive_digest == "64f6071b7f80f0e4c209532528c1ce8de2b313a8a0f6599c4c0aaa8f77960a9c"
    assert current_digest == "1372d3f490922b41dad27d37d650706d9100635de53ad2c0f89a91487521236d"
    index = (catalog / "index.yaml").read_text(encoding="utf-8")
    assert "stable: 0.1.9" in index
    assert all(
        digest in index
        for digest in (
            legacy_digest,
            previous_digest,
            prior_archive_digest,
            latest_archive_digest,
            a10_archive_digest,
            a11_archive_digest,
            a12_archive_digest,
            current_digest,
        )
    )


def test_legacy_distribution_artifacts_are_absent() -> None:
    for relative_path in (
        "fastsim-plugin.yaml",
        "schemas/config.schema.json",
        "presets/default.yaml",
        "MANIFEST.in",
    ):
        assert not (PROJECT_ROOT / relative_path).exists()
