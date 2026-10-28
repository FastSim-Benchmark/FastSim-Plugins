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
    assert manifest["version"] == "0.1.33"
    assert manifest["semantics"]["plugin"]["role"] == "control_producer"
    runtime = manifest["semantics"]["plugin"]["runtime"]
    assert runtime["distribution"] == "fastsim-plugin-mission"
    assert runtime["distribution_version"] == "0.1.33"
    assert runtime["entry_point"] == "fastsim.mission"
    assert runtime["value"] == "fastsim_plugin_mission.factory:plugin_factory"
    assert "floor" not in manifest["config_schema"]["properties"]
    schema = manifest["config_schema"]["properties"]
    assert "robots" in schema
    solver = schema["solvers"]["additionalProperties"]
    assert set(solver["properties"]) == {"robot", "solver", "motion"}
    assert solver["additionalProperties"] is False
    assert manifest["semantics"]["plugin"]["services"]["optional"] == [
        "checkpoint",
        "scene.query",
        "observations",
        "fluid.emitters",
        {"service": "planning.capture", "when": {"path": "world_capture.enabled", "equals": True}},
        "scene.command",
        "visualization",
    ]


def test_distribution_publishes_navigation_extra_and_configured_evaluation_adapter() -> None:
    project = tomllib.loads((PROJECT_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert project["project"]["version"] == "0.1.33"
    assert project["project"]["dependencies"] == [
        "fastsim>=0.1.0a44,<0.2",
        "fastsim-control-producer-kit>=0.2.8,<0.3",
        "PyYAML>=6.0,<7",
        "packaging>=24",
    ]
    assert project["project"]["optional-dependencies"]["navigation"] == [
        "fastsim-navigation>=0.1.7",
        "ruckig>=0.15.3,<0.16",
    ]
    assert set(project["project"]["entry-points"]) == {
        "fastsim.components",
        "fastsim.plugins",
        "fastsim.model_adapters",
    }
    assert project["project"]["entry-points"]["fastsim.model_adapters"] == {
        "model-adapter://fastsim/configured-sdk": "fastsim_plugin_mission.evaluation.sdk_adapter:adapter_factory"
    }


def test_catalog_preserves_released_manifests_and_publishes_0_1_33() -> None:
    catalog = PROJECT_ROOT / "src" / "fastsim_plugin_mission" / "catalog"
    legacy_digest = hashlib.sha256((catalog / "mission-0.1.2.yaml").read_bytes()).hexdigest()
    previous_digest = hashlib.sha256((catalog / "mission-0.1.3.yaml").read_bytes()).hexdigest()
    prior_archive_digest = hashlib.sha256((catalog / "mission-0.1.4.yaml").read_bytes()).hexdigest()
    latest_archive_digest = hashlib.sha256((catalog / "mission-0.1.5.yaml").read_bytes()).hexdigest()
    a10_archive_digest = hashlib.sha256((catalog / "mission-0.1.6.yaml").read_bytes()).hexdigest()
    a11_archive_digest = hashlib.sha256((catalog / "mission-0.1.7.yaml").read_bytes()).hexdigest()
    a12_archive_digest = hashlib.sha256((catalog / "mission-0.1.8.yaml").read_bytes()).hexdigest()
    a13_archive_digest = hashlib.sha256((catalog / "mission-0.1.9.yaml").read_bytes()).hexdigest()
    a14_archive_digest = hashlib.sha256((catalog / "mission-0.1.10.yaml").read_bytes()).hexdigest()
    a15_archive_digest = hashlib.sha256((catalog / "mission-0.1.11.yaml").read_bytes()).hexdigest()
    a16_archive_digest = hashlib.sha256((catalog / "mission-0.1.12.yaml").read_bytes()).hexdigest()
    a17_archive_digest = hashlib.sha256((catalog / "mission-0.1.13.yaml").read_bytes()).hexdigest()
    a18_archive_digest = hashlib.sha256((catalog / "mission-0.1.14.yaml").read_bytes()).hexdigest()
    a19_archive_digest = hashlib.sha256((catalog / "mission-0.1.15.yaml").read_bytes()).hexdigest()
    a20_archive_digest = hashlib.sha256((catalog / "mission-0.1.16.yaml").read_bytes()).hexdigest()
    previous_current = hashlib.sha256((catalog / "mission-0.1.17.yaml").read_bytes()).hexdigest()
    assert previous_current == "89c4c8c16d099b0ffeb004f70cf966bdf6df0cb0f4c6c1e3de89cea91632ce3f"
    current_digest = hashlib.sha256((catalog / "mission.yaml").read_bytes()).hexdigest()
    assert legacy_digest == "8b09e8b5458ecaa4bd0e3f18a290d3efb229bf34fab12ed1cced2198d355f673"
    assert previous_digest == "c3c895ca1a40c32d1a51dc0f634262254316e3cb77d2a1d40283ee5b8c5f0902"
    assert prior_archive_digest == "82501a10e1ac115954a3e6fc0181ce3d997d3092ac113cb2a0d1c84743cd534b"
    assert latest_archive_digest == "c43f9f58cf21eb9db49cab8ac0775bbc3606684f0e3491f17695f6ae11d164d0"
    assert a10_archive_digest == "d8934d12593db74e84ceeee6753a858b263f908571c2bdc0338cc1ab3362ef00"
    assert a11_archive_digest == "91ea3473190074a361e827b28121e32c0b9150fbcd09b52661675482d94752b0"
    assert a12_archive_digest == "64f6071b7f80f0e4c209532528c1ce8de2b313a8a0f6599c4c0aaa8f77960a9c"
    assert a13_archive_digest == "933fd613304feafcbc7dd28dc1001627b2453c5100a8df5b4ffc7ea600531c45"
    assert a14_archive_digest == "dc403664ee5bb33eb5947240e37de4118e93a173d3cc355d2fc5d49ae2f98d6d"
    assert a15_archive_digest == "cebfea7e33ae13c60f72b4bfe5fc118bf35e0065c6c7420fd2ad6f804e5b3eff"
    assert a16_archive_digest == "b8ea589c2cd17388eef37064e798cab4461e4f60471e1edfcd2e816b182a0d8a"
    assert a17_archive_digest == "a1d076dbddff0db1411acdade194e4758e2a78fd6f9ec6673985b937282f319c"
    assert a18_archive_digest == "0383f2e57c38914ae977685e551dc3a95e4fd7c7321342fdf62efa6c9039b8b3"
    assert a19_archive_digest == "2488a7cb0f69e3a204d95308a44a680e1732fbd4b09773691f529037b4b45c27"
    assert a20_archive_digest == "68b6127a06ddbcb4aeaf98074bf70a8804705c9371e3f89e1d785ddcabd62b97"
    assert hashlib.sha256((catalog / "mission-0.1.21.yaml").read_bytes()).hexdigest() == (
        "46ad3a4a1c319c7aec3d12b4e45a393a132ccae39a1d1fe3320ba469a7fc147b"
    )
    index = yaml.safe_load((catalog / "index.yaml").read_text(encoding="utf-8"))
    component = index["components"]["plugin://fastsim/mission"]
    releases = component["releases"]
    assert component["stable"] == "0.1.33"
    assert releases["0.1.9"] == {
        "manifest": "mission-0.1.9.yaml",
        "sha256": a13_archive_digest,
    }
    assert releases["0.1.10"] == {
        "manifest": "mission-0.1.10.yaml",
        "sha256": a14_archive_digest,
    }
    assert releases["0.1.11"] == {
        "manifest": "mission-0.1.11.yaml",
        "sha256": a15_archive_digest,
    }
    assert releases["0.1.12"] == {
        "manifest": "mission-0.1.12.yaml",
        "sha256": a16_archive_digest,
    }
    assert releases["0.1.13"] == {
        "manifest": "mission-0.1.13.yaml",
        "sha256": a17_archive_digest,
    }
    assert releases["0.1.14"] == {
        "manifest": "mission-0.1.14.yaml",
        "sha256": a18_archive_digest,
    }
    assert releases["0.1.15"] == {
        "manifest": "mission-0.1.15.yaml",
        "sha256": a19_archive_digest,
    }
    assert releases["0.1.16"] == {
        "manifest": "mission-0.1.16.yaml",
        "sha256": a20_archive_digest,
    }
    assert releases["0.1.20"] == {
        "manifest": "mission-0.1.20.yaml",
        "sha256": "1cc513184108a119656902b59d7fc1a9e496d42569bfa3e30b2a70e4ce7eb44f",
    }
    assert releases["0.1.23"] == {
        "manifest": "mission-0.1.23.yaml",
        "sha256": "854dd45e4e6e6af7341be8e26ac40b17d6211874baba079e1cf56214673c519a",
    }
    assert releases["0.1.24"] == {
        "manifest": "mission-0.1.24.yaml",
        "sha256": "ca7afd13778a86f3f32d80eaeb78b491167f3f859a704e9f4ac5ce564d35c1d5",
    }
    assert hashlib.sha256((catalog / "mission-0.1.24.yaml").read_bytes()).hexdigest() == releases["0.1.24"]["sha256"]
    assert releases["0.1.25"] == {
        "manifest": "mission-0.1.25.yaml",
        "sha256": "09dcd2b0cf620d8c9e6fd6850b75c71a22f5e7250c82516987ccd8f3a58da976",
    }
    assert releases["0.1.26"] == {
        "manifest": "mission-0.1.26.yaml",
        "sha256": "a62267f32f244425c9c2988d2788bbbb1c7399131b25c72b0622b723d292d0b5",
    }
    assert releases["0.1.28"] == {
        "manifest": "mission-0.1.28.yaml",
        "sha256": "4bb5e4b7b079deb1103636bd8bf6eec1a81afa9d19afa3cd2f4b363b3d26eecf",
    }
    assert hashlib.sha256((catalog / "mission-0.1.28.yaml").read_bytes()).hexdigest() == releases["0.1.28"]["sha256"]
    assert releases["0.1.29"] == {
        "manifest": "mission-0.1.29.yaml",
        "sha256": "e8a3396eb8f6b919d3889cba229a6fea0dee8408be8eb6dd4461e19a06607f2a",
    }
    assert releases["0.1.30"] == {
        "manifest": "mission-0.1.30.yaml",
        "sha256": "b677df3bc112c676816a41be603521f4162cef336d69908615f4ade3884dda7d",
    }
    assert releases["0.1.31"] == {
        "manifest": "mission-0.1.31.yaml",
        "sha256": "d56b1ad2024cf0433b72689b29e9b8b63a77ab0cc2de77e9048039c859534c13",
    }
    assert releases["0.1.32"] == {
        "manifest": "mission-0.1.32.yaml",
        "sha256": "cfc76731c9e5330405562a93fb50aa12d13cbb23af92b0af46de765ee31271f2",
    }
    assert releases["0.1.33"] == {"manifest": "mission.yaml", "sha256": current_digest}
    for identity in ("plugin://fastsim/mission", "plugin://fastsim/mission-evaluation",
                     "model-adapter://fastsim/configured-sdk"):
        item = index["components"][identity]
        assert item["stable"] in item["releases"]
        for version, release in item["releases"].items():
            archived = catalog / release["manifest"]
            assert hashlib.sha256(archived.read_bytes()).hexdigest() == release["sha256"]
            assert yaml.safe_load(archived.read_text())["version"] == version
    assert all(
        digest in {release["sha256"] for release in releases.values()}
        for digest in (
            legacy_digest,
            previous_digest,
            prior_archive_digest,
            latest_archive_digest,
            a10_archive_digest,
            a11_archive_digest,
            a12_archive_digest,
            a13_archive_digest,
            a14_archive_digest,
            a15_archive_digest,
            a16_archive_digest,
            a17_archive_digest,
            a18_archive_digest,
            a19_archive_digest,
            a20_archive_digest,
            current_digest,
        )
    )
    evaluation = index["components"]["plugin://fastsim/mission-evaluation"]["releases"]
    assert evaluation["0.1.31"] == {
        "manifest": "mission-evaluation-0.1.31.yaml",
        "sha256": "acee8f051927c14ceb8cdc8faf97547f28bf650e3dd295d3301b67a7c65255e0",
    }
    assert evaluation["0.1.32"] == {
        "manifest": "mission-evaluation-0.1.32.yaml",
        "sha256": "4536533e808abdaee7661e5b808907efddacb6bd069362497e965e7bff2fee1c",
    }
    assert evaluation["0.1.33"]["manifest"] == "mission-evaluation.yaml"
    assert evaluation["0.1.28"] == {
        "manifest": "mission-evaluation-0.1.28.yaml",
        "sha256": "091434eba05c14a2f495b4a0c2aa122dd7d6bd979893ea9cd52877240c181528",
    }
    assert hashlib.sha256((catalog / evaluation["0.1.28"]["manifest"]).read_bytes()).hexdigest() == evaluation["0.1.28"]["sha256"]
    adapter = index["components"]["model-adapter://fastsim/configured-sdk"]["releases"]
    assert adapter["0.1.4"] == {
        "manifest": "../evaluation/catalog/configured-sdk-0.1.4.yaml",
        "sha256": "4326ea8fd6c900af3570b439962f9e3a90e60afc7541fd71b7c1b38a8ed36107",
    }
    assert adapter["0.1.1"]["sha256"] == "72585d13ac00f5ccdb6f5fbe8ffc4af7901fddfe1ee4a0324c53d599d5d85dbc"
    assert hashlib.sha256((catalog / adapter["0.1.1"]["manifest"]).read_bytes()).hexdigest() == adapter["0.1.1"]["sha256"]
    archived_manifest = yaml.safe_load((catalog / "mission-0.1.14.yaml").read_text(encoding="utf-8"))
    assert archived_manifest["version"] == "0.1.14"
    assert archived_manifest["semantics"]["plugin"]["runtime"]["distribution_version"] == "0.1.14"


def test_legacy_distribution_artifacts_are_absent() -> None:
    for relative_path in (
        "fastsim-plugin.yaml",
        "schemas/config.schema.json",
        "presets/default.yaml",
        "MANIFEST.in",
    ):
        assert not (PROJECT_ROOT / relative_path).exists()
