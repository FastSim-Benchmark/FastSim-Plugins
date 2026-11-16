from __future__ import annotations

import hashlib
import tomllib
from pathlib import Path

import pytest
import yaml

import fastsim_plugin_mission

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_plugin_manifest_declares_the_deployment_boundary() -> None:
    manifest = yaml.safe_load(
        (PROJECT_ROOT / "src" / "fastsim_plugin_mission" / "catalog" / "mission.yaml").read_text(encoding="utf-8")
    )

    assert manifest["schema"] == "fastsim-component/2"
    assert manifest["id"] == "plugin://fastsim/mission"
    assert manifest["version"] == "0.1.49"
    assert manifest["semantics"]["plugin"]["role"] == "control_producer"
    runtime = manifest["semantics"]["plugin"]["runtime"]
    assert runtime["distribution"] == "fastsim-plugin-mission"
    assert runtime["distribution_version"] == "0.1.51"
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
        {"service": "physics.pause", "when": {"path": "pause_during_arm_planning", "equals": True}},
    ]


def test_distribution_publishes_navigation_extra_and_configured_evaluation_adapter() -> None:
    project = tomllib.loads((PROJECT_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert project["project"]["version"] == "0.1.51"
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


def test_catalog_preserves_released_manifests_and_publishes_0_1_49() -> None:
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
    assert component["stable"] == "0.1.49"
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
    assert releases["0.1.33"] == {
        "manifest": "mission-0.1.33.yaml",
        "sha256": "16fea7f10d077ee8eac2621001297717d090c9648676db227ad266d3750ed3c8",
    }
    assert releases["0.1.34"] == {
        "manifest": "mission-0.1.34.yaml",
        "sha256": "e846e53e26dd7614e44ff27883498ada76febc5d3ad354f4e33107851892aa02",
    }
    assert releases["0.1.35"] == {
        "manifest": "mission-0.1.35.yaml",
        "sha256": "d0f8b47d378071a5010aa0ed051db5d545c6ba28c696eb3ed7c840d3fc87297b",
    }
    assert releases["0.1.36"] == {
        "manifest": "mission-0.1.36.yaml",
        "sha256": "164b1c3e7f36a80b3cb03acee2aa8c3404a6ed1602725dc50091a2a2ea5ac117",
    }
    assert releases["0.1.49"] == {"manifest": "mission.yaml", "sha256": current_digest}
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
    assert evaluation["0.1.33"] == {
        "manifest": "mission-evaluation-0.1.33.yaml",
        "sha256": "aecc443266d002ad9cd243705834015cffc61f143741fe47207c0177efae35d8",
    }
    assert evaluation["0.1.34"] == {
        "manifest": "mission-evaluation-0.1.34.yaml",
        "sha256": "e8e723d6a42b18525af465426b972bb98c913a9dd25268d42ca7e8b6e8ad0fe3",
    }
    assert evaluation["0.1.35"] == {
        "manifest": "mission-evaluation-0.1.35.yaml",
        "sha256": "7db5f4ea64942692c46eb87b6bd67d5f8f0a7b8b5a17457e0ad9ba1926d552b2",
    }
    assert evaluation["0.1.36"] == {
        "manifest": "mission-evaluation-0.1.36.yaml",
        "sha256": "589d6d370429c3859e5e4290776a8836461653708a3d36801efde4d6ec24508f",
    }
    assert evaluation["0.1.49"] == {
        "manifest": "mission-evaluation.yaml",
        "sha256": hashlib.sha256((catalog / "mission-evaluation.yaml").read_bytes()).hexdigest(),
    }
    assert evaluation["0.1.28"] == {
        "manifest": "mission-evaluation-0.1.28.yaml",
        "sha256": "091434eba05c14a2f495b4a0c2aa122dd7d6bd979893ea9cd52877240c181528",
    }
    assert hashlib.sha256((catalog / evaluation["0.1.28"]["manifest"]).read_bytes()).hexdigest() == (
        evaluation["0.1.28"]["sha256"]
    )
    adapter = index["components"]["model-adapter://fastsim/configured-sdk"]["releases"]
    assert adapter["0.1.1"]["sha256"] == "72585d13ac00f5ccdb6f5fbe8ffc4af7901fddfe1ee4a0324c53d599d5d85dbc"
    assert hashlib.sha256((catalog / adapter["0.1.1"]["manifest"]).read_bytes()).hexdigest() == (
        adapter["0.1.1"]["sha256"]
    )
    assert index["components"]["model-adapter://fastsim/configured-sdk"]["stable"] == "0.1.20"
    assert adapter["0.1.5"] == {
        "manifest": "../evaluation/catalog/configured-sdk-0.1.5.yaml",
        "sha256": "db1a56c32ffb6e16cd63ec6c3ba5bd3126ec18d2b2ce3409423691df50638325",
    }
    assert adapter["0.1.6"] == {
        "manifest": "../evaluation/catalog/configured-sdk-0.1.6.yaml",
        "sha256": "eb0575cb058a086b135c9901de2afa6002d0f9f862eec552e240d7ab54ed9b6e",
    }
    assert adapter["0.1.7"] == {
        "manifest": "../evaluation/catalog/configured-sdk-0.1.7.yaml",
        "sha256": "9f0566d3ba6ed0cc1b76b736b1bb70334a216a72c8aaa23865f33ac33b68dde0",
    }
    assert adapter["0.1.20"]["manifest"] == "../evaluation/catalog/configured-sdk.yaml"
    assert index["components"]["plugin://fastsim/button-fluid-environment"]["releases"]["0.1.35"] == {
        "manifest": "button-fluid-environment-0.1.35.yaml",
        "sha256": "6e4f801d4312c4df3f9193a8bb472df40d6ff1ff43db296316895670db4dccad",
    }
    assert index["components"]["plugin://fastsim/button-fluid-environment"]["releases"]["0.1.36"] == {
        "manifest": "button-fluid-environment-0.1.36.yaml",
        "sha256": "348451e4a03082fbcbbb697cfd2a13c16568c30c2e468af2a932070a67186064",
    }
    archived_manifest = yaml.safe_load((catalog / "mission-0.1.14.yaml").read_text(encoding="utf-8"))
    assert archived_manifest["version"] == "0.1.14"
    assert archived_manifest["semantics"]["plugin"]["runtime"]["distribution_version"] == "0.1.14"


@pytest.mark.parametrize("catalog_kind", ["source", "installed"])
def test_full_catalog_hashes_and_release_identities_include_every_component(catalog_kind) -> None:
    package = (PROJECT_ROOT / "src" / "fastsim_plugin_mission" if catalog_kind == "source"
               else Path(fastsim_plugin_mission.__file__).resolve().parent)
    catalog = package / "catalog"
    index = yaml.safe_load((catalog / "index.yaml").read_text(encoding="utf-8"))
    assert index["schema"] == "fastsim-registry-index/1"
    expected_stable = {
        "plugin://fastsim/mission": "0.1.49",
        "plugin://fastsim/mission-evaluation": "0.1.49",
        "model-adapter://fastsim/configured-sdk": "0.1.20",
        "plugin://fastsim/button-fluid-environment": "0.1.49",
        "plugin://fastsim/reactive-environment": "0.1.49",
    }
    assert set(index["components"]) == set(expected_stable)
    for identity, component in index["components"].items():
        assert component["stable"] == expected_stable[identity]
        assert component["stable"] in component["releases"]
        for version, release in component["releases"].items():
            path = (catalog / release["manifest"]).resolve()
            assert path.is_relative_to(package.resolve())
            payload = path.read_bytes()
            assert hashlib.sha256(payload).hexdigest() == release["sha256"], (identity, version)
            manifest = yaml.safe_load(payload)
            assert (manifest["id"], manifest["version"]) == (identity, version)
            source_path = PROJECT_ROOT / "src" / "fastsim_plugin_mission" / "catalog" / release["manifest"]
            assert payload == source_path.read_bytes(), (catalog_kind, identity, version)


def test_drive_reference_option_is_disabled_in_the_manifest() -> None:
    path = PROJECT_ROOT / "src/fastsim_plugin_mission/catalog/mission.yaml"
    manifest = yaml.safe_load(path.read_bytes())
    assert manifest["defaults"]["preserve_drive_reference"] is False
    assert manifest["config_schema"]["properties"]["preserve_drive_reference"] == {"type": "boolean"}


@pytest.mark.parametrize(("name", "version", "digest"), [
    ("mission", "0.1.45", "b09f98c45c0c3233cc3be3aa10e7a858f6a4226fd68c10d8fc30bfb1916c70b0"),
    ("mission-evaluation", "0.1.45", "c62ad8710b116802b8971299e55f56a9cb5292bd72156066bea435abdb5d2292"),
    ("button-fluid-environment", "0.1.45", "38d4570355e76740c4a6a442c4d9181bcd58c708bee957e9bce88ecbbc0566e2"),
    ("configured-sdk", "0.1.16", "6356180c0e019ad263f279f6a7f9eebd0295658531c8099f71828117aa2299a4"),
])
def test_previous_release_is_archived_byte_for_byte(name, version, digest) -> None:
    package = PROJECT_ROOT / "src/fastsim_plugin_mission"
    folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
    payload = (folder / f"{name}-{version}.yaml").read_bytes()
    assert hashlib.sha256(payload).hexdigest() == digest
    assert yaml.safe_load(payload)["version"] == version


def test_legacy_distribution_artifacts_are_absent() -> None:
    for relative_path in (
        "fastsim-plugin.yaml",
        "schemas/config.schema.json",
        "presets/default.yaml",
        "MANIFEST.in",
    ):
        assert not (PROJECT_ROOT / relative_path).exists()


def test_0_1_37_and_sdk_0_1_8_are_archived_with_their_original_hashes() -> None:
    package = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    expected = {'mission': '3dbe452641afed9f4e8b79216ddb277a30c630a7db954cdeb700cf77d21039a8', 'mission-evaluation': 'cd333ebe983a67f3a0c171eee3f58017d22fb8474dee7c38d3c8cf1544d9a306', 'button-fluid-environment': '88381190c5ddf44baace0f37a3452e9058f1c873d17308bfebb7d7f63945db72', 'configured-sdk': '0bb22aabf36c3e7febda6b899c90643f42b9cc924b97eaad4b7573afc5348760'}
    for name, digest in expected.items():
        folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
        version = "0.1.8" if name == "configured-sdk" else "0.1.37"
        archived = folder / f"{name}-{version}.yaml"
        assert hashlib.sha256(archived.read_bytes()).hexdigest() == digest
        manifest = yaml.safe_load(archived.read_bytes())
        assert manifest["version"] == version
        index = yaml.safe_load((folder / "index.yaml").read_text())
        identity = ("model-adapter://fastsim/" if name == "configured-sdk" else "plugin://fastsim/") + name
        assert index["components"][identity]["releases"][version] == {"manifest": archived.name, "sha256": digest}


def test_current_configured_sdk_manifest_capability_digest_matches_installed_descriptor() -> None:
    from fastsim_plugin_mission.evaluation.sdk_adapter import _DESCRIPTOR

    path = PROJECT_ROOT / "src/fastsim_plugin_mission/evaluation/catalog/configured-sdk.yaml"
    manifest = yaml.safe_load(path.read_bytes())
    assert manifest["semantics"]["config_component"]["capability_digest"] == _DESCRIPTOR.capability_digest


def test_0_1_38_and_sdk_0_1_9_are_archived_with_their_original_hashes() -> None:
    package = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    expected = {'mission': '1496baab5883a3700e75418985105064cfd28a0215a29b4c87262570b90df3de', 'mission-evaluation': 'f30cf0527df24f025199c3ca974f9e65dcfd3a514d695f299d7a78d224161cee', 'button-fluid-environment': '28e082421c7ae33a5ce7e23d19d814aaa822c666d30ba8883f4d9d219ed235b7', 'configured-sdk': '8c29d21fd41ec45c7d10ad7b403d29feb1c1047da5540f9f1d0e0bd5e357889d'}
    for name, digest in expected.items():
        folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
        version = "0.1.9" if name == "configured-sdk" else "0.1.38"
        archived = folder / f"{name}-{version}.yaml"
        assert hashlib.sha256(archived.read_bytes()).hexdigest() == digest
        manifest = yaml.safe_load(archived.read_bytes())
        assert manifest["version"] == version
        index = yaml.safe_load((folder / "index.yaml").read_text())
        identity = ("model-adapter://fastsim/" if name == "configured-sdk" else "plugin://fastsim/") + name
        assert index["components"][identity]["releases"][version] == {"manifest": archived.name, "sha256": digest}


def test_0_1_39_and_sdk_0_1_10_are_archived_with_their_original_hashes() -> None:
    package = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    expected = {'mission': '8c9a1f6499a18c838f477b188623cb62ad4e147b8c708fe53781f2ac38de9d58', 'mission-evaluation': '290dd4af25f1e7c094c7446254617215d10db045bfa2391c1de216a8fab0d7f9', 'button-fluid-environment': 'cda8152b3526d633c56110ed5acfc3632d2d3dd76b135c7353c174618846ee0c', 'configured-sdk': 'de600cc8a87d161dac0ecab0ef2346826f59149e5c9810bbaa44712d4c86a5d4'}
    for name, digest in expected.items():
        folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
        version = '0.1.10' if name == "configured-sdk" else '0.1.39'
        archived = folder / f"{name}-{version}.yaml"
        assert hashlib.sha256(archived.read_bytes()).hexdigest() == digest
        manifest = yaml.safe_load(archived.read_bytes())
        assert manifest["version"] == version
        index = yaml.safe_load((folder / "index.yaml").read_text())
        identity = ("model-adapter://fastsim/" if name == "configured-sdk" else "plugin://fastsim/") + name
        assert index["components"][identity]["releases"][version] == {"manifest": archived.name, "sha256": digest}


def test_0_1_40_and_sdk_0_1_11_are_archived_with_their_original_hashes() -> None:
    package = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    expected = {'mission': '03c3cdf761944fbef93ea598e221b9c4f8ca853473ee2004087d715fc1392cc7', 'mission-evaluation': '705ec3c44504fda1e6276247bc5708e76f7a789ebee702c55e0b0096f762fe2a', 'button-fluid-environment': '2dde01fd59dca98da5cd941dd1aa93554c104ae3c67f47ac7a676a9a5ff9aaa6', 'configured-sdk': 'b388e0ebd2792f51c180dcf7193b9207c48a49c2ccd05fab2c6251786a016e59'}
    for name, digest in expected.items():
        folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
        version = '0.1.11' if name == "configured-sdk" else '0.1.40'
        archived = folder / f"{name}-{version}.yaml"
        assert hashlib.sha256(archived.read_bytes()).hexdigest() == digest
        manifest = yaml.safe_load(archived.read_bytes())
        assert manifest["version"] == version
        index = yaml.safe_load((folder / "index.yaml").read_text())
        identity = ("model-adapter://fastsim/" if name == "configured-sdk" else "plugin://fastsim/") + name
        assert index["components"][identity]["releases"][version] == {"manifest": archived.name, "sha256": digest}


def test_0_1_41_and_sdk_0_1_12_are_archived_with_their_original_hashes() -> None:
    package = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    expected = {'mission': '7bcd0ca8d7d4381c21d2a8e9baf28ace3cc9542ae5391814a384019bb270ea63', 'mission-evaluation': '0b9a5592e6b59a7ccba7839d5de6e6de87156618638b0443146923ace522eb2d', 'button-fluid-environment': '242082aed6b408ab0213927b0dec31e4ba9c178f593fcd4bce9c4cedaccbca3c', 'configured-sdk': '7690749d2ee1d8a5b29b3c3ae03f57209c2f1bfd36680c6d486c1a34387e6ec2'}
    for name, digest in expected.items():
        folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
        version = '0.1.12' if name == "configured-sdk" else '0.1.41'
        archived = folder / f"{name}-{version}.yaml"
        assert hashlib.sha256(archived.read_bytes()).hexdigest() == digest
        manifest = yaml.safe_load(archived.read_bytes())
        assert manifest["version"] == version
        index = yaml.safe_load((folder / "index.yaml").read_text())
        identity = ("model-adapter://fastsim/" if name == "configured-sdk" else "plugin://fastsim/") + name
        assert index["components"][identity]["releases"][version] == {"manifest": archived.name, "sha256": digest}


def test_0_1_42_and_sdk_0_1_13_are_archived_with_their_original_hashes() -> None:
    package = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    expected = {'mission': '3e9b6f5391144cec1b591caf93c7f57635276185e622ac90f5b96e99b3629cfb', 'mission-evaluation': 'a1488b2842ad9ac83efd510a8a5bacb98966afa233c6da3c682cce53551b5b5b', 'button-fluid-environment': '645ceb1bde7f8e7d75a6a8328549d477ec7549e42f0d41a8300f2ecdea8b284a', 'configured-sdk': '8869ce7bf2e3d897e8edc585462903375f9bed9014f59cba880c22dd35cf66f2'}
    for name, digest in expected.items():
        folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
        version = '0.1.13' if name == "configured-sdk" else '0.1.42'
        archived = folder / f"{name}-{version}.yaml"
        assert hashlib.sha256(archived.read_bytes()).hexdigest() == digest
        manifest = yaml.safe_load(archived.read_bytes())
        assert manifest["version"] == version
        index = yaml.safe_load((folder / "index.yaml").read_text())
        identity = ("model-adapter://fastsim/" if name == "configured-sdk" else "plugin://fastsim/") + name
        assert index["components"][identity]["releases"][version] == {"manifest": archived.name, "sha256": digest}


def test_0_1_43_and_sdk_0_1_14_are_archived_with_their_original_hashes() -> None:
    package = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    expected = {'mission': 'bb0b34b4d41353af3ae7e2fa64e1569fc245f142acb71c2869638d526ecb74eb', 'mission-evaluation': '253fd758ee8bc9de7066cfd9669afcf7e4e9aa5c119a840453632b9fa14d9612', 'button-fluid-environment': 'fc226a8927edec163f365c66765a1f1cae79c6e472f0ee09ccffc5e0550db4f9', 'configured-sdk': 'e236e004ee8620425bb5c6d701e2d2466a85c25d8c7c90d879fa8541d7873b1d'}
    for name, digest in expected.items():
        folder = package / ("evaluation/catalog" if name == "configured-sdk" else "catalog")
        version = '0.1.14' if name == "configured-sdk" else '0.1.43'
        archived = folder / f"{name}-{version}.yaml"
        assert hashlib.sha256(archived.read_bytes()).hexdigest() == digest
        manifest = yaml.safe_load(archived.read_bytes())
        assert manifest["version"] == version
        index = yaml.safe_load((folder / "index.yaml").read_text())
        identity = ("model-adapter://fastsim/" if name == "configured-sdk" else "plugin://fastsim/") + name
        assert index["components"][identity]["releases"][version] == {"manifest": archived.name, "sha256": digest}


def test_wait_checkpoint_release_preserves_previous_manifest_bytes():
    package = PROJECT_ROOT / "src/fastsim_plugin_mission"
    expected = {
        'catalog/mission-0.1.48.yaml':
            'dc1f2f8ed7f1ffc443b3e96089340d6c8c3572b9b9498a67f0a3c30a9ba94c18',
        'catalog/mission-evaluation-0.1.48.yaml':
            '5828b2b133e6f69e7d72ea66d758089505a0ec0a10bf2e27990ff381cb121859',
        'catalog/button-fluid-environment-0.1.48.yaml':
            '8df8bdbc4965f320545053e15608770751c707cce10d63b4ad9884e2659bb658',
        'catalog/reactive-environment-0.1.48.yaml':
            'fe7dab661292ecf605d3a197e38046d26491653c723ea096bb3fcc257fb10a5c',
        'evaluation/catalog/configured-sdk-0.1.19.yaml':
            'b097f4c40932b4f923263f40122af9a6ef6925175b3dea63e1d6c1470dba445b',
    }
    for name, sha in expected.items():
        assert hashlib.sha256((package/name).read_bytes()).hexdigest() == sha
