from __future__ import annotations

import subprocess
import sys
import zipfile
from pathlib import Path

from fastsim.plugins import PluginFactoryDescriptor

from fastsim_plugin_record.factory import plugin_factory


def test_factory_descriptor_matches_release_identity() -> None:
    descriptor = plugin_factory().descriptor
    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == "plugin://fastsim/record"
    assert descriptor.plugin_version == "0.3.17"
    assert descriptor.api_version == "fastsim-plugin-runtime/1"


def test_wheel_contains_versioned_catalog_and_exact_dependencies(tmp_path: Path) -> None:
    package_root = Path(__file__).resolve().parents[1]
    wheel_dir = tmp_path / "wheel"
    subprocess.run(
        [
            sys.executable,
            "-m",
            "build",
            "--wheel",
            "--no-isolation",
            "--outdir",
            str(wheel_dir),
        ],
        cwd=package_root,
        check=True,
        capture_output=True,
        text=True,
    )
    wheel = next(wheel_dir.glob("fastsim_plugin_record-*.whl"))
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        metadata_name = next(name for name in names if name.endswith(".dist-info/METADATA"))
        metadata = archive.read(metadata_name).decode()
    assert "fastsim_plugin_record/catalog/index.yaml" in names
    assert "fastsim_plugin_record/catalog/record.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.1.0.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.2.0.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.2.1.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.2.2.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.2.3.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.6.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.7.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.8.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.9.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.10.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.0.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.1.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.2.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.3.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.4.yaml" in names
    assert "fastsim_plugin_record/catalog/record-0.3.5.yaml" in names
    assert "fastsim_plugin_record/py.typed" in names
    assert "Version: 0.3.17" in metadata
    requirements = [
        line for line in metadata.splitlines() if line.startswith("Requires-Dist:") and "extra ==" not in line
    ]
    assert set(requirements) == {
        "Requires-Dist: fastsim<0.2,>=0.1.0a43",
        "Requires-Dist: fastsim-recording-format[images]==0.3.4",
    }
