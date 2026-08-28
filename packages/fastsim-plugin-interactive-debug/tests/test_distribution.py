from __future__ import annotations

import configparser
import subprocess
import sys
import tarfile
import zipfile
from pathlib import Path


def test_wheel_and_sdist_include_catalog_typing_docs_tests_and_entry_points(tmp_path: Path) -> None:
    root = Path(__file__).resolve().parents[1]
    output = tmp_path / "dist"
    subprocess.run(
        [sys.executable, "-m", "build", "--no-isolation", "--outdir", str(output)],
        cwd=root,
        check=True,
        capture_output=True,
        text=True,
    )
    wheel = next(output.glob("*.whl"))
    sdist = next(output.glob("*.tar.gz"))
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        assert "fastsim_plugin_interactive_debug/catalog/index.yaml" in names
        assert "fastsim_plugin_interactive_debug/catalog/interactive-debug.yaml" in names
        assert "fastsim_plugin_interactive_debug/py.typed" in names
        metadata_name = next(name for name in names if name.endswith(".dist-info/METADATA"))
        metadata = archive.read(metadata_name).decode("utf-8")
        assert "Version: 0.1.3" in metadata
        assert "Requires-Dist: fastsim<0.2,>=0.1.0a15" in metadata
        assert "Author-email: Hofee <lexhofee@gmail.com>" in metadata
        entry_name = next(name for name in names if name.endswith(".dist-info/entry_points.txt"))
        parser = configparser.ConfigParser()
        parser.read_string(archive.read(entry_name).decode("utf-8"))
        assert parser["fastsim.components"]["fastsim.interactive-debug"].endswith(":component_index")
        assert parser["fastsim.plugins"]["fastsim.interactive-debug"].endswith(":plugin_factory")
    with tarfile.open(sdist, "r:gz") as archive:
        names = archive.getnames()
        assert any(name.endswith("/README.md") for name in names)
        assert any(name.endswith("/README.zh-CN.md") for name in names)
        assert any(name.endswith("/tests/test_plugin.py") for name in names)
