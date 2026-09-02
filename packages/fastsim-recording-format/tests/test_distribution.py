from __future__ import annotations

import subprocess
import sys
import zipfile
from pathlib import Path


def test_wheel_is_sdk_free_and_imports_in_an_isolated_environment(tmp_path: Path) -> None:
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
    wheel = next(wheel_dir.glob("fastsim_recording_format-*.whl"))
    with zipfile.ZipFile(wheel) as archive:
        names = archive.namelist()
        metadata_name = next(name for name in archive.namelist() if name.endswith(".dist-info/METADATA"))
        metadata = archive.read(metadata_name).decode()
        assert "fastsim_recording_format/py.typed" in names
    assert "Version: 0.3.3" in metadata
    runtime_requirements = [
        line for line in metadata.splitlines() if line.startswith("Requires-Dist:") and "extra ==" not in line
    ]
    assert runtime_requirements == []
    assert "Provides-Extra: images" in metadata
    assert any(
        line.startswith("requires-dist: pillow") and "extra == 'images'" in line
        for line in metadata.lower().splitlines()
    )

    environment = tmp_path / "isolated"
    subprocess.run([sys.executable, "-m", "venv", str(environment)], check=True, capture_output=True, text=True)
    python = environment / "bin" / "python"
    subprocess.run(
        [str(python), "-m", "pip", "install", "--no-deps", str(wheel)],
        check=True,
        capture_output=True,
        text=True,
    )
    script = """
from io import BytesIO
import sys
from fastsim_recording_format import FSRReader, FSRTypedReader, FSRWriter
from fastsim_recording_format import __version__

assert "fastsim" not in sys.modules
assert "unirobosim" not in sys.modules
assert __version__ == "0.3.3"
port = BytesIO()
writer = FSRWriter(port)
writer.write_manifest({"run_id": "wheel"})
writer.finalize(completion={"status": "succeeded"}, last_record_sequence=0)
reader = FSRReader(port)
assert reader.manifest == {"run_id": "wheel"}
typed = FSRTypedReader.from_validated_reader(reader)
assert typed.file_sha256 == reader.file_sha256
assert "fastsim_plugin_replay" not in sys.modules
"""
    subprocess.run([str(python), "-I", "-c", script], check=True, capture_output=True, text=True)
