from __future__ import annotations

import runpy
from pathlib import Path


def test_static_gate_scans_product_text_and_does_not_match_its_own_rules(tmp_path: Path) -> None:
    harness = runpy.run_path(str(Path(__file__).parents[1] / "acceptance" / "scripts" / "run_phase06b.py"))
    static_checks = harness["_static_checks"]
    clean = tmp_path / "clean"
    (clean / "packages" / "sample" / "src").mkdir(parents=True)
    (clean / "packages" / "sample" / "pyproject.toml").write_text(
        '[project]\nname = "sample"\nauthors = [{ name = "Hofee", email = "lexhofee@gmail.com" }]\n',
        encoding="utf-8",
    )
    (clean / "packages" / "sample" / "src" / "sample.py").write_text("VALUE = 1\n", encoding="utf-8")
    # The helper invokes git config, so validate the real repository separately
    # and use its exact author identity for the temporary scan fixture.
    real = static_checks(Path(__file__).parents[1])
    assert real["forbidden_text_hits"] == []

    forbidden = "Open" + "A" + "I"
    (clean / "packages" / "sample" / "src" / "sample.py").write_text(
        f'VALUE = "{forbidden}"\n',
        encoding="utf-8",
    )
    # Reuse the scanner loop without calling the temporary directory's absent Git.
    patterns = harness["FORBIDDEN_TEXT"]
    text = (clean / "packages" / "sample" / "src" / "sample.py").read_text(encoding="utf-8")
    assert any(pattern.search(text) for pattern in patterns)


def test_reproducible_build_comparison_requires_exact_names_and_bytes(tmp_path: Path) -> None:
    harness = runpy.run_path(str(Path(__file__).parents[1] / "acceptance" / "scripts" / "run_phase06b.py"))
    compare = harness["_compare_reproducible_builds"]
    primary = tmp_path / "primary"
    repeated = tmp_path / "repeated"
    primary.mkdir()
    repeated.mkdir()
    first_wheel = primary / "sample-0.1.0-py3-none-any.whl"
    second_wheel = repeated / first_wheel.name
    first_sdist = primary / "sample-0.1.0.tar.gz"
    second_sdist = repeated / first_sdist.name
    for path in (first_wheel, second_wheel):
        path.write_bytes(b"same-wheel")
    for path in (first_sdist, second_sdist):
        path.write_bytes(b"same-sdist")
    exact = compare(
        tmp_path,
        {"sample": (first_wheel, first_sdist)},
        {"sample": (second_wheel, second_sdist)},
    )
    assert exact["passed"] is True
    second_sdist.write_bytes(b"changed-sdist")
    mismatch = compare(
        tmp_path,
        {"sample": (first_wheel, first_sdist)},
        {"sample": (second_wheel, second_sdist)},
    )
    assert mismatch["passed"] is False


def test_command_evidence_records_environment_removals_and_overrides(tmp_path: Path) -> None:
    harness = runpy.run_path(str(Path(__file__).parents[1] / "acceptance" / "scripts" / "run_phase06b.py"))
    runner = harness["Runner"](tmp_path / "evidence")
    safe_index = runner.output / "source" / "git-index"
    safe_index.parent.mkdir(parents=True)
    runner.run(
        "environment-record",
        ["/usr/bin/true"],
        cwd=tmp_path,
        env={"GIT_INDEX_FILE": str(safe_index), "SOURCE_DATE_EPOCH": "946684800"},
    )
    recorded = runner.commands[0].to_dict()["environment"]
    assert recorded == {
        "removed": ["PYTHONPATH"],
        "set": {
            "GIT_INDEX_FILE": str(safe_index),
            "PYTHONNOUSERSITE": "1",
            "SOURCE_DATE_EPOCH": "946684800",
        },
    }
    assert safe_index.is_relative_to(runner.output)
