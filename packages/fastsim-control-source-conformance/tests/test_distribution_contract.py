from __future__ import annotations

from pathlib import Path


def test_project_metadata_is_release_locked_and_does_not_claim_a_runtime_plugin() -> None:
    root = Path(__file__).resolve().parents[1]
    metadata = (root / "pyproject.toml").read_text(encoding="utf-8")

    assert 'version = "0.1.8"' in metadata
    assert 'authors = [{ name = "Hofee", email = "lexhofee@gmail.com" }]' in metadata
    assert 'dependencies = ["fastsim>=0.1.0a15,<0.2"]' in metadata
    assert (
        'include = ["/CHANGELOG*.md", "/README.md", "/README.zh-CN.md", "/pyproject.toml", "/src", "/tests"]'
        in metadata
    )
    assert '[project.entry-points."fastsim.plugins"]' not in metadata
    assert '[project.entry-points."fastsim.components"]' not in metadata


def test_bilingual_beginner_docs_link_to_each_other() -> None:
    root = Path(__file__).resolve().parents[1]
    english = (root / "README.md").read_text(encoding="utf-8")
    chinese = (root / "README.zh-CN.md").read_text(encoding="utf-8")

    assert "[简体中文](README.zh-CN.md)" in english
    assert "[English](README.md)" in chinese
    assert "report.raise_for_failure()" in english
    assert "report.raise_for_failure()" in chinese
    assert "not a runtime plugin" in english
    assert "不是运行时插件" in chinese
