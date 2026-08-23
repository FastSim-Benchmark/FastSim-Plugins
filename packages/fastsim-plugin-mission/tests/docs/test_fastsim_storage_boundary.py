from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_storage_boundary_is_documented_as_the_internal_runtime_contract() -> None:
    contract = (
        PROJECT_ROOT / "docs" / "interfaces" / "fastsim-plugin.md"
    ).read_text()
    adr = (
        PROJECT_ROOT
        / "docs"
        / "architecture"
        / "adr"
        / "0007-fastsim-adapter-storage-boundary.md"
    ).read_text()

    for text in (contract, adr):
        assert "ScenarioRuntimeStore" in text
        assert "scenario.adapters" in text
        assert "scenario-internal/0.1" in text
        assert "non-wire-compatible" in text
    assert "prepare/start/stop/close" in contract
    assert "official FastSim SDK" in " ".join(contract.split())
    assert "官方 FastSim SDK" in contract


def test_public_api_keeps_legacy_values_explicitly_non_wire_compatible() -> None:
    public_api = (
        PROJECT_ROOT / "docs" / "interfaces" / "public-api.md"
    ).read_text()
    compatibility = (
        PROJECT_ROOT / "scenario" / "compat" / "v0_1.py"
    ).read_text()

    assert "run_with_store(storage)" in public_api
    assert "prepare_with_storage(storage, plan)" in public_api
    assert 'CONTRACT_ORIGIN = "scenario-internal/0.1"' in compatibility
    assert "WIRE_COMPATIBLE = False" in compatibility
