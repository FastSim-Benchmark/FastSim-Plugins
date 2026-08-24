from fastsim_plugin_mission.runtime import ACTIVE_COMPATIBILITY, CompatibilityMarker


def test_compatibility_markers_are_unique_and_target_blockers_fail_closed() -> None:
    markers = tuple(status.marker for status in ACTIVE_COMPATIBILITY)

    assert len(markers) == len(set(markers))
    assert set(markers) == set(CompatibilityMarker)
    assert {
        CompatibilityMarker.FASTSIM_SDK_BINDING_PENDING,
        CompatibilityMarker.CONTROL_RECONCILIATION_CONTRACT_PENDING,
        CompatibilityMarker.RUNTIME_CLOSE_CONTRACT_PENDING,
    }.issubset(markers)
    assert all(
        status.fail_closed
        for status in ACTIVE_COMPATIBILITY
        if status.marker
        in {
            CompatibilityMarker.FASTSIM_SDK_BINDING_PENDING,
            CompatibilityMarker.CONTROL_RECONCILIATION_CONTRACT_PENDING,
            CompatibilityMarker.RUNTIME_CLOSE_CONTRACT_PENDING,
        }
    )
    assert all(
        status.fail_closed
        is (status.marker is not CompatibilityMarker.LEGACY_CLASS_LIFECYCLE_V0)
        for status in ACTIVE_COMPATIBILITY
    )
