from __future__ import annotations

import asyncio
import hashlib
import time

import numpy as np
import pytest
from fastsim_control_source_spi import ObservationChannel, ObservationView
from fastsim_teleop_driver_spi import DeviceFrame, DevicePose, TeleopDeviceDriver, TeleopDeviceDriverFactory
from fastsim_teleop_mapping_spi import TeleopMapping, TeleopMappingFactory

from fastsim_teleop_virtual_reference import driver_factory, mapping_factory
from fastsim_teleop_virtual_reference.catalog import component_index


def test_catalog_preserves_released_components_and_publishes_host_028_preset() -> None:
    catalog = component_index().parent
    expected = {
        "driver-0.1.0.yaml": "31ff796765600d35fc7aee01545c8773aa586dae4eee7148a0a1240ac3247c36",
        "driver-0.1.1.yaml": "5495524e03314cbd67760fee9a8c44ea3e42b504a41bc8b2e645e7e66f4c50c4",
        "driver-0.1.2.yaml": "f35c68c7c183be19e82ac811ae9e75ed059308c46566331578d8604448064df1",
        "driver-0.1.3.yaml": "3f0c71af355be6ac72c3fa54805d828cf7e6ad4a3bf07e494fd4c8d24285add5",
        "driver-0.1.4.yaml": "d574c992a8029451a342d35b227cb3872fa1311e36161a5cb6564d8bb7618f28",
        "driver-0.1.5.yaml": "f86d90bc13a7f614ce83d674014e703af5eea3559cd11f511410ecdea8a92fe4",
        "driver-0.1.6.yaml": "d40348dfe7b7b5d5197dc9d6fe92576acbfb42421b8113c66213e3c56d8e51c4",
        "driver-0.1.7.yaml": "90868dd3ad988ca44198e91ac1bdaa585e5b07f3e2e5eeee3209a759f3a0d582",
        "driver.yaml": "f2626b15543066f9f4f8dae8a58999af47b156c6b0f759a201262fb09a5544b6",
        "mapping-0.1.0.yaml": "dba02334e8103818ffee73b43daf4e7fd1c7e05fdaf2c2f44c9343dcaccb0222",
        "mapping-0.1.1.yaml": "c0d2fc8b93c70d9f976e01883cb2af197bc2b56c600ef346739e864f392c6d6b",
        "mapping-0.1.2.yaml": "f4096cdda5e7479d85c959385ce1e1d7820ffb49f2c54813ce9d49e217a71625",
        "mapping-0.1.3.yaml": "ffb33733bc1999870a93b270fe1f6737fc8d3c4a5c2407a93ca36be148abbea0",
        "mapping-0.1.4.yaml": "bbe956c9e5fdb76f21e7ded06e4b8c3ec184fd68582738c8375ea1698bf9f452",
        "mapping-0.1.5.yaml": "8b415e291cdf37d09a1feca87c3e5a3b69c1bba9d88066c6ea4b4cbc4345d00c",
        "mapping-0.1.6.yaml": "2cd50ea6fb2f47aa4426d9a254e0e376d6d8de4dafd078f7d5f900c643b756bf",
        "mapping-0.1.7.yaml": "9eefb0e45cc1d9473eb658d0b10e1c8541f5f789c6708bf4e16b558cb1cf130c",
        "mapping.yaml": "393afb0c3a9b2a2db10f2f301656b8841ec80aefc39e41b48d57b37d0874f36d",
        "preset-0.1.0.yaml": "1a362b568c7e5dcfe8e963dbcf94d9bc30e3c7127da46f2abc621144f281767d",
        "preset-0.1.1.yaml": "f73b6aca4ffa516131dbfd89397ed96a5ae8298cd388446b8b8c488f7eb0238e",
        "preset-0.1.2.yaml": "e92f721d2b01b5d4b9502b1809f9ff274b19964dcba3bfaabc1c02ca68cbad38",
        "preset-0.1.3.yaml": "8e72916007a69b4c931964e73b96cb27226e586aab40da45c266db09228ac02c",
        "preset-0.1.4.yaml": "04704f75fb2209938f9906cf4b495dcb2993c52448b5aac0ec8068746e8ebef3",
        "preset-0.1.5.yaml": "cfd275b7878e021a22214efbd6891ea985db6620a1c97988f214ef76f979f1f2",
        "preset-0.1.6.yaml": "4fff570d0153be4173068180f094c66f41eeb5bad9623027e41e9422552bbbd4",
        "preset-0.1.7.yaml": "1fd67eac5d161b54a844f726acdcdabd8d814d7e1ca859b07b8ece52994df638",
        "preset.yaml": "345e042d3903c72d0b48eb663847769a4d8c357744e4555a1708043997e0d1fb",
    }
    index = component_index().read_text(encoding="utf-8")
    for name, digest in expected.items():
        assert hashlib.sha256((catalog / name).read_bytes()).hexdigest() == digest
        assert digest in index
    assert index.count("stable: 0.1.4") == 0
    assert index.count("stable: 0.1.8") == 3
    preset = (catalog / "preset.yaml").read_text(encoding="utf-8")
    assert "identity: plugin://fastsim/teleop" in preset
    assert "version: 0.2.8" in preset


def _pose(x: float = 0.0) -> dict[str, object]:
    return {
        "frame": "device",
        "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        "position_xyz_m": [x, 0.0, 0.0],
    }


def _scheduled(delay_s: float = 0.0) -> dict[str, object]:
    return {
        "axes": {"axis.joint1": 0.25},
        "buttons": {"button.deadman": True},
        "connected": True,
        "connection_epoch": 1,
        "connection_quality": 1.0,
        "delay_s": delay_s,
        "poses": {"pose.hand": _pose(0.2)},
        "sequence": 1,
    }


def _observation() -> ObservationView:
    positions = tuple(float(index) / 10.0 for index in range(13))
    channel = ObservationChannel(
        key="robot.joint_position",
        entity_id="robots.droid",
        schema="robot.joint-position@1",
        schema_version="1",
        shape=(13,),
        dtype="float64",
        unit="rad",
        frame="none",
        provider="unirobosim.isaaclab",
        provider_version="1.0.0",
        freshness="fresh",
        age_ticks=0,
        value=positions,
    )
    return ObservationView(
        run_id="run-1",
        generation=1,
        sim_tick=1,
        sim_time_s=0.01,
        sequence=1,
        captured_monotonic_ns=time.monotonic_ns(),
        observation_id="obs-1",
        channels={channel.key: channel},
    )


def _numpy_observation() -> ObservationView:
    positions = np.asarray([float(index) / 10.0 for index in range(13)], dtype=np.float64)
    positions.setflags(write=False)
    channel = ObservationChannel(
        key="robot.joint_position",
        entity_id="robots.droid",
        schema="robot.joint-position@1",
        schema_version="1",
        shape=(13,),
        dtype="float64",
        unit="rad",
        frame="none",
        provider="unirobosim.isaaclab",
        provider_version="1.0.0",
        freshness="fresh",
        age_ticks=0,
        value=positions,
    )
    return ObservationView(
        run_id="run-1",
        generation=1,
        sim_tick=1,
        sim_time_s=0.01,
        sequence=1,
        captured_monotonic_ns=time.monotonic_ns(),
        observation_id="obs-1",
        channels={channel.key: channel},
    )


def test_factories_conform_to_public_spis() -> None:
    assert isinstance(driver_factory(), TeleopDeviceDriverFactory)
    assert isinstance(mapping_factory(), TeleopMappingFactory)


def test_driver_descriptor_schema_matches_the_factory_contract() -> None:
    factory = driver_factory()
    schema = factory.descriptor.config_schema
    assert schema["required"] == ("device_id", "frames", "queue_capacity")
    properties = schema["properties"]
    assert set(properties) == {"device_id", "frames", "queue_capacity"}  # type: ignore[arg-type]
    driver = factory.create({"device_id": "virtual.1", "frames": [_scheduled()], "queue_capacity": 1})
    assert isinstance(driver, TeleopDeviceDriver)
    with pytest.raises(ValueError, match="exactly"):
        factory.create({"device_id": "virtual.1", "frames": [_scheduled()]})
    with pytest.raises(ValueError, match="exactly"):
        factory.create(
            {
                "device_id": "virtual.1",
                "frames": [_scheduled()],
                "queue_capacity": 1,
                "unexpected": True,
            }
        )
    invalid_quality = _scheduled()
    invalid_quality["connection_quality"] = 2.0
    with pytest.raises(ValueError, match="connection_quality"):
        factory.create({"device_id": "virtual.1", "frames": [invalid_quality], "queue_capacity": 1})


def test_driver_timestamps_frames_when_they_are_emitted_not_when_config_is_parsed() -> None:
    async def scenario() -> None:
        factory = driver_factory()
        driver = factory.create({"device_id": "virtual.1", "frames": [_scheduled(0.04)], "queue_capacity": 1})
        assert isinstance(driver, TeleopDeviceDriver)
        created_before = time.monotonic_ns()
        await driver.open()
        with pytest.raises(TimeoutError):
            await driver.read_frame(0.01)
        frame = await driver.read_frame(0.1)
        assert frame.captured_monotonic_ns > created_before
        assert frame.sequence == 1
        await driver.close()

    asyncio.run(scenario())


def test_mapping_projects_canonical_thirteen_joint_droid_state_to_seven_arm_axes() -> None:
    factory = mapping_factory()
    mapping = factory.create(
        {
            "axis_scale": 0.4,
            "hold_s": 0.05,
            "joint_indices": [0, 1, 2, 3, 4, 5, 6],
            "pose_scale": 0.5,
        }
    )
    assert isinstance(mapping, TeleopMapping)
    frame = DeviceFrame(
        device_id="virtual.1",
        connection_epoch=1,
        sequence=3,
        captured_monotonic_ns=time.monotonic_ns(),
        connected=True,
        connection_quality=1.0,
        axes={"axis.joint1": 0.25},
        buttons={"button.deadman": True},
        poses={"pose.hand": DevicePose((0.2, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), "device")},
    )
    batch = mapping.map_frame(frame, _observation())
    assert batch is not None
    values = batch.intents[0].frames[0].values
    assert values == pytest.approx((0.1, 0.2, 0.2, 0.3, 0.4, 0.5, 0.6))
    assert len(values) == 7
    mapping.close()


def test_mapping_schema_and_runtime_require_exactly_seven_joint_indices() -> None:
    factory = mapping_factory()
    joint_indices = factory.descriptor.config_schema["properties"]["joint_indices"]  # type: ignore[index]
    assert joint_indices["minItems"] == 7  # type: ignore[index]
    assert joint_indices["maxItems"] == 7  # type: ignore[index]
    assert joint_indices["uniqueItems"] is True  # type: ignore[index]
    with pytest.raises(TypeError, match="exactly seven"):
        factory.create(
            {
                "axis_scale": 0.4,
                "hold_s": 0.05,
                "joint_indices": [0, 1, 2, 3, 4, 5],
                "pose_scale": 0.5,
            }
        )


def test_mapping_accepts_real_backend_numpy_joint_scalars_without_numpy_runtime_dependency() -> None:
    mapping = mapping_factory().create(
        {
            "axis_scale": 0.4,
            "hold_s": 0.05,
            "joint_indices": [0, 1, 2, 3, 4, 5, 6],
            "pose_scale": 0.5,
        }
    )
    frame = DeviceFrame(
        device_id="virtual.1",
        connection_epoch=1,
        sequence=3,
        captured_monotonic_ns=time.monotonic_ns(),
        connected=True,
        connection_quality=1.0,
        axes={"axis.joint1": 0.25},
        buttons={"button.deadman": True},
        poses={"pose.hand": DevicePose((0.2, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), "device")},
    )
    batch = mapping.map_frame(frame, _numpy_observation())
    assert batch is not None
    assert batch.intents[0].frames[0].values == pytest.approx((0.1, 0.2, 0.2, 0.3, 0.4, 0.5, 0.6))
    mapping.close()


def test_mapping_rejects_out_of_range_projection_without_slicing_in_the_fixture() -> None:
    mapping = mapping_factory().create(
        {
            "axis_scale": 0.4,
            "hold_s": 0.05,
            "joint_indices": [0, 1, 2, 3, 4, 5, 13],
            "pose_scale": 0.5,
        }
    )
    frame = DeviceFrame(
        "virtual.1",
        1,
        1,
        time.monotonic_ns(),
        True,
        1.0,
        {"axis.joint1": 0.0},
        {"button.deadman": True},
        {"pose.hand": DevicePose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), "device")},
    )
    with pytest.raises(ValueError, match="exceed"):
        mapping.map_frame(frame, _observation())
