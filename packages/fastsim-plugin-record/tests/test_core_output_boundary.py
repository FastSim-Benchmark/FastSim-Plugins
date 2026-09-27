from __future__ import annotations

import io
import re
from pathlib import Path

import pytest
from fastsim.api.output import RunOutputPolicy, RunOutputValidationReceipt
from fastsim.application.output import RunOutputManager
from fastsim_recording_format import FSRReader

from fastsim_plugin_record.config import BatchingConfig
from fastsim_plugin_record.lanes import BoundedLane
from fastsim_plugin_record.model import CaptureItem, LaneName, OverloadPolicy, PublishStatus, StreamSpec
from fastsim_plugin_record.worker import RecordWorker


class _Token:
    def __init__(self) -> None:
        self.active = True

    def require_active(self, service_id: str) -> None:
        if not self.active:
            raise self.revoked_error(service_id)

    def revoked_error(self, service_id: str) -> RuntimeError:
        return RuntimeError(f"revoked service: {service_id}")


@pytest.mark.parametrize("output_name", ["boundary.fsr", "auto"])
def test_record_worker_commits_through_real_core_opaque_readback_boundary(tmp_path: Path, output_name: str) -> None:
    policy = RunOutputPolicy(tmp_path)
    manager = RunOutputManager(policy, run_id="record-output-boundary", run_name="record")
    token = _Token()
    transaction = manager.scoped_grant("record", token).begin_primary(
        output_name,
        "fastsim-recording/1",
        "record-boundary-primary",
    )
    lease = transaction.open_stream()
    lane = BoundedLane(
        LaneName.CRITICAL,
        max_items=8,
        max_bytes=1 << 20,
        overload=OverloadPolicy.FAIL_RUN,
        all_streams_optional=False,
    )
    stream = StreamSpec(
        "boundary.control",
        "boundary-control/1",
        LaneName.CRITICAL,
        True,
        {"schema": "boundary-control/1"},
    )
    worker = RecordWorker(
        lease=lease,
        lanes=(lane,),
        streams=(stream,),
        manifest={"run_id": "record-output-boundary"},
        batching=BatchingConfig(8, 1 << 20, 1.0),
    )
    try:
        worker.start()
        assert worker.wait_ready(2.0)
        assert (
            lane.try_publish(CaptureItem("boundary.control", 1, 1, 1, 0, 0.0, b"joint-target", 12))
            is PublishStatus.ACCEPTED
        )
        worker.notify()
        worker.request_finalize(last_record_sequence=1, completion={"status": "complete"})
        assert worker.wait_written(2.0)
        assert worker.failure is None

        transaction.seal(lease)
        readback = transaction.open_readback()
        worker.provide_readback(readback)
        assert worker.wait_validated(2.0)
        worker.join(2.0)
        assert worker.failure is None
        validation = worker.validation_receipt
        assert type(validation) is RunOutputValidationReceipt
        transaction.confirm_validation(readback, validation)
        commit = transaction.commit()

        if output_name == "auto":
            assert re.fullmatch(r"\d{8}_\d{6}_\d{3}\.fsr", commit.logical_name)
        else:
            assert commit.logical_name == output_name
        assert commit.logical_name == transaction.logical_name
        assert sorted(path.name for path in tmp_path.iterdir()) == [commit.logical_name]
        payload = (tmp_path / commit.logical_name).read_bytes()
        reader = FSRReader(io.BytesIO(payload))
        assert reader.read_payload(reader.records()[0]) == b"joint-target"
        assert commit.bytes_written == len(payload)
        assert commit.sha256 == validation.content_sha256
    finally:
        if worker.is_alive:
            worker.cancel()
            worker.join(2.0)
        manager.close()
        policy.close()
