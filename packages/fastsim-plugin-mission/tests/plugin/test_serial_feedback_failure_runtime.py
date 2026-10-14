"""Feedback failure evidence uses the normal fatal-publication worker channel."""

import asyncio

from fastsim_plugin_mission import plugin as mission_module

from . import test_serial_command_revalidation as fixtures


def test_feedback_snapshot_is_published_before_the_original_fatal_without_new_sdk_frames(monkeypatch, tmp_path):
    configured = fixtures._configured_plugin
    original_thread = mission_module.MissionPlugin._run_retained_thread
    error = RuntimeError("joint feedback command admission budget exhausted: diagnosed failure")
    published, worker_results = [], []

    async def configure(*args, **kwargs):
        result = await configured(*args, **kwargs)
        plugin, _, lease, _, _ = result
        original_publish = plugin._publish

        def publish(topic, payload):
            if topic == "mission.revolute_door.preflight" and payload["next"] == "failed":
                assert len(plugin._session.submissions) == 1
                assert not lease.closed and not lease.revalidation.closed
                assert worker_results and isinstance(worker_results[-1], mission_module._RejectedDoorPreflight)
                published.append(payload)
            original_publish(topic, payload)

        plugin._publish = publish
        return result

    async def threaded(self, label, function, *args, **kwargs):
        if label.startswith("wholebody-step:") and args[0].steps == 1:
            execution, _state = args

            def fail(captured):
                execution._failed_preflight_diagnostics = {
                    "serial_feedback_failed": True, "serial_policy_failed": False, "preflight_failed": False,
                    "sim_time_s": captured.timestamp, "raw_model_positions": dict(captured.positions),
                    "feedback_guard_attempts": [], "feedback_final_guard_candidate_model_positions": None,
                    "failure_message": str(error),
                }
                execution.close()
                raise error

            execution.step = fail
            result = await original_thread(self, label, function, *args, **kwargs)
            worker_results.append(result)
            return result
        return await original_thread(self, label, function, *args, **kwargs)

    monkeypatch.setattr(fixtures, "_configured_plugin", configure)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    run = asyncio.run(fixtures.run_case(monkeypatch, tmp_path))
    assert run.failure is error and len(published) == 1
    assert len(run.session.submissions) == len(run.attempts) == 1 and not run.jaw_calls
    assert published[0]["diagnostics"]["serial_feedback_failed"] is True
    assert published[0]["diagnostics"]["serial_policy_failed"] is False
    assert published[0]["diagnostics"]["preflight_failed"] is False
    assert published[0]["diagnostics"]["feedback_final_guard_candidate_model_positions"] is None
    assert run.executions[0].closed and run.executions[0].solver_steps == 1
    assert all(seal.closed for seal in run.seals)
