import pytest

from fastsim_plugin_mission.evaluation.failure_classification import LEGACY_IK_MESSAGE, controller_failure


def fault(instance, error_type, message, role="control_producer"):
    return dict(instance=instance, role=role, source="plugin", failure=dict(error_type=error_type, message=message))


def execution(instance="model"):
    return fault(instance, "ModelServiceError", LEGACY_IK_MESSAGE)


def revocation(instance="model", denied="model"):
    return fault(instance, "PluginServiceRevokedError",
                 f"plugin service 'fastsim.event.publish@1' denied instance '{denied}': plugin background task failed")


def test_same_failed_producer_revocation_keeps_explicit_execution_failure():
    primary, secondary = execution(), revocation()
    result = controller_failure([secondary, primary])
    assert result["primary_execution_failures"] == [primary]
    assert result["secondary_service_revocations"] == [secondary]
    assert result["failures"] == [secondary, primary]


@pytest.mark.parametrize("failures", [
    [revocation()],
    [fault("model", "ModelServiceError", "Model callback raised RuntimeError; inspect model service logs"),
     revocation()],
    [execution(), revocation("other", "other")],
    [execution(), revocation("model", "other")],
    [execution(), fault("model", "PluginServiceRevokedError", "access revoked for another reason")],
    [execution(), fault("model", "TimeoutError", "cleanup timed out")],
    [execution(), fault("record", "PluginServiceRevokedError", "record failed", role="data_consumer")],
])
def test_unproven_or_independent_faults_remain_unknown(failures):
    assert controller_failure(failures) is None
