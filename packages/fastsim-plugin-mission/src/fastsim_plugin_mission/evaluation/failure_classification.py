"""Classify public, explicit execution errors without inspecting private logs."""

EXECUTION_CODES = frozenset({'control_ik_failure', 'control_execution_failed', 'control_target_rejected'})
LEGACY_IK_MESSAGE = 'Model callback raised IKFailure; inspect model service logs'


def controller_failure(failures):
    if any(item.get('role') == 'data_consumer' for item in failures):
        return None
    controls = [item for item in failures if item.get('role') == 'control_producer']
    if not controls:
        return None
    for item in controls:
        failure = item.get('failure') or {}
        message = failure.get('message', '')
        code = message.removeprefix('callback_error:').split(';', 1)[0]
        if not (failure.get('error_type') == 'ModelServiceError' and
                ((message.startswith('callback_error:') and code in EXECUTION_CODES) or
                 message == LEGACY_IK_MESSAGE)):
            return None
    return dict(kind='controller_failure', source='public_plugin_runtime_snapshot', failures=controls)
