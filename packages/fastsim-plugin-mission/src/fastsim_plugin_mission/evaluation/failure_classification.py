"""Classify public, explicit execution errors without inspecting private logs."""

EXECUTION_CODES = frozenset({'control_ik_failure', 'control_execution_failed', 'control_target_rejected'})
LEGACY_IK_MESSAGE = 'Model callback raised IKFailure; inspect model service logs'


def _explicit_execution_failure(item):
    failure = item.get('failure') or {}
    message = failure.get('message', '')
    code = message.removeprefix('callback_error:').split(';', 1)[0]
    return failure.get('error_type') == 'ModelServiceError' and (
        (message.startswith('callback_error:') and code in EXECUTION_CODES)
        or message == LEGACY_IK_MESSAGE
    )


def controller_failure(failures):
    if any(item.get('role') == 'data_consumer' for item in failures):
        return None
    controls = [item for item in failures if item.get('role') == 'control_producer']
    if not controls:
        return None
    primary = [item for item in controls if _explicit_execution_failure(item)]
    if not primary:
        return None
    proven_instances = {item.get('instance') for item in primary if item.get('instance')}
    secondary = []
    for item in controls:
        if item in primary:
            continue
        failure = item.get('failure') or {}
        instance = item.get('instance')
        # Core can report revocation caused by the same failed background
        # task as a second Host fault. It is secondary only when that exact
        # producer already has an explicit, public execution failure above.
        prefix = "plugin service '"
        suffix = "' denied instance '" + str(instance) + "': plugin background task failed"
        message = failure.get('message', '')
        if not (
            instance in proven_instances
            and failure.get('error_type') == 'PluginServiceRevokedError'
            and message.startswith(prefix) and message.endswith(suffix)
            and message[len(prefix):-len(suffix)]
            and "'" not in message[len(prefix):-len(suffix)]
        ):
            return None
        secondary.append(item)
    return dict(kind='controller_failure', source='public_plugin_runtime_snapshot',
                failures=controls, primary_execution_failures=primary, secondary_service_revocations=secondary)
