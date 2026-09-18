"""Public frozen run clock for Mission contract fixtures."""

from fastsim.api.services import RUN_INFO_SERVICE_ID, RunInfoSnapshot


class RunClock:
    service_id = RUN_INFO_SERVICE_ID

    def __init__(self, scenario, *, physics_hz=60.0, rate_policy="exact"):
        identity = scenario.identity()
        self.snapshot = RunInfoSnapshot(
            identity.run_id, identity.plan_digest, "mission-test", "pybullet", physics_hz, rate_policy,
        )

    def get(self):
        return self.snapshot
