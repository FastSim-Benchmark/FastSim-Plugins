"""One episode may use at most five minutes of simulation time."""

MAX_SIM_DURATION_S = 300.0


def evaluation_deadline_s(specification):
    return min(float(specification["expected_duration_s"]), MAX_SIM_DURATION_S)


def simulation_terminal_status(specification, sim_time_s):
    deadline = evaluation_deadline_s(specification)
    if sim_time_s + 1e-9 < deadline:
        return None
    return "simulation_time_limit" if deadline == MAX_SIM_DURATION_S else "simulation_budget_exhausted"
