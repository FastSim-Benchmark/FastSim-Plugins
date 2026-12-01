"""Default and versioned episode simulation-time budgets."""

MAX_SIM_DURATION_S = 300.0


def simulation_duration_cap_s(specification):
    if "scene019_profile" in specification:
        from .scene019_3d import MAX_SIM_DURATION_S as scene019_cap
        from .scene019_3d import LEGACY_PROFILE, PROFILE, expected_atom_ids

        ids = [atom["id"] for atom in specification["atoms"]]
        if specification["scene019_profile"] not in {LEGACY_PROFILE, PROFILE} or len(ids) != len(set(ids)) or set(ids) != expected_atom_ids():
            raise ValueError("Invalid Scene019 evaluation budget binding")
        return scene019_cap
    profile = specification.get('single_room_profile')
    if profile is not None:
        from .single_room import ATOM_IDS, LONG_BUDGETS_S, MODEL_PROFILES, PROFILE_VERSION
        task = profile.get('task') if isinstance(profile, dict) else None
        expected = ATOM_IDS.get(MODEL_PROFILES.get(task, task)) if isinstance(task, str) else None
        if (not isinstance(profile, dict) or profile.get('version') != PROFILE_VERSION or expected is None
                or tuple(atom['id'] for atom in specification.get('atoms', ())) != expected):
            raise ValueError('Invalid single-room scoring profile')
        return LONG_BUDGETS_S.get(profile['task'], MAX_SIM_DURATION_S)
    return MAX_SIM_DURATION_S


def evaluation_deadline_s(specification):
    return min(float(specification["expected_duration_s"]), simulation_duration_cap_s(specification))


def simulation_terminal_status(specification, sim_time_s):
    deadline = evaluation_deadline_s(specification)
    if sim_time_s + 1e-9 < deadline:
        return None
    return "simulation_time_limit" if deadline == simulation_duration_cap_s(specification) else "simulation_budget_exhausted"
