"""Locate evidence from a plain rollout or the last recovery execution."""

from pathlib import Path


def find_rollout(output):
    output = Path(output)
    single = output / "rollout"
    if single.is_dir():
        return single
    cases = output / "cases"
    recovery = sorted(cases.glob("*/execution-*/rollout"))
    direct = sorted(cases.glob("*/rollout"))
    candidates = recovery or direct
    return candidates[-1] if candidates else None
