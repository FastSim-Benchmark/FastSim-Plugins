"""Run the minimal Mission project and print bounded public completion evidence."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

from fastsim.api import ApplicationState, open_plan
from fastsim.config import load_project


def run_demo(run_path: Path, *, timeout_s: float) -> dict[str, object]:
    compiler = load_project(run_path, offline_override=True).compiler()
    plan = compiler.compile_file(run_path).execution_plan
    deadline = time.monotonic() + timeout_s
    with open_plan(plan, timeout=timeout_s) as run:
        snapshot = run.start(timeout=timeout_s)
        status = run.plugin_status()
        while (
            snapshot.state is not ApplicationState.FAILED
            and status is not None
            and status.active_task_count != 0
            and time.monotonic() < deadline
        ):
            time.sleep(0.01)
            snapshot = run.snapshot()
            status = run.plugin_status()

        payload = {
            "active_tasks": None if status is None else status.active_task_count,
            "application_failures": [failure.message for failure in snapshot.failures],
            "application_state": snapshot.state.value,
            "ok": (
                snapshot.state is not ApplicationState.FAILED
                and not snapshot.failures
                and status is not None
                and status.active_task_count == 0
                and not status.failures
            ),
            "plan_digest": plan.digest,
            "plugin_failures": [] if status is None else [failure.message for failure in status.failures],
            "plugin_state": None if status is None else status.state.value,
        }
    return payload


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, default=Path(__file__).with_name("run.yaml"))
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()
    payload = run_demo(args.run.expanduser().resolve(), timeout_s=args.timeout)
    print(json.dumps(payload, ensure_ascii=False, sort_keys=True))
    return 0 if payload["ok"] is True else 1


if __name__ == "__main__":
    raise SystemExit(main())
