"""FSR-backed mock inference through the normal model SDK service.

Only robot joint commands are returned. Recorded object states, attachments,
controller results and success labels are never applied to the new simulation.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path


class RecordedJointPolicy:
    def __init__(self, configuration):
        self.configuration = configuration
        self.cache = {}

    def load(self, sample_id):
        import numpy as np
        import inspect
        from fastsim_recording_format import FSRReader, FSRTypedReader, resolve_terminal_branch

        if sample_id in self.cache:
            return self.cache[sample_id]
        cfg = self.configuration["samples"][sample_id]
        path = Path(cfg["fsr"])
        with path.open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != cfg["sha256"]:
                raise ValueError("Mock policy FSR digest mismatch")
        axes = tuple(cfg["axes"])
        if len(set(axes)) != len(axes):
            raise ValueError("Duplicate policy axes")
        positions = dict(cfg["initial_positions"])
        expected_units = {
            name: unit
            for target in cfg["targets"].values()
            for name, unit in zip(target["axes"], target["units"], strict=True)
        }
        points = [(0.0, [positions[k] for k in axes])]
        count = 0
        with path.open("rb") as stream:
            options = {"validation": "finalized"} if "validation" in inspect.signature(FSRReader).parameters else {}
            reader = FSRReader(stream, **options)
            typed = FSRTypedReader.from_validated_reader(reader)
            branch = resolve_terminal_branch(reader)
            for ref in reader.iter_records("control.applied"):
                if not branch.contains(ref.record_sequence):
                    continue
                record = typed.read(ref)
                command = record.decoded
                for track in command["commands"]:
                    if track["resource"]["entity_id"] != cfg["robot_entity_id"]:
                        raise ValueError("Mock inference cannot control non-robot entities")
                    if track["command_space"] != "joint.position@1":
                        raise ValueError("Mock policy requires recorded joint position commands")
                    unknown = set(track["axes"]) - set(axes)
                    if unknown:
                        raise ValueError("Unmapped FSR axes: " + str(sorted(unknown)))
                    if tuple(track["units"]) != tuple(expected_units[axis] for axis in track["axes"]):
                        raise ValueError("Applied control units differ from the admitted robot binding")
                    positions.update(zip(track["axes"], track["values"], strict=True))
                points.append((float(command["apply_sim_time_s"]), [positions[k] for k in axes]))
                count += 1
        if not count:
            raise ValueError("No applied robot control in FSR")
        times = np.asarray([t for t, _ in points])
        if np.any(np.diff(times) < 0):
            raise ValueError("FSR control timeline regressed")
        value = (cfg, times, np.asarray([q for _, q in points]))
        self.cache[sample_id] = value
        return value

    def __call__(self, observation):
        import numpy as np
        from fastsim_model import ActionBatch, Actions

        cfg, times, joints = self.load(observation.instruction)
        hz = cfg["physics_hz"]
        requested = observation.sim_time_s + np.arange(1, cfg.get("horizon_frames", 31) + 1) / hz
        indices = np.maximum(0, np.searchsorted(times, requested, side="right") - 1)
        rows = joints[indices]
        tracks = []
        for name, target in cfg["targets"].items():
            columns = [cfg["axes"].index(axis) for axis in target["axes"]]
            tracks.append(Actions(rows[:, columns], 1 / hz, target=name, units=tuple(target["units"])))
        audit = dict(
            event="fsr_mock_inference",
            sample_id=observation.instruction,
            run_id=observation.run_id,
            observation_id=observation.observation_id,
            sim_tick=observation.sim_tick,
            sim_time_s=observation.sim_time_s,
            requested_source_times_s=requested.tolist(),
            selected_source_times_s=times[indices].tolist(),
            output_sha256=hashlib.sha256(rows.tobytes()).hexdigest(),
            source_sha256=cfg["sha256"],
            physical_state_restoration=False,
        )
        log = Path(cfg["audit"])
        # A reused service must never mix validation runs into a formal Run's audit.
        run_key = hashlib.sha256(observation.run_id.encode()).hexdigest()[:16]
        log = log.with_name(log.stem + "-" + run_key + log.suffix)
        log.parent.mkdir(parents=True, exist_ok=True)
        with log.open("a") as stream:
            stream.write(json.dumps(audit) + "\n")
        return ActionBatch(tuple(tracks))


def main():
    from fastsim_model import serve

    parser = argparse.ArgumentParser()
    parser.add_argument("configuration", type=Path)
    parser.add_argument("--port", type=int, default=9027)
    args = parser.parse_args()
    policy = RecordedJointPolicy(json.loads(args.configuration.read_text()))
    serve(
        policy,
        host="127.0.0.1",
        port=args.port,
        model_name="fsr-joint-mock-inference",
        request_timeout_s=180,
        session_timeout_s=3600,
    )


if __name__ == "__main__":
    main()
