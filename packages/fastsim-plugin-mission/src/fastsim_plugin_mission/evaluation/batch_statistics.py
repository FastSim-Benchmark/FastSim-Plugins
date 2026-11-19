"""Per-atom and per-episode batch statistics; no fixed task count."""

import math

from .completion_policy import ANY_FLIP_SUCCESS, FRUIT_CURRENT_SUCCESS
from .time_budget import MAX_SIM_DURATION_S, simulation_duration_cap_s


def aggregate(samples, specs, records):
    expected = {s["sample_id"] for s in samples}
    if len(expected) != len(samples) or set(specs) != expected:
        raise ValueError("Sample/spec registry mismatch")
    fruit_counts = {len(s["atoms"]) for s in specs.values()
                    if s.get("aggregation", {}).get("success") == FRUIT_CURRENT_SUCCESS}
    if len(fruit_counts) > 1:
        raise ValueError("Fruit counts differ across samples; use a separate batch for each source fruit count")
    by_id = {}
    for row in records:
        key = row["sample_id"]
        if key in by_id or key not in expected:
            raise ValueError("Duplicate or out-of-manifest result")
        declared = {a["id"] for a in specs[key]["atoms"]}
        if set(row["actions"]) != declared:
            raise ValueError("Result must cover every YAML-declared atom exactly once")
        if not row["final"]:
            raise ValueError("Live prefixes must not enter batch statistics")
        by_id[key] = row
    registry = {}
    for sample_id, spec in specs.items():
        for atom in spec["atoms"]:
            key = atom["id"]
            if key in registry and registry[key]["kind"] != atom["kind"]:
                raise ValueError("Atomic id changes semantic type across samples: " + key)
            if key in registry and registry[key]["max_score"] != atom.get("max_score", 100):
                raise ValueError("Atomic score scale changes across samples: " + key)
            if key not in registry:
                registry[key] = dict(
                    id=key, label=atom["label"], kind=atom["kind"], max_score=atom.get("max_score", 100),
                    eligible_samples=[],
                )
            registry[key]["eligible_samples"].append(sample_id)

    def valid_result(score, success, validity):
        return (
            validity == "valid"
            and type(success) is bool
            and type(score) in (int, float)
            and math.isfinite(score)
            and 0 <= score <= 100
        )

    atom_stats = {}
    for key, item in registry.items():
        attempted = [by_id[s]["actions"][key] for s in item["eligible_samples"] if s in by_id]
        valid = [a for a in attempted if valid_result(a["score"], a.get("success"), a["validity"])
                 and a["score"] <= item["max_score"]]
        n = len(valid)
        total = len(item["eligible_samples"])
        successes = sum(a["success"] for a in valid)
        atom_stats[key] = dict(
            item,
            planned_count=total,
            completed_count=len(attempted),
            valid_completed_count=n,
            unknown_count=len(attempted) - n,
            pending_count=total - len(attempted),
            success_count=successes,
            failure_count=n - successes,
            mean_score=sum(a["score"] for a in valid) / n if n else None,
            success_rate=successes / n if n else None,
            final_mean_score=sum(a["score"] for a in valid) / total if n == total else None,
            final_success_rate=successes / total if n == total else None,
            scoring_complete=n == total,
        )
    valid = [r for r in records if valid_result(r["total_score"], r.get("success"), r["validity"])]
    n = len(valid)
    planned = len(samples)
    successes = sum(r["success"] for r in valid)
    aggregations = {key: spec.get("aggregation", {}).get("score", "mean") for key, spec in specs.items()}
    success_policies = {
        key: spec.get("aggregation", {}).get("success", "all_atoms_pass") for key, spec in specs.items()
    }
    modes = set(aggregations.values())
    return dict(
        schema="atomic-task-batch/1",
        planned_count=planned,
        completed_count=len(records),
        valid_completed_count=n,
        invalid_count=len(records) - n,
        pending_count=planned - len(records),
        success_count=successes,
        failure_count=n - successes,
        time_limit_failure_count=sum(r.get("time_limit_exceeded") is True for r in records),
        mean_score=sum(r["total_score"] for r in valid) / n if n else None,
        success_rate=successes / n if n else None,
        final_mean_score=sum(r["total_score"] for r in valid) / planned if n == planned else None,
        final_success_rate=successes / planned if n == planned else None,
        final=n == planned,
        execution_complete=len(records) == planned,
        atomic_task_count_by_sample={k: len(s["atoms"]) for k, s in specs.items()},
        score_aggregation_by_sample=aggregations,
        max_score_by_sample={key: spec.get("aggregation", {}).get("max_score", 100) for key, spec in specs.items()},
        success_policy_by_sample=success_policies,
        fruit_count_by_sample={key: len(spec["atoms"]) for key, spec in specs.items()
                               if success_policies[key] == FRUIT_CURRENT_SUCCESS},
        fruit_score_contract_by_sample={key: spec["fruit_score_contract"] for key, spec in specs.items()
                                        if spec.get("fruit_score_contract") is not None},
        atomic_tasks=atom_stats,
        episodes=list(records),
        policy=dict(
            atomic_score="individual physical rule",
            atomic_success="individual pass predicate",
            episode_score=(
                "100 times currently contained source-fruit count divided by declared source-fruit count; "
                "each contribution is 100/N, episode maximum 100, display rounding never enters scoring"
                if set(success_policies.values()) == {FRUIT_CURRENT_SUCCESS} else
                "sum of source box flip contributions; each box maximum 50; "
                "episode maximum is source box count times 50"
                if modes == {"sum"} else "arithmetic mean of all atoms declared for that episode"
                if modes == {"mean"} else "per-episode aggregation declared in score_aggregation_by_sample"
            ),
            episode_success=(
                "all source fruits currently satisfy stable plate containment; scores are revoked when a fruit leaves"
                if set(success_policies.values()) == {FRUIT_CURRENT_SUCCESS} else
                "any one box reaches stable 180 degrees within simulation deadline and no controller failure"
                if set(success_policies.values()) == {ANY_FLIP_SUCCESS}
                else "per-episode declared success policy; historical specifications default to all atoms"
                if {ANY_FLIP_SUCCESS, FRUIT_CURRENT_SUCCESS}.intersection(success_policies.values())
                else "all declared atoms pass within simulation deadline and no controller failure"
            ),
            max_sim_duration_s=max(map(simulation_duration_cap_s, specs.values()), default=MAX_SIM_DURATION_S),
            live_denominator="valid completed results; each atom reports its own denominator",
            unknown="preserved; never fabricated as zero",
        ),
    )
