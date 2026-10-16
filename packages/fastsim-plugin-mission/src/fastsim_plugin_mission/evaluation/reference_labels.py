"""Optional dataset group/label comparisons, separate from physical scoring."""


def compare_labels(episodes, results):
    by_id = {row["sample_id"]: row for row in results}
    groups = {}
    mismatches = []
    for episode in episodes:
        group = episode.get("task_family", episode.get("group"))
        if group is None:
            continue
        item = groups.setdefault(
            str(group),
            dict(
                planned_count=0,
                completed_count=0,
                valid_completed_count=0,
                success_count=0,
                scores=[],
                labelled_count=0,
                compared_count=0,
                agreement_count=0,
                reference_success_count=0,
            ),
        )
        item["planned_count"] += 1
        expected = episode.get("expected_success")
        labelled = type(expected) is bool
        if labelled:
            item["labelled_count"] += 1
            item["reference_success_count"] += int(expected)
        row = by_id.get(episode["id"])
        if row is None:
            continue
        item["completed_count"] += 1
        if row["validity"] != "valid" or type(row.get("success")) is not bool or row.get("total_score") is None:
            continue
        item["valid_completed_count"] += 1
        item["success_count"] += int(row["success"])
        item["scores"].append(row["total_score"])
        if labelled:
            item["compared_count"] += 1
            item["agreement_count"] += int(expected == row["success"])
            if expected != row["success"]:
                mismatches.append(
                    dict(
                        sample_id=episode["id"],
                        reference_success=expected,
                        observed_success=row["success"],
                        total_score=row["total_score"],
                    )
                )
    for item in groups.values():
        n, scores = item["valid_completed_count"], item.pop("scores")
        item.update(
            mean_score=sum(scores) / n if n else None,
            success_rate=item["success_count"] / n if n else None,
            reference_agreement=item["agreement_count"] / item["compared_count"] if item["compared_count"] else None,
            unknown_count=item["completed_count"] - n,
            pending_count=item["planned_count"] - item["completed_count"],
        )
    return dict(groups=groups, mismatches=mismatches, labels_used_for_scoring=False)
