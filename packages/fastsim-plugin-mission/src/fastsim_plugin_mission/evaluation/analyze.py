"""Cloud-safe preflight: compile and explain source YAML without model inference."""

from pathlib import Path

import yaml

from .artifacts import atomic_bytes, write_json
from .batch_config import admit, load_config


def analyze_batch(config_path, output, *, compile_runtime=False):
    cfg = load_config(config_path)
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    rows = []
    for index, episode in enumerate(cfg["episodes"], 1):
        admitted = admit(episode, cfg)
        runtime_path, runtime_identity = None, None
        if compile_runtime:
            from .cli_runner import prepare_episode_run

            # Use the same final input builder as the public CLI runner.  A
            # model-only compile misses observer/specification/Record contracts
            # and can accept a Run that the actual evaluation cannot start.
            runtime_episode = dict(
                admitted,
                episode_id=index,
                output=str(output / f"{index:03d}-runtime"),
                project=admitted.get("project", cfg.get("project")),
                cameras=cfg["cameras"],
                capture_hz=cfg.get("capture_hz", 30),
                render_quality=cfg.get("render_quality"),
                wall_timeout_s=cfg.get("wall_timeout_s", 1800),
                evaluation_mode=cfg.get("evaluation_mode", "model_inference"),
            )
            runtime_path, runtime_identity = prepare_episode_run(runtime_episode)
        spec = admitted["specification"]
        audit = spec.get("source_action_audit")
        row = dict(
            sample_id=episode["id"],
            parser=spec["parser"],
            provenance=admitted["provenance"],
            atomic_task_count=len(spec["atoms"]),
            atoms=spec["atoms"],
            source_action_audit=audit,
            project=admitted.get("project", cfg.get("project")),
            native_binding=admitted.get("native_binding"),
            runtime_compiled=compile_runtime,
        )
        runtime_report = {}
        if runtime_identity is not None:
            runtime_report = dict(
                runtime_compile_scope="final_mission_cli_input",
                runtime_run_yaml=str(runtime_path),
                runtime_plan_digest=runtime_identity["plan_digest"],
                runtime_identity=runtime_identity,
            )
            row.update(runtime_report)
        write_json(output / f"{index:03d}-decomposition.json", row)
        atomic_bytes(
            output / f"{index:03d}-spec.yaml", yaml.safe_dump(spec, sort_keys=False, allow_unicode=True).encode()
        )
        lines = [
            "# YAML任务拆解",
            "",
            "解析在Plugin内完成，不调用大模型或推理服务。",
            "",
            "- 源YAML：" + admitted["source_yaml"],
            "- 解析器：" + spec["parser"],
            "- 语义任务数：" + str(len(spec["atoms"])),
            "",
            "| 顺序 | 评测任务 | 来源节点 |",
            "| --- | --- | --- |",
        ]
        for n, atom in enumerate(spec["atoms"], 1):
            lines.append(f"| {n} | {atom['kind']} | {', '.join(atom.get('source_nodes', []))} |")
        if audit:
            lines.extend(["", "| 源动作节点 | 动作库类型 | 处理方式 | 对应评测项 |", "| --- | --- | --- | --- |"])
            for node in audit["nodes"]:
                lines.append(
                    f"| {node['node_id']} | {node['action_type']} | {node['disposition']} | "
                    f"{', '.join(node['atomic_ids'])} |"
                )
        atomic_bytes(output / f"{index:03d}-decomposition.md", ("\n".join(lines) + "\n").encode())
        rows.append(
            dict(
                sample_id=episode["id"],
                atomic_task_count=len(spec["atoms"]),
                task_kind_counts=audit["task_kind_counts"] if audit else {},
                source_action_node_count=audit["source_action_node_count"] if audit else None,
                project=admitted.get("project", cfg.get("project")),
                native_binding=admitted.get("native_binding"),
                runtime_compiled=compile_runtime,
                **runtime_report,
            )
        )
    report = dict(schema="yaml-semantic-analysis/1", runtime_llm_required=False, episodes=rows)
    write_json(output / "analysis.json", report)
    return report
