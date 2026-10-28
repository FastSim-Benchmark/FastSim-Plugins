"""Mission's portable YAML evaluation entry point."""

import argparse
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    run = commands.add_parser("run")
    run.add_argument("config", type=Path)
    run.add_argument("--resume", action="store_true")
    run.add_argument("--port", type=int)
    run.add_argument("--no-dashboard", action="store_true",
                     help="Keep this internal execution unit off the shared dashboard")
    series = commands.add_parser("series", help="Run standard batches as one ordered canonical evaluation collection")
    series.add_argument("config", type=Path)
    series.add_argument("--resume", action="store_true")
    analysis = commands.add_parser("analyze", help="Compile source YAML tasks without inference or simulation")
    analysis.add_argument("config", type=Path)
    analysis.add_argument("--output", type=Path, required=True)
    analysis.add_argument("--compile-runtime", action="store_true", help="Also check runtime registry/dependency compatibility without starting the simulator")
    for name in ("split-groups", "run-groups"):
        grouped = commands.add_parser(name, help="Keep each task family in an independent batch")
        grouped.add_argument("config", type=Path)
        grouped.add_argument("--output", type=Path, required=True)
        grouped.add_argument("--field", default="task_family")
        if name == "run-groups":
            grouped.add_argument("--only", action="append")
            grouped.add_argument("--resume", action="store_true")
    web = commands.add_parser("serve")
    web.add_argument("batch", type=Path)
    web.add_argument("--host", default="127.0.0.1")
    web.add_argument("--port", type=int, default=8766)
    web.add_argument("--state-file", type=Path, help=argparse.SUPPRESS)
    replay = commands.add_parser("finalize")
    replay.add_argument("episode", type=Path)
    rebuild = commands.add_parser("rebuild-exports", help="Recover images/videos from settled results without inference")
    rebuild.add_argument("batch", type=Path)
    revise = commands.add_parser("resettle", help="Create a traceable settlement revision using saved same-run evidence")
    revise.add_argument("batch", type=Path)
    revise.add_argument("--output", type=Path, required=True)
    portal = commands.add_parser("serve-results", help="Serve running and historical batches from one results root")
    portal.add_argument("root", type=Path)
    portal.add_argument("--host", default="127.0.0.1")
    portal.add_argument("--port", type=int, default=8767)
    upload = commands.add_parser("upload-results", help="Publish a completed batch to an explicit OSS prefix")
    upload.add_argument("batch", type=Path)
    upload.add_argument("--destination", required=True)
    upload.add_argument("--endpoint")
    args = parser.parse_args()
    if args.command == "resettle":
        from .resettle import resettle

        print("RESETTLED", resettle(args.batch, args.output))
    elif args.command == "rebuild-exports":
        from .rebuild_exports import rebuild

        summary = rebuild(args.batch)
        print("EXPORTS_COMPLETE", summary["mean_score"], summary["success_rate"])
    elif args.command == "serve-results":
        from .result_portal import serve

        serve(args.root, host=args.host, port=args.port)
    elif args.command == "upload-results":
        from .result_store import upload

        result = upload(args.batch, args.destination, endpoint=args.endpoint)
        print("UPLOADED_RESULTS", result["manifest_uri"])
    elif args.command in {"split-groups", "run-groups"}:
        from .task_groups import run_groups, split_groups

        if args.command == "run-groups":
            run_groups(args.config, args.output, field=args.field, only=args.only, resume=args.resume)
        else:
            result = split_groups(args.config, args.output, field=args.field)
            print("TASK_GROUPS", [(g["task"], g["planned_count"]) for g in result["groups"]])
    elif args.command == "analyze":
        from .analyze import analyze_batch

        report = analyze_batch(args.config, args.output, compile_runtime=args.compile_runtime)
        print("YAML_ANALYSIS", args.output.resolve(), len(report["episodes"]), "episodes; no LLM")
    elif args.command == "series":
        from .series import run_series

        run_series(args.config, resume=args.resume)
    elif args.command == "run":
        from .batch import run_batch

        run_batch(args.config, resume=args.resume, dashboard_port=args.port,
                  dashboard_enabled=False if args.no_dashboard else None)
    elif args.command == "serve":
        from .dashboard import serve

        serve(args.batch, host=args.host, port=args.port, state_file=args.state_file)
    else:
        from .artifacts import read_json
        from .atomic_finalize import finalize

        episode = read_json(args.episode / "admission/episode.json")
        finalize(args.episode, episode["specification"], read_json(args.episode / "run-result.json"))


if __name__ == "__main__":
    main()
