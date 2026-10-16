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
    web = commands.add_parser("serve")
    web.add_argument("batch", type=Path)
    web.add_argument("--host", default="127.0.0.1")
    web.add_argument("--port", type=int, default=8766)
    web.add_argument("--state-file", type=Path, help=argparse.SUPPRESS)
    replay = commands.add_parser("finalize")
    replay.add_argument("episode", type=Path)
    args = parser.parse_args()
    if args.command == "run":
        from .batch import run_batch

        run_batch(args.config, resume=args.resume, dashboard_port=args.port)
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
