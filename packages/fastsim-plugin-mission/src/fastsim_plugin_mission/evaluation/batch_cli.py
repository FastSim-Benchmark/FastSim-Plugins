"""Mission's portable YAML evaluation entry point."""

import argparse
import threading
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
    web.add_argument("--port", type=int, default=8765)
    replay = commands.add_parser("finalize")
    replay.add_argument("episode", type=Path)
    args = parser.parse_args()
    if args.command == "run":
        from .batch import run_batch

        if args.port:
            from .batch_config import load_config
            from .dashboard import serve

            root = load_config(args.config)["output_directory"]
            threading.Thread(target=serve, args=(root,), kwargs={"port": args.port}, daemon=True).start()
        run_batch(args.config, resume=args.resume)
    elif args.command == "serve":
        from .dashboard import serve

        serve(args.batch, host=args.host, port=args.port)
    else:
        from .artifacts import read_json
        from .atomic_finalize import finalize

        episode = read_json(args.episode / "admission/episode.json")
        finalize(args.episode, episode["specification"], read_json(args.episode / "run-result.json"))


if __name__ == "__main__":
    main()
