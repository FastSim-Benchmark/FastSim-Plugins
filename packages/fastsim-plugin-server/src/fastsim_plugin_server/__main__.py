"""Run ``python -m fastsim_plugin_server`` as the safe single-worker CLI."""

from .cli import main

raise SystemExit(main())
