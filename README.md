# FastSim control plugins

This repository hosts independently released FastSim control-source packages.
It is a source workspace, not an aggregate runtime distribution.

Current packages:

- `fastsim-control-producer-kit`: optional source-neutral producer helpers;
- `fastsim-plugin-model`: Model plugin lifecycle shell;
- `fastsim-plugin-teleop`: Teleop plugin lifecycle shell;
- `fastsim-control-source-conformance`: reusable test helpers.

The two runtime packages publish exact `fastsim.components` and
`fastsim.plugins` entry points. The helper and conformance packages publish no
FastSim entry points. Model inference, hardware drivers, planning algorithms,
and backend verification are outside this repository checkpoint.

## Development

Use Python 3.11 and an installed FastSim wheel. Every package builds from its
own directory:

```bash
python -m build packages/fastsim-control-producer-kit
python -m build packages/fastsim-plugin-model
python -m build packages/fastsim-plugin-teleop
python -m build packages/fastsim-control-source-conformance
```

Run the repository tests with:

```bash
python -m pytest
python -m ruff check .
python -m ruff format --check .
```
