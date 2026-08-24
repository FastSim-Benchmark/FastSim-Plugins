# Minimal PyBullet Mission demo

This project loads a physical one-joint URDF through the real UniRoboSim
PyBullet provider. FastSim Mission reads the locked
`scenario.behavior.task`, seeds commanded state from the locked Scenario, and sends one
`joint.position@1` control command that moves `joint1` from `0.0` to `0.75`
radians.

Run from this directory after installing FastSim, FastSim Mission,
`unirobosim==0.9.1`, `unirobosim-pybullet==0.9.0`, and `pybullet==3.2.7` into a
Python 3.11 environment:

```bash
FASTSIM_CORE=/absolute/path/to/FastSim
python3.11 -m venv .venv
.venv/bin/python -m pip install \
  'git+https://github.com/GitHofee/UniRoboSim.git@e53afd6664cae7a86a1e54b2c970cbfedf02d6c6' \
  'git+https://github.com/GitHofee/UniRoboSim-pybullet.git@fa3154e3a2f7aacba95ede41dec141cf358aaab7' \
  "$FASTSIM_CORE" \
  ../../../fastsim-control-producer-kit \
  ../..

source .venv/bin/activate
fastsim config validate run.yaml --offline --json
fastsim plugins diagnose run.yaml --offline --json
fastsim config lock run.yaml --output run.lock.yaml --offline --json
fastsim config verify-lock run.lock.yaml --offline --json
fastsim run run.yaml --lock run.lock.yaml --offline --duration 2 --timeout 10 --json
python verify_demo.py
```

The backend runs in PyBullet DIRECT mode, so the demonstration is headless and
does not open a native window. `verify_demo.py` uses only the public FastSim
facade and succeeds only when the Mission background Task has completed and
both the application and plugin failure lists are empty.
