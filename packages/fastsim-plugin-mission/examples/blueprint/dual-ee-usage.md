# Simultaneous end-effector planning

[English](dual-ee-usage.md) | [简体中文](dual-ee-usage.zh-CN.md)

This interface plans targets for two or more end effectors of one robot together in one cuRobo request, producing one joint trajectory and one control submission. This guide targets the [FastSim-Plugins main source branch](https://github.com/FastSim-Benchmark/FastSim-Plugins/tree/main/packages/fastsim-plugin-mission), whose current Mission source version is `0.1.27`; this does not imply a PyPI release. Use a source revision containing the implementation.

## Install the main source

First follow the project installation instructions to prepare compatible FastSim, Isaac Lab and the project cuRobo fork in `isaac6`. The commands below install this repository's Producer Kit and Mission only. Do not substitute a same-named cuRobo package from another source for the project fork.

Run these commands from the directory where you want to store the repository:

```bash
conda run -n isaac6 git clone --branch main https://github.com/FastSim-Benchmark/FastSim-Plugins.git
conda run -n isaac6 python -m pip install -e FastSim-Plugins/packages/fastsim-control-producer-kit -e FastSim-Plugins/packages/fastsim-plugin-mission
conda run -n isaac6 python -c "import importlib.metadata as m; import fastsim_plugin_mission as mission; print(m.version('fastsim-plugin-mission')); print(mission.__file__)"
```

For an existing main checkout, skip the clone and replace the relative installation paths with that checkout's location. The installed version should be `0.1.27`, and the import location should point into that checkout's `packages/fastsim-plugin-mission/src`. Installing the source does not supply scenes, robot assets, OSS verification or a complete Run configuration.

## Prerequisites

- An existing Run declares the robot, scene, Mission plugin and a complete `fastsim-robot/2` model. The model contains all independent robot joints, and `plugins.mission.config.robots.g2.tool_frames` includes the two tool names used below.
- `solver_profile: curobo` selects an existing cuRobo solver configuration for this robot. Replace `g2`, `curobo` and the tool names with the names in your Run. One Motion selects one profile; that profile's `motion.lock_joints` must leave both arms available for planning.
- Joints shared by the two chains, such as the base, waist or torso, each appear once in the complete configuration vector `q`. Both tool targets constrain this same `q`; independently planned arm trajectories are not combined afterward. Unlocked shared joints may participate in the solve. Locked joints keep their captured positions. Locking arm joints does not keep a hand fixed in world space when the base moves.
- `motion.lock_joints` and Action/Motion `constraints` resolve to one global set of holds and limits. Motion overrides take precedence over Action overrides, and explicit constraints override profile defaults. Check physical limits and control grants when unlocking shared joints. Separate Actions requesting the same physical joint wait for resources rather than writing different targets concurrently.
- Before physical execution, perform the project's OSS preflight: use the locally configured credentials to access the required bucket and objects directly, and verify manifests, object versions, SHA-256, local copies and dependency references. Stop on failure. This document contains no credentials and does not replace that verification.

See [fixed models](../../docs/interfaces/fixed-model.md) and [robot configuration](../../docs/reference/robot-configuration.md) for model configuration.

## Standard move Action

The following is a complete, parseable `mission-blueprint/3` Blueprint with illustrative coordinates. `position` uses metres, `quaternion` uses `[w, x, y, z]`, and `frame: world` selects world coordinates. Replace the poses with reachable targets for the actual model, initial state and scene.

```yaml
schema: mission-blueprint/3
name: dual-ee-move
entry: move_both
move_both:
  kind: action
  action:
    type: move
    robot: g2
    solver_profile: curobo
    targets:
      left_gripper_center:
        name: world_to_left_gripper_center
        pose:
          source: inline
          frame: world
          data:
            - name: left-goal
              position: [0.55, 0.25, 1.0]
              quaternion: [1.0, 0.0, 0.0, 0.0]
        trans: []
      right_gripper_center:
        name: world_to_right_gripper_center
        pose:
          source: inline
          frame: world
          data:
            - name: right-goal
              position: [0.55, -0.25, 1.0]
              quaternion: [1.0, 0.0, 0.0, 0.0]
        trans: []
```

Place the entire Blueprint mapping under `scenario.behavior.task` in an **existing complete Run**. The Blueprint alone is not a Run containing robot assets and plugin configuration. The repository also includes the equivalent fragment [dual-ee-move.yaml](dual-ee-move.yaml). Run an offline check from the Mission package directory:

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/dual-ee-move.yaml --json
```

After preparing robot assets, OSS verification, solver configuration and control grants, execute the merged Run file:

```bash
conda run -n isaac6 fastsim run run.yaml
```

Structural validation does not establish reachability, collision safety or physical task success.

## multi_pose in a custom Action

Use the following complete Blueprint when composing other sequential Motions in the same Action. `kind: multi_pose` belongs inside the custom Action's `motions` and still issues one simultaneous planning request.

```yaml
schema: mission-blueprint/3
name: dual-ee-custom
entry: move_both
move_both:
  kind: action
  action:
    type: custom
    robot: g2
    motions:
      - name: move_both
        kind: multi_pose
        robot: g2
        solver_profile: curobo
        targets:
          left_gripper_center:
            name: world_to_left_gripper_center
            pose:
              source: inline
              frame: world
              data:
                - name: left-goal
                  position: [0.55, 0.25, 1.0]
                  quaternion: [1.0, 0.0, 0.0, 0.0]
            trans: []
          right_gripper_center:
            name: world_to_right_gripper_center
            pose:
              source: inline
              frame: world
              data:
                - name: right-goal
                  position: [0.55, -0.25, 1.0]
                  quaternion: [1.0, 0.0, 0.0, 0.0]
            trans: []
```

## Targets and limits

- `targets` requires at least two declared tools, with exactly one final deterministic pose per tool. Existing single-target `ee` + `pose` / `target` forms remain supported. A request cannot mix those fields with `targets`.
- The native MissionPlugin resolves `world`, `robot`, `ee`, `object` and `object_link` references, plus deterministic constant or lookup transforms, from one capture. Local/remote pose sources are frozen during admission; each tool must still have exactly one candidate.
- Multi-tool Motions reject sampled transforms, including `samples: 1`, and do not accept `hold_axis`, `withdrawal` or boundary-collision options. Splitting a request into independent arm plans does not provide simultaneous planning with those behaviors.
- Both endpoint targets must be satisfied together. This interface does not preserve the hands' relative pose throughout the path or supply insertion, force-control or closed-chain constraints. Independent payload collision support is outside its scope; the existing single-payload restriction remains.
- An incomplete target, failed plan or cancellation cannot submit a partial trajectory for the other hand. Completion checks read all targeted tools from the same fresh capture.
- The retained synchronous Task runtime supports world targets without `trans`; dynamic references and transforms require the native Run path described above. The retained older asynchronous Task runtime explicitly rejects multi-tool Motions.

## Verification performed

The full Mission `0.1.27` source test run reported **6,405 passed, 2 failed and 41 skipped**. Both failures came from the unavailable `fastsim_model` module; the full suite was not green. Skips include some native backend, asset and CUDA integrations.

An additional native cuRobo synthetic shared-parent regression reported **1 passed in 7.69 seconds**. Its two branches share one parent joint and verify the complete `q`, simultaneous tool goals, output trajectory and rejection of conflicting goals as a whole. This is numerical evidence on a synthetic model, **not physical dual-arm acceptance in a G2 scene**. Interface tests also cover one joint planning request and control submission, hold conflicts, failure without partial execution, cancellation and completion checks for both tools in one capture.

The example blueprint's offline compilation, Ruff checks on all 131 changed Python files and the `0.1.27` wheel build passed. Full-package Ruff still reports 67 issues, and strict mypy reports 892 errors. Repository-level contract tests reported **45 passed, 11 failed and 1 skipped**, with failures involving old version and CLI assertions, trusted configuration paths and scanning ignored dependency directories; these checks are not green.

This verification read the current source directly; the existing Mission installation metadata in `isaac6` remains `0.1.26`, and the environment was not reinstalled. Before running this version through the native Run path, follow the installation steps above to refresh to `0.1.27`, then verify plugin versions and import paths.
