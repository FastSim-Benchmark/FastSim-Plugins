# G2 SDK adapter for the isolated 1e model evaluation

`model-adapter://fastsim/g2-sdk@0.1.1` keeps the tutorial-pinned
FastSim-Model MessagePack request and response format, but authorizes the
channels published by the G2 1e Run. It is shipped only with this isolated
`fastsim-plugin-model` distribution. The default SDK bridge remains unchanged.

The descriptor declares three RGB channels (`sensors.camera.camera.rgb`,
`sensors.camera_wide.camera.rgb`, and `sensors.camera_coffee.camera.rgb`) and
11 separate G2 joint-position channels as optional capabilities. A Run selects
which of these are actually needed with `policy.config.required_channels` and
registers each selected channel in `observations.channels`. The Host waits for
that selected set to be fresh before its first model request. The adapter
sends only the selected channels; it does not substitute missing data or read
objects directly from the simulator.

The 11 joints are the three mobile-base axes (`joint_mobile_forward`,
`joint_mobile_side`, `joint_mobile_yaw`), seven right-arm axes
(`idx61_arm_r_joint1` through `idx67_arm_r_joint7`), and the right gripper
(`idx71_gripper_r_inner_joint1`). The Model service receives their original
full channel names and physical units. `observations.channels` mapping keys
are FastSim aliases such as `base_forward` or `right_arm_1`, while the values
are the full channel names.

A model response can contain an `ActionBatch` with `base` and `right` tracks.
The Run maps these names to `mobile_base` and `right_curobo`; the adapter passes
through target values, per-axis units, and frame timing. The base track must
use `(m, m, rad)` units, and the eight-axis right track uses radians. The
adapter does not plan the task, attach the cup, decide stages, or assign
scores. Those are separate from the model-to-control conversion.

The isolated example Run is
`model_eval_tutorial_1e/config/1e/run-model-evaluation.yaml`. Its project
registry is `model_eval_tutorial_1e/config/1e/.fastsim/project.yaml`.
