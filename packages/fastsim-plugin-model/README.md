# FastSim Model plugin

This package publishes the canonical V2 Model component catalog, factory, and
native asynchronous lifecycle shell for FastSim `0.1.0a3`. Dynamic Scenario
bindings and bound-entity control discovery are enabled; the manifest does not
choose a robot or control group.

It intentionally does not implement model loading, preprocessing, inference,
decoding, or closed-loop control yet.

Importing this package requires neither Torch nor ONNX Runtime.
