# Minimal FastSim control-source template

This directory is a buildable lifecycle-only template. It proves package
metadata, component discovery, factory construction, and managed lifecycle; it
does not emit control commands.

Before using it as a real plugin:

1. copy it under `packages/fastsim-plugin-<name>` or into an independent repo;
2. replace the distribution, import package, entry-point, component ID, class,
   and display names consistently;
3. add only the services and private configuration the implementation uses;
4. recompute the manifest SHA-256 in `catalog/index.yaml`;
5. implement behavior and add its unit, failure, and integration tests.

See [the full contribution guide](../../docs/adding-a-plugin.md).
