# Minimal FastSim control-source template

This directory is a buildable lifecycle-only template. It proves package
metadata, component discovery, factory construction, and managed lifecycle; it
does not emit control commands.

The checked-in template is pinned to the repository's validated development
pair: FastSim Core `0.1.0a20` and FastSim Control Producer Kit `0.2.8`. Update
both pins together when the root compatibility matrix advances.

Before using it as a real plugin:

1. copy it under `packages/fastsim-plugin-<name>` or into an independent repo;
2. replace the distribution, import package, entry-point, component ID, class,
   and display names consistently;
3. add only the services and private configuration the implementation uses;
4. recompute the manifest SHA-256 in `catalog/index.yaml`;
5. implement behavior and add its unit, failure, and integration tests.

See [the full contribution guide](../../docs/adding-a-plugin.md).
