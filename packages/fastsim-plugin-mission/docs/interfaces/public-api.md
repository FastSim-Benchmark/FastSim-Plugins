# Public API

The supported integration API is installed discovery, not direct construction:

- `fastsim.components`: `fastsim.mission` component index;
- `fastsim.plugins`: `fastsim.mission` factory;
- component URI: `plugin://fastsim/mission`;
- Scenario value: `scenario.behavior.task`.

The root `fastsim_plugin_mission` package exports identity constants, the
factory, lifecycle implementation, and strict behavior admission function for
contract tests. Modules below `fastsim_plugin_mission.task` and
`fastsim_plugin_mission.runtime` are internal implementation and are not a
separate compatibility or application API.
