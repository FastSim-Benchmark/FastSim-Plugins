# Documentation

This is the only documentation tree for FastSim Mission.

## Start here

- [Architecture overview](architecture/overview.md)
- [System boundary](interfaces/system-boundary.md)
- [FastSim Mission Plugin contract](interfaces/fastsim-plugin.md)
- [ADR 0010: public FastSim integration](architecture/adr/0010-public-fastsim-integration.md)
- [ADR 0006: Scenario Plugin modes](architecture/adr/0006-scenario-plugin-modes.md)
- [ADR 0007: FastSim adapter and storage boundary](architecture/adr/0007-fastsim-adapter-storage-boundary.md)
- [ADR 0009: FastSim Mission product identity](architecture/adr/0009-fastsim-mission-product-identity.md)
- [Public API](interfaces/public-api.md)
- [Integration guide](interfaces/integration-guide.md)
- [Mission Scenario configuration](reference/configuration.md)
- [Blueprint design and current schema](design/blueprint.md)
- [Blueprint: independent Evaluation and named outlets](design/blueprint-evaluation-control.md)
- [Blueprint editor](../editor/README.md)
- [Native Blueprint acceptance](design/blueprint-native-acceptance.md)
- [Blueprint v2 integration and native acceptance](design/blueprint-v2-acceptance.md)
- [PosePathMotion](reference/pose-path-motion.md)
- [RevoluteDoorMotion](reference/revolute-door-motion.md)
- [cuRobo V2 MPC assessment](reference/curobo-v2-mpc.md)

## Structure

- `architecture/`: system shape and architectural decisions.
- `interfaces/`: authoritative Plugin, Task, runtime-storage, adapter, and solver contracts.
- `components/`: component-level explanations for Task execution and UniSolver.
- `reference/`: schemas, supported Actions, and implementation audits.
- `design/`: bilingual proposals that are not yet implemented contracts.
- `development/`: verification and contributor workflows.

Chinese peers use the `.zh-CN.md` suffix where a document has separate language
versions. Some established reference documents contain both languages in one
file.
