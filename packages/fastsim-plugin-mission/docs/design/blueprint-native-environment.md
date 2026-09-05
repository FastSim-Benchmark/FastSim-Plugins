# Blueprint native acceptance environment synchronization

[English](blueprint-native-environment.md) | [简体中文](blueprint-native-environment.zh-CN.md)

Status: source synchronization and installation verification completed; three
native direct JointMotion cases passed. See the [acceptance report](blueprint-native-acceptance.md)
for the evidence boundary. Checkpoint remains deferred.

## Authorization and execution result

After receiving this report, the user authorized synchronization and explicitly
allowed reverting local edits. The operation was confined to the synchronization
target, UniRoboSim-isaaclab: the two files identified below were restored, then the
checkout fast-forwarded to `63a14b1`. The backend is now clean. Existing Mission
and other repository edits remain present. References below to preserving backend
edits describe the original proposal, superseded by this authorization.

Editable reinstalls completed in isaac6 in order: UniRoboSim, UniRoboSim-isaaclab,
FastSim. Installed versions `0.10.5`, `0.10.18`, and `0.1.0a37` match their
respective pyprojects; all import paths point into the current workspace. The
Isaac Lab entry point distribution, version and value match FastSim's frozen
metadata. `python -m pip check` returned `No broken requirements found.`.
Environment verification does not establish physical acceptance.

## Verified blocker

After fetching origin references in all nine checked-out first-party repositories
on 2026-09-05:

- FastSim is clean and its main matches origin/main at
  `16d27babf5014fc4edf35d01f252a7f1b4c252dc`. Its public Isaac Lab alias freezes
  `unirobosim-isaaclab==0.10.18`.
- The backend checkout and installed distribution in isaac6 are both 0.10.17.
  Local HEAD `bd1c5518cf0585814b1ad21088da1c69ad8b9d07` is two commits behind origin/main.
- Backend origin/main contains the actual 0.10.18 implementation at
  `63a14b1383b3614c83b96ba57aea6ae011ba24f6`. No fabricated version or Core freeze
  change is needed.
- The backend has existing user edits in `native_planning.py` and
  `test_composite_planning_helpers.py`. Neither incoming commit touches those two
  files. The checkout is nevertheless dirty, so the workspace protocol requires
  explicit authorization before updating it.

The public Run entry rejects the mismatch during prepare. Reinstalling local
0.10.17 cannot resolve it; compilation and browser tests cannot replace native
acceptance.

## Minimum requested operation

1. Recheck backend state and the named commits, including preservation and
   non-overlap of existing edits.
2. Run only `git merge --ff-only origin/main` in UniRoboSim-isaaclab. Preserve
   uncommitted edits without staging, committing, rebasing, switching branches or
   force-resetting. Stop and report if fast-forward is unavailable or new overlap
   appears.
3. Perform editable reinstalls of the current workspace UniRoboSim,
   UniRoboSim-isaaclab and fastsim, in that order, within isaac6.
4. Verify each installed version against its pyproject and each import path
   against its current checkout. Verify the Isaac Lab entry point distribution,
   version and value in unirobosim.backends against Core's frozen metadata, then
   run `python -m pip check`.
5. Use public prepare to obtain the real SceneCatalog, explicitly bind acceptance
   configuration joint IDs to authoritative identities, and execute acceptance
   for one robot's disjoint parts, multiple robots, and coordinated motion.

All Python, install and verification commands use `conda run -n isaac6 ...`.
This request does not include functional source changes to Core, UniRoboSim or
the backend, or discarding any existing work.

## Compatibility and risks

Incoming commits are `f278440` (GPU partition scheduling for small worlds) and
`63a14b1` (balanced runtime physics profile). They contain real configuration and
physics behavior changes, not only a version bump. Native capability probing and
acceptance must be repeated; results from 0.10.17 do not prove 0.10.18 behavior.

The original proposal preserved backend planning edits. The later authorization
instead reverted those two edits, leaving clean remote 0.10.18 source. If editable
reinstallation exposes other installed first-party packages pinned to older
versions, report the conflicts without ignoring dependencies or expanding install
scope automatically.

The remaining repositories were only fetched and inspected. Navigation, Plugins
and Demo have existing changes; Studio's current branch has no upstream. No
merges or source updates were performed in them.

## Alternatives evaluated

- Keep the current state: upper-layer development and deterministic checks can
  continue, but native acceptance remains blocked.
- Reinstall the current backend: it remains 0.10.17 and still mismatches the freeze.
- Rewrite the freeze, falsify a version or bypass admission: rejected because it
  hides the actual compatibility contract.
- Stash or overwrite user changes to update: unnecessary and outside this request.

The recommended operation is the fast-forward-only synchronization and environment
verification above. Checkpoint remains deferred.
