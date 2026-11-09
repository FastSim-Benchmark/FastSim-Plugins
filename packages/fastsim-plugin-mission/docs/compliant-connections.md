# Co-moving planning payloads (local review)

Physical connector behavior is declared in the scene and executed by its physics
provider, not by Mission actions. It therefore also works for a model controller.
Hands still grasp through contact. See the Core passive connector contract.

## Co-moving assemblies in CuRobo

`compound_payloads: true` is an explicit CuRobo solver option, default `false`.
It permits distinct task-logical payload selections to share one declared
anchor/slot after the objects actually become a co-moving assembly. For example,
an inserted phone and plug can share the left wrist carrier while remaining two
independently colliding native rigid bodies.

Each object retains its existing full-volume fit policy, precision, geometry
digest, fit certificate, capture fence, link-local readback and public FK
attestation. The slot concatenates every member sphere. Capacity overflow fails;
no member or sphere is dropped. When explicitly enabled through
`preserve_authored_payload_collision_filters`, world-collision exclusions remain scoped
to each member's own sphere indices. Internal shapes share one carrier link as
one assembly; all external/world geometry and native body collisions remain.

Declare capacity for the sum of actual certified member counts and appropriate
grasp touch links. The default retains distinct-slot validation. Task authors
must ensure co-motion and validate physical retention, not infer it from shared
planning registration. Planning registration applies no physical forces.
