# Action support matrix

[English](actions.md) | [简体中文](actions.zh-CN.md)

The Blueprint authoring contract is the [minimal Action configuration](actions.md).
Standard Actions accept core goals and compile into existing Motion values.
Custom Actions accept an ordered list of 1–1024 Motions.

| Action | Required parameters | Ordered Motions |
| --- | --- | --- |
| move | pose | P(move) |
| navigate | position | N(navigate) |
| move_to_joint_state | joints | J(move) |
| pick | pose | P(grasp) → J(close) |
| place | pose | P(place, end) → J(open) |
| pick_and_place | pick_pose, place_pose | P(grasp) → J(close) → P(place, both) → J(open) |
| revolute | joint, angle | RevoluteDoorMotion(revolute) |
| insert | pose | P(insert) |
| click | pose | J(prepare) → P(approach) → P(press) → P(retreat) |
| grasp | none | J(close) |
| release | none | J(open) |
| custom | motions | Authored Motion order |

P = PoseMotion; J = JointMotion; N = NavigationMotion.
Retreat, safe_release, pull, push, pour and twist are deferred. Removed composite
names are rejected at Blueprint admission. Physical/planning attachments and
fluid effects remain available as Motion kinds in custom Actions.
