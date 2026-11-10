# Local single-grasp lead trial

[简体中文](door-lead-local-trial.zh-CN.md)

The current local trial reduces the single-grasp nominal lead from the previous
0.0525 rad experiment through 0.025 to 0.0125 rad, testing whether a smaller pulling reference
reduces moving-handle velocity spikes and inclination drift. It is not yet
physically qualified. Prior physical results, including microwave repetitions,
apply only to their archived controller versions and require revalidation if
this revision is adopted. Geometry and joint-rate limits, grasp contact checks and
terminal completion checks retain their existing behavior.
The previous 0.0525 value was the cross-object calibration table's entry for radii at or
below 0.4 m. It is neither a fixed per-step lead nor a universal setting for
larger doors. This edit does not implement automatic radius interpolation.

The associated refrigerator trial measures the original handle-frame origin's
perpendicular distance to the hinge axis as approximately 0.37058 m. Its local
asset variant separately applies the missing PhysxJointAPI to the tested door
joint, retaining its authored friction value of 0.1 and all existing geometry.
That asset change must be recorded separately; a combined trial cannot isolate
speed gains attributable to the nominal lead alone. Physical opening and safe
withdrawal remain subject to real simulation and independent validation.

The subsequent local controller experiment reduces single-grasp arc advance
when transverse tool drift or hinge-axis inclination exceeds half the model
alignment precision. The scale is the inverse square of the largest error normalized to that half-precision,
bounded above by one. Tangential pulling preload receives one full position
precision allowance, then also reduces progress; it cannot grow without limit
merely because transverse drift or tilt remains small.
Only nominal forward progress is scaled. The existing bounded measured preload
is added afterwards, followed by measured-rate braking and the unchanged total
geometry/joint-rate cap. Scaling the preload itself can cancel progress while
the door remains far from its target.
The captured door-relative grasp remains fixed; the QP still corrects the full
grasp pose. No contact threshold, collision exemption, terminal criterion or
physical attachment changes. This experiment requires new physical validation;
the prior refrigerator success does not validate this controller revision.

The next local revision separates the single-grasp compensation allowance from
the nominal progress lead. A retained 0.014 rad grasp deflection fits inside the
existing geometry/joint-rate envelope, but the previous 0.0125 rad compensation
ceiling could consume almost all forward progress. Compensation now uses that
existing envelope; nominal advance is still scaled, and their combined reference
is still clipped by the same envelope. The filter, frozen grasp anchor, contact
checks, collision policy and terminal hold are unchanged. Lost contact removes
the compensation allowance. Serial pulling keeps its existing nominal-lead cap.
The deterministic regression fails on the previous implementation and also
checks that compensation and the total reference remain rate bounded. This
revision requires fresh native verification for both appliances; the archived
five successful refrigerator repetitions belong to the previous controller.
