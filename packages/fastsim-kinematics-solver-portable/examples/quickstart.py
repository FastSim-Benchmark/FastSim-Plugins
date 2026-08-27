from pathlib import Path

from fastsim_kinematics_solver_spi import IKRequest, JointState

from fastsim_kinematics_solver_portable import PortableKinematicsSolver

here = Path(__file__).resolve().parent
solver = PortableKinematicsSolver.from_urdf((here / "two_link.urdf").read_text())

# Create a reachable target from a known configuration. In an application the
# target normally comes from scene annotations, an Agent, or a controller plugin.
target = solver.forward(
    base_frame_id="base",
    tip_frame_id="tool",
    joints=JointState(("shoulder", "elbow"), (0.6, -0.8), ("rad", "rad")),
)
result = solver.solve(
    IKRequest(
        request_id="quickstart-1",
        run_id="example",
        generation=1,
        robot_entity_id="robot",
        base_frame_id="base",
        tip_frame_id="tool",
        target=target,
        start=JointState(("shoulder", "elbow"), (0.4, -0.6), ("rad", "rad")),
    )
)

print(result.status.value)
if result.solutions:
    print(dict(zip(result.solutions[0].joints.joint_ids, result.solutions[0].joints.positions, strict=True)))
