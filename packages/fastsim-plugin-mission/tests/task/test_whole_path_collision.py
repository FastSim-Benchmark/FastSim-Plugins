"""Native mesh gradients, collision avoidance, and contact-policy regressions."""
from types import SimpleNamespace
import numpy as np
import pytest
import coal
import pinocchio as pin
from fastsim_wholebody_qp.model import RobotModel, distance
from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.whole_path_collision import WholePathCollision, signed_distance_normal


def triangle_box():
    import trimesh
    mesh = trimesh.creation.box(extents=(.04, 1.0, .8))
    shape = coal.BVHModelOBBRSS()
    shape.beginModel(len(mesh.faces), len(mesh.vertices))
    vertices = coal.StdVec_Vec3s()
    triangles = coal.StdVec_Triangle()
    for vertex in mesh.vertices: vertices.append(vertex)
    for face in mesh.faces: triangles.append(coal.Triangle(*map(int, face)))
    shape.addSubModel(vertices, triangles); shape.endModel()
    return shape


@pytest.mark.parametrize('x', [-.1, .15])
def test_native_triangle_signed_gradient_matches_finite_difference(x):
    body, door = coal.Box(.6, .4, .2), triangle_box()
    pose = pin.SE3(np.eye(3), np.array([x, 0., 0.]))
    other = pin.SE3(np.eye(3), np.array([.4, 0., 0.]))
    value, first, second = distance(body, pose, door, other)
    assert (value < 0) == (x > 0)
    normal = signed_distance_normal(value, first, second)
    numeric = []
    for axis in range(3):
        step = np.eye(3)[axis]*1e-6
        plus = distance(body, pin.SE3(pose.rotation, pose.translation+step), door, other)[0]
        minus = distance(body, pin.SE3(pose.rotation, pose.translation-step), door, other)[0]
        numeric.append((plus-minus)/2e-6)
    np.testing.assert_allclose(normal, numeric, atol=2e-5)


def setup_path(tmp_path, allowed=False, self_collision=False, start=-1.):
    root_collision = '<collision><origin xyz="0.4 0 0"/><geometry><box size="0.04 1 0.8"/></geometry></collision>' if self_collision else ''
    urdf = tmp_path/'test.urdf'
    urdf.write_text(f'''<robot name="test"><link name="world">{root_collision}</link>
<link name="mobile_base_link"><collision><geometry><box size="0.6 0.4 0.2"/></geometry></collision></link>
<joint name="move" type="prismatic"><parent link="world"/><child link="mobile_base_link"/>
<axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="100" velocity="1"/></joint></robot>''')
    robot = RobotModel(urdf, 'mobile_base_link');q0=robot.configuration({'move':start})
    config = SimpleNamespace(safe_distance=.002, alignment_tolerance_m=.002, excluded_frame_pairs=())
    planner = BoundedFramePlanner(robot, None, config)
    obstacle = SimpleNamespace(name='door', shape=triangle_box(), pose=pin.SE3(np.eye(3),np.array([.4,0.,0.])), allowed_frames=('mobile_base_link',) if allowed else ())
    obstacles=() if self_collision else (obstacle,)
    return WholePathCollision(planner, obstacles, {'door'}, lambda _:pin.SE3.Identity(), 1., q0, [0], [0])


@pytest.mark.parametrize('self_collision', [False, True])
def test_global_inequalities_remove_penetration_with_fixed_start(tmp_path, self_collision):
    from scipy import sparse
    import osqp
    checker = setup_path(tmp_path, self_collision=self_collision)
    X = np.array([[-1.], [-.4], [.15]])
    C, lower, violation, closest = checker.linearize(X, np.linspace(0,1,3))
    assert violation > .05 and closest is not None
    solver=osqp.OSQP()
    solver.setup(P=sparse.eye(3,format='csc'),q=np.zeros(3),A=sparse.vstack([C,sparse.csc_matrix([[1.,0.,0.]])],format='csc'),l=np.r_[lower,0.],u=np.r_[np.full(len(lower),np.inf),0.],eps_abs=1e-9,eps_rel=1e-9,verbose=False)
    result=solver.solve();assert result.info.status_val==1
    repaired=X+result.x[:,None]
    assert repaired[0,0]==pytest.approx(-1.,abs=1e-8)
    assert repaired[-1,0]<.09
    assert checker.linearize(repaired,np.linspace(0,1,3))[2]<1e-7


def test_only_explicit_contact_permission_exempts_scene_pair(tmp_path):
    checker=setup_path(tmp_path,allowed=True)
    C, lower, violation, closest=checker.linearize(np.array([[-1.],[.15]]),np.array([0.,1.]))
    assert C.shape==(0,2) and not len(lower) and violation==0 and closest is None


def test_initial_intersection_is_not_admitted_as_margin_exception(tmp_path):
    checker=setup_path(tmp_path,start=.15)
    with pytest.raises(RuntimeError,match='Initial collision'):
        checker.linearize(np.array([[.15],[.16]]),np.array([0.,1.]))


def test_door_pose_rotates_about_hinge_without_changing_native_mesh(tmp_path):
    checker=setup_path(tmp_path)
    hinge=np.array([.4,-.5,0.])
    def rotate(angle):
        R=pin.exp3(np.array([0.,0.,angle]));return pin.SE3(R,hinge-R@hinge)
    checker.swing=rotate;checker.arc=np.pi/2
    poses, _=checker.scene(1.)
    np.testing.assert_allclose(poses[0].translation,[-.1,-.5,0.],atol=1e-12)
    np.testing.assert_allclose(poses[0].rotation,rotate(np.pi/2).rotation,atol=1e-12)
    assert isinstance(checker.obstacles[0].shape,coal.BVHModelOBBRSS)


def test_vertical_penetration_plateau_gets_horizontal_escape(tmp_path):
    checker=setup_path(tmp_path)
    checker.obstacles[0].pose.translation[2]=.49  # Only 1 cm of vertical overlap.
    checker.scene_cache.clear()
    native=checker.obstacles[0].shape
    original_vertices=native.vertices().copy()
    checker.robot.update(checker.robot.configuration({'move':.15}))
    value,p1,p2=distance(checker.bodies[0],checker.robot.geom_data.oMg[0],native,checker.obstacles[0].pose)
    assert value==pytest.approx(-.01,abs=1e-6)
    assert abs(signed_distance_normal(value,p1,p2)[0])<1e-5
    X=np.array([[-1.],[-.4],[.15]])
    C,lower,violation,closest=checker.linearize(X,np.linspace(0,1,3))
    assert closest['constraint']=='horizontal_support'
    assert violation>.08 and np.max(np.abs(C.toarray()))>.99
    from scipy import sparse
    import osqp
    solver=osqp.OSQP();solver.setup(P=sparse.eye(3,format='csc'),q=np.zeros(3),
        A=sparse.vstack([C,sparse.eye(3)],format='csc'),l=np.r_[lower,[0,-.12,-.12]],
        u=np.r_[np.full(len(lower),np.inf),[0,.12,.12]],eps_abs=1e-9,eps_rel=1e-9,verbose=False)
    result=solver.solve();assert result.info.status_val==1
    repaired=X+result.x[:,None]
    assert checker.linearize(repaired,np.linspace(0,1,3))[2]<1e-7
    assert checker.obstacles[0].shape is native
    np.testing.assert_array_equal(native.vertices(),original_vertices)


def test_high_door_does_not_create_projected_footprint_obstacle(tmp_path):
    checker=setup_path(tmp_path)
    checker.obstacles[0].pose.translation[2]=2.
    checker.scene_cache.clear()
    C,lower,violation,_=checker.linearize(np.array([[-1.],[.4]]),np.array([0.,1.]))
    assert violation==0 and C.shape[0]==0 and checker.horizontal_constraints==0
