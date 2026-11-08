"""Native signed-distance constraints for all knots of a door trajectory.

The obstacle geometry, contact permissions and self-pair policy are the same as
the final playback validator. No obstacle mesh is convexified here. Collision
linearizations are optimization aids; dense playback validation is still needed.
"""
import math
import numpy as np


def signed_distance_normal(value, first, second):
    if not math.isfinite(value) or not np.isfinite([first, second]).all():
        raise ValueError('Nonfinite native collision distance')
    if abs(value) < 1e-9:
        return None
    normal = (first - second) / value
    length = np.linalg.norm(normal)
    return normal / length if math.isfinite(length) and length > 1e-12 else None


class WholePathCollision:
    def __init__(self, planner, obstacles, moving, swing, arc, q0, qi, vi):
        import coal
        from fastsim_wholebody_qp.model import distance
        self.planner, self.robot = planner, planner.robot
        self.obstacles, self.moving = obstacles, set(moving)
        self.swing, self.arc, self.q0 = swing, arc, q0.copy()
        self.qi, self.vi = qi, vi
        self.geometry = list(self.robot.geometry.geometryObjects)
        self.bodies = [g.geometry for g in self.geometry]
        self.pairs = np.asarray(planner.self_pairs, dtype=int).reshape(-1, 2)
        self.allowed = np.asarray([[f in o.allowed_frames for o in obstacles] for f in planner.frames], dtype=bool)
        self.distance = distance
        self.checks = 0
        self.linearizations = 0
        self.minimum = math.inf
        self.margins = {}
        self.scene_cache = {}
        self.vertex_cache = {}
        self.horizontal_constraints = 0
        self.required = max(0.0, planner.config.safe_distance-planner.config.alignment_tolerance_m)

        def bounds(shape):
            if isinstance(shape, (coal.Plane, coal.Halfspace)):
                return None
            shape.computeLocalAABB()
            lo, hi = np.asarray(shape.aabb_local.min_), np.asarray(shape.aabb_local.max_)
            if not np.isfinite([lo, hi]).all() or np.max(np.abs([lo, hi])) > 1e100:
                return None
            return (lo+hi)/2, (hi-lo)/2
        self.local = [bounds(s) for s in self.bodies]
        self.scene_local = [bounds(o.shape) for o in obstacles]
        self.robot.update(q0)
        self.initial_poses = [p.copy() for p in self.robot.geom_data.oMg]

    @staticmethod
    def boxes(local, poses):
        boxes = []
        for b, p in zip(local, poses):
            if b is None:
                boxes.append((np.full(3, -np.inf), np.full(3, np.inf)))
            else:
                center, extent = p.rotation @ b[0] + p.translation, np.abs(p.rotation) @ b[1]
                boxes.append((center-extent, center+extent))
        return np.asarray(boxes).reshape(-1, 2, 3)

    def scene(self, progress):
        key = float(progress)
        if key not in self.scene_cache:
            transform = self.swing(key*self.arc)
            poses = [transform*o.pose if o.name in self.moving else o.pose for o in self.obstacles]
            self.scene_cache[key] = poses, self.boxes(self.scene_local, poses)
        return self.scene_cache[key]

    def margin(self, i, j, is_self):
        key = (i, j, is_self)
        if key not in self.margins:
            target = max(self.required, self.planner.config.safe_distance)
            # Additional robustness for the large moving door near the base;
            # all other pairs retain the configured nominal clearance.
            if not is_self and self.planner.frames[i] == 'mobile_base_link' and self.obstacles[j].name in self.moving:
                target = max(target, 0.02)
            shape = self.bodies[j] if is_self else self.obstacles[j].shape
            pose = self.initial_poses[j] if is_self else self.obstacles[j].pose
            initial = self.distance(self.bodies[i], self.initial_poses[i], shape, pose)[0]
            self.checks += 1
            if not math.isfinite(initial) or initial < self.required:
                raise RuntimeError(f'Initial collision for {key}: {initial}')
            # Existing sub-margin clearances are not worsened. This handles
            # rigid/held self pairs without altering the rejection threshold.
            self.margins[key] = min(target, max(self.required, initial-1e-5))
        return self.margins[key]

    def linearize(self, X, grid):
        from scipy import sparse
        from ..._continuation_geometry import separated
        N, d = X.shape
        rows, columns, values, bounds = [], [], [], []
        worst = 0.0
        closest = None
        # Both knots and linear midpoints constrain the same global variables.
        for k in range(2*N-1):
            index, fraction = k//2, 0.5*(k%2)
            progress = grid[index] if not fraction else (grid[index]+grid[index+1])/2
            q = self.q0.copy()
            q[self.qi] = X[index] if not fraction else (X[index]+X[index+1])/2
            self.robot.update(q)
            poses = list(self.robot.geom_data.oMg)
            box = self.boxes(self.local, poses)
            scene_poses, sb = self.scene(progress)
            # Broad phase only skips pairs certainly beyond the activation band.
            activation = max(0.05, self.planner.config.safe_distance+0.03)
            scene_skip = separated(box[:, None, 0], box[:, None, 1], sb[None, :, 0], sb[None, :, 1], activation) | self.allowed
            candidate = [(int(i), int(j), False) for i, j in zip(*np.nonzero(~scene_skip))]
            if len(self.pairs):
                skip = separated(box[self.pairs[:, 0], 0], box[self.pairs[:, 0], 1], box[self.pairs[:, 1], 0], box[self.pairs[:, 1], 1], activation)
                candidate += [(int(i), int(j), True) for i, j in self.pairs[~skip]]
            for i, j, is_self in candidate:
                shape = self.bodies[j] if is_self else self.obstacles[j].shape
                other_pose = poses[j] if is_self else scene_poses[j]
                value, p1, p2 = self.distance(self.bodies[i], poses[i], shape, other_pose)
                self.checks += 1
                if not math.isfinite(value):
                    raise RuntimeError('Nonfinite whole-path collision distance')
                self.minimum = min(self.minimum, value)
                target = self.margin(i, j, is_self)
                if value >= target+0.03:
                    continue
                native_value = value
                normal = signed_distance_normal(value, p1, p2)
                horizontal = False
                # A vertical nearest-face normal cannot move a planar base.
                # Use a conservative separating plane in its actuated plane.
                if (not is_self and self.planner.frames[i] == 'mobile_base_link'
                        and self.obstacles[j].name in self.moving
                        and box[i,0,2] <= sb[j,1,2]+target
                        and sb[j,0,2] <= box[i,1,2]+target):
                    from .planar_separation import collider_vertices, horizontal_support_separation
                    vertices=[]
                    for key, collider, pose in [('body'+str(i), self.bodies[i], poses[i]),
                                                ('scene'+str(j), shape, other_pose)]:
                        if key not in self.vertex_cache:
                            self.vertex_cache[key]=collider_vertices(collider)
                        local=self.vertex_cache[key]
                        vertices.append(None if local is None else local @ pose.rotation.T + pose.translation)
                    support = (horizontal_support_separation(*vertices)
                               if all(v is not None for v in vertices) else None)
                    if support is not None:
                        value, p1, p2, normal = support
                        horizontal = True
                        self.horizontal_constraints += 1
                violation = target-value
                if violation > worst:
                    worst = violation
                    closest = {'progress':float(progress), 'robot':self.geometry[i].name,
                               'obstacle':self.geometry[j].name if is_self else self.obstacles[j].name,
                               'distance_m':native_value, 'optimization_distance_m':value,
                               'constraint':'horizontal_support' if horizontal else 'native_signed_distance',
                               'target_clearance_m':target}
                if normal is None:
                    # At exactly touching features the signed nearest-point
                    # normal may be undefined; differentiate the same distance.
                    gradient = np.zeros(d)
                    for a, coordinate in enumerate(self.qi):
                        samples = []
                        for sign in [-1, 1]:
                            probe = q.copy(); probe[coordinate] += sign*1e-5
                            self.robot.update(probe)
                            pp = self.robot.geom_data.oMg
                            samples.append(self.distance(self.bodies[i], pp[i], shape, pp[j] if is_self else other_pose)[0])
                            self.checks += 1
                        gradient[a] = (samples[1]-samples[0])/2e-5
                    self.robot.update(q)
                else:
                    jac = self.robot.point_jacobian(self.geometry[i].parentFrame, p1)
                    if is_self:
                        jac -= self.robot.point_jacobian(self.geometry[j].parentFrame, p2)
                    gradient = normal @ jac[:, self.vi]
                if not np.isfinite(gradient).all():
                    raise RuntimeError('Nonfinite whole-path collision gradient')
                if np.linalg.norm(gradient) < 1e-10:
                    if violation > 1e-6:
                        raise RuntimeError(f'Uncontrollable collision clearance: {closest}')
                    continue
                row = len(bounds)
                nonzero = np.flatnonzero(np.abs(gradient) > 1e-14)
                for knot, weight in [(index, 1-fraction)] + ([(index+1, fraction)] if fraction else []):
                    rows.extend([row]*len(nonzero)); columns.extend((knot*d+nonzero).tolist())
                    values.extend((weight*gradient[nonzero]).tolist())
                bounds.append(violation)
        self.linearizations += 1
        C = sparse.csc_matrix((values, (rows, columns)), shape=(len(bounds), N*d))
        return C, np.asarray(bounds), worst, closest
