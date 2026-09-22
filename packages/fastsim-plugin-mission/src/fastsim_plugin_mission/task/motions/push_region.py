"""Select a local reference on the admitted inward-facing door surface."""

from __future__ import annotations

from typing import Any


class DoorPushRegion:
    def __init__(self, tolerance_m: float) -> None:
        self.tolerance_m = tolerance_m
        self.source: Any = None
        self.surface: Any = None
        self.normals: Any = None
        self.normal: Any = None
        self.faces: Any = None
        self.inward: Any = None
        self.triangles: Any = None
        self.ray_data: Any = None

    def closest(self, obstacle: Any, normal: Any, tip: Any, hinge: Any, axis: Any, direction: float) -> Any:
        import coal
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp.model import transform

        if self.source is not obstacle.shape:
            local_normal = obstacle.pose.rotation.T @ normal
            local_axis = obstacle.pose.rotation.T @ axis
            local_hinge = obstacle.pose.actInv(hinge.translation)
            shape = obstacle.shape
            if isinstance(shape, coal.Box):
                faces = []
                for dimension in range(3):
                    other = [i for i in range(3) if i != dimension]
                    for sign in (-1, 1):
                        corners = []
                        for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                            point = np.zeros(3)
                            point[dimension] = sign * shape.halfSide[dimension]
                            point[other] = np.asarray([a, b]) * shape.halfSide[other]
                            corners.append(point)
                        if np.cross(corners[1] - corners[0], corners[2] - corners[0])[dimension] * sign < 0:
                            corners.reverse()
                        faces.extend([np.array([corners[0], corners[i], corners[i + 1]]) for i in (1, 2)])
            elif isinstance(shape, coal.BVHModelOBBRSS):
                vertices = np.asarray(shape.vertices())
                faces = [vertices[[int(shape.tri_indices(i)[j]) for j in range(3)]] for i in range(shape.num_tris)]
            else:
                raise ValueError("door push regions require triangle-mesh or box collision geometry")
            self.faces, self.inward = np.asarray(faces), local_normal
            face_array = np.asarray(faces)
            face_normals = np.cross(face_array[:, 1] - face_array[:, 0], face_array[:, 2] - face_array[:, 0])
            lengths = np.linalg.norm(face_normals, axis=1)
            edge1, edge2 = face_array[:, 1] - face_array[:, 0], face_array[:, 2] - face_array[:, 0]
            ray = -local_normal
            cross = np.cross(ray, edge2)
            determinant = np.einsum("ij,ij->i", edge1, cross)
            ray_valid = np.abs(determinant) > np.finfo(float).eps
            inverse = np.divide(1., determinant, out=np.zeros_like(determinant), where=ray_valid)
            extent = np.linalg.norm(np.ptp(face_array.reshape(-1, 3), axis=0)) + self.tolerance_m
            self.ray_data = (extent, cross, np.cross(edge1, ray), face_normals, inverse, ray_valid, lengths)
            admitted = (lengths > 0) & (face_normals @ local_normal > 0)
            selected, normals = face_array[admitted], face_normals[admitted] / lengths[admitted, None]
            # Unit contact force points into the door, opposite its inner normal.
            levers = direction * np.cross(-normals, local_axis)
            gaps = np.einsum("ijk,ik->ij", selected - local_hinge, levers) - self.tolerance_m
            triangles = list(selected[np.all(gaps >= 0, axis=1)])
            crossing = np.any(gaps >= 0, axis=1) & np.any(gaps < 0, axis=1)
            for face, face_gaps in zip(selected[crossing], gaps[crossing], strict=True):
                # Clip only triangles crossing the hinge dead zone. Vectorized
                # admission avoids delaying a live capture on dense CAD panels.
                polygon = []
                previous, previous_gap = face[-1], face_gaps[-1]
                for point, gap in zip(face, face_gaps, strict=True):
                    if (gap >= 0) != (previous_gap >= 0):
                        polygon.append(previous + (point - previous) * previous_gap / (previous_gap - gap))
                    if gap >= 0:
                        polygon.append(point)
                    previous, previous_gap = point, gap
                triangles.extend([np.array([polygon[0], polygon[i], polygon[i + 1]])
                                  for i in range(1, len(polygon) - 1)])
            if triangles:
                triangle_array = np.asarray(triangles)
                areas = np.linalg.norm(np.cross(triangle_array[:, 1] - triangle_array[:, 0],
                                                triangle_array[:, 2] - triangle_array[:, 0]), axis=1)
                triangles = list(triangle_array[areas > 0])
            if not triangles:
                raise ValueError("door has no inward-facing surface with an opening lever arm")
            points, indices = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
            for index, triangle in enumerate(triangles):
                points.extend(triangle)
                indices.append(coal.Triangle(3 * index, 3 * index + 1, 3 * index + 2))
            surface = coal.BVHModelOBBRSS()
            surface.beginModel(len(triangles), len(points))
            surface.addSubModel(points, indices)
            surface.endModel()
            self.source, self.surface = shape, surface
            self.triangles = np.asarray(triangles)
            normals = np.cross(self.triangles[:, 1] - self.triangles[:, 0],
                               self.triangles[:, 2] - self.triangles[:, 0])
            lengths = np.linalg.norm(normals, axis=1)
            self.normals = np.divide(normals, lengths[:, None], out=np.zeros_like(normals),
                                     where=lengths[:, None] > 0)
        request, result = coal.DistanceRequest(), coal.DistanceResult()
        request.enable_signed_distance = True
        coal.distance(self.surface, transform(obstacle.pose), coal.Sphere(0.0),
                      transform(pin.SE3(np.eye(3), tip)), request, result)
        if not 0 <= result.b1 < len(self.normals):
            raise RuntimeError("push region distance did not identify its surface triangle")
        candidate = obstacle.pose.actInv(result.getNearestPoint1())
        point = self._visible(candidate, obstacle, hinge, axis, direction)
        if point is None:
            # The nearest back face can project onto a non-pushable rim. Search
            # the remaining geometric candidates instead of rejecting an entire
            # usable door because this one projection was invalid.
            local_tip = obstacle.pose.actInv(tip)
            candidates = self._triangle_candidates(local_tip)
            order = np.argsort(np.linalg.norm(candidates - local_tip, axis=1), kind="stable")
            for index in order:
                point = self._visible(candidates[index], obstacle, hinge, axis, direction)
                if point is not None:
                    break
        if point is None:
            raise ValueError("visible push surface cannot produce the requested opening moment")
        return obstacle.pose.act(point)

    def _triangle_candidates(self, tip: Any) -> Any:
        import numpy as np

        start = self.triangles[:, 0]
        ab, ac = self.triangles[:, 1] - start, self.triangles[:, 2] - start
        relative = tip - start
        aa, cc, cross = np.sum(ab * ab, axis=1), np.sum(ac * ac, axis=1), np.sum(ab * ac, axis=1)
        ra, rc = np.sum(relative * ab, axis=1), np.sum(relative * ac, axis=1)
        denominator = np.sum(np.cross(ab, ac) ** 2, axis=1)
        u, v = (ra * cc - rc * cross) / denominator, (rc * aa - ra * cross) / denominator
        projected = start + u[:, None] * ab + v[:, None] * ac
        interior = (u >= 0) & (v >= 0) & (u + v <= 1)
        edges = []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            edge = self.triangles[:, j] - self.triangles[:, i]
            fraction = np.clip(np.sum((tip - self.triangles[:, i]) * edge, axis=1)
                               / np.sum(edge * edge, axis=1), 0, 1)
            edges.append(self.triangles[:, i] + fraction[:, None] * edge)
        edges = np.asarray(edges)
        best = np.argmin(np.linalg.norm(edges - tip, axis=2), axis=0)
        return np.where(interior[:, None], projected, edges[best, np.arange(len(start))])

    def _visible(self, candidate: Any, obstacle: Any, hinge: Any, axis: Any, direction: float) -> Any:
        import numpy as np

        # A layered panel can have inward-facing triangles hidden inside its
        # skin. Select the first actual surface visible from the interior.
        extent, cross_u, cross_v, normals, inverse, valid, lengths = self.ray_data
        origin, ray = candidate + self.inward * extent, -self.inward
        relative = origin - self.faces[:, 0]
        u = np.einsum("ij,ij->i", relative, cross_u) * inverse
        v = np.einsum("ij,ij->i", relative, cross_v) * inverse
        travel = np.einsum("ij,ij->i", relative, normals) * inverse
        valid = valid.copy()
        valid &= (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (travel >= 0)
        if not np.any(valid):
            return None
        index = int(np.argmin(np.where(valid, travel, np.inf)))
        face_normal = normals[index] / lengths[index]
        point = origin + ray * travel[index]
        moment = direction * np.dot(np.cross(point - obstacle.pose.actInv(hinge.translation), -face_normal),
                                    obstacle.pose.rotation.T @ axis)
        if face_normal @ self.inward <= 0 or moment < self.tolerance_m - 1e-9:
            return None
        self.normal = obstacle.pose.rotation @ face_normal
        return point
