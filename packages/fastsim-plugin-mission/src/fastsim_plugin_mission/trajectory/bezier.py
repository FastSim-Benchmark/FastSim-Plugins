"""Certified Cartesian Bezier geometry; heading follows the tangent."""

from __future__ import annotations

import math
from functools import lru_cache
from itertools import pairwise

from .model import TrajectoryError

Points = tuple[tuple[float, float], ...]


def derivative(points: Points) -> Points:
    n = len(points) - 1
    return tuple(((b[0] - a[0]) * n, (b[1] - a[1]) * n) for a, b in pairwise(points))


def evaluate(points: Points, t: float) -> tuple[float, float]:
    while len(points) > 1:
        points = tuple(
            (a[0] * (1 - t) + b[0] * t, a[1] * (1 - t) + b[1] * t)
            for a, b in pairwise(points)
        )
    return points[0]


def split(points: Points) -> tuple[Points, Points]:
    left, right = [points[0]], [points[-1]]
    while len(points) > 1:
        points = tuple(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2) for a, b in pairwise(points))
        left.append(points[0])
        right.append(points[-1])
    return tuple(left), tuple(reversed(right))


def cross(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[1] - a[1] * b[0]


def dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


@lru_cache(maxsize=1024)
def derivatives(points: Points) -> tuple[Points, ...]:
    result = []
    for _ in range(4):
        points = derivative(points)
        result.append(points)
    return tuple(result)


def geometry(
    points: Points, t: float, start_yaw: float, reverse: bool,
) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    p = evaluate(points, t)
    v, a, j = (evaluate(d, t) for d in derivatives(points)[:3])
    squared = dot(v, v)
    if squared <= 1e-24:
        raise TrajectoryError("INVALID_INPUT", "Bezier path has a singular tangent")
    yaw = math.atan2(v[1], v[0]) + (math.pi if reverse else 0)
    yaw = start_yaw + math.atan2(math.sin(yaw - start_yaw), math.cos(yaw - start_yaw))
    return (
        (*p, yaw),
        (*v, cross(v, a) / squared),
        (*a, cross(v, j) / squared - 2 * cross(v, a) * dot(v, a) / squared**2),
    )


@lru_cache(maxsize=1024)
def bounds(points: Points) -> tuple[tuple[float, ...], ...]:
    """Bernstein hull bounds on q', q'', q''', including rational yaw derivatives."""
    levels = [derivatives(points)]
    for _ in range(5):
        children: list[tuple[Points, ...]] = []
        for level in levels:
            halves = [split(d) for d in level]
            children.extend(tuple(pair[side] for pair in halves) for side in (0, 1))
        levels = children
    result = [[0.0] * 3 for _ in range(3)]
    for v, a, j, snap in levels:
        axis = evaluate(v, 0.5)
        size = math.hypot(*axis)
        if size <= 1e-12:
            raise TrajectoryError("INVALID_INPUT", "Bezier path has a singular tangent")
        axis = (axis[0] / size, axis[1] / size)
        minimum = min(dot(p, axis) for p in v)
        if minimum <= 1e-12:
            raise TrajectoryError("INVALID_INPUT", "Bezier tangent cannot be certified regular")
        aa, jj, ss = (max(math.hypot(*p) for p in d) for d in (a, j, snap))
        angular = (aa / minimum, jj / minimum + 2 * (aa / minimum)**2,
                   ss / minimum + 7 * aa * jj / minimum**2 + 10 * (aa / minimum)**3)
        for order, d in enumerate((v, a, j)):
            for axis_index in (0, 1):
                result[order][axis_index] = max(result[order][axis_index], max(abs(p[axis_index]) for p in d))
            result[order][2] = max(result[order][2], angular[order])
    return tuple(tuple(row) for row in result)
