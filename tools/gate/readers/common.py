"""Small rotation maths and the result type shared by the readers (standard library only)."""
from __future__ import annotations

import math
from typing import List, NamedTuple, Sequence

Matrix = List[List[float]]

FLIP = [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]]  # (x, y, z) -> (x, -y, -z)


class Check(NamedTuple):
    name: str
    status: str  # PASS, FAIL or SKIPPED
    tolerance: float
    measured: float
    detail: str


def skipped(name: str, why: str) -> Check:
    return Check(name, "SKIPPED", 0.0, 0.0, why)


def matmul(a: Matrix, b: Matrix) -> Matrix:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def transpose(a: Matrix) -> Matrix:
    return [[a[j][i] for j in range(3)] for i in range(3)]


def matvec(a: Matrix, v: Sequence[float]) -> List[float]:
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def quat_to_matrix(q: Sequence[float]) -> Matrix:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def rot(axis: str, degrees: float) -> Matrix:
    a = math.radians(degrees)
    c, s = math.cos(a), math.sin(a)
    if axis == "X":
        return [[1, 0, 0], [0, c, -s], [0, s, c]]
    if axis == "Y":
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def from_euler(order: str, angles: Sequence[float]) -> Matrix:
    """R = R_a(first) R_b(second) R_c(third) for `order` such as "ZXY"."""
    r = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]
    for axis, angle in zip(order, angles):
        r = matmul(r, rot(axis, angle))
    return r


def max_abs_diff(a, b) -> float:
    flat_a = [x for row in a for x in row] if isinstance(a[0], (list, tuple)) else list(a)
    flat_b = [x for row in b for x in row] if isinstance(b[0], (list, tuple)) else list(b)
    return max(abs(x - y) for x, y in zip(flat_a, flat_b))


def world_to_y_up(v: Sequence[float]) -> List[float]:
    """The Y-up, camera-down--z world the usd, alembic and nuke writers use."""
    return [v[0], -v[1], -v[2]]


def camera_in_y_up(r_native: Matrix) -> Matrix:
    """The camera's orientation there: the world turned by FLIP, the camera turned by FLIP."""
    return matmul(matmul(FLIP, r_native), FLIP)


def verdict(name: str, tolerance: float, measured: float, detail: str = "") -> Check:
    return Check(name, "PASS" if measured <= tolerance else "FAIL", tolerance, measured, detail)
