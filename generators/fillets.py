# SPDX-FileCopyrightText: 2026 ROS Mobile Robots
# SPDX-License-Identifier: BSD-3-Clause
"""Calculate tangent arcs for the wheel and caster profiles."""
import math
from typing import NamedTuple
from typing import Tuple


class FilletArc(NamedTuple):
    """The three points of a circular corner in the profile plane."""

    start: Tuple[float, float]
    middle: Tuple[float, float]
    end: Tuple[float, float]


def fillet_arc(corner: Tuple[float, float], radius: float,
               first: Tuple[float, float], second: Tuple[float, float]) -> FilletArc:
    """Return the arc tangent to two non-collinear unit directions away from a corner."""
    cx, cz = corner
    first_x, first_z = first
    second_x, second_z = second
    angle = math.acos(max(-1.0, min(1.0, first_x * second_x + first_z * second_z)))
    reach = radius / math.tan(angle / 2)
    start = (cx + first_x * reach, cz + first_z * reach)
    end = (cx + second_x * reach, cz + second_z * reach)
    bx, bz = first_x + second_x, first_z + second_z
    length = math.hypot(bx, bz)
    bx, bz = bx / length, bz / length
    centre_distance = radius / math.sin(angle / 2)
    middle = (cx + bx * (centre_distance - radius), cz + bz * (centre_distance - radius))
    return FilletArc(start, middle, end)
