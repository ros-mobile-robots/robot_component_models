# SPDX-FileCopyrightText: 2026 ROS Mobile Robots
# SPDX-License-Identifier: BSD-3-Clause
"""Generate DiffBot's 25 mm swivel caster as separate base, fork and wheel meshes.

A pressed-steel swivel caster with a 25.5 mm plastic wheel, as on DiffBot and in the robot kit
DiffBot is built on (Joy-IT Robot Car Kit 2WD, robot05): a plate with four corner lugs on four
brass hex standoffs below the chassis, held by Phillips screws. The plate is pressed into a
raceway: a trough that bulges below it, an arch over a row of balls, and a centre with the
kingpin's flat head on top. The fork's top is a shallow cup that opens towards the wheel, with
the lower ball track, a stepped race cap and the kingpin's flat lower head inside. On the axle
sides the cup's wall runs into two arms joined by a fold above the tread. The axle ends are
modelled as a rolled rim and a dome on a washer. Dimensions measured with a caliper on DiffBot's
caster set the scale for the estimates. A Tente bearing section guides the internal layout.
DiffBot's caster macro and caster_wheel.yaml set the base and swivel frames.
See provenance/swivel_caster_25mm.md.

Frames (positions in mm, the files are in metres, z up):
- swivel_caster_25mm_base: the fixed part, with standoffs, plate, bearing and kingpin. z = 0 is
  the shared bearing datum. The standoffs end at the chosen z = +15 mm. The swivel axis is at
  x = -1 mm (DiffBot's hub joint is 1 mm behind its base joint).
- swivel_caster_25mm_wheel_support: the swivelling fork, its swivel axis at x = y = 0 and its
  datum at z = 0. The axle is 17.25 mm below the datum with an estimated trail of 14.3 mm.
- swivel_caster_25mm_wheel: the wheel, centred on its axle, the axle along y.
"""
from enum import Enum
import math
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Tuple

import cadquery as cq

from generators.dg01d_e_gearmotor import Cross
from generators.fillets import fillet_arc
from generators.mesh_export import Model
from generators.mesh_export import phong
from generators.mesh_export import SubPart
from generators.mesh_export import tessellate_faces

TITLE = 'Swivel caster with a 25 mm wheel (DiffBot)'


class PlateDimensions(NamedTuple):
    """Distances along the plate's short and long sides (mm)."""

    x: float
    y: float


class Bore(NamedTuple):
    """A blind bore in a standoff (mm)."""

    diameter: float
    depth: float


class ProfilePoint(NamedTuple):
    """A point on a sheet's middle surface or the cap outline in radial section (mm)."""

    radius: float
    z: float


class ProfileDrop(NamedTuple):
    """A radius and a distance down from a reference plane (mm)."""

    radius: float
    drop: float


class SidePoint(NamedTuple):
    """A point in the side view of the fork (mm)."""

    x: float
    z: float


class PathKind(Enum):
    """The two ways to reach the next point on a turned profile."""

    LINE = 1
    ARC = 2


class PathPiece(NamedTuple):
    """A segment in (radius, axial position), with a point on the arc for a round."""

    kind: PathKind
    end: Tuple[float, float]
    middle: Optional[Tuple[float, float]] = None


class Head(NamedTuple):
    """A head's size across and along its axis (mm)."""

    diameter: float
    height: float


class Washer(NamedTuple):
    """The narrow shoulder under the domed axle head (mm)."""

    radius: float
    thickness: float


class WheelDish(NamedTuple):
    """Dimensions of the recessed side before rounding its corners (mm)."""

    hub_radius: float
    face_radius: float
    lip_radius: float
    face_y: float


class TreadShoulder(NamedTuple):
    """Centre of the +y shoulder arc (mm) and direction to the crown contact (radians)."""

    centre_radius: float
    centre_y: float
    angle: float


# ---------------------------------------------------------------------------------------------
# Parameters in mm. Caliper readings refer to DiffBot's caster.
# The base and swivel offsets follow DiffBot's caster_wheel.yaml and caster macro.
# ---------------------------------------------------------------------------------------------
SWIVEL_AXIS_X = -1.0          # in the base's frame: hub joint dx -0.077 minus base dx -0.076
STANDOFF_TOP_Z = 15.0         # choice of mounting plane relative to the bearing datum
STANDOFF_LENGTH = 10.0        # caliper, brass end to end
PLATE_TOP_Z = STANDOFF_TOP_Z - STANDOFF_LENGTH
STANDOFF_ACROSS_FLATS = 5.0   # assumed for a hexagonal M3 standoff
STANDOFF_CHAMFER = 0.3        # the hexagon's end edges (choice)
# The M3 internal thread at the chassis end, shown as a smooth blind bore of the tapping
# diameter, without a thread profile (choice)
STANDOFF_THREAD = Bore(diameter=2.5, depth=3.0)
PLATE_SIZE = PlateDimensions(x=31.87, y=38.12)  # caliper, outside the corner lugs
PLATE_THICKNESS = 1.3         # estimate from a similar 38 x 32 mm plate (Electrokit)
PLATE_BOTTOM_Z = PLATE_TOP_Z - PLATE_THICKNESS
PLATE_MIDDLE_Z = PLATE_TOP_Z - PLATE_THICKNESS / 2
PLATE_CORNER_RADIUS = 3.5     # estimated from plate width, also used at the scallop ends
PLATE_SIDE_CUT = 3.0          # estimated inset at the middle of each short edge
PLATE_CUT_RADIUS = 22.0       # estimate from the inset and the span between the lugs
PLATE_HOLE_DIAMETER = 3.4     # choice for M3 clearance
# Caliper across the outside of two standoff screw heads and across one head. Assume the
# screws under the plate have the same diameter. Estimate their height from that diameter.
SCREW_SPAN = PlateDimensions(x=28.5, y=34.5)
TOP_SCREW_DIAMETER = 5.0
PLATE_HOLES = PlateDimensions(x=(SCREW_SPAN.x - TOP_SCREW_DIAMETER) / 2,
                              y=(SCREW_SPAN.y - TOP_SCREW_DIAMETER) / 2)
SCREW_HEAD = Head(diameter=TOP_SCREW_DIAMETER, height=1.5)
SCREW_CROSS = Cross(length=3.0, width=0.6, depth=0.6)  # choice
# The plate's pressed raceway, a revolved sheet. Drops are below the flat plate's middle.
# Estimate the outer shoulder from the plate width. The trough's depth of
# 3.35 and the arch over the balls are choices guided by Tente's section.
PLATE_RACE = (
    ProfileDrop(14.6, 0.0), ProfileDrop(13.0, 0.6), ProfileDrop(11.6, 2.7),
    ProfileDrop(10.7, 3.35), ProfileDrop(9.9, 3.05), ProfileDrop(9.3, 1.9),
    ProfileDrop(8.8, 1.35), ProfileDrop(8.3, 1.1), ProfileDrop(7.5, 1.0),
    ProfileDrop(6.7, 1.1), ProfileDrop(6.2, 1.4), ProfileDrop(5.6, 1.9),
    ProfileDrop(4.8, 1.45), ProfileDrop(4.2, 0.9), ProfileDrop(3.6, 0.65), ProfileDrop(0.0, 0.65))
BALLS = 12                    # chosen count in a single row (Tente and Adafruit)
BALL_DIAMETER = 3.2           # choice (Tente's section: about 3.5 to 4)
BALL_CIRCLE_RADIUS = 7.5      # Tente's section: about Ø 15 mm
BALL_Z = 0.95                 # the balls' centres, between the plate's arch and the fork's track
KINGPIN_DIAMETER = 4.0        # choice
KINGPIN_HEAD = Head(diameter=7.44, height=2.0)  # height estimated from the measured diameter
KINGPIN_HEAD_ROUND = 0.4      # choice
# Estimate the concentric steps of the race cap from the arm span. Drops run from the
# underside of the cup floor down to each step, from the rim inwards to the lower head.
RACE_CAP = (ProfileDrop(5.6, 0.1), ProfileDrop(5.6, 0.5), ProfileDrop(5.2, 0.9),
            ProfileDrop(4.9, 0.9), ProfileDrop(4.8, 1.3), ProfileDrop(4.7, 1.3))
LOWER_HEAD_RADIUS = 4.6       # estimate from the arm span
LOWER_HEAD_BOTTOM_Z = -3.3    # chosen lowest point of the base
LOWER_HEAD_MIN_HEIGHT = 0.2   # choice, leave a visible rim below the cap

# Assume the arm edge reading also applies to the folded bridge and cup.
FORK_THICKNESS = 1.4          # caliper, one arm
FORK_OUTER_WIDTH = 18.0       # caliper, both arms beside the axle
FORK_INNER_HALF_WIDTH = FORK_OUTER_WIDTH / 2 - FORK_THICKNESS
# Cup (r, z of the sheet's middle). Estimate the Ø24.7 rim from the arm span and its depth
# from the wheel diameter. Choose the internal profile to clear the bearing above.
FORK_CUP = (
    ProfilePoint(0.0, -0.75), ProfilePoint(3.0, -0.75), ProfilePoint(5.7, -0.75),
    ProfilePoint(6.3, -1.1), ProfilePoint(6.9, -1.45), ProfilePoint(7.5, -1.55),
    ProfilePoint(8.1, -1.45), ProfilePoint(8.7, -1.1), ProfilePoint(9.3, -0.75),
    ProfilePoint(10.0, -0.75), ProfilePoint(10.65, -0.75), ProfilePoint(11.15, -0.89),
    ProfilePoint(11.52, -1.25), ProfilePoint(11.65, -1.75), ProfilePoint(11.65, -2.7),
    ProfilePoint(11.65, -3.65))
KINGPIN_HOLE = 2.2            # choice of radius for clearance around the kingpin
# Estimate the arm outline and the position of the fold from the wheel diameter.
FORK_FRONT_X = 5.5            # estimate where the diagonal meets the cup rim before rounding
FORK_FRONT_FILLET = 3.0       # estimated radius of that transition
FORK_ARM_FLAT_Z = -18.0       # choice, carry the visible crease down to the diagonal cut
FORK_FOLD_X = -8.0            # estimated crease between the curved and flat portions
FORK_BRIDGE_BOTTOM = -3.75    # estimated underside of the fold just above the tread
FORK_BRIDGE_ROUND = 2.5       # estimate from the arm span, leaves a visible inside bend
FORK_BRIDGE_OPENING = 10.7    # choice of radius, trim the bridge just inside the cup wall
FORK_TIP_RADIUS = 4.75        # estimate, the Ø9.3 dome nearly fills the rounded tip
FORK_ARM_BEND_STEPS = 20      # choice of loft resolution
FORK_ARM_ARC_STEPS = 16       # choice of samples across each face
FORK_ARM_START_ANGLE = 40.0   # choice, degrees from +x, beyond the fillet for trimming
FORK_ARM_OVERLAP = 0.4        # choice, extend both faces up into the cup wall
# Keep the loft clear of coincident cup surfaces and leave a strip at the rim wide enough
# for a closed tessellation.
FORK_ROOT_INSET = 0.05        # choice
FORK_FOLD_BLEND = 3.0         # choice, ease the rim into the fold near the back of each arm

CASTER_HEIGHT = 45.0          # caliper, open standoff ends to the bottom of the tread
WHEEL_RADIUS = 25.5 / 2       # caliper, diameter across the tread at axle height
TREAD_SPAN = 43.0  # approximate caliper span from the front long edge to the back of the tread
AXLE_Z = STANDOFF_TOP_Z - CASTER_HEIGHT + WHEEL_RADIUS
# Assume the swivel axis is midway between the plate's long edges.
AXLE_X = -round(TREAD_SPAN - PLATE_SIZE.x / 2 - WHEEL_RADIUS, 1)
AXLE_DIAMETER = 3.0           # choice
AXLE_CLEARANCE = 0.1          # choice of radial clearance in the arms and wheel
# Both end diameters were measured with a caliper. Estimate the profiles from those
# diameters and the span over the arms. The narrow shoulder may be part of the head.
AXLE_HEAD = Head(diameter=9.3, height=1.9)
AXLE_HEAD_ROUND = 0.4         # estimate from the larger end diameter
AXLE_WASHER = Washer(radius=3.25, thickness=0.6)  # estimate
AXLE_ROLLED_HEAD = Head(diameter=7.0, height=1.5)
AXLE_DIMPLE_RADIUS = 2.1      # estimate from the rolled end
AXLE_ROLL_RADIUS = (AXLE_ROLLED_HEAD.diameter / 2 - AXLE_DIMPLE_RADIUS) / 2  # semicircular lip

WHEEL_HALF_WIDTH = 7.2        # hub width estimated from the gap between the arms
TREAD_HALF_WIDTH = 12.71 / 2  # caliper, likely across the white tread
TREAD_ROUND = 2.5             # estimate from the tread width
TREAD_CROWN_RADIUS = 30.0     # choice for the slight bow across the tread
# Estimate the hub and lip from the wheel diameter, the face depth from the projecting hub.
WHEEL_DISH = WheelDish(hub_radius=4.5, face_radius=9.0, lip_radius=9.6, face_y=2.8)
DISH_FLOOR_ROUND = 0.6        # choice for the soft turns at both ends of the recessed face
WHEEL_EDGE_ROUND = 0.25       # choice for the narrower highlights at the lip and hub end
WHEEL_BORE = AXLE_DIAMETER / 2 + AXLE_CLEARANCE
TOOL_MARGIN = 1.0             # choice, extend cuts beyond the sheet
JOIN_OVERLAP = 0.01           # choice, overlap adjoining solids for Boolean operations


LINEAR_DEFLECTION = 0.03
ANGULAR_DEFLECTION = 0.3

# The model uses zinc-plated steel for the plate, raceway, fork and kingpin, brass for the
# standoffs and matte white plastic for the wheel. In COLLADA (Gazebo, RViz) a darker
# diffuse colour with strong, tight highlights reads as metal, a light diffuse colour with weak,
# broad highlights as plastic. In glTF the metals are metallic, with a low roughness from the
# shininess, the wheel is not metallic and rough.
STEEL = phong((0.56, 0.58, 0.62, 1.0), (0.90, 0.91, 0.95, 1.0), 30.0, metallic=True)
MATERIALS = {
    'steel': STEEL,
    'brass': phong((0.72, 0.53, 0.20, 1.0), (0.95, 0.85, 0.55, 1.0), 30.0, metallic=True),
    'axle': phong((0.62, 0.63, 0.66, 1.0), (0.92, 0.92, 0.95, 1.0), 40.0, metallic=True),
    'wheel': phong((0.93, 0.93, 0.90, 1.0), (0.08, 0.08, 0.08, 1.0), 6.0),
}


# ---------------------------------------------------------------------------------------------
# Checks of the parameters
# ---------------------------------------------------------------------------------------------
def race_cap_profile() -> List[ProfilePoint]:
    """Locate the steps of the cap below the underside of the cup floor."""
    underside = FORK_CUP[0].z - FORK_THICKNESS / 2
    return [ProfilePoint(step.radius, underside - step.drop) for step in RACE_CAP]


def check_race_cap() -> None:
    """Check that the cap leaves room for the lower head and stays inside the ball track."""
    cap_bottom = race_cap_profile()[-1].z
    if cap_bottom - LOWER_HEAD_BOTTOM_Z < LOWER_HEAD_MIN_HEIGHT:
        raise ValueError(f'race cap reaches {cap_bottom} mm: no room for the lower head above '
                         f'{LOWER_HEAD_BOTTOM_Z} mm')
    # The normal offset brings the descending underside inwards. Conservatively stop at
    # the last level node of the middle surface, before the first descending segment.
    floor_limit = next(node.radius for node, after in zip(FORK_CUP, FORK_CUP[1:])
                       if after.z < node.z)
    if max(step.radius for step in RACE_CAP) > floor_limit:
        raise ValueError("the race cap must stay inside the cup floor's ball track")


def check_wheel_space() -> None:
    """Check the running clearances beside the hub and above the tread."""
    if FORK_INNER_HALF_WIDTH <= WHEEL_HALF_WIDTH:
        raise ValueError(f'the arms are {2 * FORK_INNER_HALF_WIDTH} mm apart: no room for the '
                         f"wheel's hub, which is {2 * WHEEL_HALF_WIDTH} mm wide")
    if AXLE_Z + WHEEL_RADIUS >= FORK_BRIDGE_BOTTOM:
        raise ValueError('the bridge must clear the tread')


def check_fork_arms() -> None:
    """Check that the arm lofts run from inside the cup wall to the flat sheet."""
    rim = FORK_CUP[-1]
    if FORK_INNER_HALF_WIDTH >= rim.radius - FORK_THICKNESS / 2:
        raise ValueError("the flat arms must lie inside the cup's wall")
    if not AXLE_Z - FORK_TIP_RADIUS - TOOL_MARGIN < FORK_ARM_FLAT_Z < rim.z:
        raise ValueError("the arm's flat part must lie between its bottom and the cup rim")
    if (math.hypot(FORK_FOLD_X, FORK_INNER_HALF_WIDTH) <= rim.radius - FORK_THICKNESS / 2
            or math.hypot(FORK_FOLD_X, FORK_OUTER_WIDTH / 2) >= rim.radius + FORK_THICKNESS / 2):
        raise ValueError('the arm roots must start within the thickness of the cup wall')


def dish_wall_angle() -> float:
    """Return the angle from the radial face to the tapered wall before rounding."""
    return math.atan2(TREAD_HALF_WIDTH - WHEEL_DISH.face_y,
                      WHEEL_DISH.lip_radius - WHEEL_DISH.face_radius)


def tread_shoulder() -> TreadShoulder:
    """Locate the shoulder circle tangent to the side and inside the crown circle."""
    # The common normal through the contact joins the two centres. Their separation
    # is the difference of the radii, and the crown centre lies on the middle plane.
    distance = TREAD_CROWN_RADIUS - TREAD_ROUND
    centre_y = TREAD_HALF_WIDTH - TREAD_ROUND
    angle = math.asin(centre_y / distance)
    centre_radius = WHEEL_RADIUS - TREAD_CROWN_RADIUS + distance * math.cos(angle)
    return TreadShoulder(centre_radius, centre_y, angle)


def check_wheel_dish() -> None:
    """Check that the crown spans the shoulders and the dish leaves a flat lip."""
    if not TREAD_ROUND < TREAD_HALF_WIDTH < TREAD_CROWN_RADIUS:
        raise ValueError('the crown and shoulders must fit across the tread')
    lip_end = WHEEL_DISH.lip_radius + WHEEL_EDGE_ROUND * math.tan(dish_wall_angle() / 2)
    if tread_shoulder().centre_radius <= lip_end:
        raise ValueError("the wheel's dish reaches into the tread's rounds")


def check_axle_head() -> None:
    """Leave a positive rise for the spherical cap above the rounded edge."""
    if 2 * AXLE_HEAD_ROUND >= AXLE_HEAD.height:
        raise ValueError('the rounded edge leaves no rise for the axle dome')


PARAMETER_CHECKS = (check_race_cap, check_wheel_space, check_fork_arms, check_wheel_dish,
                    check_axle_head)


def check_parameters() -> None:
    """Reject inconsistent dimensions before building any of the three meshes."""
    for check in PARAMETER_CHECKS:
        check()


# ---------------------------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------------------------
def line(radius: float, position: float) -> PathPiece:
    """Return a straight segment ending at the given radius and axial position."""
    return PathPiece(PathKind.LINE, (radius, position))


def round_corner(corner: Tuple[float, float], radius: float,
                 first: Tuple[float, float], second: Tuple[float, float]) -> List[PathPiece]:
    """Approach a corner along a straight edge and turn onto the next edge by a tangent arc."""
    arc = fillet_arc(corner, radius, first, second)
    return [PathPiece(PathKind.LINE, arc.start), PathPiece(PathKind.ARC, arc.end, arc.middle)]


def revolve_path(start: Tuple[float, float], pieces: Sequence[PathPiece],
                 plane: str = 'XZ') -> cq.Workplane:
    """Revolve a closed profile of (radius, position) about z in XZ or y in XY."""
    wp = cq.Workplane(plane).moveTo(*start)
    for piece in pieces:
        if piece.kind is PathKind.LINE:
            wp = wp.lineTo(*piece.end)
        else:
            assert piece.middle is not None
            wp = wp.threePointArc(piece.middle, piece.end)
    return wp.close().revolve(360, (0, 0, 0), (0, 1, 0))


# Keep local copies of union_all, volume and disc so the released 30 mm generator stays
# frozen and neither caster depends on the other for its geometry.
def union_all(shapes: Sequence[cq.Workplane]) -> cq.Workplane:
    """Return the union of the shapes."""
    result = shapes[0]
    for shape in shapes[1:]:
        result = result.union(shape)
    return result


def sheet(nodes: Sequence[ProfilePoint], thickness: float) -> cq.Workplane:
    """Revolve a pressed sheet about z, offsetting its middle along the profile normals.

    Both sheets start on a horizontal run. The plate must meet the flat lugs at full
    thickness even when the next point is already partway down the shoulder.
    """
    upper, lower, tangents = [], [], []
    for k, node in enumerate(nodes):
        before = nodes[max(k - 1, 0)]
        after = nodes[min(k + 1, len(nodes) - 1)]
        radial = after.radius - before.radius
        vertical = after.z - before.z if k else 0.0
        length = math.hypot(radial, vertical)
        tangent_radius, tangent_z = radial / length, vertical / length
        normal_radius, normal_z = -tangent_z, tangent_radius
        if normal_z < 0 or (normal_z == 0 and normal_radius < 0):
            normal_radius, normal_z = -normal_radius, -normal_z
        tangents.append((tangent_radius, tangent_z))
        offset_radius = normal_radius * thickness / 2
        offset_z = normal_z * thickness / 2
        upper.append((node.radius + offset_radius, node.z + offset_z))
        lower.append((node.radius - offset_radius, node.z - offset_z))
    backwards = [(-tangent_radius, -tangent_z)
                 for tangent_radius, tangent_z in reversed(tangents)]
    wp = (cq.Workplane('XZ').moveTo(*upper[0])
          .spline(upper[1:], tangents=tangents, includeCurrent=True)
          .lineTo(*lower[-1])
          .spline(lower[-2::-1], tangents=backwards, includeCurrent=True).close())
    return wp.revolve(360, (0, 0, 0), (0, 1, 0))


def ball(x: float) -> cq.Workplane:
    """Return one bearing ball at x on the y = 0 plane, at the balls' height."""
    return cq.Workplane('XY').sphere(BALL_DIAMETER / 2).translate((x, 0, BALL_Z))


def volume(shape: cq.Workplane) -> float:
    """Return the total volume of the solids in shape (0 if there are none)."""
    return sum(solid.Volume() for solid in shape.solids().vals())


def disc(diameter: float, z0: float, height: float,
         x: float = 0.0, y: float = 0.0) -> cq.Workplane:
    """Return a vertical cylinder from z0 up by height."""
    return cq.Workplane('XY', origin=(x, y, z0)).circle(diameter / 2).extrude(height)


def lug_screw_head(x: float, y: float) -> cq.Workplane:
    """Return a domed screw head with a cross recess under one lug."""
    radius = SCREW_HEAD.diameter / 2
    tip = PLATE_BOTTOM_Z - SCREW_HEAD.height
    sphere = (radius ** 2 + SCREW_HEAD.height ** 2) / (2 * SCREW_HEAD.height)
    middle = (radius / 2, tip + sphere - math.sqrt(sphere ** 2 - radius ** 2 / 4))
    head = revolve_path((0, PLATE_BOTTOM_Z), [
        line(radius, PLATE_BOTTOM_Z), PathPiece(PathKind.ARC, (0, tip), middle)])
    start = tip - JOIN_OVERLAP
    depth = SCREW_CROSS.depth + JOIN_OVERLAP
    slot = (cq.Workplane('XY', origin=(0, 0, start))
            .rect(SCREW_CROSS.length, SCREW_CROSS.width).extrude(depth))
    cross = slot.union(slot.rotate((0, 0, 0), (0, 0, 1), 90))
    return head.cut(cross).translate((x, y, 0))


def mounting_plate(holes: Sequence[Tuple[float, float]]) -> cq.Workplane:
    """Return the pressed plate with straight long edges and scalloped short edges."""
    plate = (cq.Workplane('XY', origin=(SWIVEL_AXIS_X, 0, PLATE_BOTTOM_Z))
             .rect(*PLATE_SIZE).extrude(PLATE_THICKNESS))
    start = PLATE_BOTTOM_Z - TOOL_MARGIN
    depth = PLATE_THICKNESS + 2 * TOOL_MARGIN
    cut_y = PLATE_SIZE.y / 2 + PLATE_CUT_RADIUS - PLATE_SIDE_CUT
    for y in (-cut_y, cut_y):
        plate = plate.cut(disc(2 * PLATE_CUT_RADIUS, start, depth, SWIVEL_AXIS_X, y))
    # Round the four lugs and both ends of each scallop in the same operation.
    plate = plate.edges('|Z').fillet(PLATE_CORNER_RADIUS)
    plate = plate.cut(cq.Workplane('XY', origin=(0, 0, start))
                      .pushPoints(holes).circle(PLATE_HOLE_DIAMETER / 2).extrude(depth))
    plate = plate.cut(disc(2 * PLATE_RACE[0].radius, start, depth, x=SWIVEL_AXIS_X))
    race = sheet([ProfilePoint(node.radius, PLATE_MIDDLE_Z - node.drop) for node in PLATE_RACE],
                 PLATE_THICKNESS)
    if volume(race.intersect(ball(BALL_CIRCLE_RADIUS))) > 0:
        raise ValueError("the balls must stay clear of the plate's raceway")
    return plate.union(race.translate((SWIVEL_AXIS_X, 0, 0)))


def race_cap() -> cq.Workplane:
    """Turn the stepped cap and the kingpin's lower head below the cup floor."""
    profile = race_cap_profile()
    head_radius = LOWER_HEAD_RADIUS
    cap_bottom = profile[-1].z
    head_height = cap_bottom - LOWER_HEAD_BOTTOM_Z
    return revolve_path((0, profile[0].z), [
        *[line(step.radius, step.z) for step in profile],
        line(head_radius, cap_bottom), line(head_radius, LOWER_HEAD_BOTTOM_Z + head_height / 2),
        PathPiece(PathKind.ARC, end=(head_radius - head_height / 2, LOWER_HEAD_BOTTOM_Z),
                  middle=(head_radius - head_height / 4, LOWER_HEAD_BOTTOM_Z + head_height / 10)),
        line(0, LOWER_HEAD_BOTTOM_Z)])


def kingpin() -> cq.Workplane:
    """Join the upper head and shaft to the cap and lower head on the swivel axis."""
    centre_top = PLATE_TOP_Z - PLATE_RACE[-1].drop
    head_top = centre_top + KINGPIN_HEAD.height
    radius = KINGPIN_HEAD.diameter / 2
    head = revolve_path((0, centre_top - JOIN_OVERLAP), [
        line(radius, centre_top - JOIN_OVERLAP),
        *round_corner((radius, head_top), KINGPIN_HEAD_ROUND, (0, -1), (-1, 0)),
        line(0, head_top)])
    shaft = disc(KINGPIN_DIAMETER, LOWER_HEAD_BOTTOM_Z, centre_top - LOWER_HEAD_BOTTOM_Z)
    return head.union(shaft).union(race_cap()).translate((SWIVEL_AXIS_X, 0, 0))


def ball_row() -> cq.Workplane:
    """Space the bearing balls evenly around the swivel axis."""
    angles = [2 * math.pi * k / BALLS for k in range(BALLS)]
    return union_all([ball(SWIVEL_AXIS_X + BALL_CIRCLE_RADIUS * math.cos(angle))
                      .translate((0, BALL_CIRCLE_RADIUS * math.sin(angle), 0))
                      for angle in angles])


def make_base() -> Dict[str, cq.Workplane]:
    """Assemble the fixed steel parts and the four brass standoffs."""
    check_parameters()
    holes = [(SWIVEL_AXIS_X + sx * PLATE_HOLES.x, sy * PLATE_HOLES.y)
             for sx in (-1, 1) for sy in (-1, 1)]
    steel = mounting_plate(holes).union(kingpin()).union(ball_row())
    for x, y in holes:
        steel = steel.union(lug_screw_head(x, y))
    if len(steel.solids().vals()) != BALLS + 1:
        raise ValueError('the balls must stay separate from the rest of the steel and each other')
    brass = union_all([standoff(x, y, PLATE_TOP_Z) for x, y in holes])
    return {'steel': steel, 'brass': brass}


def standoff(x: float, y: float, z0: float) -> cq.Workplane:
    """Return a hexagonal brass standoff from z0 up to the chassis, chamfered, with a bore."""
    body = (cq.Workplane('XY', origin=(x, y, z0))
            .polygon(6, STANDOFF_ACROSS_FLATS / math.cos(math.pi / 6))
            .extrude(STANDOFF_TOP_Z - z0))
    body = body.faces('>Z').edges().chamfer(STANDOFF_CHAMFER)
    body = body.faces('<Z').edges().chamfer(STANDOFF_CHAMFER)
    bottom = STANDOFF_TOP_Z - STANDOFF_THREAD.depth
    return body.cut(cq.Workplane('XY', origin=(x, y, bottom))
                    .circle(STANDOFF_THREAD.diameter / 2)
                    .extrude(STANDOFF_THREAD.depth + TOOL_MARGIN))


def tangent_point(point: SidePoint, centre: SidePoint, radius: float, side: int) -> SidePoint:
    """Return the contact of the tangent on the chosen side of the tip circle."""
    dx, dz = point.x - centre.x, point.z - centre.z
    distance = math.hypot(dx, dz)
    angle = math.atan2(dz, dx) + side * math.acos(radius / distance)
    return SidePoint(centre.x + radius * math.cos(angle), centre.z + radius * math.sin(angle))


def arm_outline() -> cq.Workplane:
    """Return a prism that trims the arms to the side outline around the axle and bridge."""
    rim = FORK_CUP[-1]
    front = SidePoint(FORK_FRONT_X, rim.z)
    rear = SidePoint(AXLE_X, rim.z)
    axle = SidePoint(AXLE_X, AXLE_Z)
    front_tip = tangent_point(front, axle, FORK_TIP_RADIUS, -1)
    rear_tip = tangent_point(rear, axle, FORK_TIP_RADIUS, 1)
    bottom = SidePoint(AXLE_X, AXLE_Z - FORK_TIP_RADIUS)
    edge = SidePoint(front_tip.x - front.x, front_tip.z - front.z)
    length = math.hypot(*edge)
    arc = fillet_arc(front, FORK_FRONT_FILLET, (1, 0), (edge.x / length, edge.z / length))
    span = rim.radius + FORK_THICKNESS
    return (cq.Workplane('XZ', origin=(0, span, 0))
            .moveTo(span, 0).lineTo(span, rim.z).lineTo(*arc.start)
            .threePointArc(arc.middle, arc.end).lineTo(*front_tip)
            .threePointArc(bottom, rear_tip).lineTo(*rear)
            .lineTo(rear.x, 0).close().extrude(2 * span))


def fork_bridge() -> cq.Workplane:
    """Return the folded sheet over the tread and down both sides to the axle."""
    rear = AXLE_X - FORK_TIP_RADIUS - TOOL_MARGIN
    bottom = AXLE_Z - FORK_TIP_RADIUS - TOOL_MARGIN
    length = FORK_FOLD_X - rear
    height = FORK_BRIDGE_BOTTOM - bottom
    outside = (cq.Workplane('XY', origin=(rear, 0, bottom))
               .box(length, FORK_OUTER_WIDTH, height + FORK_THICKNESS,
                    centered=(False, True, False))
               .edges('|X and >Z').fillet(FORK_BRIDGE_ROUND))
    inside = (cq.Workplane('XY', origin=(rear - TOOL_MARGIN, 0, bottom - TOOL_MARGIN))
              .box(length + 2 * TOOL_MARGIN, 2 * FORK_INNER_HALF_WIDTH, height + TOOL_MARGIN,
                   centered=(False, True, False))
              .edges('|X and >Z').fillet(FORK_BRIDGE_ROUND - FORK_THICKNESS))
    opening = disc(2 * FORK_BRIDGE_OPENING, FORK_BRIDGE_BOTTOM - TOOL_MARGIN,
                   FORK_THICKNESS + 2 * TOOL_MARGIN)
    return outside.cut(inside).cut(opening)


def arm_face_points(flat_y: float, radius: float, z: float, share: float,
                    fold_y: float) -> List[cq.Vector]:
    """Ease a circular section towards the flat arm face and into the fold at this height.

    The cup and the flat sheet meet at slightly different widths. Confine the correction
    to the back of the flare so the rest of the root follows the cup's radius.
    """
    start = math.radians(FORK_ARM_START_ANGLE)
    end = math.acos(FORK_FOLD_X / radius)
    root_y = math.sqrt(radius ** 2 - FORK_FOLD_X ** 2)
    correction = fold_y - (root_y + (flat_y - root_y) * share)
    points = []
    for k in range(FORK_ARM_ARC_STEPS):
        angle = start + (end - start) * k / FORK_ARM_ARC_STEPS
        x = radius * math.cos(angle)
        blend = max(0.0, 1 - (x - FORK_FOLD_X) / FORK_FOLD_BLEND)
        wall_y = radius * math.sin(angle)
        y = wall_y + (flat_y - wall_y) * share + correction * blend ** 2
        points.append(cq.Vector(x, y, z))
    points.append(cq.Vector(FORK_FOLD_X, fold_y, z))
    return points


def arm_section(z: float, share: float) -> cq.Wire:
    """Close the two face splines at height z inside the bend of the bridge."""
    rim = FORK_CUP[-1]
    offset = FORK_THICKNESS / 2 - FORK_ROOT_INSET
    flat_y = FORK_OUTER_WIDTH / 2
    # Follow the cup across the top of the crease. Ease back to the flat arm over
    # one outer bend radius below the rim, leaving the inside of the fold in place.
    cup_y = math.sqrt((rim.radius + offset) ** 2 - FORK_FOLD_X ** 2)
    depth = min(1.0, max(0.0, (rim.z - z) / FORK_BRIDGE_ROUND))
    fold_y = flat_y + (cup_y - flat_y) * (1 + math.cos(math.pi * depth)) / 2
    outer = arm_face_points(flat_y, rim.radius + offset, z, share, fold_y)
    inner = arm_face_points(FORK_INNER_HALF_WIDTH, rim.radius - offset, z, share,
                            FORK_INNER_HALF_WIDTH)
    # Reach one inside bend radius behind the crease, midway through the flat sheet.
    # This overlap fills the notch where the outside of the bridge curves inwards.
    overlap = FORK_BRIDGE_ROUND - FORK_THICKNESS
    join = cq.Vector(FORK_FOLD_X - overlap, (flat_y + FORK_INNER_HALF_WIDTH) / 2, z)
    return cq.Wire.assembleEdges([
        cq.Edge.makeSpline(outer),
        cq.Edge.makeLine(outer[-1], join),
        cq.Edge.makeLine(join, inner[-1]),
        cq.Edge.makeSpline(inner[::-1]),
        cq.Edge.makeLine(inner[0], outer[0])])


def fork_arm() -> cq.Workplane:
    """Return the curved part of the +y arm between the cup and the folded sheet."""
    top = FORK_CUP[-1].z + FORK_ARM_OVERLAP
    sections = []
    for k in range(FORK_ARM_BEND_STEPS + 1):
        step = k / FORK_ARM_BEND_STEPS
        # The half cosine leaves the wall and meets the flat sheet vertically.
        share = (1 - math.cos(math.pi * step)) / 2
        z = top + (FORK_ARM_FLAT_Z - top) * step
        sections.append(arm_section(z, share))
    sections.append(arm_section(AXLE_Z - FORK_TIP_RADIUS - TOOL_MARGIN, 1.0))
    return cq.Workplane('XY').add(cq.Solid.makeLoft(sections, True))


def axle_head(shoulder: float) -> cq.Workplane:
    """Turn the larger axle head with a round tangent to its underside and spherical cap."""
    # The edge circle touches the cap from inside, so the distance between their
    # centres equals the difference of their radii.
    edge = AXLE_HEAD_ROUND
    centre_radius = AXLE_HEAD.diameter / 2 - edge
    rise = AXLE_HEAD.height - 2 * edge
    sphere = edge + (centre_radius ** 2 + rise ** 2) / (2 * rise)
    centre = shoulder - AXLE_HEAD.height + sphere
    angle = math.atan2(centre - (shoulder - edge), centre_radius)
    contact = (centre_radius + edge * math.cos(angle), shoulder - edge - edge * math.sin(angle))
    halfway = (angle + math.pi / 2) / 2
    return revolve_path((0, shoulder), [
        line(centre_radius, shoulder),
        PathPiece(PathKind.ARC, end=contact, middle=(AXLE_HEAD.diameter / 2, shoulder - edge)),
        PathPiece(PathKind.ARC, end=(0, shoulder - AXLE_HEAD.height),
                  middle=(sphere * math.cos(halfway), centre - sphere * math.sin(halfway)))])


def make_axle() -> cq.Workplane:
    """Return the axle with a shoulder and dome at -y and a recessed rolled rim at +y."""
    outer = FORK_OUTER_WIDTH / 2
    shoulder = -outer - AXLE_WASHER.thickness
    shaft_radius = AXLE_DIAMETER / 2
    rim_radius = AXLE_ROLLED_HEAD.diameter / 2
    tip = outer + AXLE_ROLLED_HEAD.height
    lip = tip - AXLE_ROLL_RADIUS
    body = revolve_path((0, shoulder), [
        line(AXLE_WASHER.radius, shoulder), line(AXLE_WASHER.radius, -outer),
        line(shaft_radius, -outer), line(shaft_radius, outer),
        line(rim_radius, outer), line(rim_radius, lip),
        PathPiece(PathKind.ARC, end=(AXLE_DIMPLE_RADIUS, lip),
                  middle=(rim_radius - AXLE_ROLL_RADIUS, tip)),
        line(0, lip)])
    return (body.union(axle_head(shoulder)).rotate((0, 0, 0), (1, 0, 0), -90)
            .translate((AXLE_X, 0, AXLE_Z)))


def fork_steel() -> cq.Workplane:
    """Join the cup, arms and bridge and bore the swivel and axle holes."""
    cup = sheet(FORK_CUP, FORK_THICKNESS)
    if volume(cup.intersect(ball(BALL_CIRCLE_RADIUS))) > 0:
        raise ValueError("the balls must stay clear of the cup's ball track")
    arm = fork_arm()
    arms = fork_bridge().union(arm).union(arm.mirror('XZ')).intersect(arm_outline())
    steel = cup.union(arms)
    steel = steel.cut(disc(2 * KINGPIN_HOLE, FORK_CUP[0].z - FORK_THICKNESS,
                           2 * FORK_THICKNESS))
    span = FORK_OUTER_WIDTH / 2 + TOOL_MARGIN
    axle_hole = (cq.Workplane('XZ', origin=(AXLE_X, span, AXLE_Z))
                 .circle(AXLE_DIAMETER / 2 + AXLE_CLEARANCE).extrude(2 * span))
    return steel.cut(axle_hole)


def make_fork() -> Dict[str, cq.Workplane]:
    """Fit the axle through the tips of the pressed steel fork."""
    check_parameters()
    return {'steel': fork_steel(), 'axle': make_axle()}


def tread_profile() -> List[PathPiece]:
    """Trace the two shoulders and their tangent crown from the -y side to the +y side."""
    shoulder = tread_shoulder()
    radius = shoulder.centre_radius
    y = shoulder.centre_y
    contact_radius = radius + TREAD_ROUND * math.cos(shoulder.angle)
    contact_y = y + TREAD_ROUND * math.sin(shoulder.angle)
    halfway = (shoulder.angle + math.pi / 2) / 2
    middle_radius = radius + TREAD_ROUND * math.cos(halfway)
    middle_y = y + TREAD_ROUND * math.sin(halfway)
    return [
        line(radius, -TREAD_HALF_WIDTH),
        PathPiece(PathKind.ARC, (contact_radius, -contact_y), (middle_radius, -middle_y)),
        PathPiece(PathKind.ARC, (contact_radius, contact_y), (WHEEL_RADIUS, 0)),
        PathPiece(PathKind.ARC, (radius, TREAD_HALF_WIDTH), (middle_radius, middle_y))]


def make_wheel() -> Dict[str, cq.Workplane]:
    """Turn the projecting hub, rounded dishes and crowned tread about y."""
    check_parameters()
    dish = WHEEL_DISH
    angle = dish_wall_angle()
    radial, axial = math.cos(angle), math.sin(angle)
    pieces = [
        *round_corner((dish.hub_radius, -WHEEL_HALF_WIDTH), WHEEL_EDGE_ROUND, (-1, 0), (0, 1)),
        *round_corner((dish.hub_radius, -dish.face_y), DISH_FLOOR_ROUND, (0, -1), (1, 0)),
        *round_corner((dish.face_radius, -dish.face_y), DISH_FLOOR_ROUND,
                      (-1, 0), (radial, -axial)),
        *round_corner((dish.lip_radius, -TREAD_HALF_WIDTH), WHEEL_EDGE_ROUND,
                      (-radial, axial), (1, 0)),
        *tread_profile(),
        *round_corner((dish.lip_radius, TREAD_HALF_WIDTH), WHEEL_EDGE_ROUND,
                      (1, 0), (-radial, -axial)),
        *round_corner((dish.face_radius, dish.face_y), DISH_FLOOR_ROUND,
                      (radial, axial), (-1, 0)),
        *round_corner((dish.hub_radius, dish.face_y), DISH_FLOOR_ROUND, (1, 0), (0, 1)),
        *round_corner((dish.hub_radius, WHEEL_HALF_WIDTH), WHEEL_EDGE_ROUND, (0, -1), (-1, 0)),
        line(WHEEL_BORE, WHEEL_HALF_WIDTH)]
    return {'wheel': revolve_path((WHEEL_BORE, -WHEEL_HALF_WIDTH), pieces, plane='XY')}


# ---------------------------------------------------------------------------------------------
# Meshes
# ---------------------------------------------------------------------------------------------
FRAMES = {
    'swivel_caster_25mm_base': (
        'Base of the 25 mm caster. The bearing datum is at z = 0. '
        f'The standoffs end at the mounting plane z = {STANDOFF_TOP_Z:+g} mm. '
        f'The swivel axis is at x = {SWIVEL_AXIS_X:g} mm, y = 0.'),
    'swivel_caster_25mm_wheel_support': (
        'Fork of the 25 mm caster. The swivel axis is at x = y = 0, the bearing datum at z = 0. '
        f'The axle runs along y at x = {AXLE_X:g} mm (estimated), z = {AXLE_Z:g} mm.'),
    'swivel_caster_25mm_wheel': (
        'Wheel of the 25 mm caster. The origin is at the axle centre, the axle along y. '
        f'Tread radius {WHEEL_RADIUS:g} mm.'),
}
SUB_PARTS = {
    'swivel_caster_25mm_base': {'plate': 'steel', 'standoffs': 'brass'},
    'swivel_caster_25mm_wheel_support': {'fork': 'steel', 'axle': 'axle'},
    'swivel_caster_25mm_wheel': {'wheel': 'wheel'},
}


def caster_model(name: str, solids: Dict[str, cq.Workplane]) -> Model:
    """Return one of the caster's meshes, one sub-part per material."""
    sub_parts = [SubPart(part, {material: tessellate_faces(solids[material], LINEAR_DEFLECTION,
                                                           ANGULAR_DEFLECTION)})
                 for part, material in SUB_PARTS[name].items()]
    return Model(name, f'{TITLE}: {name}', FRAMES[name], MATERIALS, sub_parts)


def build() -> List[Model]:
    """Return the caster's three meshes."""
    return [caster_model('swivel_caster_25mm_base', make_base()),
            caster_model('swivel_caster_25mm_wheel_support', make_fork()),
            caster_model('swivel_caster_25mm_wheel', make_wheel())]
