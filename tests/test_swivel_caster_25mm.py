# SPDX-FileCopyrightText: 2026 ROS Mobile Robots
# SPDX-License-Identifier: BSD-3-Clause
"""Test the 25 mm caster's caliper dimensions and the clearances between its moving parts.

Run from the repository's root with the packages of generators/requirements.txt:

  python3 -m unittest discover -s tests
"""
import math
from typing import Dict
import unittest
from unittest import mock

import cadquery as cq

from generators import swivel_caster_25mm as caster

# Caliper readings in mm. Each screw span includes one head diameter beyond the centres.
PLATE_WIDTH = 31.87
PLATE_LENGTH = 38.12
TOP_SCREW_DIAMETER = 5.0
KINGPIN_HEAD_DIAMETER = 7.44
HALF_PITCH_X = (28.5 - TOP_SCREW_DIAMETER) / 2
HALF_PITCH_Y = (34.5 - TOP_SCREW_DIAMETER) / 2
POST_CENTRES = {(x, y) for x in (-HALF_PITCH_X, HALF_PITCH_X)
                for y in (-HALF_PITCH_Y, HALF_PITCH_Y)}
STANDOFF_LENGTH = 10.0
CASTER_HEIGHT = 45.0
WHEEL_DIAMETER = 25.5
TREAD_SPAN = 43.0  # approximate span from the plate's front long edge to the back of the tread
TREAD_WIDTH = 12.71  # likely across the white tread, contact with the hub is uncertain
OUTER_ARM_SPAN = 18.0
ARM_THICKNESS = 1.4
INNER_ARM_SPAN = OUTER_ARM_SPAN - 2 * ARM_THICKNESS
# Both diameters were measured with a caliper. The end profiles and sides are estimates.
DOME_DIAMETER = 9.3
ROLLED_DIAMETER = 7.0
# Design clearances and probe locations in mm.
ARM_CLEARANCE = INNER_ARM_SPAN / 2 - caster.WHEEL_HALF_WIDTH
AXLE_CLEARANCE = 0.1  # radial gap specified for the model
BRIDGE_OUTER_ROUND = 2.5  # estimated bridge bend in the caster parameter block
HALF_WIDTH_INSIDE_THE_HUB = caster.WHEEL_HALF_WIDTH - ARM_CLEARANCE / 2
FOLD_INSIDE_THE_CUP = -7.5  # the inner root falls short of the wall at this fold
HALF_GAP_BEYOND_WALL = 11.0  # just outside the cup's 10.95 inner radius
FLAT_LIMIT_AT_BOTTOM = -23.0  # bottom of the untrimmed arm
NOMINAL_CAP_RADIUS = 5.6  # half the estimated 11.2 diameter
CAP_RADII_IN_TRACK = (6.0, 6.3)  # both enclose the underside probe in the outer step
LIP_IN_SHOULDER = 9.85  # the edge round runs past the crowned shoulder's side contact
PROBE_OFFSET = 0.2  # mm outside a face, so a misplaced face changes the distance
RIM_BAND = 0.05  # bracket each expected face above and below the cup rim
DISTANCE_TOLERANCE = 0.001  # mm


class CasterTest(unittest.TestCase):
    """The caster at the inferred screw pitch, derived axle height and estimated trail."""

    base: Dict[str, cq.Workplane]
    fork: Dict[str, cq.Workplane]
    wheel: cq.Workplane
    plate: cq.Solid
    arms: cq.Solid

    @classmethod
    def setUpClass(cls) -> None:
        """Build the three parts once and centre the wheel on the fork's axle."""
        cls.base = caster.make_base()
        cls.fork = caster.make_fork()
        cls.wheel = caster.make_wheel()['wheel'].translate((caster.AXLE_X, 0.0, caster.AXLE_Z))
        # The fixed steel also contains separate bearing balls.
        cls.plate = max(cls.base['steel'].solids().vals(), key=lambda solid: solid.Volume())
        cls.arms = cls.fork['steel'].solids().val()

    def assert_distance(self, shape: cq.Shape, x: float, y: float, z: float,
                        expected: float = PROBE_OFFSET) -> None:
        """Check the nearest surface from a point in free space."""
        point = cq.Vertex.makeVertex(x, y, z)
        self.assertAlmostEqual(shape.distance(point), expected, delta=DISTANCE_TOLERANCE,
                               msg=f'probe at {(x, y, z)}')

    def distance(self, material: str) -> float:
        """Return how far the fork's solid of the material is from the wheel, in millimetres."""
        fork_shape = cq.Compound.makeCompound(self.fork[material].solids().vals())
        wheel_shape = cq.Compound.makeCompound(self.wheel.solids().vals())
        return float(fork_shape.distance(wheel_shape))

    def test_standoffs_match_the_screw_spans_and_brass_length(self) -> None:
        """Locate each standoff by the middle of its hexagon and check its end planes."""
        posts = self.base['brass'].solids().vals()
        self.assertEqual(len(posts), 4)
        centres = set()
        for post in posts:
            bounds = post.BoundingBox()
            self.assertAlmostEqual(bounds.zlen, STANDOFF_LENGTH, delta=DISTANCE_TOLERANCE)
            self.assertAlmostEqual(bounds.zmax, caster.STANDOFF_TOP_Z, delta=DISTANCE_TOLERANCE)
            centres.add((round(bounds.center.x, 3), round(bounds.center.y, 3)))
        self.assertEqual(centres, POST_CENTRES)

    def test_base_origin_is_on_the_swivel_axis_midway_between_the_standoffs(self) -> None:
        """Compare the middle of the bearing balls and of the standoffs with x = y = 0."""
        balls = [solid for solid in self.base['steel'].solids().vals()
                 if solid.BoundingBox().xlen < 2 * caster.BALL_DIAMETER]
        posts = self.base['brass'].solids().vals()
        self.assertEqual((len(balls), len(posts)), (caster.BALLS, 4))
        for solids in (balls, posts):
            centres = [solid.BoundingBox().center for solid in solids]
            for middle in (sum(centre.x for centre in centres) / len(centres),
                           sum(centre.y for centre in centres) / len(centres)):
                self.assertAlmostEqual(middle, 0.0, delta=DISTANCE_TOLERANCE)

    def test_standoffs_have_open_blind_bores_at_the_chassis_ends(self) -> None:
        """Probe each opening, its cylindrical wall and the floor of its bore."""
        posts = self.base['brass'].val()
        bore = caster.STANDOFF_THREAD
        for x, y in POST_CENTRES:
            self.assert_distance(posts, x, y, caster.STANDOFF_TOP_Z, bore.diameter / 2)
            self.assert_distance(posts, x + bore.diameter / 2 - PROBE_OFFSET, y,
                                 caster.STANDOFF_TOP_Z - bore.depth / 2)
            self.assert_distance(posts, x, y, caster.STANDOFF_TOP_Z - bore.depth + PROBE_OFFSET)

    def test_plate_holes_pass_through_the_lugs_at_the_inferred_screw_centres(self) -> None:
        """Fit a cylinder through each lug and locate opposite walls along both axes."""
        radius = caster.PLATE_HOLE_DIAMETER / 2
        for x, y in POST_CENTRES:
            gauge = (cq.Workplane('XY', origin=(x, y, caster.PLATE_BOTTOM_Z))
                     .circle(radius - DISTANCE_TOLERANCE).extrude(caster.PLATE_THICKNESS))
            self.assertEqual(caster.volume(self.base['steel'].intersect(gauge)), 0.0)
            for offset in (radius - PROBE_OFFSET, PROBE_OFFSET - radius):
                self.assert_distance(self.plate, x + offset, y, caster.PLATE_MIDDLE_Z)
                self.assert_distance(self.plate, x, y + offset, caster.PLATE_MIDDLE_Z)

    def test_plate_has_straight_long_sides_and_recessed_short_sides(self) -> None:
        """Check the lug spans, three points on each long edge and the short edge insets."""
        bounds = self.plate.BoundingBox()
        self.assertAlmostEqual(bounds.xlen, PLATE_WIDTH, delta=DISTANCE_TOLERANCE)
        self.assertAlmostEqual(bounds.ylen, PLATE_LENGTH, delta=DISTANCE_TOLERANCE)
        for sign in (-1, 1):
            x = sign * (PLATE_WIDTH / 2 + PROBE_OFFSET)
            for y in (-PLATE_LENGTH / 4, 0, PLATE_LENGTH / 4):
                self.assert_distance(self.plate, x, y, caster.PLATE_MIDDLE_Z)
            self.assert_distance(self.plate, 0, sign * PLATE_LENGTH / 2,
                                 caster.PLATE_MIDDLE_Z, caster.PLATE_SIDE_CUT)

    def test_scallops_turn_into_the_lugs_on_rounds(self) -> None:
        """Measure the gap left by each round at the sharp intersection of arc and edge."""
        radius = caster.PLATE_CUT_RADIUS
        inset = caster.PLATE_SIDE_CUT
        corner = caster.PLATE_CORNER_RADIUS
        half_chord = math.sqrt(radius ** 2 - (radius - inset) ** 2)
        centre_x = math.sqrt((radius + corner) ** 2 - (radius + corner - inset) ** 2)
        gap = math.hypot(centre_x - half_chord, corner) - corner
        for x in (-half_chord, half_chord):
            for y in (-PLATE_LENGTH / 2, PLATE_LENGTH / 2):
                self.assert_distance(self.plate, x, y,
                                     caster.PLATE_MIDDLE_Z, gap)

    def test_race_shoulder_has_steel_just_inside_both_plate_faces(self) -> None:
        """Look for steel just inside both faces on the race side of the join."""
        shoulder = caster.PLATE_RACE[0].radius
        for sign in (-1, 1):
            x = sign * (shoulder - RIM_BAND)
            for z in (caster.PLATE_TOP_Z - RIM_BAND, caster.PLATE_BOTTOM_Z + RIM_BAND):
                self.assertTrue(self.plate.isInside(cq.Vector(x, 0, z)))

    def test_upper_kingpin_head_has_the_measured_diameter(self) -> None:
        """Probe opposite flanks of the upper head above the centre of the race."""
        z = caster.PLATE_TOP_Z - caster.PLATE_RACE[-1].drop + caster.KINGPIN_HEAD.height / 2
        for sign in (-1, 1):
            x = sign * (KINGPIN_HEAD_DIAMETER / 2 + PROBE_OFFSET)
            self.assert_distance(self.plate, x, 0, z)

    def test_lug_heads_use_the_assumed_top_screw_diameter_and_have_cross_recesses(self) -> None:
        """Check each dome, both slots and the steel between them below the lug."""
        radius = TOP_SCREW_DIAMETER / 2
        height = caster.SCREW_HEAD.height
        sphere_radius = (radius ** 2 + height ** 2) / (2 * height)
        gap = math.hypot(radius, sphere_radius - height + PROBE_OFFSET) - sphere_radius
        cross = caster.SCREW_CROSS
        offset = cross.length / 4
        z = caster.PLATE_BOTTOM_Z - height + cross.depth - PROBE_OFFSET
        for x, y in POST_CENTRES:
            self.assert_distance(self.plate, x + radius, y, caster.PLATE_BOTTOM_Z - PROBE_OFFSET,
                                 gap)
            self.assert_distance(self.plate, x + offset, y, z)
            self.assert_distance(self.plate, x, y + offset, z)
            self.assertTrue(self.plate.isInside(cq.Vector(x + offset, y + offset, z)))

    def test_stepped_cap_clears_the_cup_floor_and_leaves_the_lower_head_exposed(self) -> None:
        """Probe the gap at the cup floor, the steps and the exposed lower head."""
        floor = caster.FORK_CUP[0].z - ARM_THICKNESS / 2
        gap = caster.RACE_CAP[0].drop
        radius = caster.FORK_CUP[1].radius  # on the flat floor, clear of the shaft
        x = radius
        self.assert_distance(self.plate, x, 0, floor - gap / 2, gap / 2)
        self.assert_distance(self.arms, radius, 0, floor - gap / 2, gap / 2)
        bottom = caster.LOWER_HEAD_BOTTOM_Z
        self.assert_distance(self.plate, x, 0, bottom - PROBE_OFFSET)
        for outer, inner in zip(caster.RACE_CAP, caster.RACE_CAP[1:]):
            if outer.drop == inner.drop:
                x = (outer.radius + inner.radius) / 2
                self.assert_distance(self.plate, x, 0, floor - outer.drop - RIM_BAND, RIM_BAND)
        height = floor - caster.RACE_CAP[-1].drop - bottom
        self.assertGreaterEqual(height, caster.LOWER_HEAD_MIN_HEIGHT)
        x = caster.LOWER_HEAD_RADIUS + RIM_BAND
        self.assert_distance(self.plate, x, 0, bottom + 3 * height / 4, RIM_BAND)

    def test_cup_underside_clears_the_nominal_cap_but_enters_a_wider_step(self) -> None:
        """Probe the finished cup at a height inside the cap's vertical outer step."""
        top, bottom = caster.RACE_CAP[:2]
        floor = caster.FORK_CUP[0].z - ARM_THICKNESS / 2
        z = floor - top.drop - (bottom.drop - top.drop) / 4
        x = NOMINAL_CAP_RADIUS + PROBE_OFFSET
        self.assert_distance(self.plate, x, 0, z)
        self.assertFalse(self.arms.isInside(cq.Vector(NOMINAL_CAP_RADIUS, 0, z)))
        self.assertTrue(self.arms.isInside(cq.Vector(min(CAP_RADII_IN_TRACK) - RIM_BAND, 0, z)))

    def test_fork_clears_the_fixed_steel_with_the_wheel_straight_back(self) -> None:
        """Put the fork's origin on the base's and check the gap with the wheel straight back."""
        steel = self.fork['steel']
        self.assertEqual(len(steel.solids().vals()), 1)
        self.assertTrue(steel.val().isValid())
        self.assertGreater(self.base['steel'].val().distance(steel.val()), DISTANCE_TOLERANCE)

    def test_wheel_matches_the_tread_readings_and_the_height_from_the_standoffs(self) -> None:
        """Check the wheel diameter, both tread shoulders and the low point on the axle."""
        wheel = self.wheel.val()
        bounds = wheel.BoundingBox()
        self.assertAlmostEqual(bounds.zlen, WHEEL_DIAMETER, delta=DISTANCE_TOLERANCE)
        self.assertAlmostEqual(caster.STANDOFF_TOP_Z - bounds.zmin, CASTER_HEIGHT,
                               delta=DISTANCE_TOLERANCE)
        # Probe the narrow flat beyond the lip's edge round on both sides.
        lip = caster.WHEEL_DISH.lip_radius + caster.WHEEL_EDGE_ROUND + RIM_BAND
        for sign in (-1, 1):
            point = cq.Vertex.makeVertex(caster.AXLE_X + lip,
                                         sign * (TREAD_WIDTH / 2 + PROBE_OFFSET), caster.AXLE_Z)
            self.assertAlmostEqual(wheel.distance(point), PROBE_OFFSET, delta=DISTANCE_TOLERANCE)

    def test_wheel_faces_are_recessed_around_the_projecting_hub(self) -> None:
        """Probe both dish floors and the hub walls between the floors and the hub ends."""
        dish = caster.WHEEL_DISH
        face_x = caster.AXLE_X + (dish.hub_radius + dish.face_radius) / 2
        hub_x = caster.AXLE_X + dish.hub_radius + PROBE_OFFSET
        for sign in (-1, 1):
            self.assert_distance(self.wheel.val(), face_x, sign * (dish.face_y + PROBE_OFFSET),
                                 caster.AXLE_Z)
            self.assert_distance(self.wheel.val(), hub_x,
                                 sign * (caster.WHEEL_HALF_WIDTH + dish.face_y) / 2, caster.AXLE_Z)

    def test_hub_ends_and_dish_lips_round_away_from_their_sharp_corners(self) -> None:
        """Measure the relief at the former corners on both faces."""
        dish = caster.WHEEL_DISH
        angle = math.atan2(TREAD_WIDTH / 2 - dish.face_y, dish.lip_radius - dish.face_radius)
        edge = caster.WHEEL_EDGE_ROUND
        for sign in (-1, 1):
            self.assert_distance(self.wheel.val(), caster.AXLE_X + dish.hub_radius,
                                 sign * caster.WHEEL_HALF_WIDTH, caster.AXLE_Z,
                                 edge * (math.sqrt(2) - 1))
            self.assert_distance(self.wheel.val(), caster.AXLE_X + dish.lip_radius,
                                 sign * TREAD_WIDTH / 2, caster.AXLE_Z,
                                 edge * (1 / math.cos(angle / 2) - 1))

    def test_dish_floors_round_into_the_hub_and_the_tapered_wall(self) -> None:
        """Probe each concave round along the bisector of its two straight edges."""
        dish = caster.WHEEL_DISH
        angle = math.atan2(TREAD_WIDTH / 2 - dish.face_y, dish.lip_radius - dish.face_radius)
        radius = caster.DISH_FLOOR_ROUND
        for corner, turn, direction in ((dish.hub_radius, math.pi / 2, 1),
                                        (dish.face_radius, angle, -1)):
            reach = radius * (1 / math.cos(turn / 2) - 1) + PROBE_OFFSET
            x = caster.AXLE_X + corner + direction * reach * math.sin(turn / 2)
            y = dish.face_y + reach * math.cos(turn / 2)
            for sign in (-1, 1):
                self.assert_distance(self.wheel.val(), x, sign * y, caster.AXLE_Z)

    def test_tread_curves_down_from_the_measured_diameter_towards_both_shoulders(self) -> None:
        """Probe the crown circle halfway from the middle plane to either side."""
        crown = caster.TREAD_CROWN_RADIUS
        y = TREAD_WIDTH / 4
        centre = caster.AXLE_X + WHEEL_DIAMETER / 2 - crown
        x = centre + math.sqrt((crown + PROBE_OFFSET) ** 2 - y ** 2)
        for sign in (-1, 1):
            self.assert_distance(self.wheel.val(), x, sign * y, caster.AXLE_Z)

    def test_tread_shoulders_round_into_the_wheel_sides(self) -> None:
        """Probe each shoulder on a 45 degree normal to its arc."""
        radius = caster.TREAD_ROUND
        crown = caster.TREAD_CROWN_RADIUS
        half = TREAD_WIDTH / 2 - radius
        centre = WHEEL_DIAMETER / 2 - crown + math.sqrt((crown - radius) ** 2 - half ** 2)
        diagonal = (radius + PROBE_OFFSET) / math.sqrt(2)
        x = caster.AXLE_X + centre + diagonal
        for sign in (-1, 1):
            y = sign * (half + diagonal)
            self.assert_distance(self.wheel.val(), x, y, caster.AXLE_Z)

    def test_flat_arms_have_the_measured_span_and_thickness_beside_the_axle(self) -> None:
        """Probe both faces of each arm just above the hole through the tip."""
        z = caster.AXLE_Z + caster.FORK_TIP_RADIUS / 2
        for sign in (-1, 1):
            for y in (INNER_ARM_SPAN / 2 - PROBE_OFFSET, OUTER_ARM_SPAN / 2 + PROBE_OFFSET):
                self.assert_distance(self.arms, caster.AXLE_X, sign * y, z)

    def assert_arm_faces(self, x: float, z: float, inner: float, outer: float) -> None:
        """Bracket both faces of each finished arm at a section through the flare."""
        for sign in (-1, 1):
            for y, direction in ((inner, 1), (outer, -1)):
                inside = cq.Vector(x, sign * (y + direction * RIM_BAND), z)
                outside = cq.Vector(x, sign * (y - direction * RIM_BAND), z)
                self.assertTrue(self.arms.isInside(inside), inside)
                self.assertFalse(self.arms.isInside(outside), outside)

    def test_arm_flares_follow_the_cup_at_the_rim_and_narrow_towards_the_fold(self) -> None:
        """Bound the rim step and check both walls halfway down each flare."""
        rim = caster.FORK_CUP[-1]
        cup_inner = rim.radius - ARM_THICKNESS / 2
        cup_outer = rim.radius + ARM_THICKNESS / 2
        self.assert_arm_faces(0, rim.z + RIM_BAND, cup_inner, cup_outer)
        inner = cup_inner + caster.FORK_ROOT_INSET
        outer = cup_outer - caster.FORK_ROOT_INSET
        self.assert_arm_faces(0, rim.z - RIM_BAND, inner, outer)
        x = caster.FORK_FOLD_X / 2
        z = (rim.z + caster.FORK_ARM_OVERLAP + caster.FORK_ARM_FLAT_Z) / 2
        self.assert_arm_faces(x, z, (math.sqrt(inner ** 2 - x ** 2) + INNER_ARM_SPAN / 2) / 2,
                              (math.sqrt(outer ** 2 - x ** 2) + OUTER_ARM_SPAN / 2) / 2)
        self.assert_arm_faces(caster.FORK_FOLD_X, z, INNER_ARM_SPAN / 2, OUTER_ARM_SPAN / 2)

    def test_upper_folds_follow_the_cup_into_the_bridge_bends(self) -> None:
        """Bracket the outer steel just below the rim on both sides of each crease."""
        rim = caster.FORK_CUP[-1]
        z = rim.z - RIM_BAND
        radius = BRIDGE_OUTER_ROUND
        centre_z = caster.FORK_BRIDGE_BOTTOM + ARM_THICKNESS - radius
        bend_y = OUTER_ARM_SPAN / 2 - radius + math.sqrt(radius ** 2 - (z - centre_z) ** 2)
        fold = caster.FORK_FOLD_X
        arm_radius = rim.radius + ARM_THICKNESS / 2 - caster.FORK_ROOT_INSET
        for x in (fold + RIM_BAND, fold - RIM_BAND, fold - (radius - ARM_THICKNESS)):
            arm_y = math.sqrt(arm_radius ** 2 - x ** 2)
            outer = max(arm_y, bend_y)
            for sign in (-1, 1):
                inside = cq.Vector(x, sign * (outer - RIM_BAND), z)
                outside = cq.Vector(x, sign * (outer + RIM_BAND), z)
                self.assertTrue(self.arms.isInside(inside), inside)
                self.assertFalse(self.arms.isInside(outside), outside)

    def test_creases_still_separate_the_flares_from_the_flat_arms_near_the_diagonal(self) -> None:
        """Check the change of width across each fold close to the lower cut edge."""
        z = caster.AXLE_Z + ROLLED_DIAMETER / 2
        fold = caster.FORK_FOLD_X
        self.assert_arm_faces(fold - ARM_THICKNESS, z, INNER_ARM_SPAN / 2, OUTER_ARM_SPAN / 2)
        self.assert_arm_faces(fold, z, INNER_ARM_SPAN / 2, OUTER_ARM_SPAN / 2)
        x = fold + ARM_THICKNESS
        for sign in (-1, 1):
            outer = sign * (OUTER_ARM_SPAN / 2 + RIM_BAND)
            inner = sign * (INNER_ARM_SPAN / 2 + RIM_BAND)
            self.assertTrue(self.arms.isInside(cq.Vector(x, outer, z)))
            self.assertFalse(self.arms.isInside(cq.Vector(x, inner, z)))

    def test_bridge_spans_the_arms_above_the_tread(self) -> None:
        """Check both bridge faces across the width, the rear gap and both bends."""
        top = caster.AXLE_Z + WHEEL_DIAMETER / 2
        bottom = caster.FORK_BRIDGE_BOTTOM
        self.assert_distance(self.arms, caster.AXLE_X, 0, top, bottom - top)
        x = (caster.AXLE_X - caster.FORK_CUP[-1].radius) / 2
        radius = BRIDGE_OUTER_ROUND
        centre_y = OUTER_ARM_SPAN / 2 - radius
        centre_z = bottom + ARM_THICKNESS - radius
        for sign in (-1, 1):
            for y in (0.0, centre_y / 2, centre_y):
                self.assert_distance(self.arms, x, sign * y, bottom - PROBE_OFFSET)
                self.assert_distance(self.arms, x, sign * y, bottom + ARM_THICKNESS + PROBE_OFFSET)
            for reach in (radius - ARM_THICKNESS - PROBE_OFFSET, radius + PROBE_OFFSET):
                delta = reach / math.sqrt(2)
                self.assert_distance(self.arms, x, sign * (centre_y + delta), centre_z + delta)

    def test_arm_outline_rounds_the_front_edge_and_tip_to_the_specified_radii(self) -> None:
        """Check both arcs on each side of the prism that trims the fork arms."""
        radii = sorted(edge.radius() for edge in caster.arm_outline().edges().vals()
                       if edge.geomType() == 'CIRCLE')
        expected = sorted([caster.FORK_FRONT_FILLET, caster.FORK_TIP_RADIUS] * 2)
        self.assertEqual(len(radii), len(expected))
        for radius, target in zip(radii, expected):
            self.assertAlmostEqual(radius, target, delta=DISTANCE_TOLERANCE)

    def test_trimmed_arms_round_the_diagonal_at_the_front_and_wrap_around_the_axle(self) -> None:
        """Probe the front arc at its bisector and the bottom of the circular tip."""
        rim = caster.FORK_CUP[-1]
        run = caster.FORK_FRONT_X - caster.AXLE_X
        rise = rim.z - caster.AXLE_Z
        tip = caster.FORK_TIP_RADIUS
        angle = math.atan2(rise, run) + math.asin(tip / math.hypot(run, rise))
        radius = caster.FORK_FRONT_FILLET
        centre_x = caster.FORK_FRONT_X + radius * math.tan(angle / 2)
        x = centre_x - (radius - PROBE_OFFSET) * math.sin(angle / 2)
        z = rim.z - radius + (radius - PROBE_OFFSET) * math.cos(angle / 2)
        for sign in (-1, 1):
            self.assert_distance(self.arms, x, sign * math.sqrt(rim.radius ** 2 - x ** 2), z)
            y = sign * (OUTER_ARM_SPAN - ARM_THICKNESS) / 2
            self.assert_distance(self.arms, caster.AXLE_X, y, caster.AXLE_Z - tip - PROBE_OFFSET)

    def test_axle_centre_matches_the_trail_estimated_from_the_tread_span(self) -> None:
        """Compare the midpoint of the axle's x extremes with the position from the readings."""
        expected_x = -round(TREAD_SPAN - PLATE_WIDTH / 2 - WHEEL_DIAMETER / 2, 1)
        bounds = self.fork['axle'].solids().val().BoundingBox()
        self.assertAlmostEqual((bounds.xmin + bounds.xmax) / 2, expected_x,
                               delta=DISTANCE_TOLERANCE)

    def test_negative_y_axle_head_has_a_narrow_shoulder_and_a_rounded_dome(self) -> None:
        """Check the assumed large end's shoulder, measured diameter, edge round and rise."""
        axle = self.fork['axle'].val()
        outer = OUTER_ARM_SPAN / 2
        shoulder = -outer - caster.AXLE_WASHER.thickness
        radius = DOME_DIAMETER / 2
        edge = caster.AXLE_HEAD_ROUND
        x, z = caster.AXLE_X, caster.AXLE_Z
        self.assert_distance(axle, x + caster.AXLE_WASHER.radius + PROBE_OFFSET,
                             (shoulder - outer) / 2, z)
        self.assert_distance(axle, x + radius + PROBE_OFFSET, shoulder - edge, z)
        self.assert_distance(axle, x + radius, shoulder, z, edge * (math.sqrt(2) - 1))
        pole = shoulder - caster.AXLE_HEAD.height
        self.assert_distance(axle, x, pole - PROBE_OFFSET, z)
        self.assertGreater(axle.distance(cq.Vertex.makeVertex(x + radius / 2, pole, z)),
                           PROBE_OFFSET)

    def test_positive_y_axle_head_has_a_projecting_round_rim_and_recessed_centre(self) -> None:
        """Check the small end's diameter, projection, edge and central setback."""
        axle = self.fork['axle'].val()
        outer = OUTER_ARM_SPAN / 2
        radius = ROLLED_DIAMETER / 2
        tip = outer + caster.AXLE_ROLLED_HEAD.height
        edge = caster.AXLE_ROLL_RADIUS
        x, z = caster.AXLE_X, caster.AXLE_Z
        self.assert_distance(axle, x + radius + PROBE_OFFSET, outer, z)
        self.assert_distance(axle, x + radius - edge, tip + PROBE_OFFSET, z)
        self.assert_distance(axle, x + radius, tip, z, edge * (math.sqrt(2) - 1))
        self.assert_distance(axle, x, tip, z, edge)

    def test_make_fork_rejects_a_bridge_that_touches_the_tread(self) -> None:
        """Lower the bridge until the running clearance vanishes."""
        with mock.patch.object(caster, 'FORK_BRIDGE_BOTTOM', caster.AXLE_Z + caster.WHEEL_RADIUS):
            with self.assertRaisesRegex(ValueError, 'bridge must clear the tread'):
                caster.make_fork()

    def test_make_fork_rejects_an_arm_root_on_either_side_of_the_cup_wall(self) -> None:
        """Move the fold past the outer wall and then inside the inner wall."""
        for fold in (-caster.FORK_CUP[-1].radius, FOLD_INSIDE_THE_CUP):
            with self.subTest(fold=fold), mock.patch.object(caster, 'FORK_FOLD_X', fold):
                with self.assertRaisesRegex(ValueError, 'arm roots'):
                    caster.make_fork()

    def test_build_rejects_an_arm_that_starts_flat_at_the_rim(self) -> None:
        """Remove the vertical space for the bend before building the meshes."""
        with mock.patch.object(caster, 'FORK_ARM_FLAT_Z', caster.FORK_CUP[-1].z):
            with self.assertRaisesRegex(ValueError, 'flat part'):
                caster.build()

    def test_build_rejects_an_arm_that_only_flattens_at_the_loft_bottom(self) -> None:
        """Leave no flat section below the bend in the untrimmed arm."""
        with mock.patch.object(caster, 'FORK_ARM_FLAT_Z', FLAT_LIMIT_AT_BOTTOM):
            with self.assertRaisesRegex(ValueError, 'flat part'):
                caster.build()

    def test_build_rejects_an_inner_half_gap_beyond_the_cup_wall(self) -> None:
        """Move the flat inner faces outside the cup's inner radius."""
        with mock.patch.object(caster, 'FORK_INNER_HALF_WIDTH', HALF_GAP_BEYOND_WALL):
            with self.assertRaisesRegex(ValueError, 'flat arms must lie inside'):
                caster.build()

    def test_build_rejects_arms_touching_the_hub(self) -> None:
        """Set the gap to the exact hub width."""
        with mock.patch.object(caster, 'FORK_INNER_HALF_WIDTH', caster.WHEEL_HALF_WIDTH):
            with self.assertRaisesRegex(ValueError, "no room for the wheel's hub"):
                caster.build()

    def test_build_rejects_a_cap_that_leaves_too_little_of_the_lower_head(self) -> None:
        """Extend the last step until only half the minimum head height remains."""
        underside = caster.FORK_CUP[0].z - ARM_THICKNESS / 2
        bottom = caster.LOWER_HEAD_BOTTOM_Z + caster.LOWER_HEAD_MIN_HEIGHT / 2
        step = caster.RACE_CAP[-1]._replace(drop=underside - bottom)
        with mock.patch.object(caster, 'RACE_CAP', (*caster.RACE_CAP[:-1], step)):
            with self.assertRaisesRegex(ValueError, 'no room for the lower head'):
                caster.build()

    def test_build_rejects_a_cap_that_intersects_the_cup_underside(self) -> None:
        """Widen both ends of the vertical step past the steel in the underside probe."""
        top, bottom = caster.RACE_CAP[:2]
        for radius in CAP_RADII_IN_TRACK:
            cap = (top._replace(radius=radius), bottom._replace(radius=radius),
                   *caster.RACE_CAP[2:])
            with self.subTest(radius=radius), mock.patch.object(caster, 'RACE_CAP', cap):
                with self.assertRaisesRegex(ValueError, 'ball track'):
                    caster.build()

    def test_build_rejects_an_edge_round_that_consumes_the_axle_dome(self) -> None:
        """Set the edge diameter equal to the full height of the larger head."""
        with mock.patch.object(caster, 'AXLE_HEAD_ROUND', caster.AXLE_HEAD.height / 2):
            with self.assertRaisesRegex(ValueError, 'no rise for the axle dome'):
                caster.build()

    def test_make_wheel_rejects_a_tread_with_no_room_for_the_crown_or_shoulders(self) -> None:
        """Remove the span of the crown or the arc between the crown and each side."""
        for name in ('TREAD_ROUND', 'TREAD_CROWN_RADIUS'):
            with self.subTest(name=name), mock.patch.object(caster, name, TREAD_WIDTH / 2):
                with self.assertRaisesRegex(ValueError, 'fit across the tread'):
                    caster.make_wheel()

    def test_make_wheel_rejects_a_dish_that_reaches_the_tread_round(self) -> None:
        """Widen the dish until first its edge round and then the lip itself overlap."""
        for radius in (LIP_IN_SHOULDER, caster.WHEEL_RADIUS - caster.TREAD_ROUND):
            dish = caster.WHEEL_DISH._replace(lip_radius=radius)
            with self.subTest(radius=radius), mock.patch.object(caster, 'WHEEL_DISH', dish):
                with self.assertRaisesRegex(ValueError, 'dish reaches'):
                    caster.make_wheel()

    def test_make_wheel_rejects_a_dish_that_leaves_no_flat_beside_the_tread_round(self) -> None:
        """End the lip's round exactly where the shoulder starts, so no flat remains."""
        # The crown and shoulder centres form a 3-4-5 triangle: the shoulder starts at
        # 12.75 - 7.5 + 4 = 9.25. The wall rises 1.5 over 1.125, so the tangent of its half
        # angle is 0.5 and the lip's round ends at 9.125 + 0.25 * 0.5 = 9.25.
        dish = caster.WHEEL_DISH._replace(face_radius=8.0, face_y=4.0, lip_radius=9.125)
        with mock.patch.multiple(caster, WHEEL_RADIUS=12.75, TREAD_HALF_WIDTH=5.5,
                                 TREAD_ROUND=2.5, TREAD_CROWN_RADIUS=7.5,
                                 WHEEL_EDGE_ROUND=0.25, WHEEL_DISH=dish):
            with self.assertRaisesRegex(ValueError, 'dish reaches'):
                caster.make_wheel()

    def test_make_fork_raises_a_value_error_for_arms_inside_the_wheels_hub(self) -> None:
        """Make the fork narrower than the hub: an error names both widths."""
        with mock.patch.object(caster, 'FORK_INNER_HALF_WIDTH', HALF_WIDTH_INSIDE_THE_HUB):
            with self.assertRaisesRegex(ValueError, "no room for the wheel's hub"):
                caster.make_fork()

    def test_forks_steel_and_the_wheel_share_no_volume(self) -> None:
        """Intersect the fork's steel with the placed wheel: nothing, the arms clear the hub."""
        self.assertEqual(caster.volume(self.fork['steel'].intersect(self.wheel)), 0.0)
        self.assertAlmostEqual(self.distance('steel'), ARM_CLEARANCE, delta=DISTANCE_TOLERANCE)

    def test_axle_and_the_wheel_share_no_volume(self) -> None:
        """Intersect the axle with the placed wheel: nothing, the bore is wider than the axle."""
        self.assertEqual(caster.volume(self.fork['axle'].intersect(self.wheel)), 0.0)
        self.assertAlmostEqual(self.distance('axle'), AXLE_CLEARANCE, delta=DISTANCE_TOLERANCE)


if __name__ == '__main__':
    unittest.main()
