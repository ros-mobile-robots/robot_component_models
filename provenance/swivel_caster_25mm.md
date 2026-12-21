<!-- SPDX-FileCopyrightText: 2026 ROS Mobile Robots
     SPDX-License-Identifier: BSD-3-Clause -->
# Swivel caster with a 25 mm wheel (DiffBot)

The model's nominal wheel size is 25 mm. The [generator](../generators/swivel_caster_25mm.py) uses the **measured tread diameter of 25.5 mm**. The caster stands 45 mm from the open ends of the brass standoffs to the bottom of the tread. Both dimensions were measured with a caliper on DiffBot's caster, off the robot.

The [30 mm caster](swivel_caster_30mm.md) is an earlier estimate made before the caster was measured. Its wheel radius comes from the 15 mm value in DiffBot's [`caster_wheel.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/config/diffbot/caster_wheel.yaml).

The [measurements](#measurements) set the wheel radius, axle height, mounting pattern and space between the arms. The model estimates the [trail](#trail) from the span to the back of the tread. Use the [mesh offsets](#frames) below to put the wheel on the axle.

## Frames

The files use metres. All positions below are in millimetres, with x forward, y along the axle when the wheel points straight back, and z up.

With DiffBot's current base and swivel joints and the wheel centred on this fork's axle, the tread ends **4.8 mm above the nominal ground plane**. This is a display model. The robot description determines placement, collision shapes and dynamics. Centring the wheel alone does not establish ground contact.

![The caster from above and from the side, with the base's frame, the four standoffs and the three meshes' names](../docs/images/frames/swivel_caster_25mm.png)

In the top view, trace the four mounting bores from the base origin at the red dot. The standoff centres in the base frame are (x, y) = (−12.75, ±14.75) and (+10.75, ±14.75). In the side view, follow the height from the open standoff ends through the plate to the axle. The base and fork share the bearing datum z = 0. The chosen mounting datum at the open ends is z = +15 mm. The measured standoff length and overall height then put the plate top at +5 mm and the lowest point of the tread at −30 mm.

| Mesh | Origin and attachment | Motion |
|---|---|---|
| `swivel_caster_25mm_base` | The swivel axis passes through (−1, 0, 0) at the bearing datum. The race cap and lower kingpin head extend below z = 0. | Fixed to the chassis |
| `swivel_caster_25mm_wheel_support` | (−1, 0, 0) in the base frame, on the swivel axis at the fork's height datum | Swivels about z |
| `swivel_caster_25mm_wheel` | Axle centre at (−14.3, 0, −17.25) in the fork frame, or (−15.3, 0, −17.25) in the base frame with the wheel straight back | Rolls about y |

### DiffBot joint offsets

DiffBot's [caster macro](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/urdf/include/diffbot_caster_macro.urdf.xacro) and [caster configuration](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/config/diffbot/caster_wheel.yaml) place the robot's own caster meshes.

- `rear_caster_base_joint` places `rear_caster_base_link` 76 mm behind and 4.5 mm above `chassis_link`. Its visual origin is 20 mm below the link.
- `rear_caster_rotation_joint` places `rear_caster_rotation_link` 77 mm behind `chassis_link` at the same height as `rear_caster_base_link`. Its visual origin is also 20 mm below the link. The 1 mm difference along x puts the swivel axis at x = −1 in the base mesh.
- `rear_caster_wheel_joint` places `rear_caster_wheel_link` 16 mm behind and 40 mm below the rotation link. The wheel visual is centred at that link's origin, 20 mm below the fork mesh origin. With this fork, the wheel centre would be **1.7 mm behind and 2.75 mm below the modelled axle**.

To centre the wheel on this axle with the two −20 mm visual offsets and zero wheel visual offset, the wheel joint would need to be at (−14.3, 0, −37.25) mm relative to the rotation link. The 37.25 mm combines the fork visual offset and the 17.25 mm drop to the axle.

The [footprint and chassis joints](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/urdf/include/common_macros.urdf.xacro#L197-L270) and [front wheel settings](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/config/diffbot/front_wheel.yaml) put `chassis_link` at 33.3 − (−17) = 50.3 mm above `base_footprint`. Adding the swivel joint height and subtracting the drop to the aligned wheel centre and the radius gives 50.3 + 4.5 − 37.25 − 12.75 = 4.8 mm.

## Measurements

For the height reading, the wheel pointed straight back, with its axle parallel to the long edges of the plate. The intended setup for the three spans was the same wheel position with one caliper jaw flat against the plate's front long edge, the 38.12 mm edge away from the wheel. The table lists the surfaces that the caliper jaws touched.

| Quantity | Caliper contacts | Reading (mm) |
|---|---|---:|
| Wheel diameter | Opposite points on the tread, front to back at axle height | 25.5 |
| Tread width | Probably across the white tread. Contact with the projecting hub cannot be ruled out. | 12.71 |
| Overall height | Two open brass standoff ends on one jaw and the far side of the wheel on the other | 45 |
| Standoff length | End faces of one brass standoff, excluding the screw | 10 |
| Plate size | Outside edges at the corner lugs, along x and y | 31.87 × 38.12 |
| Mounting screw spans | Outside edges of two screw heads on the standoff tops, first along x and then along y | 28.5 × 34.5 |
| Screw head diameter | Opposite edges of one of those heads | 5.0 |
| Upper kingpin head diameter | Across the flat round head at the centre of the plate | 7.44 |
| Fork width | Outer faces of both arms next to the axle, clear of the heads | 18 |
| Arm thickness | Both faces of a single arm at its free edge | 1.4 |
| Axle end diameters | Across each round end in turn | 7 (thin) and 9.3 (domed) |
| Front edge to thin axle end | Front long edge to the back of the Ø7 mm end | 34.5 |
| Front edge to domed axle end | Front long edge to the back of the Ø9.3 mm end | 36.5 |
| Front edge to tread | Front long edge to the back of the tread | About 43 |

The wheel radius follows from the measured diameter, 25.5 / 2 = 12.75 mm. The axle is 45 − 12.75 = 32.25 mm below the standoff ends and 22.25 mm below the plate top. That puts the axle at z = 15 − 32.25 = −17.25 mm. The plate top is 35 mm above the bottom of the tread.

The gap between the arms is 18 − 2 × 1.4 = 15.2 mm. Subtracting one head diameter from each screw span gives the centre distances of 23.5 mm along x and 29.5 mm along y. The model centres this pattern on the swivel axis and assumes the plate holes align with the screws. The screw spans alone cannot establish the shape of the bare holes, mounting play or fit on the chassis.

### Trail

Trail is the distance from the swivel axis back to the axle. The span from the plate's front long edge to the back of the tread was about 43 mm. The estimate assumes contact at the middle of the tread and a swivel axis midway between the plate's long edges. Subtracting half the plate width and half the tread diameter gives 43 − 31.87 / 2 − 25.5 / 2 = 14.315 mm. The model uses an estimated **14.3 mm**, rounded to one decimal place.

A small turn of the fork changes the span to the middle of the tread very little. Turning the fork can increase the span to either axle end. The fork angle at each axle end reading is unknown.

## Meshes

| Mesh | Parts | Materials |
|---|---|---|
| `swivel_caster_25mm_base` | Four brass hex standoffs, a pressed plate with straight long edges and scalloped short edges, four Phillips heads under the lugs, a single row of balls, the kingpin and stepped race cap | `steel` (zinc-plated), `brass` |
| `swivel_caster_25mm_wheel_support` | A shallow cup with a lower ball track, flared arm roots and a folded bridge over the tread. A domed axle head and washer face −y. A smaller rolled end faces +y. | `steel`, `axle` |
| `swivel_caster_25mm_wheel` | A crowned tread with rounded shoulders, recessed sides and a projecting hub | `wheel` (matte white plastic) |

## Sources

| What | Source |
|---|---|
| Dimensions of DiffBot's caster | The [measurements](#measurements) list the caliper contacts. The [estimates and modelling choices](#simplified-or-estimated) below identify the features used for scale. |
| Kit and mounting arrangement | The [components page](https://ros-mobile-robots.com/components/) identifies DiffBot's kit. The [Joy-IT Robot Car Kit 2WD](https://joy-it.net/en/products/robot05) product views and [assembly manual](https://joy-it.net/files/files/Produkte/robot05/Robot05-Anleitung.pdf), pages 2 and 6, show the four standoffs. |
| Bearing section and single ball race | The section through a similar caster in [Tente 1430POI032P60-38X32](https://cdn.tente.com/datasheets/1430POI032P60_38X32_en.pdf) guides the internal layout. |
| Fork flare, plain cut edges and balls beneath the plate | Product views of similar casters from [Adafruit](https://www.adafruit.com/product/2942) and [Bits & Parts](https://www.bitsandparts.nl/en/caster-wheel-swivel-wheel-for-robot-smart-cars-cars-nylon-p100105) |
| Plate thickness | [Electrokit](https://www.electrokit.com/en/stodhjul-25mm) lists 1.3 mm for a similar plate. This is an estimate for DiffBot's plate. |
| Joint and visual origins | [DiffBot joint offsets](#diffbot-joint-offsets) |

## Simplified or estimated

### Plate and fasteners

- The measured plate width sets the scale for the estimated 3.5 mm rounds at the corners and scallop ends, the 3 mm inset on the short sides and the 14.6 mm radius where the pressing meets the flat plate. The inset and lug spacing suggest a 22 mm scallop radius. The round 3.4 mm mounting holes are a clearance choice for M3 screws.
- The model assumes 5 mm across the brass flats. The 0.3 mm chamfers and smooth Ø2.5 mm bores, 3 mm deep, are modelling choices. The chassis ends are open.
- The screws under the lugs are assumed to match the measured 5 mm diameter of the top screw heads. Their height is estimated at 1.5 mm from that diameter. The two slots in each cross recess are a modelling choice. Each is 3 mm long, 0.6 mm wide and 0.6 mm deep.

### Bearing and kingpin

- The [Tente section](#sources) guides the bearing layout. The 3.35 mm raceway drop, internal cup profile and intermediate points of both profiles are modelling choices. The chosen ball arrangement is a single row of 12 balls, Ø3.2 mm on a Ø15 mm circle at z = +0.95 mm.
- The 4 mm kingpin shaft and the 4.4 mm opening through the cup are clearance choices. The estimated 2 mm height of the upper head uses its measured 7.44 mm diameter for scale. The 0.4 mm edge round is a modelling choice.
- The 18 mm outer arm span sets the scale for the estimated cap steps, the 11.2 mm cap diameter and the 9.2 mm lower head diameter. The steps drop 0.1 to 1.3 mm below the flat cup floor. The nominal gap of 0.1 mm applies only at the flat floor, which curves down towards the ball track.
- The model sets the lower head bottom at z = −3.3 mm and requires at least 0.2 mm of exposed height below the cap. Both are choices. The cap ends at z = −2.75 mm, leaving 0.55 mm exposed.

### Fork and axle

- The estimated cup rim diameter of 24.7 mm uses the arm span for scale. The wheel diameter sets the scale for the estimated rim depth of 3.65 mm below the fork datum. The model assumes the 1.4 mm arm thickness also applies to the cup and bridge. Thickness varies through the curved arms.
- The wheel diameter also sets the scale for the crease at x = −8 mm and the front diagonal, which would meet the rim at x = +5.5 mm before rounding. The estimated 3 mm round starts on the rim at (x, z) ≈ (+6.770, −3.650) mm and ends on the diagonal at (+4.616, −4.562) mm. The model extends the bend to z = −18 mm before trimming the arms. Each flare starts with a chosen 0.05 mm inset on each face. This leaves a strip wide enough for triangles to close the mesh at the cup rim. The flare blends into the fold over the last 3 mm towards the crease.
- The bridge extends back to the axle. Using the wheel diameter for scale puts the underside at an estimated z = −3.75 mm in the fork frame. The tread reaches z = −4.5 mm, leaving 0.75 mm clearance. The outer bend radius, estimated at 2.5 mm from the arm span, leaves a 1.1 mm inside radius.
- At the crease the outer face follows the cup into the bend, narrowing to the flat arm over 2.5 mm below the rim. The straight span, circular cutout of radius 10.7 mm and short overlap into each bend are modelling choices. A small ledge can remain near the fold.
- The [estimated trail](#trail) places the axle 14.3 mm behind the swivel axis.
- The diameters of both axle ends and the spans to them were measured with a caliper. The end profiles and their assignment to sides are estimates. The end diameters and outer arm span give the scale. The larger end on −y nearly fills the rounded arm tip, estimated at 4.75 mm in radius. The dome rises 1.9 mm above a Ø6.5 × 0.6 mm shoulder and has a 0.4 mm edge round. The model treats the shoulder as a washer. The shoulder may be part of the head. The smaller end on +y projects 1.5 mm. A rolled rim around a flat Ø4.2 mm depression approximates its centre.

### Wheel and finish

- The tread has its measured 25.5 mm diameter at the middle. With the chosen crown radius of 30 mm, the tread drops radially by about 0.30 mm before meeting each shoulder tangentially. The estimated shoulder radius of 2.5 mm uses the tentative tread width for scale.
- The wheel diameter sets the scale for the estimated lip and hub radii of 9.6 and 4.5 mm before rounding. The estimated hub width of 14.4 mm leaves 0.4 mm on each side within the arm gap. The recessed face sits about a third of a tread width in from the projecting hub end. The model uses 4.4 mm, putting the face 2.8 mm from the middle plane. The tapered wall meets the face at an estimated radius of 9 mm.
- The chosen edge rounds are 0.6 mm where the face meets the hub and tapered wall, and 0.25 mm at the lip and hub end. After rounding, the flat part of the face runs from a radius of 5.1 mm to about 8.49 mm. The chosen Ø3 mm axle has 0.1 mm radial clearance in the wheel and arms.
- The wheel is opaque white in the model. The real plastic is translucent. The metals use Phong highlights in COLLADA and metallic surfaces with low roughness in glTF. Their appearance depends on the viewer's lighting.

## Checks

The caster tests build the three parts and centre the wheel on the axle. One test uses the tread span, plate width and tread diameter to [estimate the trail](#trail). It compares the negative of the rounded estimate with the midpoint between the axle solid's minimum and maximum x coordinates.

The tests also check the standoff and hole pattern, screw heads, plate outline, bearing cap, arm bends, bridge, axle ends and wheel profile against the readings and design dimensions. When a distance must equal a target, the tests allow a difference of 0.001 mm. At selected sections of each flare, probes 0.05 mm either side of the expected face check for steel on one side and free space on the other. These are geometry checks, independent of caliper accuracy.

The tests check the gap between the fixed and swivelling steel with the wheel straight back. They require zero shared volume between the wheel and the steel fork and between the wheel and the axle. Separate cases check that the generator rejects a cap crowding the lower head or ball track, an arm or bridge touching the wheel, misplaced arms, a bend with no room to flatten, an edge round consuming the axle dome, a tread with no room for the crown or shoulders, and a dish reaching into the tread round.

Direct measurements of the bare plate holes, hub width and dish depth would improve the fit estimates.
