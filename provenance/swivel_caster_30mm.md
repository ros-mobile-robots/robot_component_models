<!-- SPDX-FileCopyrightText: 2026 ROS Mobile Robots
     SPDX-License-Identifier: BSD-3-Clause -->
# Swivel caster with a 30 mm wheel (DiffBot)

This model is an earlier estimate of the pressed-steel caster in DiffBot's Joy-IT Robot Car Kit 2WD (robot05). [`swivel_caster_25mm`](swivel_caster_25mm.md) models the measured caster.

A datasheet for a similar caster guides the plate dimensions and bearing section. DiffBot's caster configuration gives the wheel radius and axle position. The [estimated proportions](#sources) of the fork and wheel use the 32 × 38 mm plate and 30 mm wheel for scale.

Generator: [`generators/swivel_caster_30mm.py`](../generators/swivel_caster_30mm.py).

## Frames

![The caster from above and from the side, with the base's frame, the four standoffs and the three meshes' names](../docs/images/frames/swivel_caster_30mm.png)

The picture shows the three meshes from above and from the side at the offsets below. The red dot is the origin of the frame of `swivel_caster_30mm_base` and the red arrows are its positive axes. The green rings mark the four standoffs with their Ø2.5 mm bores, 3 mm deep, at (x, y) = (-13, ±15) mm and (11, ±15) mm. Their tops, the dashed line at z = +15 mm, are the intended mounting surface against the chassis. The side view names the mesh of each piece. The fork's frame lies 1 mm behind the base's frame, on the swivel axis, and the wheel's frame lies on the axle.

The files are in metres, z up. Positions on this page are in millimetres.

- `swivel_caster_30mm_base`: z = 0 is the swivel bearing's lower face. The standoffs end at z = +15 mm, at the chassis. The swivel axis is at x = -1 mm, y = 0, because DiffBot's hub joint is 1 mm behind its base joint (`dx` -0.077 and -0.076 m in `caster_wheel.yaml`).
- `swivel_caster_30mm_wheel_support`: the swivel axis at x = y = 0, the fork's top at z = 0. The wheel axle runs along y at x = -16 mm, z = -20 mm.
- `swivel_caster_30mm_wheel`: centred on its axle, the axle along y.

This model matches DiffBot's joint offsets. DiffBot loads its own meshes. The [robot description](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/urdf/diffbot.urdf.xacro#L12-L24) and [caster macro](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/urdf/include/diffbot_caster_macro.urdf.xacro) look up the three STL files named in [`caster_wheel.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/config/diffbot/caster_wheel.yaml) under `diffbot_description/meshes/diffbot/`.

- `rear_caster_base_joint` puts `rear_caster_base_link` 76 mm behind and 4.5 mm above `chassis_link`. The base visual origin is 20 mm below the base link. At that offset this model's standoff tops would lie 0.5 mm below the chassis link origin.
- `rear_caster_rotation_joint` puts `rear_caster_rotation_link` 77 mm behind `chassis_link`, 1 mm behind the base link at the same height. The fork visual origin is also 20 mm below its link. The swivel axis is at x = −1 mm in the base frame.
- `rear_caster_wheel_joint` puts `rear_caster_wheel_link` 16 mm behind and 40 mm below the rotation link. The wheel visual is centred at the link origin. Relative to the fork visual, the centre is at x = −16 mm, z = −20 mm.

For a robot description with one link per mesh, the table gives the relative placements. A description that already uses the macro's joint and visual offsets needs no additional shift.

| Mesh | Placed in the frame of | Offset (x, y, z) | Moves |
|---|---|---|---|
| `swivel_caster_30mm_base` | The chassis | The standoff tops define the intended chassis mounting plane at z = +15 mm. Four screws from above reach into the standoffs' bores | Fixed |
| `swivel_caster_30mm_wheel_support` | `swivel_caster_30mm_base` | (-1, 0, 0) mm | Swivels about z |
| `swivel_caster_30mm_wheel` | `swivel_caster_30mm_wheel_support` | (-16, 0, -20) mm | Rolls about y |

With these offsets the 30 mm wheel's lowest point would be 0.2 mm below DiffBot's `base_footprint`.

## Meshes

| Mesh | What | Materials |
|---|---|---|
| `swivel_caster_30mm_base` | The fixed part: four brass hex standoffs (M3, 5 mm across flats, 10 mm long, 0.3 mm chamfers at both ends, the M3 thread at the chassis end shown as a smooth bore), a plate 32 × 38 × 1.3 mm with four corner lugs and concave sides. The plate is pressed into a raceway: a trough that bulges 3.35 mm below it (Ø26.8 mm, seen from the side as a smooth lens), an arch over one row of 12 balls (Ø3.2 mm on a Ø15 mm circle), and a centre that carries the kingpin's flat head (Ø7.5 × 2 mm). Inside the fork's cup: the stepped race cap (Ø11.2 mm) and the kingpin's flat lower head (Ø9.2 mm). Four Phillips pan heads under the lugs | `steel` (zinc-plated, metallic), `brass` (metallic) |
| `swivel_caster_30mm_wheel_support` | The swivelling fork, bent from one 1.2 mm sheet. Its top is a shallow cup (rim Ø24.5 mm) that opens towards the wheel, its floor pressed into the lower ball track (a raised ring inside the cup). On the axle sides the cup's wall runs on into the arms: curved at the cup, between 48° and 132° around it, flat and parallel to the wheel from 9 mm below the top. Seen along the axle each arm narrows to a rounded tip (r 4.75 mm) around the axle, with a diagonal front edge that curves into the rim. The edges are plain cut. The axle with a domed head and a washer on the -y side and a Phillips pan head on the +y side | `steel`, `axle` (metallic) |
| `swivel_caster_30mm_wheel` | The wheel: Ø30 mm, hub 15.6 mm wide, crowned 12 mm tread with 3 mm rounds, dished sides | `wheel` (matte white plastic) |

Each STL file is closed and consistently oriented. The base's balls are separate closed shells. At the [listed offsets](#frames) the three meshes don't intersect. The base and the fork are at least 0.09 mm apart. The axle has 0.1 mm clearance in the wheel's bore.

## Sources

| What | Source |
|---|---|
| DiffBot's Joy-IT Robot Car Kit 2WD | DiffBot's kit section on [Components](https://ros-mobile-robots.com/components/) |
| The caster from above and below, on four standoffs | Joy-IT's product page [joy-it.net/en/products/robot05](https://joy-it.net/en/products/robot05): the product photos `Robot05-01.png` and `Robot05-02.png` (underside). The assembly manual [Robot05-Anleitung.pdf](https://joy-it.net/files/files/Produkte/robot05/Robot05-Anleitung.pdf), page 2 ("4x Abstandshalter") and page 6 |
| Cup rim Ø24–25 mm, raised ring Ø15 mm, race cap about Ø12.5 mm, kingpin heads about Ø7.5 and Ø9 mm, arm tip about 9.5 mm wide | Approximate proportions estimated using the 30 mm wheel and 32 × 38 mm plate for scale. The [model](#meshes) uses an 11.2 mm cap. |
| Finish and details | The zinc-plated steel, brass and white plastic finishes, axle end profiles and tread crown are modelling assumptions. |
| The same caster family: one ball race, the plate's dome Ø26.5 mm, the bearing stack in section, an offset of 11 mm between swivel axis and axle | [Tente, datasheet 1430POI032P60-38X32](https://cdn.tente.com/datasheets/1430POI032P60_38X32_en.pdf) (a caster with the same 38 × 32 mm plate) |
| The fork's shape: the cup, the arms that run on from its wall, bow out at the cup and run parallel lower down, plain cut edges, the ball row in the gap under the plate | Product photos of the same caster type: [Adafruit 2942](https://www.adafruit.com/product/2942) and [Bits & Parts](https://www.bitsandparts.nl/en/caster-wheel-swivel-wheel-for-robot-smart-cars-cars-nylon-p100105) |
| Sheet thickness: the fork 1.2 mm, the plate 1.3 mm | Listings of the same caster type: [Makerfabs](https://www.makerfabs.com/universal-caster-whee.html) (1.2 mm cold-rolled steel) and [Electrokit](https://www.electrokit.com/en/stodhjul-25mm) (plate 38 × 32 × 1.3 mm) |
| Wheel radius of 15 mm and [joint and visual offsets](#frames) | DiffBot's [`caster_wheel.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/config/diffbot/caster_wheel.yaml) and [caster macro](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/urdf/include/diffbot_caster_macro.urdf.xacro) |
| Choices | The raceway and cup profiles between the estimated diameters, ball size, race cap steps, screw and rivet sizes, arm angles and outline, standoff chamfers and bores, and material values are parameters at the top of the generator. |

## Simplified or estimated

- The trail is the distance from the swivel axis back to the axle. This model uses the 16 mm joint offset. The [Tente datasheet](#sources) gives 11 mm for a similar caster. At the [assumed wheel and plate sizes](#sources), [Joy-IT's product photo](https://joy-it.net/en/products/robot05) suggests about 11 ± 2 mm. A different axle position requires a new mesh name.
- The plate underside stands 3.7 mm above the fork's cup. The chosen 3.35 mm bulge leaves a narrow gap above the cup.
- The balls form one row of 12 spheres, Ø3.2 mm. The plate's arch and the cup's ball track are smooth revolved sheets. The race cap is a revolved profile with sharp steps.
- The standoffs' M3 internal thread is a smooth blind bore of the tapping diameter (2.5 mm, 3 mm deep), without a thread profile.
- Each arm's root is a ruled loft through 21 sections that blend from the cup's wall into the flat sheet with a half cosine. It is smooth across the arm, with bends of a few degrees between the sections along it: about 6° in the middle of the arm, up to 13° at its rear edge just below the rim. Where the arm leaves the cup's rim its faces step 0.15 mm inside the wall's faces. The fork's inner width, 17.2 mm, is a design choice that leaves room for the 15.6 mm wheel.
- The generator refuses parameters that leave no room for the rivet head, let a ball touch the plate's raceway or the cup's ball track, put the race cap into the ball track, the flat arms outside the cup's wall, or the arms into the wheel's hub. It checks that the twelve balls stay separate solids.
- The wheel is one solid part in opaque white. The real wheel is translucent.
- The materials are Phong values in COLLADA and metallic or not in glTF, without textures: the zinc plating's sheen and the brass's colour come from a darker diffuse colour and strong highlights (COLLADA) or from metallic, low-roughness surfaces (glTF). A viewer without an environment light shows the glTF metals dark.

## Assumptions of the 30 mm estimate

The 30 mm model assumes a 10 mm standoff and a 30 mm tread diameter. Both dimensions have since been [measured with a caliper on the 25 mm caster](swivel_caster_25mm.md#measurements). The standoff is 10 mm long and the tread diameter is 25.5 mm.

| Quantity | 30 mm estimate | 25 mm caster |
|---|---|---|
| Axle below the plate top | 25 mm (23.7 mm below the underside) | 22.25 mm derived from the overall height, standoff length and tread radius |
| Trail | 16 mm | [Provisional 16 mm](swivel_caster_25mm.md#trail) |
| Mounting pitch | 24 × 30 mm | 23.5 × 29.5 mm inferred from the screw heads. The bare holes remain unmeasured. |
| Gap between arms | 17.2 mm | 15.2 mm derived from the outside span and arm thickness |
| Tread width | 12 mm | Tentative reading of 12.71 mm |
| Hub width | 15.6 mm | Estimated at 14.4 mm |
