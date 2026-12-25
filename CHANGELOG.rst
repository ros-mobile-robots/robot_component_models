^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package robot_component_models
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* The package is in beta until version 2.0.0. Until then, a change can move a mesh's origin, turn
  its axes, move an attachment point, or rename or remove a file without a new version. This
  section lists each such change
* Removed ``swivel_caster_30mm`` (``meshes/swivel_caster_30mm/``), an estimate of DiffBot's caster
  from before it was measured. ``swivel_caster_25mm`` models the measured caster. It has another
  wheel radius, other mounting holes and other joints, see its table of frames
* ``swivel_caster_25mm_base``: the origin moved 1 mm back in x, onto the swivel axis and midway
  between the four standoffs. In the base's frame, the swivel axis was at x = -1 mm and is now at
  x = 0. The standoffs' centres were at x = -12.75 mm and +10.75 mm and are now at x = -11.75 mm
  and +11.75 mm. For a URDF in which the fork's joint hangs on the base's link and the link frames
  are the mesh frames: move the base's joint 1 mm back along the base's x, and change the x of the
  fork's joint from -1 mm to 0. The caster then stays where it was, and the wheel's joint stays at
  (-14.3, 0, -17.25) mm from the fork. For a URDF that attaches the fork to the chassis, move
  the base's joint 1 mm back and leave the fork's joint. In both cases, the base's visual keeps
  its origin. A collision shape, an inertia or another joint on the base's link moves back with
  the link. To keep it in place, add 1 mm to its x

1.1.0 (2026-12-21)
------------------
* A display model of the DG01D-E gear motor with its hall encoder, the motor of DiffBot and
  Remo: the gearbox with the output shaft and the mounting tab, the round motor housing with its
  vents, the D-shaped encoder cover with the six-pin connector, as eight sub-parts. Dimensions
  from SparkFun's drawing DS-16413, from measurements of the motor made for Remo's design and
  from a motor measured with a caliper
* A display model of DiffBot's 25 mm swivel caster in three meshes for the mounting base,
  the swivelling fork and the wheel. Caliper measurements give a tread diameter of 25.5 mm
  and a height of 45 mm from the brass standoffs to the bottom of the tread. The model
  places the axle an estimated 14.3 mm behind the swivel axis
* CI's "ROS noetic, colcon" job installs colcon from ``packages.ros.org`` after checking
  the SHA-256 checksum of the ``ros-apt-source`` package for Ubuntu Focal

1.0.0 (2026-11-20)
------------------
* The first release: display models of DiffBot's swivel caster (three meshes), a 360 degree
  laser scanner of the RPLIDAR A2's size, the Raspberry Pi 4 Model B, the Jetson Nano Developer
  Kit B01, the Teensy 4.0 with two 14-pin headers, a 400-point breadboard, the Raspberry Pi
  Camera Module v2 and the 65 mm wheel for TT gear motors. Each mesh comes as STL, COLLADA and
  glTF (coloured), all in metres, in a local frame documented in the manifest and the part's
  provenance page
* The Raspberry Pi 4 Model B and the Jetson Nano Developer Kit B01 in detail: metal and
  solder mask materials with highlights, FR-4 board edges, connector shells with frames and
  spring fingers, pointed header pins, small parts with end caps, and the Jetson's heatsink
  after its drawing
* The boards' connector insides after the connector makers' drawings: metal walls, insulators,
  tongues with their contacts, the USB 2.0 springs, the RJ45 contact springs and the DC jack's
  centre pin and sleeve spring
* Both boards with every part a named node, so viewers can show them exploded: the
  processors' dies under their lids, the wireless chip under its shield, and the Jetson
  module's board, processor, memory and power parts, thermal pad, heatsink and screws, and
  the screws, pads and plated holes under the carrier
* Both boards checked against product photos, sizes and positions in the provenance pages:
  the Pi's processor lid, AV jack and flat cable connectors, the Jetson's black module, fan
  header, capacitors, J48, camera connectors and port widths after the photos
* The CadQuery generators, each model's source references, meshes/manifest.yaml with checksums,
  units, frames and bounding boxes, and checks in CI
* A display model of a 360 degree laser scanner of the RPLIDAR A1's size (A1M8), from the
  datasheet's mechanical drawing: base, board, connectors, motor, pulley, belt, head and window
  as sub-parts, z = 0 in the scan plane
* ``python3 -m generators --millimetre-collada DIR`` writes the COLLADA files in millimetres,
  with that unit declared in each file, into a new folder outside meshes/, for close-ups in
  Gazebo Classic. The released files stay in metres
