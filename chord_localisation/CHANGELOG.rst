^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package chord_localisation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.0.0 (2026-12-28)
------------------
* First release of the CHORD matcher as a C++ library. It matches a scan
  against a map or against an earlier scan. The library uses no ROS package.
* First release of the node, which uses this matcher in one of two modes.
  Odometry mode matches each scan against an earlier scan and publishes the
  motion of the sensor. Amelioration mode matches a scan against an occupancy
  grid and publishes the corrected pose of the robot.
