^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package chord_localisation
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.0 (2027-01-01)
------------------
* Corrects each scan for the motion of the sensor while the scanner took it, in
  both modes. In odometry mode the published pose is now the one at the stamp
  of the scan. Before, it was about the one in the middle of the scan. In
  amelioration mode the corrected pose is the one at the stamp of the estimate,
  which its message carries. The node takes the motion between the two stamps
  from the wheel odometry, which may not jump there. A scan stamped before zero
  is refused in amelioration mode too. The new parameter
  ``corrects_sweep`` switches the correction off, and it is on by default.
* Reads the ``time_increment`` of a scan, and takes its stamp for the time of
  the first ray. A driver that writes other values gives wrong poses. The page
  ``doc/troubleshooting.md`` shows how to check a driver and what to set. With
  ``corrects_sweep`` on, a scan whose ``time_increment`` is not finite is
  refused. In odometry mode, a scan whose rays take more than twice the time
  since the scan before it is matched as it came, with a warning.
* Reads ``odom_frame_id`` in amelioration mode too. The motion of the sensor
  during a scan comes from the wheel odometry there. Without the wheel odometry
  the node warns and matches the scan as it came.
* Adds ``scanFromOnePose`` and ``RayTimes`` to the library, and the fields
  ``corrects_sweep`` and ``ray_times`` to its odometry. The library corrects no
  scan by default.
* Casts virtual scans with inverse ranges, which needs no division for a ray.
  A cast against a map takes 12 to 25 % less time at 3600 and 9000 rays. A cast
  against an earlier scan takes about as long as before. The ranges stay the
  same to rounding. In rare cases rounding decides whether a ray counts, and a
  match then ends at another pose.
* Takes the limit of the last stage again from the rays within it, until it
  falls no further. Fewer matches end at a wrong place when 35 % of the rays or
  more meet things that the map lacks. In a long corridor with 15 to 30 % of
  such rays, more matches do, by up to 1 in 100.
  Among many thin things, such as the trunks of a forest, more matches in
  odometry mode do too, at 720 rays to a turn. In a simulated forest it was 51 %
  of the matches, against 33 % with release 1.0.0. The page
  ``doc/troubleshooting.md`` says what helps.
* Rewrites the comments of ``params_odometry.yaml`` and
  ``params_amelioration.yaml`` in plain words. Each comment says what the
  setting does and gives an example with numbers. No value changes.
* Moves the settings of the CHORD estimate to the end of the two files, with a
  note that a user does not have to change them. In ``params_odometry.yaml``,
  ``jump_edges`` moves there too. In ``params_amelioration.yaml``,
  ``tf_lookup_timeout`` moves below the frames.
* Adds the page ``doc/experiments.md`` with the paths of both modes on
  simulated drives of up to 1 km and on recordings of two trucks. The README
  shows one drive of a truck in both modes. No code changes.
* Shortens the README. The table of the settings of the CHORD estimate and the
  commands that fit the node to a sensor driver move to ``doc/parameters.md``.
  No code changes.
* Gives odometry to a sensor with any field of view, which is that of the rays
  in the message. The walls of an earlier scan count only from the side that the
  scan saw, and a wide run of its missing rays stops no ray. A match against one
  earlier scan with such a run may start and end outside what that scan saw.
  This rule changes no match against a map, and none against an earlier scan
  without such a run.
* Takes a scan as the keyframe when it has a wall and enough ranges. Before, its
  end-points had to go around the sensor.
* Adds the parameter ``keyframe_seen_share`` and the setting of the same name in
  ``OdometrySettings``. The first keyframe has a range on at least this share of
  the rays of the sensor, or ranges on all sides of it. The default is 0.5.
* Adds the parameter ``keyframe_replacement_share`` and the setting of the same
  name in ``OdometrySettings``. A scan replaces the keyframe only when it has at
  least this share of the number of ranges of the keyframe. The default is
  0.518. Along one bare wall, a sensor that sees the whole turn now ends farther
  off than with release 1.0.0. It also loses its path more often when something
  covers it slowly, or takes about half of its ranges away for good.
* Adds ``rays_in_view`` to ``WholeTurnScan`` and to ``StampedScan``.
* Adds the parameter ``keyframe_overlap`` and the setting of the same name in
  ``OdometrySettings``. A scan becomes the keyframe when a lower share of its
  rays meets walls of the old one. The default of 0 switches this rule off.
* Matches a scan again from the last pose when its match from a motion starts
  outside what the keyframe saw. The second result counts only when it fits
  better by more than the noise of the scan explains, or when the first one is
  faster than the limits. The node warns when it leaves the motion out, and when
  fewer than half of the rays of a scan count.
* Gives the last ray before a gap the slope of the wall of the two rays before
  it, when it lies on that wall.
* Changes the type ``KeyframeMatch`` of the library. It returns a
  ``MatchedPose``, which also holds how well the match fits, in place of a
  ``Pose``. A match function that returns a ``Pose`` still works.
* Changes the layout of ``Reference``, ``OdometrySettings``, ``StampedScan``,
  ``WholeTurnScan`` and ``Odometry``. A program that uses the library has to be
  built again.
* Changes which poses lie inside the ring of an earlier scan. The sensor of that
  scan is now a corner of a ring with a gap, so ``isInside`` leaves out the
  blind sector. A match against several rings uses the new function
  ``isInsideOneOfSeveral``, which closes each gap with a straight edge.
* Gives a match against a map no covariance when its rays do not fix the pose,
  for example when all of them meet one wall of a polygon, or one wall along the
  rows or the columns of a grid. Before, rounding let some of these matches have
  a covariance, and a few of those had a negative variance. A match in front of
  one slanted wall of a grid still has a covariance that is far too small.
  More matches now have no covariance when the sensor sees 150 degrees or less.
  The node publishes the squares of ``xy_bound`` and ``t_bound`` for them when
  ``covariance_source`` is ``match``. No pose changes.

1.0.0 (2026-12-28)
------------------
* First release of the CHORD matcher as a C++ library. It matches a scan
  against a map or against an earlier scan. The library uses no ROS package.
* First release of the node, which uses this matcher in one of two modes.
  Odometry mode matches each scan against an earlier scan and publishes the
  motion of the sensor. Amelioration mode matches a scan against an occupancy
  grid and publishes the corrected pose of the robot.
