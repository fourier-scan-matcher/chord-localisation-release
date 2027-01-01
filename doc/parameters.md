# Parameters in detail

This page gives the reasons behind several settings and the measurements that support them. The tables of every setting, with its meaning and its default, are in [Parameters](../README.md#parameters) in the README. [The settings](chord_maintenance.md#the-settings) on the maintenance page gives the reasons behind the settings of the CHORD estimate.

"Measured" means that it was measured in simulation. "Derived" means that it follows by arithmetic from other statements.

## The two parameter files

Both parameter files are keyed by the wildcard `/**:` and not by a node name, so a file applies whatever the node is called. A node reads only the settings of its own mode. A value that the other mode would refuse does not stop it.

Two nodes may not share a name, so the second one needs its `node_name`. The two parameter files also carry different names for `pose_estimate_topic`. Both modes publish a pose there, but the two message types differ, so the two nodes may not share that topic. The topics and the frame of the odometry node are written out in the files, so they do not change when you change `node_name`.

## Frame ids and topic names

Write frame ids without a leading slash, because tf2 rejects one. The node checks this for `odom_frame_id` and for the four frames of amelioration mode. In odometry mode it does not check `global_frame_id`, `base_frame_id` and `lo_frame_id`. It also checks every topic name of its mode, and refuses to start on one that no topic can have.

## How the rays of a scan are laid out

In both modes, each ray of a scan is laid out over a whole turn by its own angle, which is `angle_min` plus the number of the ray times `angle_increment`. A direction that the sensor does not cover counts as missing. So does a range that is not finite, or that lies outside `range_min` to `range_max`. A missing ray takes no part in a match. Only in the early stages of a match are short runs of missing rays bridged by a straight wall, as `widest_bridge` says.

## `size_scan`

`size_scan` is the setting to lower when a match takes too long. Any value but 0 lays every scan out at that many rays. Each ray of the scan goes to the nearest ray of the layout, and when several rays go to one, the nearest one counts. A ray of the layout to which none goes is missing, so a value above the scan's own number of rays leaves rays missing. The least value is twice the highest harmonic of `schedule` plus two, which is 130 with the default schedule, and the greatest value is 300000. The node refuses to start on a value outside of that. The same two numbers bound the rays to a whole turn that the scan itself has, whatever `size_scan` is, and a scan outside of them is refused. With 0, the first keyframe settles the number in odometry mode, and later scans are laid out at it. In amelioration mode every correction settles its own number. When a match takes longer than the time between its inputs, the node says so, at most every ten seconds, and names this setting.

## `range_noise`

`range_noise` is not needed. Without it the node takes the result of every match as it is, and a match draws nothing at random. With it, the node tests how well each result fits the scan. A result that fails the test makes the match start again from a random pose within the bounds, at most `max_recoveries` times. When every start fails, the result that fits best is published all the same, and the node warns that it fails the test. When a restart passes the test, the node warns with the number of restarts.

## The start of a match and the keyframes

The start of a match decides whether the match can succeed, because the result never leaves `xy_bound` and `t_bound` around it. The shipped file takes a new keyframe every 0.50 m or 5 degrees, so the sensor can be further from the keyframe than the `xy_bound` of 0.2 m. The shipped file therefore needs a start from the previous motion or from the wheel odometry. If you switch both off, set `keyframe_distance` to half of `xy_bound` at most. Every match then starts at the keyframe. It can follow a step between two scans only up to `xy_bound` less the distance that the sensor has already gone from the keyframe. In the worst case that is `xy_bound` less `keyframe_distance`. With a keyframe every 0.10 m and the shipped bound, that is a step of 0.10 m. It stands for 1 m/s at 10 scans per second, and for 0.5 m/s at 5 (all derived). At 5 scans per second, 11 of 72 simulated drives with that setting ended more than 1 m off. All 11 had a top speed above 1 m/s (measured). At 10 scans per second a keyframe every 0.15 m, with the bound at 0.2 m, lost 36 to 42 of 216 drives by more than 1 m, and a keyframe every 0.10 m lost 1 to 17 (measured). The section [Drives that get lost](odometry-limits.md#drives-that-get-lost) gives the table.

## `covariance_source`

With `covariance_source: match`, the covariance is that of the pose of the robot in x, y and yaw. It says how far the noise of the ranges moves the pose. It takes the map as right, so it does not cover the errors of the map. When a match has no covariance, the squares of `xy_bound` and `t_bound` stand on the diagonal, as in odometry mode.

## Walls and unknown cells of the map

A wall runs through the middle of the blocked cells, because a grid does not say where in a cell the surface lies. No wall is known at a cell of which nothing is known, whatever `occupancy_threshold` is. A ray that meets such a cell takes no part in the match.
