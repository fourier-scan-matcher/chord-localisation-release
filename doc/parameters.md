# Parameters in detail

This page gives the reasons behind several settings and the measurements that support them. The tables of the settings of the node, each with its meaning and its default, are in [Parameters](../README.md#parameters) in the README. The table of the settings of the CHORD estimate is [at the end of this page](#settings-of-the-chord-estimate), and [The settings](chord_maintenance.md#the-settings) on the maintenance page gives the reason for each of their defaults.

"Measured" means that it was measured in simulation. "Derived" means that it follows by arithmetic from other statements. "Read from the code" means that nobody has measured it.

## The two parameter files

Both parameter files are keyed by the wildcard `/**:` and not by a node name, so a file applies whatever the node is called. A node reads only the settings of its own mode. A value that the other mode would refuse does not stop it.

Two nodes may not share a name, so the second one needs its `node_name`. The two parameter files also carry different names for `pose_estimate_topic`. Both modes publish a pose there, but the two message types differ, so the two nodes may not share that topic. The topics and the frame of the odometry node are written out in the files, so they do not change when you change `node_name`.

Both nodes can run with the shipped files. The odometry node publishes its transform for a frame of its own, `chord_localisation/sensor`, so the sensor keeps its place on the robot in your transform tree. In a simulated room with the two shipped files, every correction was made while the odometry ran (measured).

## The settings that have to fit your sensor driver

Two settings have to fit your sensor driver before the node receives a scan. `scan_topic` is the topic of the scans, and the shipped files read `/base_scan`. `scan_qos_reliability` is `reliable` in the shipped files. A driver that publishes `best_effort` then gives the node nothing. While your driver runs, this command prints the reliability of a topic, here `/scan`:

```bash
ros2 topic info --verbose /scan
```

These commands make a copy of the odometry file for a driver that publishes `best_effort` on `/scan`, and start odometry mode with it. Leave out the second `-e` line if your driver publishes `reliable`:

```bash
source ~/ros2_ws/install/setup.bash
share=$(ros2 pkg prefix --share chord_localisation)
sed -e 's#scan_topic: "/base_scan"#scan_topic: "/scan"#' \
  -e 's/reliability: "reliable"/reliability: "best_effort"/' \
  $share/config/params_odometry.yaml > ~/params_odometry.yaml
ros2 launch chord_localisation chord_localisation.launch.xml \
  params:=$HOME/params_odometry.yaml
```

If you run both modes at once, give the odometry node this copy too, with `params:=$HOME/params_odometry.yaml`.

## Frame ids and topic names

Write frame ids without a leading slash, because tf2 rejects one. The node checks this for the four frames of amelioration mode, and for `odom_frame_id` when a setting of its mode uses that frame. In odometry mode it does not check `global_frame_id`, `base_frame_id` and `lo_frame_id`. It also checks every topic name of its mode, and refuses to start on one that no topic can have.

## How the rays of a scan are laid out

In both modes, each ray of a scan is laid out over a whole turn by its own angle, which is `angle_min` plus the number of the ray times `angle_increment`. A direction that the sensor does not cover counts as missing. So does a range that is not finite, or that lies outside `range_min` to `range_max`. A missing ray takes no part in a match. [Sensors that do not see a whole turn](non-panoramic.md) says what a sensor loses that does not cover all directions. Only in the early stages of a match are short runs of missing rays bridged by a straight wall, as `widest_bridge` says. With `corrects_sweep` on, the end-points are laid out a second time, where a sensor that stands still would see them.

## `size_scan`

`size_scan` is the number of rays that the matcher works with, counted around a full circle. It is the setting to lower when a match takes too long.

The matcher does not use a scan as the sensor sends it. It first copies the scan onto a full circle of evenly spaced directions, and `size_scan` is the number of those directions. The part of the circle that the sensor does not see stays empty.

With 0 the node keeps the sensor's own spacing. For example, a sensor that sends a ray every 0.25 degrees is matched at 1440 rays, because 360 / 0.25 = 1440 (derived). In odometry mode the first keyframe settles the number, and later scans are laid out at it. In amelioration mode every correction settles its own number.

Any other value lays every scan out at that many rays. A lower value makes a match faster and coarser. With 720 in the example, two rays of the sensor fall on each direction, and only the ray that points closest to that direction is kept. A value above the one that 0 gives gains nothing, because some directions then get no ray and stay empty. In odometry mode it also weakens the correction of [`corrects_sweep`](#corrects_sweep), which reads the slope of a wall from the directions on both sides of a ray, and finds none when one of them is empty (read from the code). On a simulated drive at 1 m/s and 0.5 rad/s, with scans of 360 rays, the largest position error was 31 mm with 720 and 4 mm with 0 (measured).

The least value is twice the highest harmonic of `schedule` plus two, which is 130 with the default schedule, and the greatest value is 300000. The node refuses to start on a value outside of that. The same two numbers bound the rays to a whole turn that the scan itself has, whatever `size_scan` is, and a scan outside of them is refused.

When a match takes longer than the time between its inputs, the node says so, at most every ten seconds, and names this setting.

## `corrects_sweep`

A scanner takes its rays one after the other. When the sensor moves, each ray starts from another place, and the scan comes out bent. With `corrects_sweep` on, the node takes that motion out of the scan before the match. The published pose is then the one at the stamp of the scan in odometry mode, and the one at the stamp of the estimate in amelioration mode. With the setting off, it is about the one in the middle of the scan. The setting is on by default in both modes. [How CHORD works](chord.md#a-scanner-that-moves-during-a-scan) explains the method.

Each mode has its own source for the motion during a scan. Odometry mode takes the motion between its last two poses. Amelioration mode reads the wheel odometry from the transform tree, see [The motion of the sensor](input-and-output.md#the-motion-of-the-sensor). When a mode does not know the motion, it matches the scan as it came.

The correction needs the right times in each scan. The stamp has to be the time of the first ray, and `time_increment` the time from one ray to the next, in seconds. [The times in the scans of a driver](troubleshooting.md#the-times-in-the-scans-of-a-driver) shows how to check both.

The table gives the position error of the published pose for drivers that write other values (all measured). The simulated sensor drove at 1 m/s and turned at 0.5 rad/s. It gave 10 scans per second with 360 rays and a range noise of 1 cm. The error of odometry mode is the largest one over 149 scans, on a drive that began at rest. The error of amelioration mode is the mean over six poses.

| What the driver writes | Odometry, off | Odometry, on | Amelioration, off | Amelioration, on |
| --- | --- | --- | --- | --- |
| The right values | 0.051 m | 0.007 m | 0.042 m | 0.001 m |
| The stamp of the last ray | 0.150 m | 0.102 m | 0.063 m | 0.100 m |
| The stamp of the middle of the turn | 0.102 m | 0.057 m | 0.018 m | 0.051 m |
| A `time_increment` half as large as the right one | 0.051 m | 0.024 m | 0.041 m | 0.019 m |
| A `time_increment` twice as large as the right one | 0.051 m | 0.060 m | 0.042 m | 0.045 m |
| A `time_increment` in milliseconds | 0.051 m | 0.051 m, with a warning | 0.042 m | 0.042 m, after a wait of 0.1 s |
| A `time_increment` in microseconds | 0.051 m | 0.051 m, with a warning | 0.042 m | 0.042 m, after a wait of 0.1 s |
| An `angle_min` that varies by up to 1 ray | 0.053 m | 0.020 m | not measured | not measured |
| An `angle_min` that varies by up to 10 rays | 0.053 m | 0.126 m | not measured | not measured |

A driver may stamp a scan at its last ray. The pose is then late by one turn of the scanner, which is 0.1 m at 1 m/s and 10 scans per second. In amelioration mode this is worse than no correction, with 0.100 m against 0.063 m. The remedy is to correct the stamp in the driver. If you cannot do that, set `corrects_sweep` to `false` in amelioration mode. In odometry mode, leave it on. The error is larger there with the setting off, with 0.150 m against 0.102 m. The same holds for a driver that stamps the middle of the turn.

A scanner or a simulator may take all rays at once and still fill in `time_increment`. The node then takes out a motion that is not in the scan. On the drive of the table the largest error in odometry mode was 0.051 m with the setting on and 0.004 m with it off (measured). Set it to `false` for such scans, in both modes.

In amelioration mode, a match with the setting on gives the pose at the stamp of the scan, and the corrected pose goes out with the stamp of the estimate. The two stamps are the same when the estimate was made from that scan. An estimate from another source, such as a filter that publishes at its own rate, can have another stamp than the scan. The node then adds the motion of the wheel odometry between the two stamps to the pose. It also takes the same motion off the estimate before the match, so that `xy_bound` and `t_bound` lie around the place of the sensor at the scan. A jump of the wheel odometry between the two stamps goes into the pose, so the wheel odometry may not jump. With the setting off the node does neither. The match then gives the pose at about the middle of the scan, and only `time_increment` could say when that is. With the setting off the node does not read this field, because the setting is there for drivers that write it wrongly.

The next table gives the mean position error over six poses at the stamp of the message, at 1 m/s, 0.5 rad/s and 10 scans per second (measured).

| The estimate comes after the scan by | Off | On |
| --- | --- | --- |
| -0.05 s | 0.091 m | 0.002 m |
| 0.00 s | 0.042 m | 0.001 m |
| 0.02 s | 0.024 m | 0.001 m |
| 0.03 s | 0.016 m | 0.002 m |
| 0.05 s | 0.018 m | 0.002 m |
| 0.10 s | 0.064 m | 0.002 m |
| 0.15 s | 0.113 m | 0.002 m |
| 0.20 s | 0.149 m | 0.001 m |

The node takes the pose to hold at the stamp of the scan in two cases. In the first one it took the motion out of the scan. In the second one `time_increment` is 0, which says that all rays were taken at the stamp. Some drivers leave `time_increment` at 0 although their scanner turns. The pose then holds about in the middle of the turn, and the node carries it from the wrong time. With an estimate 0.05 s after such a scan the pose was 0.041 m off with the setting on and 0.019 m with it off (measured). With an estimate 0.10 s after it, the pose was 0.041 m off with the setting on and 0.063 m with it off (measured). The remedy is to fill in `time_increment` in the driver.

Without the wheel odometry the node cannot carry the pose. It then warns, and the corrected pose is the one at the time of the scan, see [A correction without the wheel odometry](troubleshooting.md#a-correction-without-the-wheel-odometry).

In odometry mode the node checks the size of `time_increment`. When the rays of a scan take more than twice the time since the scan before it, `time_increment` is wrong or the stamps are uneven. The node then warns with both times and matches the scan as it came. This finds a value in milliseconds or microseconds, and the poses are then those with the setting off. Without the check, a value 2.5 times as large as the right one put the pose up to 1.6 m off, and one in milliseconds up to 3.9 m (measured). The check allows twice the time because the stamps of some drivers jitter. On one truck a scan with the right times took up to 1.59 times the time between two stamps (measured).

A scan with the right times loses its correction too when its stamp comes too soon after the one before it. Its pose is then the one near the middle of the scan and not the one at the stamp, so it lies about half a turn of the scanner ahead. The next pose is back at its stamp. The velocity on `lo_topic` follows both steps. On a simulated drive at 1 m/s with 10 scans per second, one scan was matched as it came. The poses of the scan before it, of that scan and of the next two were 1, 39, 13 and 4 mm off. The velocities were 1.00, 1.39, 0.74 and 0.90 m/s (all measured).

The check compares a scan only with the stamp before it. After a gap or a lost scan that stamp lies further back, and a larger fault passes. With 20 % of the scans lost, values 2.5, 3 and 3.9 times as large as the right one gave 0.121, 0.116 and 0.204 m, against 0.032 m with the setting off (measured). After 60 s without scans, a value in milliseconds passed for one scan. The velocity of the next scan was then 1.30 m/s, against 0.99 m/s with the setting off (measured). The pose can be off too. A node was stopped for 120 s while the sensor moved by 0.15 m, and its next scan came with a value in milliseconds. The pose of that scan was 78 mm off, against 35 mm with the setting off, and the pose after it was 34 mm off in both cases (measured). When a stamp repeats or jumps back, the node checks nothing, but it then matches the scan as it came. The one exception is a scan that repeats the stamp of a scan which `max_speed` or `max_turn_rate` has just refused. The node corrects it with the times that it carries. With a value in milliseconds such a scan got no pose (measured).

The check does not see a value that is too large by less than a factor of 2, nor one that is too small or negative. A value twice as large as the right one gave 0.060 m, which is more than the 0.051 m with the setting off. The factor at which the odometry begins to run away depends on the rays that carry the match. The 2.5 is a figure of this one simulated drive, and another place can have a lower one. Amelioration mode has no such check. There, milliseconds and microseconds make the node ask for the wheel odometry of a time that has not come yet. The node waits for `tf_lookup_timeout`, warns, and matches the scan as it came. Correct the value in the driver, or set `corrects_sweep` to `false`.

An `angle_min` that changes from scan to scan is a known limit of odometry mode. The node takes the change for a turn of the sensor and corrects the next scan by it. With changes of up to 10 rays the error was 0.126 m, against 0.053 m with the setting off. With changes of up to 1 ray the correction still helped. No value between the two was measured. Set `corrects_sweep` to `false` for a driver with larger changes than that. Amelioration mode lays out each scan on its own, so such a change does no harm there (read from the code).

## `range_noise`

`range_noise` is the noise of one range of the sensor, in metres, as a standard deviation. The node does not need it. Without it the node takes the result of every match as it is, and a match draws nothing at random.

With it, the node checks whether each result explains the scan as well as that noise allows. This check is the acceptance test. In odometry mode, a `range_noise` of 0.03 lets a result pass when the scan and the keyframe differ by 0.171 m or less on the median ray. In amelioration mode, a `range_noise` of 0.03 and a `map_noise` of 0.05 let a result pass when the scan and the map differ by 0.234 m or less on the mean over the rays (both derived). [The acceptance test](chord.md#the-acceptance-test) gives the formula.

A result that fails the test makes the match start again from a random pose within the bounds, at most `max_recoveries` times. When every start fails, the result that fits best is published all the same, and the node warns that it fails the test. When a restart passes the test, the node warns with the number of restarts.

## The start of a match and the keyframes

The start of a match decides whether the match can succeed, because the result never leaves `xy_bound` and `t_bound` around it. The shipped file takes a new keyframe every 0.50 m or 5 degrees, so the sensor can be further from the keyframe than the `xy_bound` of 0.2 m. The shipped file therefore needs a start from the previous motion or from the wheel odometry. If you switch both off, set `keyframe_distance` to half of `xy_bound` at most. Every match then starts at the keyframe. It can follow a step between two scans only up to `xy_bound` less the distance that the sensor has already gone from the keyframe. In the worst case that is `xy_bound` less `keyframe_distance`. With a keyframe every 0.10 m and the shipped bound, that is a step of 0.10 m. It stands for 1 m/s at 10 scans per second, and for 0.5 m/s at 5 (all derived). At 5 scans per second, 11 of 72 simulated drives with that setting ended more than 1 m off. All 11 had a top speed above 1 m/s (measured). At 10 scans per second a keyframe every 0.15 m, with the bound at 0.2 m, lost 36 to 42 of 216 drives by more than 1 m, and a keyframe every 0.10 m lost 1 to 17 (measured). The section [Drives that get lost](odometry-limits.md#drives-that-get-lost) gives the table.

`keyframe_overlap` can add a rule for a sensor that turns away from what the keyframe saw. It is off in the shipped file. [Settings that matter](non-panoramic.md#settings-that-matter) gives what was measured with it.

`keyframe_replacement_share` keeps the scan of a covered sensor from replacing the keyframe. [A scan that cannot become the keyframe](odometry-limits.md#a-scan-that-cannot-become-the-keyframe) says what the rule does and what was measured with it.

## `covariance_source`

With `covariance_source: match`, the covariance is that of the pose of the robot in x, y and yaw. It says how far the noise of the ranges moves the pose. It takes the map as right, so it does not cover the errors of the map. In amelioration mode it also takes the motion of the wheels between the stamp of the scan and that of the estimate as right. When a match has no covariance, the squares of `xy_bound` and `t_bound` stand on the diagonal, as in odometry mode.

## Walls and unknown cells of the map

A wall runs through the middle of its cells, because a grid does not say where in a cell the surface lies. No wall is known at a cell of which nothing is known, whatever `occupancy_threshold` is. A ray that meets such a cell takes no part in the match.

## Settings of the CHORD estimate

These settings belong to the matching method. Both modes read them. You should not need to change them, which is why they stand last on this page and in the shipped files. The defaults are those of the library, both shipped files hold the same values, and the node works without a change to any of them. They were chosen in trials on simulated matches. In one trial, 15 of 18 changes to them moved the mean position error by less than 4 %, and the other three made it worse. [The settings](chord_maintenance.md#the-settings) gives the trial and the reason for each default.

| Parameter | Description | Default |
| --- | --- | --- |
| `schedule` | A match works in stages, from the coarse shape of the surroundings to the detail. Each number is one stage, and it is the highest harmonic that the stage uses. The highest one of all sets the least number of rays. | [8, 12, 16, 24, 32, 48, 64] |
| `steps_per_stage` | The most steps that one stage takes. | 6 |
| `damping_start` | The damping at the start of a stage. The damping is a number that shortens a step, and a higher damping gives a shorter step. | 0.001 |
| `damping_up` | The damping is multiplied by this number after a step that made the fit worse. That step is thrown away and solved again. | 100.0 |
| `damping_down` | The damping is divided by this number after a step that made the fit better. | 5.0 |
| `damping_tries` | How often one step is solved before the stage ends. | 2 |
| `ridge` | A very small number that is added to the diagonal of the linear equations of a step. It keeps the equations solvable when the rays do not fix the pose. | 1e-12 |
| `step_epsilon_xy` | A stage ends at a step that is shorter than this, in metres, and also turns by less than `step_epsilon_heading`. | 0.001 |
| `step_epsilon_heading` | The turn of such a step, in radians. | 0.0001 |
| `limit_deviations` | What a match does with a ray that disagrees far more than the others. The difference between a measured range and the expected one is cut down to this many times the typical size of these differences. When the typical difference is 0.03 m, a ray that is 5 m off counts as 0.12 m off. The same number says when two headings fit equally well, when an edge of the keyframe is a jump from a near wall to a far one, and which of two matches of a scan the odometry keeps. | 4.0 |
| `far_rays_below_harmonic` | A ray beyond that limit still helps to choose the direction of a step in the stages whose highest harmonic is below this one. With 16 those are the stages 8 and 12. | 16 |
| `widest_bridge` | A short run of rays without a range is filled with a straight wall between the two measured rays beside it. This is the widest angle between those two rays, in radians. 0.09 is about 5 degrees. A longer run is a [wide run of missing rays](non-panoramic.md#the-words-of-this-page) and stays open. A sensor that leaves out more of the turn than this angle counts as one that does not see the whole turn. | 0.09 |
| `bridges_below_harmonic` | The filled runs hold in the stages whose highest harmonic is below this one. With 32 those are the stages 8 to 24. | 32 |
| `last_stage_steps` | The most steps of the last stage, which comes after the schedule and compares the ranges themselves. | 10 |
| `last_stage_tries` | How often one step of the last stage is solved before that stage ends. | 4 |
| `last_stage_tolerance` | The last stage ends at a step shorter than this share of the standard deviation of the result. With 0.1 and a result that is certain to 2 mm, that is a step of less than 0.2 mm. | 0.1 |
| `acceptance_deviations` | The pass mark of the acceptance test is this number times the noise of a range difference, plus `acceptance_offset`. | 4.0 |
| `acceptance_offset` | What is added to the pass mark of the acceptance test, in metres. | 0.001 |
