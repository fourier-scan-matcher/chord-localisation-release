# Sensors that do not see a whole turn

Many lidars do not see a whole turn. The robot hides some directions, or the sensor covers only 270 degrees by design. This page says how well each mode of the node works with such a sensor and what limits it. It also says what the node does with the part that the sensor does not see. [How CHORD works](chord.md) explains the method. [Maintaining CHORD](chord_maintenance.md#sensors-that-do-not-see-a-whole-turn) gives the full tables and the derivations.

Each statement on this page says where it comes from. "Measured" means that it was measured in simulation, unless the text names a truck. The measurements are of a development version, unless the text names release 1.0.0, and "this version" stands for that development version in the figures. It had the rules for sensors with a narrow view. It did not yet have the settled limit of the last stage and the correction for the motion during a scan. The part [Repeated with the finished version](#repeated-with-the-finished-version) gives the figures that were measured again. "Derived" means that it follows by arithmetic or algebra. "Read from the code" means that nobody has measured it. No sensor with a narrow field of view has been on a robot in these tests. In its place, [the scans of two trucks](#scans-of-a-real-scanner-cut-to-a-narrow-view) were cut to a narrow view.

## What to expect

- Both modes give poses at every field of view that was measured, from 360 down to 90 degrees. In amelioration mode the scan has to be centred on the heading of the sensor.
- A narrower sensor has larger errors and loses its way more often. At a range noise of 0.03 m, 10 of 120 simulated drives in odometry mode were lost with 360 degrees. It was 11 with 270 degrees, 19 with 180 and 49 with 120 (measured with the finished version).
- Odometry mode now works with half a turn or less. Release 1.0.0 gave no pose in any drive there (measured).
- From 360 down to 190 degrees, this version loses about as many of the 216 drives of the first table as release 1.0.0 (measured). In other places the two differ. Out of a hall and along the front of a building, release 1.0.0 lost all of 72 drives with 190, 200 and 220 degrees, and this version lost none (measured).
- In two places a narrower sensor loses its path more often than with release 1.0.0 (all measured):
  - One bare straight wall is all that lies in range. With 270 degrees, the median error after 18 m was 24 m, and about 6 m with release 1.0.0. [Along one bare wall](odometry-limits.md#along-one-bare-wall) says more.
  - The sensor drives through an open yard with a few boxes. With 220 degrees and a range of 10 m, 100 of 144 drives ended more than 1 m off, and 69 with release 1.0.0.
- When all rays meet one straight wall, the scan does not fix the position along that wall (derived). No setting changes this.

## The words of this page

- The field of view is the angle that the sensor covers. The blind sector is the rest of the turn.
- The keyframe is the earlier scan that odometry mode matches each new scan against.
- A wide run of missing rays is an angle in which a scan has no range and that is larger than `widest_bridge`, which is 0.09 rad or about 5 degrees. The blind sector is such a run. A wall beyond the greatest range leaves one too, also with a sensor that sees a whole turn.
- A ray counts when it has a range and the match finds a known wall to compare it with.
- A match ends far off when its result lies more than 0.1 m or 0.1 rad from the true pose.
- A drive is lost when its last pose lies more than 1 m from the truth. A drive in which no scan gets a pose is lost too.

## Whole drives in odometry mode

The table holds 216 simulated drives of at least 40 m for each field of view and each noise. The sensor has 360 rays to a whole turn, a greatest range of 20 m and 10 scans per second. The blind sector lies straight behind it. The settings are those of the shipped odometry file. The last column gives the median error of the motion over 5 m of path, at a range noise of 0.03 m (all measured).

| Field of view | Lost drives at a range noise of 0.01, 0.03 and 0.10 m | The same with release 1.0.0 | Position error over 5 m |
| --- | --- | --- | --- |
| 360 degrees | 0, 9 and 16 | 1, 9 and 16 | 1.6 cm |
| 270 degrees | 16, 27 and 66 | 17, 25 and 60 | 2.1 cm |
| 240 degrees | 19, 28 and 68 | 18, 27 and 66 | 2.2 cm |
| 210 degrees | 23, 34 and 71 | 23, 31 and 77 | 2.3 cm |
| 190 degrees | 25, 39 and 88 | 26, 36 and 82 | 2.4 cm |
| 180 degrees | 32, 38 and 88 | all, no pose | 2.4 cm |
| 150 degrees | 40, 41 and 99 | all, no pose | 2.7 cm |
| 120 degrees | 66, 78 and 156 | all, no pose | 3.1 cm |
| 90 degrees | 150, 164 and 188 | all, no pose | 4.3 cm |

From 360 down to 190 degrees, the two versions lose about as many drives. No difference is larger than chance explains (derived from 95 % intervals). In these drives the gain begins at 180 degrees, where release 1.0.0 gave no pose at all. With 90 degrees, 69 to 87 % of the drives are still lost. Do not rely on the odometry of such a sensor alone.

In corridors this version can do worse than release 1.0.0. A state of the code shortly before this version was compared with release 1.0.0 on 36 kinds of simulated corridor drive. In three kinds, it was more than 10 % off in the reported distance more often than release 1.0.0. The rule that was set before the runs allowed two such kinds, so that state did not pass. All three kinds start from the wheel odometry. Two have a sensor of 270 degrees that looks back, and one has a sensor of 360 degrees. With this version, the distance is more than 10 % off in 98, 95 and 80 of the 108 drives of these three kinds. With release 1.0.0 it was 92, 89 and 67 (all measured). By the same rule, this version is worse in the last two. [Distance lost in corridors](chord_maintenance.md#distance-lost-in-corridors-compared-with-release-100) gives the figures.

### Repeated with the finished version

Four fields of view ran again with the version that this page belongs to, on 120 other drives. None of them was in a bare corridor, so their counts do not belong beside those of the table above. [Experiments](experiments.md#short-simulated-drives-with-a-narrow-view) has the figures and compares them with release 1.0.0.

A sensor that something covers for one scan loses its path about as often with the finished version as with the development version. The sensor saw 270 or 200 degrees, and 5 of its rays were left in the covered scan. Of 5184 drives, 1265 ended more than 0.1 m off, and 1278 with the development version (measured).

## Scans of a real scanner cut to a narrow view

Four recordings of two trucks in a hall were cut to the rays within 270 and 180 degrees around the heading, and the odometry ran on what was left. [Experiments](experiments.md#the-recordings-of-the-trucks) describes the trucks and the reference pose, which is not independent of CHORD. The first two rows are of the truck with 3600 rays per scan and the last two of the truck with 9000. On the second truck, ranges below 2 m were left out, because its body stands there. The table gives the median position error over stretches of 20 m of path, with the shipped file (all measured).

| Path | 360 degrees | 270 degrees | 180 degrees | Wheel odometry |
| --- | --- | --- | --- | --- |
| 39 m | 2.6 cm | 2.7 cm | 3.3 cm | 19.5 cm |
| 112 m | 6.2 cm | 6.7 cm | 6.3 cm | 114.7 cm |
| 77 m | 9.2 cm | 9.0 cm | 9.1 cm | 26.2 cm |
| 190 m | 15.7 cm | 15.2 cm | 14.9 cm | 29.3 cm |

Every scan after the first one got a pose. With 180 degrees, release 1.0.0 gave no pose on any of the four drives. With 270 degrees it gave the same errors as this version to within 5 % (measured). In this hall, half a turn is therefore nearly as good as the whole turn on three of the drives. On the shortest one the error is 24 % larger (derived). One hall and four drives are a small sample.

## Single matches in both modes

This table gives the errors of single matches, about 10000 for each cell, at a range noise of 0.03 m. The start of a match is up to 0.2 m off along x and along y, and up to 45 degrees off in heading. In a match against an earlier scan, both scans have the same field of view. Each cell gives the median position error and the share of the matches that end far off (measured).

| Field of view | Against a map | Against an earlier scan |
| --- | --- | --- |
| 360 degrees | 2.4 mm, 0.00 % | 4.4 mm, 0.14 % |
| 270 degrees | 2.9 mm, 0.04 % | 5.7 mm, 0.88 % |
| 210 degrees | 3.5 mm, 0.12 % | 7.0 mm, 1.60 % |
| 180 degrees | 4.0 mm, 0.32 % | 8.2 mm, 3.80 % |
| 150 degrees | 4.7 mm, 2.25 % | 9.9 mm, 7.60 % |
| 120 degrees | 5.9 mm, 6.29 % | 13.1 mm, 13.37 % |
| 90 degrees | 8.0 mm, 12.39 % | 21.2 mm, 21.66 % |

Against a map, the rules for a narrow view change nothing. With the development version, each result was the same as with release 1.0.0, to the last digit (measured). Other changes since release 1.0.0 do change the results of amelioration mode, and [Maintaining CHORD](chord_maintenance.md) describes them.

## What limits a narrow sensor

The rays that are missing would have said something about the pose, and no method can replace them (derived). In surroundings that look alike in every direction, the least possible error grows with `sqrt(360 / field of view)`. It is 1.15 times that of a whole turn with 270 degrees, 1.41 times with 180 and 2 times with 90. The simulated rooms do not look alike in every direction, and a narrow sensor loses more there. In the median, the least error in heading is 2.1 times that of a whole turn with 180 degrees. With 90 degrees it is 5.7 times (all derived).

Against a map, CHORD comes close to that least error at every field of view. Its errors are 0.94 to 1.09 times the least error, when the matches that end far off are left out (measured, over a derived bound).

Odometry mode has a second loss, because the keyframe has a blind sector too. After a turn, some rays look where the keyframe saw nothing. Take a sensor that has turned by 45 degrees, with walls that are far away. With 180 degrees, 75 % of its rays still count, and with 90 degrees 50 % (derived).

Some places do not fix the pose at all. For example, a sensor of 90 degrees faces a flat wall from 3 m. It sees 6 m of that wall and nothing else, and a move along the wall changes no range (derived). Most matches that end far off are at places that fix the pose badly. Take the matches against an earlier scan with 90 degrees. The rays that count fix the pose at 43.5 % of the places, and there 1.3 % of the matches end far off. At the other places it is 37 % (measured, with a derived test of the place).

Corridors are such places when their ends are out of range. The drives of the first table include 24 drives through bare corridors of 15 to 40 m. With 270 degrees and a range noise of 0.03 m, 19 of these 24 were lost, and none of them with 360 degrees (measured). The sensor does not see the end behind it, and the end ahead is out of range on a part of the way. A longer range helps there. At the same noise, release 1.0.0 lost 17 of the 24 drives with a greatest range of 20 m, and none with 60 m (measured).

## Hidden rays

The node takes the field of view from the rays in the message. Some drivers and scan filters send all rays of the turn, and leave those that see nothing of the surroundings without a range. Let the driver or the filter cut these hidden rays off. The first keyframe needs a range on half of the rays in the message, or ranges on all sides, and a hidden ray never has a range (read from the code).

A sensor of 180 degrees was driven out of a hall and along the front of a building, with a range of 10 m. When the hidden rays were in the message, none of the 24 drives got a pose. When they were cut off, all 24 drives got their poses, and none ended more than 1 m off (measured).

[Limits of odometry mode](odometry-limits.md#a-sensor-that-does-not-see-a-whole-turn) gives the figures for other fields of view.

## What the node does with the part that is not seen

There is no setting for the blind sector. The node lays each scan out over a whole turn by the angles of its rays. A direction that the sensor does not cover becomes a missing ray. In odometry mode the blind sector may lie anywhere around the sensor (read from the code).

The node takes each wide run of missing rays of a keyframe for unknown space. That space does not stop a ray, and it does not count for or against a pose. A wall of the keyframe counts only when a ray meets it from the side from which the keyframe saw it. The odometry can therefore go on when the sensor drives backwards out of the area that the keyframe saw. Release 1.0.0 closed such a run with a straight line, and a match that started beyond that line had no result (all read from the code).

A scan can become the keyframe only when two neighbouring rays of it meet the same wall. The first keyframe also needs a range on enough of the rays that the sensor has, or ranges on all sides. The setting `keyframe_seen_share` says how many are enough, and it ships as 0.5. A later keyframe needs enough ranges beside the keyframe before it. The setting `keyframe_replacement_share` says how many, and it ships as 0.518, which is about half (all read from the code). [A scan that cannot become the keyframe](odometry-limits.md#a-scan-that-cannot-become-the-keyframe) says what the two rules do for a covered sensor.

### When a scan is matched twice

A match can start from the previous motion or from the wheel odometry. That start can lie outside the area that the keyframe saw, and it can still be right, for example when the sensor drives backwards. It can also be wrong, for example after a jump of the wheel odometry. The node therefore matches such a scan from the last pose too. The rules are these (read from the code):

- The node keeps the match from the motion as a rule. It keeps the match from the last pose only when that one fits better by more than the noise of the scan explains.
- When the match from the motion is faster than `max_speed` or `max_turn_rate`, the node keeps the other one, if that is within these limits.
- When a match from the wheels has no result, the node keeps the match from the last pose.

The second match about doubles the time of such a scan, and the node seldom keeps it. How many scans need it differs much between the two trucks. With a view cut to 270 degrees, it was 46 and 4 % of the scans on the two drives of the truck with 3600 rays, and 94 and 81 % on those of the truck with 9000 rays. None of these second matches was kept. With 180 degrees, one was kept (all measured). Lower `size_scan` when the node warns that a match takes too long.

The second match pays when the wheel odometry jumps to a place that the keyframe did not see. In 216 simulated drives with 270 degrees, exact wheels jumped backwards by 5 m once. With the second match 18 drives ended more than 1 m off, as many as without the jump. Without the second match all 216 did, and with release 1.0.0 it was 27 (measured). It also helps a little with the shipped file when the scans have a gap in which the sensor stops. After a gap of 2 s, 116 of 216 drives with 270 degrees were lost with it, and 128 without it (measured). [Limits of odometry mode](odometry-limits.md#the-start-from-the-previous-motion) says what else to do about gaps.

A match from the last pose can only move by `xy_bound` along x and along y. When the sensor really moved further, the rest of its motion is lost, and that error stays in every later pose. [The start from the wheel odometry](odometry-limits.md#the-start-from-the-wheel-odometry) says more.

### What the node tells you

The node logs each of these warnings at most every ten seconds (read from the code):

| Text in the warning | What it means |
| --- | --- |
| `so this scan was matched from the last pose instead` | The node kept the match from the last pose, and what the sensor moved beyond `xy_bound` is lost. Either that pose lies out of reach of the start from the motion, or the match from the wheels had no result. |
| `lies on the bound around the start of its match` | The match was cut at `xy_bound` or `t_bound`, and the pose may be wrong. In the drives of the first table with 270 degrees and a range noise of 0.03 m, 20 of the 27 lost drives had such a result, and so had 4 of the 189 others (measured). |
| `Fewer than half of the rays of this scan with a range met a wall that the keyframe saw` | The node publishes the pose, and the pose may be wrong. |
| `The first scan cannot be the keyframe` | The scan has no two neighbouring rays with a range on the same wall, or it sees too little. The node waits for a scan that can be the first keyframe. |

The node has no warning of its own for rays that do not fix the pose. The covariance of a match is larger then, but it does not single out the wrong matches. Take the matches against an earlier scan with 90 degrees, and the largest standard deviation of the position that each covariance predicts. In the median it was 32 mm for the matches that ended far off, and 16 mm for the others. None of the 9965 matches was without a covariance (all measured). In amelioration mode it can be missing. This happens when the rays do not fix the pose, for example because all of them meet one wall along the rows or the columns of the map. When that wall stands at a slant to the rows, the match has a covariance, and it is far too small along the wall. With 90 degrees, 3600 rays and a range noise of 0.03 m, the median error along a wall at 10 degrees was 124 mm. The covariance gave a deviation of 11 mm (measured on 200 matches). Against a map, 1301 of 9969 matches had no covariance with 90 degrees, 626 with 120 degrees, 194 with 150 degrees and 2 with 180 degrees (measured). With `covariance_source: match`, the node then publishes the squares of `xy_bound` and `t_bound` in place of a covariance of the match. [The covariance](chord.md#the-covariance) says what else it can and cannot tell.

## Settings that matter

Start with the shipped file. These settings of the odometry file matter more for a narrow sensor than for one that sees a whole turn.

`keyframe_seen_share` matters when the sensor starts in an open place. With 180 to 200 degrees and a range of 10 m, no drive that started in front of a building got a pose (measured). A value of 0.35 lets such a sensor start there (derived).

`keyframe_overlap` takes a new keyframe when too few rays of a scan count in its match. It ships as 0.0, which is off, so `keyframe_distance` and `keyframe_angle` decide alone. One other rule was run on the same drives. It has `keyframe_distance` at 0.50, `keyframe_overlap` at 0.9, and `keyframe_angle` at 4.0, which no turn reaches. Each cell of the table gives the lost drives of 216 and the median position error over 5 m, at a range noise of 0.03 m (measured).

| Field of view | Shipped file | The other rule |
| --- | --- | --- |
| 360 degrees | 9, 1.6 cm | 1, 1.0 cm |
| 270 degrees | 27, 2.1 cm | 19, 1.7 cm |
| 180 degrees | 38, 2.4 cm | 29, 2.0 cm |
| 120 degrees | 78, 3.1 cm | 71, 2.9 cm |
| 90 degrees | 164, 4.3 cm | 165, 4.5 cm |

With 120 and 90 degrees, the difference in lost drives is within chance. These figures come from one set of simulated drives, and the package does not recommend the values. [Other rules for a new keyframe](chord_maintenance.md#other-rules-for-a-new-keyframe) gives more rules and all three noise levels.

`start_from_wheel_odometry` matters in corridors. In 108 simulated drives, a sensor of 270 degrees looked ahead in bare corridors whose ends were never in range. With the start from the previous motion, the reported distance was more than 10 % off in all 108 drives. In the median it was 28 times the true distance. With the start from exact wheels, the distance was more than 10 % off in 58 drives (all measured). So the wheels help a sensor that looks ahead, but they do not solve the problem. When the sensor looked back, 106 of 108 drives were more than 10 % off with exact wheels too (measured).

`max_speed` and `max_turn_rate` refuse a match that is faster than your robot. They ship as 0, which sets no limit. Nobody has measured how much they help in such a corridor.

## What the package does not do

- It does not join the scans of two sensors. The node reads one topic of scans.
- The node does not put several keyframes together to see more of the turn.
- There are no figures for less than 90 degrees, or for a blind sector that does not lie straight behind the sensor.
