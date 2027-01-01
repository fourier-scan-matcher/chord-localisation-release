# Limits of odometry mode

This page says when odometry mode loses its way, what each start of a match can and cannot do, and which scans it cannot use. [The bounds of the estimate](troubleshooting.md#the-bounds-of-the-estimate) says what the warning about the bounds is worth.

Each statement on this page says where it comes from. "Measured" means that it was measured in simulation. "Read from the code" means that nobody has measured it.

## Drives that get lost

Odometry mode adds up the results of its matches, and it can lose its way without a warning. The odometry class of the library was run on 216 simulated drives, without speed limits and at 10 scans per second. The top speed of a drive was 0.2 to 1.5 m/s, and the sensor turned on the spot and in arcs. The table gives the number of drives whose last pose lay more than 1 m from the truth (measured). In the last two rows both starts from a motion were off.

| Setting | Range noise 0.01 m | 0.03 m | 0.10 m |
| --- | --- | --- | --- |
| The shipped file, with a keyframe every 0.50 m and the start from the previous motion | 1 | 9 | 16 |
| A keyframe every 0.10 m and the start at the keyframe | 8 | 1 | 17 |
| A keyframe every 0.15 m and the start at the keyframe | 42 | 36 | 40 |

The table comes from release 1.0.0 and a sensor that sees a whole turn. The shipped file of this version ran on 120 other drives, none of them in a bare corridor. It lost 1, 10 and 20 of them, and release 1.0.0 lost 1, 10 and 22 (measured).

Every scan after the first one got a pose in all of these drives. The warning about the bounds does not find most of the lost drives either. With release 1.0.0 and the shipped file, 5 of the 26 lost drives had a result on a bound, and so had 27 of the 622 other drives. With a development version, which had the rules for narrow sensors and lost 25 drives, it was 5 of 25 and 27 of 623 (measured).

With the shipped file, a wrong step came three times in a row or more on 0, 2 and 14 of the 216 drives (measured). A step counts as wrong when it is longer than twice the true step plus 5 cm, or turns more than twice the true turn plus 2 degrees. No such run went on to the end of a drive.

Turning on the spot in small rooms is a weak point of the shipped file. Each match turns a little too far there, and the errors add up. This was measured on 24 further drives through small rooms, with the direction of each about-turn drawn at random and a range noise of 0.03 m. The shipped file lost 4 of them. A keyframe every 0.10 m with the start at the keyframe lost none. [Maintaining CHORD](chord_maintenance.md#why-the-shipped-file-starts-from-the-previous-motion) has the full comparison.

Long corridors are another weak point, because the scans say little there about the position along the corridor. The figures here come from a development version, which this paragraph calls this version. It can lose more of the distance there than release 1.0.0. An earlier form of this version was worse in 3 of 36 kinds of simulated corridor drive, and this version is still worse in two of them. In one of these, the reported distance is more than 10 % off in 80 of 108 drives with this version and in 67 with release 1.0.0 (measured). [Distance lost in corridors](chord_maintenance.md#distance-lost-in-corridors-compared-with-release-100) gives the figures.

## Places with many thin things

Among many thin things, such as the trunks of a forest, a match against the keyframe can end at a wrong place when the scanner has few rays. The node then publishes a wrong step, mostly without a warning. In a simulated forest with 720 rays to a turn, 51 % of 2000 single matches ended 50 mm or more from the truth. With release 1.0.0 it was 33 %, and with 3600 rays it was 2 % for both (measured with the version that the sentence names). Nobody has measured how far a whole drive goes wrong there. [Troubleshooting](troubleshooting.md#a-path-that-goes-wrong-among-trunks) says what helps.

## The start from the previous motion

The shipped odometry file switches `start_from_previous_motion` on. The node scales the previous motion by the time since the last scan that got a pose. When scans go missing and the sensor slows down meanwhile, the start of the next match lies too far on, by the distance that the sensor did not go. When that is more than `xy_bound`, the match cannot reach the right pose. The error stays in the accumulated pose. The table gives four drives with the shipped odometry file, 10 scans per second and a range noise of 1 cm. In each of them the result ended on the bound, and the node warned (measured):

| Before the gap | Gap | During the gap the sensor moved | Accumulated distance | Right distance |
| --- | --- | --- | --- | --- |
| 1 m/s | 1 s | 0.10 m | 1.91 m | 1.20 m |
| 0.5 m/s | 2 s | 0 m | 1.82 m | 1.00 m |
| 0.5 m/s | 5 s | 0 m | 3.36 m | 1.00 m |
| at rest | 60 s | 0 m | 0.95 m | 0 m |

In the last drive, the small false motion between the last two scans before the gap was scaled up by 600.

The start can lie so far on that it is outside the keyframe. When the keyframe has a [wide run of missing rays](non-panoramic.md#the-words-of-this-page), for example the blind sector of the sensor, the match can still have a result. The node then [matches the scan twice](non-panoramic.md#when-a-scan-is-matched-twice) (read from the code). When the keyframe has no such run, the scan gets no pose. The node then forgets the previous motion, and the next match starts at the last pose. After gaps of 10 s and of 20 s in which the sensor moved 0.10 m, only the first scan got no pose, and the poses after it were right (measured). `stop` and `start` also make the node forget the previous motion. With them around the gap of 1 s in the first row, the accumulated distance was right (measured).

A match from the last pose can only reach a sensor that is still within the bounds. After a gap of 10 s in which the sensor moved 1.50 m, the accumulated distance was 1.90 m where 2.60 m was right. With `stop` and `start` around that gap it was 1.85 m. The node warned in both cases (all measured).

If your robot has wheel odometry in its transform tree, set `start_from_wheel_odometry`, because the wheels know what happened in the gap. With it, the gap of 1 s in the first row and the gap of 10 s with 1.50 m gave the right distance (measured). Read the next section first.

`max_speed` and `max_turn_rate` refuse a match that is faster than your robot can be. They stop a wrong motion of that size from being passed on to the next match. They do not catch a start that lies too far on after a gap, because the wrong step is no faster than the drive before the gap. In the first row of the table the step was 0.81 m in 1 s, and a `max_speed` of 1.5 let it through (measured). Set each limit clearly above the fastest motion of your robot, because the noise of the estimate counts too. A `max_speed` of 1.0 refused most scans of a drive at 1 m/s (measured).

You can also set `start_from_previous_motion: false`. That trades one fault for another. A match then starts at the keyframe, so it cannot reach a sensor that kept its speed through a gap. The table compares the two on simulated drives with one gap, at a range noise of 0.03 m. It gives the median error of 60 drives, 5 s after the gap (measured):

| In the gap the sensor | Gap | The shipped file | `start_from_previous_motion: false`, a keyframe every 0.10 m |
| --- | --- | --- | --- |
| keeps its speed | 2 s | 1.3 cm | 179 cm |
| brakes to a stop | 2 s | 120 cm | 17 cm |
| stands still, as before and after the gap | 60 s | 105 cm | 0.3 cm |

With `start_from_previous_motion: false`, `keyframe_distance` has to be half of `xy_bound` at most, as the page [Parameters in detail](parameters.md#the-start-of-a-match-and-the-keyframes) says. With the shipped 0.50 m and no start from a motion, the reported pose stayed at 0.20 m while the sensor drove on. The node warned that the pose lay on the bound (measured).

## The start from the wheel odometry

With `start_from_wheel_odometry`, the wheels can put the start of a match outside the area that the keyframe saw, for example after a gap that ends in the next room, or when the wheel odometry restarts at zero. When the keyframe has no wide run of missing rays, a match from that start has no result, and the node matches the same scan once more from the last pose. When the keyframe has such a run, the match from the wheels can have a result, which can be right or wrong. The node then matches the scan from the last pose too. It keeps that second match only when it fits better by more than the noise of the scan explains, or when the first one is faster than the limits (read from the code). When the node leaves the wheels out for a scan, it warns at most every 10 s. The scans after it use the wheels again.

The motion that the sensor made in the gap is lost when it is more than the bounds allow. This was measured on the odometry class of the library, without the node. The sensor went 11 m into the next room without a scan. The class was then told to forget the previous motion, which is what the `start` service of the node does after a `stop`. Every one of the 300 scans after that got a pose, but the pose did not hold the 11 m (measured).

A smaller jump of the wheel odometry can leave the start inside the area that the keyframe saw. The match then begins at a wrong start. In simulated drives, jumps of 0.10 m and 0.18 m did no harm. Jumps of 0.25, 0.35 and 0.50 m gave one or two wrong poses, and the poses after them were right again. A jump of 1.00 m left an error of 0.80 m. The node warned at each jump of 0.25 m or more, because the result lay on the bound (all measured). `max_speed` and `max_turn_rate` do not prevent this. They refuse the wrong match only while it is faster than the limits, counted from the last scan that got a pose. That time grows with each refused scan, so the limits delay the wrong pose (read from the code; measured on `fsm_localisation`, which has the same rule: with limits of 2 m/s and 2 rad/s and a scan every 0.1 s, 15 scans got no pose after a jump of 1 m, and then the wrong pose was accepted).

## Stamps that jump back

When a scan has a stamp that is not later than that of the last scan with a pose, the node does not know the time between the two. The match of that scan does not start from the previous motion or from the wheel odometry. It has no speed limit either. With either of the two starts from a motion switched on, it starts at the last pose. The velocity on `lo_topic` is 0. The node also matches that scan as it came, without the correction for the motion of the sensor. The pose of that scan is the one in its middle (both read from the code). At 1 m/s and 10 scans per second, that one pose was 0.039 m off (measured). The scans after it are timed from its middle. The pose of the next scan was 0.013 m off, and its velocity was 0.97 m/s where the true one was 1 m/s (both measured). After a jump of 100 s, every scan got a pose with the shipped odometry file, also with a `max_speed` of 2.0 (measured).

A recording that is played in a loop also puts the sensor back to where the recording began. The first match after the jump cannot reach that place when it lies beyond the bounds. In a loop whose beginning lay 1.1 m from its end, the node warned that the pose lay on the bound. The accumulated pose was still 0.20 m off after twelve more scans (measured). Launch the node again for each round of a recording.

## A sensor that moves during a scan

The node corrects each scan for the motion of the sensor while the scanner took it. Odometry mode takes that motion from its last two poses. It assumes that the sensor kept its speed and its turning rate. [`corrects_sweep`](parameters.md#corrects_sweep) switches the correction off, and its section says which drivers need that.

The first two scans that the node uses are matched as they came, because no motion is known yet. The same holds for the scan after a match with no result, and for the scan after `stop` and `start`. It also holds for a scan whose stamp repeats or jumps back, and for the scan after it. A scan whose rays take too long for the time since the scan before it is matched as it came too, see [`corrects_sweep`](parameters.md#corrects_sweep) (all read from the code). A sensor that already moves at its first scan therefore keeps an error in its pose. At 1 m/s, 0.5 rad/s and 10 scans per second, the mean error of a simulated drive was 0.060 m and 0.031 rad. Without the correction it was 0.066 m and 0.033 rad (measured). Over the first 2 s the correction makes such a start worse. The mean error was then 0.042 m with it and 0.013 m without it (measured). The error without the correction starts smaller and grows with the drive. Let the sensor stand still when you call `start`.

When the velocity changes, the correction is late by one scan. It also uses one velocity for the whole scan, so a change within the scan stays in it. A simulated sensor that sped up to 1 m/s was 18 mm off at most with an acceleration of 1 m/s^2. With 0.25 m/s^2 it was 10 mm (measured).

The correction does not look at the time since the last scan. After a pause in the scans, the first scan is still corrected with the velocity from before the pause. Take a sensor that drove at 1 m/s and 0.5 rad/s, and that stood still when the scans came back 60 s later. The pose of that scan was 21 mm and 2.9 mrad off. Without the correction it was right (measured on a development version). Call `stop` and `start` around such a pause, because no scan is then corrected with the old velocity (read from the code).

The scans have to begin at the same `angle_min`. The node takes a change of that angle for a turn of the sensor. It then corrects the next scan by a motion that did not happen. With an `angle_min` that varied by up to 10 rays, the largest error was 0.126 m, against 0.053 m without the correction (measured). Set `corrects_sweep` to `false` for such a driver.

## A sensor that does not see a whole turn

Both modes read such a sensor. The node lays a narrower scan out over a whole turn, with the rest missing (read from the code). In odometry mode, a narrower sensor loses its way more often. At a range noise of 0.03 m, 10 of 120 simulated drives ended more than 1 m from the truth with a sensor that sees the whole turn. It was 11 with 270 degrees, 19 with 180 and 49 with 120 (measured). [Sensors that do not see a whole turn](non-panoramic.md) gives the figures for each field of view and the settings that matter.

The field of view is that of the rays in the message. Some drivers and scan filters send all rays of the turn, and leave those that see nothing of the surroundings without a range. The node cannot tell such a ray from one that something covers. The first keyframe needs a range on half of the rays in the message, or ranges on all sides. So hidden rays can keep the odometry from starting (read from the code). This was measured on 24 simulated drives out of a hall and along the front of a building, with a range of 10 m. When all rays were sent, sensors that see 120 and 180 degrees got no pose at all. When only the seen rays were sent, every drive got its poses, and none ended more than 1 m off. With 190 to 270 degrees no drive was lost either way. A wider sensor can fail to start in another place. In front of the building, with a range of 20 m, a sensor of 190 degrees got its poses in all of 72 drives when only the seen rays were sent, and in none when all rays were sent (all measured). So let the driver or the filter cut the hidden rays off.

The tests of this package cover missing rays in simulation. The estimate found the true pose with a quarter of the rays missing in one block, in the scan or in the earlier scan that it was matched against. Against a map it also did so with 220 of 360 rays missing in one block. These scans had no noise. With noise, a wide run of missing rays costs accuracy. With release 1.0.0 and a range noise of 0.03 m, 25 % of the rays were missing in one block, in both scans. Of the matches against an earlier scan, 2.29 % then ended more than 0.1 m or 0.1 rad off, against 0.14 % with no ray missing (measured). [Maintaining CHORD](chord_maintenance.md#missing-rays-and-bridges) gives the other cases. Other tests run the node in odometry mode with sensors of 270, 200, 180 and 120 degrees.

## Along one bare wall

Along one bare straight wall, no range tells the node how far the sensor has gone, and the error can grow larger than the way driven. This was measured in simulation with a range of 10 m, on drives of 18 m out of a hall and along such a wall. A sensor of 270 degrees was more than 1 m off in each of 72 drives after the last corner was out of range. At the end the median error was 24 m, and with release 1.0.0 it was 6 m. A sensor that sees the whole turn goes wrong there too, a few metres later. Over four runs of 72 drives its median error at the end was 9 to 11 m, and with release 1.0.0 it was about 3 m (all measured).

## A scan that cannot become the keyframe

A scan can become the keyframe only when two neighbouring rays of it meet the same wall. Two more rules keep the scan of a covered sensor from being the keyframe (read from the code):

- The first keyframe needs a range on at least the share `keyframe_seen_share` of the rays of the sensor. Ranges on all sides of the sensor, with less than half a turn between any two, are enough too.
- Each later keyframe needs at least the share `keyframe_replacement_share` of the number of ranges that the keyframe before it has. The setting ships as 0.518, which is about half.

When a scan cannot become the keyframe, it can still get a pose, and the old keyframe stays. When there is no keyframe yet, the scan gets no pose. The node then publishes nothing and logs a warning at most every 10 s, until a scan can be the first keyframe (read from the code).

The second rule keeps the path when something covers the sensor for one scan, just when a new keyframe is due. In 72 simulated drives of 3 m, a sensor of 270 degrees kept a range on 5 rays in one such scan. After that, 20 drives ended more than 0.1 m off, and with release 1.0.0 it was 19. With the rule switched off it was 70 (all measured).

Something that covers the sensor slowly, by the same ratio each time, gets past the second rule, because each scan then has more than half as many ranges as the keyframe before it. In 288 simulated drives of 6 m, a sensor that sees the whole turn was covered little by little until 5 rays had a range. That took the time of eight keyframes, and each scan that was due as a keyframe had 0.59 of the ranges of the one before it (derived). After that, 282 drives ended more than 0.1 m off, and with release 1.0.0 it was 263 (measured).

A sensor that suddenly loses about half of its ranges and does not get them back keeps its old keyframe for as long as the node runs. No later scan has enough ranges to replace it. The path is lost when the robot leaves the area that this keyframe saw. A scanner that is switched to half its resolution while the node runs, or a load that hides half of the view, could cause this (inferred). It was measured on 144 simulated drives of 18 m out of a hall and along the front of a building, with a sensor that sees the whole turn and a range of 20 m. From the sixth scan on, only every second ray had a range. After that, 115 drives ended more than 1 m off, and none with release 1.0.0. With the rule switched off none did either. When 200 neighbouring rays around the heading were hidden in place of every second ray, 85 drives ended more than 1 m off, and all 144 with release 1.0.0 (all measured).

The sign of this is the warning `Fewer than half of the rays of this scan with a range met a wall that the keyframe saw`. The node logged it when it was launched with the scans of one such drive, and its last pose was 6.6 m off (measured). The service `start` does not help, because the keyframe stays (read from the code). Launch the node again, so that it takes a new first keyframe. That scan has to meet the first rule, so the node may need a lower `keyframe_seen_share` too (derived). When the loss of ranges is a part of normal work, set `keyframe_replacement_share` to 0.0. Something that covers the sensor for one scan can then cost the path again.

A sensor that starts in an open place can wait long for its first keyframe. A lower `keyframe_seen_share` lets it start there. This was measured with a value of 0.35 and a range of 10 m, on 24 simulated drives of 25 m along the front of a building. The sensor sees the whole turn, and nothing was in range on its other side. None of the drives ended more than 1 m off. With the shipped value of 0.5, none of them got a pose.

## Noise-free scans

A simulator with a perfect lidar can stop the odometry. In 400 matches against an earlier scan, a sensor moved along the long walls of a room, and the ranges had no noise. All 400 matches gave no motion. With a range noise of 1 mm it was 122 of 400, with 2 mm 6 of 400, and from 3 mm on none (measured on the library).

How much noise is enough depends on the room and on the step. A second run had 4000 matches for each noise, in random rectangular rooms. There, 6 matches still gave no motion at 5 mm, and none did at 10 mm (measured on the library). Add a noise of about 10 mm to the ranges of such a simulator.

The cause is that more than half of the ranges do not change at all when the sensor moves along two parallel walls. The matcher takes its limit on a range difference from the median of the differences. In a run of 400 noise-free matches, that median was zero to within rounding every time (measured on the library). Every range that did change then counts as an outlier.
