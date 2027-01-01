# Input and output in detail

This page describes how each mode works and what its messages, services and transforms hold. The tables of the topics and the services are in [Input and output](../README.md#input-and-output) in the README.

## The times of the rays

Both modes correct a scan for the motion of the sensor while the scanner took it. For this the node reads two fields of the scan, and expects in them what the `LaserScan` message asks for:

| Field | What it has to hold |
| --- | --- |
| `header.stamp` | The time of the first ray, which is the ray of `ranges[0]`. |
| `time_increment` | The time from one ray to the next, in seconds. |

For example, a scanner with 3600 rays and 50 turns per second needs 0.02 s for one turn. Its `time_increment` is 0.02 / 3600 = 5.556e-06 s (derived). The node does not read `scan_time`. A scan may begin in any direction, and the scanner may turn either way. The node reads both from `angle_min` and `angle_increment`.

What the node does with a scan depends on its `time_increment`:

- A value of 0 means that the scan carries no times. The node matches the scan as it came, and gives no warning.
- A value that is not finite makes the scan unusable. In odometry mode the scan gets no pose. In amelioration mode the correction is refused.
- The node uses each other value as it is, with one exception in odometry mode. When the rays of a scan take more than twice the time since the scan before it, the node warns and matches the scan as it came, see [`corrects_sweep`](parameters.md#corrects_sweep).

With `corrects_sweep` off, the node does not read the field and matches each scan as it came.

The correction also decides at which time a pose holds. With it, the pose is the one at the stamp of the scan. Without it, the pose is about the one in the middle of the scan. In amelioration mode with the correction on, the node then carries the pose on to the stamp of the estimate, see [The motion of the sensor](#the-motion-of-the-sensor).

## Odometry mode

### How the mode works

The node matches each scan against the keyframe, which is a scan that it keeps together with the pose the scan was taken at. Each match gives the motion since the scan before, and the node adds these motions up to a pose. When a match lies far enough from the keyframe, its scan becomes the new keyframe. The first scan becomes the first keyframe and gets no pose. Not every scan can be the keyframe, see [A scan that cannot become the keyframe](odometry-limits.md#a-scan-that-cannot-become-the-keyframe). The sensor may see less than a whole turn, see [Sensors that do not see a whole turn](non-panoramic.md).

This mode gives the motion of the sensor and not that of the robot. It does not read how the sensor is mounted. For a sensor mounted upside down, y and the heading therefore have the opposite sign.

### What the node listens to

`initial_pose_topic` is not a standing subscription. The node reads one message from it when `set_initial_pose` is called, and listens to nothing there otherwise. With `start_from_wheel_odometry` on, the node also listens to the transform tree.

### What the messages hold

The pose of the message on `lo_topic` is the displacement in metres and radians, in the frame of the sensor at the last scan that got a pose. Its covariance holds x, y and yaw, in rows and columns 0, 1 and 5 of the 6 by 6 matrix. The other entries are 0. The covariance is that of the latest match against the keyframe, turned to the axes of the displacement. It is not the covariance of the difference between two matches, although the displacement usually is such a difference. When a match has no covariance, the squares of the bounds stand on the diagonal, which are `xy_bound` squared for x and for y and `t_bound` squared for yaw. Zeros would read as certainty.

The velocity on `lo_topic` is the displacement divided by the time since the last scan that got a pose. It is given along the same axes of the sensor as the displacement. When that time is zero or negative, the velocity is 0 and the node warns. The covariance of the velocity is always 0, which means that the node does not give one. The pose of the first scan holds in the middle of that scan, because no motion is known yet. The first displacement and its time are therefore counted from the middle of the first scan.

The `child_frame_id` of the message is the frame that the scan names, which is the frame of the sensor. A reader of the message can therefore carry the velocity to the robot through the transform tree of the robot. The `frame_id` of the message is `lo_frame_id`.

A scan can also get no pose. Then nothing is published for it. [Why a scan gets no pose](troubleshooting.md#why-a-scan-gets-no-pose) lists the reasons.

### The services and the keyframe

None of the services of odometry mode changes the keyframe. With the shipped file, the first match after `stop` and `start` starts at the last pose, so the sensor may not move further than the bounds in between, see [The start from the previous motion](odometry-limits.md#the-start-from-the-previous-motion).

### The transform of odometry mode

```
lo_frame_id <- base_frame_id
```

This transform holds the displacement since the last scan that got a pose, as `lo_topic` does. It does not hold the accumulated pose, which is on `pose_estimate_topic`.

`base_frame_id` names only the child of this transform. The messages on `lo_topic` name the frame of the scan instead. By default `base_frame_id` is a frame of the node's own, so this transform takes no frame of your tree away. A frame has one parent only. If you set `base_frame_id` to a frame that your tree already has, this transform cuts it off from its old parent. With the frame of the sensor on the robot, an amelioration node beside this one can then make no correction. A start from the wheel odometry then loses the sensor in `odom_frame_id` (both measured).

## Amelioration mode

### How a correction is made

An estimate arrives, and the node reports where the robot was. The matcher casts a virtual scan into the map at every pose that it tries, so the map is the reference throughout the match.

**A transform is required.** The estimate places the robot, and the matcher needs to know where the sensor sits on it. The node therefore looks up `robot_frame_id`, which is `base_footprint` by default, against the frame that the scan names. It reads the whole rotation, so a sensor mounted upside down needs nothing set. Without that transform in the tree, every correction is refused.

**The sensor may see less than a whole turn.** The scan has to be centred on the heading of the sensor, to within one ray. It may not span more than a whole turn, except that the first ray may be repeated at the end.

### The motion of the sensor

With `corrects_sweep` on, the node reads the wheel odometry from the transform tree. This input is optional. The node looks up where the frame of the scan lies in `odom_frame_id`, which is `odom` by default. It does this for the time of the first ray and for the time of the last ray. The two places give the velocity of the sensor, and the node uses this velocity for the whole scan. Only the motion between the two places counts, so it does not matter where the wheel odometry began.

The estimate can have another stamp than the scan. The node then also looks up the place of the sensor at the stamp of the estimate. It takes the motion between the two stamps off the estimate before the match, and adds it to the pose after the match. The corrected pose is then the one at the stamp of its message. When the two stamps are equal, the node does not look this up. The wheel odometry may not jump between the two stamps, because the jump goes into the pose, often without a warning. With a jump of 0.15 m the corrected pose of a robot that stood still was 0.149 m off (measured).

When the tree cannot give the places at the first and at the last ray, the node matches the scan as it came. The corrected pose is then about the one in the middle of the scan. When the tree cannot give the place at the stamp of the estimate, the corrected pose is the one at the stamp of the scan. In both cases the node warns at most every ten seconds. While the tree holds no route between the two frames, the node does not wait. Otherwise each lookup waits for at most `tf_lookup_timeout`, for example when the wheel odometry arrives later than the scan.

### The map and the transform tree

The map subscription uses transient local durability at a depth of one, so a map that was latched before this node started still arrives. A second map replaces the first, and a correction that is already running finishes against the map it started with. A map that the node cannot use gives an error in the log, and the node keeps the map it had.

The node also listens to the transform tree.

### What the messages of a correction hold

The messages on `pose_estimate_topic` and `map_scan_topic` both carry the timestamp of the estimate, and both hold at that time. The section [The motion of the sensor](#the-motion-of-the-sensor) says what this takes. In the scan on `map_scan_topic`, a cell of which nothing is known stops a ray as a wall does, and a ray that meets nothing within `range_max` gets that range. This scan lies over the scan of the sensor ray for ray when a whole turn is a whole number of the angles between two rays. Otherwise a ray of it points up to half such an angle beside the ray of the sensor. The node casts the scan on `map_scan_topic` from one pose, and a sensor that moves takes its rays from many. It casts it from where the sensor is at the stamp of the estimate, which can differ from the stamp of the scan. The ranges of the two scans can therefore differ by the motion during the scan and by the motion between the two stamps, even when the corrected pose is right.

### `correct_once`

`correct_once` does not wait for a new estimate. When none has arrived yet, it says so and fails. It also fails while the node is stopped.

### The transforms of amelioration mode

```
global_frame_id <- estimate_frame_id <- correction_frame_id
```

These two frames exist only to carry the answer of this node, so no frame of your tree gains a second parent. The first one holds the estimate as it arrived. The second one holds the correction alone. The two together give the corrected pose of the robot.
