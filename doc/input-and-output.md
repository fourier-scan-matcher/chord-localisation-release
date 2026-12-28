# Input and output in detail

This page describes how each mode works and what its messages, services and transforms hold. The tables of the topics and the services are in [Input and output](../README.md#input-and-output) in the README.

## Odometry mode

### How the mode works

The node matches each scan against the keyframe, which is a scan that it keeps together with the pose the scan was taken at. Each match gives the motion since the scan before, and the node adds these motions up to a pose. When a match lies far enough from the keyframe, its scan becomes the new keyframe. The first scan becomes the first keyframe and gets no pose. A scan whose end-points do not go around the sensor never becomes a keyframe, see [A scan with half a turn missing](odometry-limits.md#a-scan-with-half-a-turn-missing).

This mode gives the motion of the sensor and not that of the robot. It does not read how the sensor is mounted. For a sensor mounted upside down, y and the heading therefore have the opposite sign.

### What the node listens to

`initial_pose_topic` is not a standing subscription. The node reads one message from it when `set_initial_pose` is called, and listens to nothing there otherwise. With `start_from_wheel_odometry` on, the node also listens to the transform tree.

### What the messages hold

The pose of the message on `lo_topic` is the displacement in metres and radians, in the frame of the sensor at the last scan that got a pose. Its covariance holds x, y and yaw, in rows and columns 0, 1 and 5 of the 6 by 6 matrix. The other entries are 0. The covariance is that of the latest match against the keyframe, turned to the axes of the displacement. It is not the covariance of the difference between two matches, although the displacement usually is such a difference. When a match has no covariance, the squares of the bounds stand on the diagonal, which are `xy_bound` squared for x and for y and `t_bound` squared for yaw. Zeros would read as certainty.

The velocity on `lo_topic` is the displacement divided by the time since the last scan that got a pose. It is given along the same axes of the sensor as the displacement. When that time is zero or negative, the velocity is 0 and the node warns. The covariance of the velocity is always 0, which means that the node does not give one.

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

### The map and the transform tree

The map subscription uses transient local durability at a depth of one, so a map that was latched before this node started still arrives. A second map replaces the first, and a correction that is already running finishes against the map it started with. A map that the node cannot use gives an error in the log, and the node keeps the map it had.

The node also listens to the transform tree.

### What the messages of a correction hold

The messages on `pose_estimate_topic` and `map_scan_topic` both carry the timestamp of the estimate. In the scan on `map_scan_topic`, a cell of which nothing is known stops a ray as a wall does, and a ray that meets nothing within `range_max` gets that range. This scan lies over the scan of the sensor ray for ray when a whole turn is a whole number of the angles between two rays. Otherwise a ray of it points up to half such an angle beside the ray of the sensor.

### `correct_once`

`correct_once` does not wait for a new estimate. When none has arrived yet, it says so and fails. It also fails while the node is stopped.

### The transforms of amelioration mode

```
global_frame_id <- estimate_frame_id <- correction_frame_id
```

These two frames exist only to carry the answer of this node, so no frame of your tree gains a second parent. The first one holds the estimate as it arrived. The second one holds the correction alone. The two together give the corrected pose of the robot.
