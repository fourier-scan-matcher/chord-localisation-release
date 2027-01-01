# CHORD: Coarse-to-fine Harmonic Optimisation of Range Data

![One drive of a truck in both modes of the node](doc/figures/two_modes.png)

*One drive of a truck through a hall, with a Pepperl+Fuchs R2000 UHD at 3600 rays per scan. On the left the node computes odometry from the scans alone, without a map. Over 83 m its pose stays within 8.5 cm of a reference. On the right the node corrects the pose that the localisation of the truck gives, against a map of the hall. Both results are measured with release 1.0.0, and [Experiments](doc/experiments.md) says how.*

`chord_localisation` is a ROS 2 package written in C++ that matches 2D lidar scans. It has one node with two modes, and both modes use the same matcher.

**Odometry mode** matches each scan against an earlier scan that it keeps, and reports how far the sensor moved. No map and no pose estimate are needed.

**Amelioration mode** matches a scan against an occupancy grid and reports where the robot was. This corrects a pose estimate that another node produced.

CHORD does not pair points of the scan with points of the reference. It compares the harmonics of the two scans, from the coarse shape to the detail, and solves for x, y and heading at the same time. [Background](doc/background.md) says how, and [How CHORD works](doc/chord.md) explains the method with one example.

The matcher is also a C++ library that you can use without the node. [Use the library from C++](doc/using-the-library.md) shows how.

The topics, the services, the frames and most of the settings have the names that they have in [`fsm_localisation`](https://github.com/fourier-scan-matcher/fsm-localisation). [Coming from fsm_localisation](doc/coming-from-fsm-localisation.md) lists what differs.

Read [Limits of odometry mode](doc/odometry-limits.md) and [The bounds of the estimate](doc/troubleshooting.md#the-bounds-of-the-estimate) before you run the node on a robot.

Table of contents
=================

* [Requirements](#requirements)
* [Installation](#installation)
* [Run](#run)
* [Input and output](#input-and-output)
* [Parameters](#parameters)
* [Troubleshooting](#troubleshooting)
* [Performance](#performance)
* [Licensing](#licensing)
* [Citation](#citation)
* [Further documentation](#further-documentation)

## Requirements

* ROS 2 Lyrical
* A compiler with C++20 support
* FFTW3 and Eigen3. Both are declared in the package manifest, so `rosdep` installs them.
* A 2D lidar. The sensor may have any field of view in both modes. In amelioration mode, a scan that covers less than a turn has to be centred on the heading of the sensor. [Sensors that do not see a whole turn](doc/non-panoramic.md) says how well a narrower sensor works.

Old versions of `tf2_ros` and Fast DDS can keep a node from ending as it should. Upgrade your ROS packages before you build. [A node that does not end](doc/troubleshooting.md#a-node-that-does-not-end) names the versions and gives the command.

## Installation

### With Docker

The image holds ROS 2 Lyrical, every dependency of this package and a built workspace, so the host needs only git and Docker with its Compose plugin. It holds no visualisation or simulation tools. These commands build it from a clone of this repository:

```bash
git clone https://github.com/fourier-scan-matcher/chord-localisation.git
cd chord-localisation
docker compose -f docker/docker-compose.yml build
```

The folders `docker/shared-input` and `docker/shared-output` on the host are mounted into the container. Use them to give the container a recording and to take one back.

### From source

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/fourier-scan-matcher/chord-localisation.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select chord_localisation
```

[Building](doc/building.md) describes the container in detail, and how to link the matcher from your own package.

## Run

### Launch

Two settings have to fit your sensor driver before the node receives a scan. They are `scan_topic`, which is `/base_scan` in the shipped files, and `scan_qos_reliability`, which is `reliable` there. [The settings that have to fit your sensor driver](doc/parameters.md#the-settings-that-have-to-fit-your-sensor-driver) shows how to check your driver and how to start the node with a copy of the shipped file. The node also uses the time of each ray in a scan. [The times in the scans of a driver](doc/troubleshooting.md#the-times-in-the-scans-of-a-driver) shows how to check that your driver gives the right ones.

Without arguments, the launch file starts odometry mode with the shipped file:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch chord_localisation chord_localisation.launch.xml
```

Amelioration mode needs its own parameter file and a name of its own:

```bash
ros2 launch chord_localisation chord_localisation.launch.xml \
  node_name:=chord_localisation_amelioration \
  params:=$(ros2 pkg prefix --share chord_localisation)/config/params_amelioration.yaml
```

With Docker, start the container and then launch into it:

```bash
docker compose -f docker/docker-compose.yml up -d
docker compose -f docker/docker-compose.yml exec --user chord_localisation \
  chord_localisation bash -lc \
  'ros2 launch chord_localisation chord_localisation.launch.xml'
```

Both `--user chord_localisation` and `bash -lc` are needed. If your robot uses another `ROS_DOMAIN_ID` than 0, add it to `exec`, for example `-e ROS_DOMAIN_ID=10`. [The container](doc/building.md#the-container) says why.

**`mode` has no default.** A node without a mode refuses to start and exits with code 1. In practice you set the mode by passing one of the two parameter files.

The launch file takes three arguments. `namespace` defaults to `/`, `node_name` defaults to `chord_localisation`, and `params` defaults to `config/params_odometry.yaml` of this package.

### Both modes at once

Two nodes can run side by side, one in each mode. Start the same launch file twice, in two terminals. The section [Launch](#launch) gives the command of each mode. Two nodes may not share a name, so the second one needs its `node_name`. Each node also needs its own parameter file, because the two files publish on different topics. [The two parameter files](doc/parameters.md#the-two-parameter-files) explains why, and why both nodes can run with the shipped files.

### Call

After the launch the node is in stand-by and matches nothing until it is told to. In odometry mode it logs `Will not process this scan` for every scan that arrives meanwhile. To start it:

```bash
ros2 service call /chord_localisation/start std_srvs/srv/Trigger
```

The service follows the name of the node. For the amelioration node of the section [Launch](#launch), it is `/chord_localisation_amelioration/start`.

## Input and output

The executable is `chord_localisation_interface_node` in both modes. It runs on a multi-threaded executor, so a service call is taken up while a scan is being matched. `start` answers at once. The other services wait for the match that is running before they do their work.

Every service is node relative, so it follows the node's name. The names below assume the default name `chord_localisation`. All services take `std_srvs/srv/Trigger` and return a success flag and a message.

[Input and output in detail](doc/input-and-output.md) says how each mode works and what its messages, services and transforms hold.

### Odometry mode

The node matches each scan against the keyframe, which is a scan that it keeps, and adds the motions up to a pose. This mode gives the motion of the sensor and not that of the robot.

| Direction | Topic | Type | What |
| --- | --- | --- | --- |
| in | `scan_topic` | `sensor_msgs/msg/LaserScan` | The scans are read here. The sensor may have any field of view. The narrower it is, the less a scan fixes the pose, see [Sensors that do not see a whole turn](doc/non-panoramic.md). The field of view is that of the rays in the message. Let the driver or a filter cut hidden rays off, and not send them without a range. Otherwise the odometry may never start, see [Hidden rays](doc/non-panoramic.md#hidden-rays). |
| in | `initial_pose_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | This topic is optional. It sets the accumulated pose to something other than the origin. The node reads one message from it when `set_initial_pose` is called, and listens to nothing there otherwise. |
| out | `pose_estimate_topic` | `geometry_msgs/msg/PoseStamped` | The pose accumulated from every match so far, relative to `global_frame_id`. |
| out | `path_estimate_topic` | `nav_msgs/msg/Path` | The whole estimated trajectory, relative to `global_frame_id`. |
| out | `lo_topic` | `nav_msgs/msg/Odometry` | The displacement since the last scan that got a pose, with a covariance, and the velocity. Its `child_frame_id` is the frame that the scan names. |
| out | transform | `lo_frame_id <- base_frame_id` | The displacement since the last scan that got a pose. It does not hold the accumulated pose. By default `base_frame_id` is a frame of the node's own. |

Every message carries the timestamp of the scan that produced it. A replay of a recording therefore gives the same stamps every time. A scan that gets no pose publishes nothing, and [Why a scan gets no pose](doc/troubleshooting.md#why-a-scan-gets-no-pose) lists the reasons.

| Service | What |
| --- | --- |
| `chord_localisation/start` | The node starts to match. After a `stop`, it also forgets the previous motion. |
| `chord_localisation/stop` | The node stops matching and stays alive. The call waits for the match that is running, and nothing is published after it has answered. |
| `chord_localisation/clear_estimated_trajectory` | The node empties the path and returns the accumulated pose to the origin. |
| `chord_localisation/set_initial_pose` | The node waits for one message on `initial_pose_topic`, takes the accumulated pose from it, and returns. It waits for as long as it takes. Only one call waits at a time. A second call fails at once and says that a call is already waiting. |

### Amelioration mode

An estimate arrives, and the node reports where the robot was. An estimate triggers a correction. A scan on its own triggers nothing. The node holds the newest scan until an estimate asks for it.

**A transform is required.** The node looks up `robot_frame_id`, which is `base_footprint` by default, against the frame that the scan names. Without that transform in the tree, every correction is refused.

The wheel odometry in the transform tree is optional. With it, the node corrects the scan for the motion of the sensor during the scan, and carries the corrected pose from the stamp of the scan to that of the estimate, see [The motion of the sensor](doc/input-and-output.md#the-motion-of-the-sensor).

| Direction | Topic | Type | What |
| --- | --- | --- | --- |
| in | `scan_topic` | `sensor_msgs/msg/LaserScan` | The scans are read here, of a whole turn or less and centred on the heading of the sensor. |
| in | `map_topic` | `nav_msgs/msg/OccupancyGrid` | The map to match against. A map that was latched before this node started still arrives. A second map replaces the first. |
| in | `pose_estimate_input_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | The estimates to correct. Each one that arrives triggers a correction. |
| out | `pose_estimate_topic` | `geometry_msgs/msg/PoseWithCovarianceStamped` | The corrected pose of the robot in `global_frame_id`. `covariance_source` says which covariance it carries. |
| out | `map_scan_topic` | `sensor_msgs/msg/LaserScan` | This topic is optional. It carries the scan that the sensor would see from the corrected pose, cast from the map along the rays of the scan. Leave the setting empty to publish nothing. |
| out | transform | `global_frame_id <- estimate_frame_id <- correction_frame_id` | The first frame holds the estimate as it arrived. The second one holds the correction alone. The two together give the corrected pose of the robot. |

Both messages carry the timestamp of the estimate.

| Service | What |
| --- | --- |
| `chord_localisation/start` | The node starts to correct. |
| `chord_localisation/stop` | The node stops correcting and stays alive. The call waits for the correction that is running, and nothing is published after it has answered. |
| `chord_localisation/correct_once` | The node corrects the estimate that it already holds, once, and returns the outcome in its message. It does not wait for a new estimate. |

## Parameters

There are two files under `config/`, one for each mode. They are `params_odometry.yaml` and `params_amelioration.yaml`, and both explain every setting that they hold. A node reads only the settings of its own mode.

The defaults in the tables are those of the code, which hold when no file sets the parameter. `params_amelioration.yaml` sets `mode` and otherwise holds these defaults. Its topics and frames are those that the node name `chord_localisation_amelioration` gives. `params_odometry.yaml` sets `mode`, and it differs from the defaults in four other settings:

| Parameter | Default in the code | In `params_odometry.yaml` |
| --- | --- | --- |
| `initial_pose_topic` | `<node name>/initial_pose` | `/amcl_pose` |
| `keyframe_distance` | 0.0 | 0.50 |
| `keyframe_angle` | 0.0 | 0.0873, which is 5 degrees |
| `start_from_previous_motion` | `false` | `true` |

The node reads its settings once, at its start, and they are read-only after that. A later `ros2 param set` is refused. When a setting has a value that the node cannot use, the node names the setting and the value in the log and exits with code 1. A setting whose default has a decimal point needs a value with one, so `max_speed: 0.0` works and `max_speed: 0` stops the node (measured). `ros2 param describe` prints a short description of every parameter.

[Parameters in detail](doc/parameters.md) gives the reasons behind several settings and the measurements that support them.

### Shared by both modes

| Parameter | Description | Default |
| --- | --- | --- |
| `mode` | `odometry` or `amelioration`. The node refuses to start without it. | none |
| `scan_topic` | Where the scans are read. | `/base_scan` |
| `pose_estimate_topic` | Where the answer of the node is published. The message type differs by mode. | `<node name>/pose_estimate` |
| `global_frame_id` | The frame of the published poses. In amelioration mode it is also the frame of the map. | `map` |
| `base_frame_id` | The child of the transform that odometry mode publishes in `lo_frame_id`. By default it is a frame of the node's own and not that of the sensor, see [The transform of odometry mode](doc/input-and-output.md#the-transform-of-odometry-mode). Amelioration mode does not use this setting. | `<node name>/sensor` |
| `size_scan` | The number of rays that the matcher works with, counted around a full circle. With 0 the node keeps the sensor's own spacing, so a sensor with a ray every 0.25 degrees is matched at 1440 rays. A lower number makes a match faster and coarser. | 0 |
| `corrects_sweep` | Corrects each scan for the motion of the sensor while the scanner took it. The published pose is then the one at the stamp of the scan in odometry mode, and at the stamp of the estimate in amelioration mode. The driver has to give the right stamp and the right `time_increment` for this. [`corrects_sweep`](doc/parameters.md#corrects_sweep) says what wrong ones do and when to switch the correction off. | `true` |
| `xy_bound` | How far a match may move the pose away from the pose that it starts at, along x and along y, in metres. With 0.2, a match that starts at x = 1.0 m ends at an x from 0.8 to 1.2 m. | 0.2 |
| `t_bound` | How far a match may turn the pose away from the heading that it starts at, in radians. 0.786 is about 45 degrees. | 0.786 |
| `range_noise` | The noise of one range of the sensor, in metres, as a standard deviation. It is optional, and 0.0 means that it is not given. A value above 0.0 switches on a check of every result, the acceptance test, see [`range_noise`](doc/parameters.md#range_noise). | 0.0 |
| `max_recoveries` | The most times that a match starts again after a failed acceptance test. Without `range_noise` it has no effect. | 10 |
| `rng_seed` | The seed of the random poses from which a match starts again. 0 draws the seed from hardware entropy. Without `range_noise` it has no effect. | 0 |
| `scan_qos_reliability` | `reliable` or `best_effort`. Any other value is refused at start. Sensor drivers commonly publish `best_effort`, and a `reliable` subscription receives nothing from them. | `reliable` |
| `scan_qos_depth` | The depth of the queue of the subscription to the scans. A negative value is refused at start. | 1 |
| `odom_frame_id` | The frame of the wheel odometry. Odometry mode reads it only with `start_from_wheel_odometry`, and amelioration mode only with `corrects_sweep`. | `odom` |
| `tf_lookup_timeout` | The longest wait for a transform, in seconds. In amelioration mode it limits the wait for the place of the sensor on the robot, and for each lookup of the wheel odometry. In odometry mode it is read only with `start_from_wheel_odometry`. | 0.1 |

Write frame ids without a leading slash, because tf2 rejects one.

`size_scan` is the setting to lower when a match takes too long. Any value but 0 lays every scan out at that many rays. The least value is 130 with the default `schedule`. [`size_scan`](doc/parameters.md#size_scan) gives the detail.

### Odometry mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `initial_pose_topic` | Where an initial pose may be given, for the service `set_initial_pose`. | `<node name>/initial_pose` |
| `path_estimate_topic` | Where the whole trajectory is published. | `<node name>/path_estimate` |
| `lo_topic` | Where the displacement since the last scan that got a pose is published. | `<node name>/lo` |
| `lo_frame_id` | The parent frame of the motion between the last two scans, in the messages on `lo_topic` and in the transform that the node publishes. | `lo` |
| `keyframe_distance` | How far from the keyframe a match has to lie, in metres, for its scan to become the new keyframe. With 0.0 every scan that can be the keyframe becomes it, whatever `keyframe_angle` is. `keyframe_replacement_share` says which scan can be it. | 0.0 |
| `keyframe_angle` | How far a match has to be turned from the keyframe, in radians, for its scan to become the new keyframe. With 0.0 every scan that can be the keyframe becomes it, whatever `keyframe_distance` is. | 0.0 |
| `keyframe_overlap` | The share of the rays with a range, from 0 to 1, that have to meet walls of the keyframe in a match. A scan with a lower share that can be the keyframe becomes it, also when it is nearer than `keyframe_distance` and `keyframe_angle` say. A value outside of 0 to 1 is refused at start. 0 switches this rule off. | 0.0 |
| `keyframe_seen_share` | The share of the rays of the sensor, from 0 to 1, that need a range in the first keyframe. It keeps the scan of a covered sensor from being the first keyframe. A scan with ranges on all sides of the sensor can be the first one with a lower share. A sensor that starts in an open place gives no odometry until a scan sees enough. While the node waits for that scan, it publishes nothing and logs a warning at most every 10 s. A lower value lets a sensor start there. A value outside of 0 to 1 is refused at start. 0 switches this rule off. | 0.5 |
| `keyframe_replacement_share` | How many ranges a scan needs to replace the keyframe, as a share from 0 to 1 of the number of ranges that the keyframe has. It keeps the scan of a covered sensor from becoming the keyframe. That scan still gets its pose, and the old keyframe stays. When a sensor suddenly loses about half of its ranges and does not get them back, the old keyframe stays for good, and the path is lost when the robot leaves what that keyframe saw. A higher value makes this more likely. [A scan that cannot become the keyframe](doc/odometry-limits.md#a-scan-that-cannot-become-the-keyframe) says how to see it and what helps. A value outside of 0 to 1 is refused at start. 0 switches this rule off. | 0.518 |
| `start_from_previous_motion` | Starts each match where the sensor would be if it had kept its last speed and turning rate since the last scan that got a pose. While no previous motion is known, a match starts at the last pose. When it is off, each match starts at the pose of the keyframe, unless `start_from_wheel_odometry` is on. | `false` |
| `start_from_wheel_odometry` | Starts each match from the motion of the wheel odometry since the last scan that got a pose. The node reads it from the transform tree, as the place of the scan's frame in `odom_frame_id` at the stamp of each scan. A scan that the tree cannot place starts as `start_from_previous_motion` says, and so does the scan after it. While the tree holds no route between the two frames, a scan does not wait. | `false` |
| `max_speed` | The fastest that the sensor can move, in metres per second. A match that moves it faster since the last scan that got a pose is refused. A scan whose stamp is not later than that of the last one is not checked. 0.0 sets no limit. | 0.0 |
| `max_turn_rate` | The fastest that the sensor can turn, in radians per second. A faster match is refused as with `max_speed`. 0.0 sets no limit. | 0.0 |
| `jump_edges` | `unseen` or `walls`. What the matcher makes of an edge of the keyframe that runs from a near wall to a far wall behind it, such as at the corner of a pillar. `unseen` takes the edge for a place that the keyframe did not see, and `walls` takes it for a wall. `unseen` gave the lower error, see [An earlier scan](doc/chord.md#an-earlier-scan). | `unseen` |

The shipped file needs a start from the previous motion or from the wheel odometry, because its keyframe can lie further away than `xy_bound`. If you switch both off, set `keyframe_distance` to half of `xy_bound` at most. [The start of a match and the keyframes](doc/parameters.md#the-start-of-a-match-and-the-keyframes) gives the reason.

### Amelioration mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `map_topic` | The map to match against. | `/map` |
| `pose_estimate_input_topic` | The estimates to correct. | `/amcl_pose` |
| `map_scan_topic` | Where the node publishes the scan that the sensor would take at the corrected pose if the map were the world. Shown together with the real scan, it lets you see how well the corrected pose fits. An empty name publishes nothing. | `<node name>/map_scan` |
| `occupancy_threshold` | From which value a cell of the map counts as a wall, on the scale of 0 to 100 of an occupancy grid. With 65, a cell of 70 is a wall and a cell of 50 is free. | 65 |
| `map_noise` | How far the walls of the map are off, in metres, as a standard deviation. Only the acceptance test that `range_noise` switches on uses it. | 0.0 |
| `covariance_source` | `estimate` copies the covariance of the incoming estimate. `match` publishes the covariance of the match. | `estimate` |
| `robot_frame_id` | The frame of the robot, which is what an incoming estimate places. | `base_footprint` |
| `estimate_frame_id` | The frame that receives the estimate as it arrived. | `<node name>/estimate` |
| `correction_frame_id` | The frame that receives the correction alone. | `<node name>/corrected` |

With `covariance_source: match`, the covariance takes the map as right, so it does not cover the errors of the map. [`covariance_source`](doc/parameters.md#covariance_source) gives the detail.

### Settings of the CHORD estimate

These settings belong to the matching method. Both modes read them. You should not need to change them, and the node works without a change to any of them. They stand last in the shipped files, which explain each one. [Settings of the CHORD estimate](doc/parameters.md#settings-of-the-chord-estimate) lists them with their defaults, and [The settings](doc/chord_maintenance.md#the-settings) gives the trial and the reason for each default.

## Troubleshooting

| What you see | What to check |
| --- | --- |
| No scan ever arrives, in either mode | `scan_topic`, and `scan_qos_reliability` against what the sensor driver publishes |
| `Will not process this scan` in the log | the node is in stand-by until you call `start` |
| A correction is refused because the node holds no map, or no scan | `map_topic` and `scan_topic`, and `scan_qos_reliability` |
| A correction is refused because the scan is not centred on the heading of the sensor | `angle_min` and `angle_increment` of the scan |
| A correction is refused because the estimate names another frame | the frame of the estimate against `global_frame_id` |
| A correction is refused because the place of the sensor on the robot cannot be read | the transform between `robot_frame_id` and the frame of the scan |
| The log says that the published pose lies on the bound | the pose, which may be wrong. The start of the match can lie further from the true pose than `xy_bound` or `t_bound` |
| The path of odometry mode goes wrong among tree trunks | the number of rays of your scanner. With 720 rays to a turn or fewer this is a known fault, see [A path that goes wrong among trunks](doc/troubleshooting.md#a-path-that-goes-wrong-among-trunks) |
| The pose lies behind the sensor while it drives, or the node warns that a scan takes too long by its `time_increment` | the stamp and the `time_increment` of the scans, see [The times in the scans of a driver](doc/troubleshooting.md#the-times-in-the-scans-of-a-driver) |

A refused correction publishes no pose. The reason is a sentence. `correct_once` returns it as its message. For an estimate that arrived on the topic, the node logs it as a warning, at most every ten seconds. [Troubleshooting](doc/troubleshooting.md) lists every reason for a refused correction and for a scan without a pose. It also says how far you can rely on the warning about the bounds.

Odometry mode can lose its way without a warning. The shipped file was run on 120 simulated drives of a sensor that sees a whole turn. At a range noise of 0.01, 0.03 and 0.10 m, 1, 10 and 20 of them ended more than 1 m from the truth (measured). [Limits of odometry mode](doc/odometry-limits.md) says when this happens and what each start of a match can and cannot do.

## Performance

These figures come from release 1.0.0, on simulated scans with a range noise of 0.03 m. The median position error of a match is 2.4 mm against a right map and 4.4 mm against an earlier scan. Against a map whose corners are off by a noise of 0.05 m it is 24.8 mm. One match takes about 0.3 ms on one core of an i7-13700H (all measured). [Performance](doc/performance.md) compares these figures with two earlier methods, and [How accurate it is](doc/chord.md#how-accurate-it-is) gives the other noise levels. [Experiments](doc/experiments.md) shows the paths of both modes on simulated drives of up to 1 km and on recordings of two trucks.

On 12 fresh simulated drives with a range noise of 0.03 m, the sensor moved for 20 ms during each scan. The median error of odometry mode over 20 m of path was 2.4 cm there, and 4.4 cm with release 1.0.0. When each scan was taken at one instant it was 2.4 cm with both versions (all measured). [This version against release 1.0.0](doc/experiments.md#this-version-against-release-100) has the whole comparison. It also says where this version is worse, which is among tree trunks with 720 rays to a turn, and by a small margin on the recordings of one of the two trucks.

## Licensing

This package is MIT. See [LICENSE](LICENSE). A binary built from these sources carries GPL terms through FFTW if you redistribute it. The test data is derived from public datasets under the Creative Commons Attribution 1.0 licence. [Licensing](doc/licensing.md) gives the full reading.

## Citation

There is no paper about CHORD. To cite this software, use [CITATION.cff](CITATION.cff). [Earlier work](doc/chord.md#earlier-work) names the papers of the two methods before it.

## Further documentation

* [Background](doc/background.md) says in short how CHORD matches scans without pairing their points.
* [How CHORD works](doc/chord.md) explains the method to a new reader, with one example, and names the earlier work.
* [Building](doc/building.md) describes the container in detail, and how to use this package as a dependency of your own package.
* [Use the library from C++](doc/using-the-library.md) shows a program that matches a scan without the node.
* [Input and output in detail](doc/input-and-output.md) says how each mode works and what its messages, services and transforms hold.
* [Parameters in detail](doc/parameters.md) gives the reasons behind several settings and the measurements that support them, and lists the settings of the CHORD estimate.
* [Troubleshooting](doc/troubleshooting.md) lists every reason for a refused correction and for a scan without a pose, describes three faults that give no warning, and says what the warning about the bounds is worth.
* [Limits of odometry mode](doc/odometry-limits.md) says when the odometry loses its way, with the simulated drives.
* [Sensors that do not see a whole turn](doc/non-panoramic.md) says how well a narrower sensor works, what limits it and which settings matter.
* [Performance](doc/performance.md) compares CHORD with two earlier methods on simulated scans, and gives the time of a scan on recordings of two trucks.
* [Experiments](doc/experiments.md) shows the paths of both modes on simulated drives of up to 1 km and on recordings of two trucks, and compares this version with release 1.0.0.
* [Licensing](doc/licensing.md) gives the licence of the sources, the obligations of a redistributed binary and the terms of the test data.
* [Coming from fsm_localisation](doc/coming-from-fsm-localisation.md) lists what a user of `fsm_localisation` has to change.
* [Maintaining CHORD](doc/chord_maintenance.md) gives the reasons and the numbers behind the code, for people who change it.
