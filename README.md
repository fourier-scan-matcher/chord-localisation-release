# CHORD: Coarse-to-fine Harmonic Optimisation of Range Data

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
* A 2D lidar. Odometry mode expects a sensor whose field of view is 360 degrees. Amelioration mode also reads a sensor that covers less, when the scan is centred on the heading of the sensor. [A sensor that does not see a whole turn](doc/odometry-limits.md#a-sensor-that-does-not-see-a-whole-turn) gives the detail.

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

Two nodes can run side by side, one in each mode. Start the same launch file twice, in two terminals. The section [Launch](#launch) gives the command of each mode. If you made a copy of the odometry file for your sensor driver, add `params:=$HOME/params_odometry.yaml` to the command of the odometry node.

Both nodes can run with the shipped files. The odometry node publishes its transform for a frame of its own, `chord_localisation/sensor`, so the sensor keeps its place on the robot in your transform tree. In a simulated room with the two shipped files, every correction was made while the odometry ran (measured).

Two nodes may not share a name, so the second one needs its `node_name`. Each node also needs its own parameter file, because the two files publish on different topics. [The two parameter files](doc/parameters.md#the-two-parameter-files) explains why.

### Call

After the launch the node is in stand-by and matches nothing until it is told to. In odometry mode it logs `Will not process this scan` for every scan that arrives meanwhile. To start it:

```bash
ros2 service call /chord_localisation/start std_srvs/srv/Trigger
```

The amelioration node of the commands above has another name, so its service has another name too:

```bash
ros2 service call /chord_localisation_amelioration/start std_srvs/srv/Trigger
```

## Input and output

The executable is `chord_localisation_interface_node` in both modes. It runs on a multi-threaded executor, so a service call is taken up while a scan is being matched. `start` answers at once. The other services wait for the match that is running before they do their work.

Every service is node relative, so it follows the node's name. The names below assume the default name `chord_localisation`. All services take `std_srvs/srv/Trigger` and return a success flag and a message.

[Input and output in detail](doc/input-and-output.md) says how each mode works and what its messages, services and transforms hold.

### Odometry mode

The node matches each scan against the keyframe, which is a scan that it keeps, and adds the motions up to a pose. This mode gives the motion of the sensor and not that of the robot.

| Direction | Topic | Type | What |
| --- | --- | --- | --- |
| in | `scan_topic` | `sensor_msgs/msg/LaserScan` | The scans are read here. The mode expects a sensor that sees a whole turn. It does not refuse a narrower one, see [Limits of odometry mode](doc/odometry-limits.md#a-sensor-that-does-not-see-a-whole-turn). |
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

The node reads its settings once, at its start, and they are read-only after that. A later `ros2 param set` is refused. When a setting has a value that the node cannot use, the node names the setting and the value in the log and exits with code 1. `ros2 param describe` prints a short description of every parameter.

[Parameters in detail](doc/parameters.md) gives the reasons behind several settings and the measurements that support them.

### Shared by both modes

| Parameter | Description | Default |
| --- | --- | --- |
| `mode` | `odometry` or `amelioration`. The node refuses to start without it. | none |
| `scan_topic` | Where the scans are read. | `/base_scan` |
| `pose_estimate_topic` | Where the answer of the node is published. The message type differs by mode. | `<node name>/pose_estimate` |
| `global_frame_id` | The frame of the published poses. In amelioration mode it is also the frame of the map. | `map` |
| `base_frame_id` | The child of the transform that odometry mode publishes in `lo_frame_id`, see [The transform of odometry mode](doc/input-and-output.md#the-transform-of-odometry-mode). It names nothing else. By default it is a frame of the node's own and not that of the sensor. Both modes read the frame of the sensor from the scan. Amelioration mode does not use this setting. | `<node name>/sensor` |
| `size_scan` | The number of rays that a scan is matched at. With 0 it is the number that a whole turn has at the scan's own angle between two rays. | 0 |
| `xy_bound` | The bound of the estimate around its start, along x and along y, in metres. | 0.2 |
| `t_bound` | The bound of the estimate around its start in heading, in radians. | 0.786 |
| `range_noise` | The standard deviation of the noise of a range, in metres. It is optional, and 0 means that it is not given. A value above 0 switches on the acceptance test, see [`range_noise`](doc/parameters.md#range_noise). | 0.0 |
| `max_recoveries` | The most times that a match starts again after a failed acceptance test. Without `range_noise` it has no effect. | 10 |
| `rng_seed` | The seed of the poses from which a match starts again. 0 draws the seed from hardware entropy. | 0 |
| `scan_qos_reliability` | `reliable` or `best_effort`. Any other value is refused at start. Sensor drivers commonly publish `best_effort`, and a `reliable` subscription receives nothing from them. | `reliable` |
| `scan_qos_depth` | The depth of the queue of the subscription to the scans. A negative value is refused at start. | 1 |
| `tf_lookup_timeout` | The longest wait for a transform, in seconds. In amelioration mode it is the wait for the place of the sensor on the robot. In odometry mode it is read only with `start_from_wheel_odometry`. | 0.1 |

Write frame ids without a leading slash, because tf2 rejects one.

`size_scan` is the setting to lower when a match takes too long. Any value but 0 lays every scan out at that many rays. The least value is 130 with the default `schedule`. [`size_scan`](doc/parameters.md#size_scan) gives the detail.

### Odometry mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `initial_pose_topic` | Where an initial pose may be given, for the service `set_initial_pose`. | `<node name>/initial_pose` |
| `path_estimate_topic` | Where the whole trajectory is published. | `<node name>/path_estimate` |
| `lo_topic` | Where the displacement since the last scan that got a pose is published. | `<node name>/lo` |
| `lo_frame_id` | The odometry frame. | `lo` |
| `jump_edges` | `unseen` or `walls`. What a match makes of the edges at which the keyframe jumps from a near wall to a far one. `unseen` takes them for places that the keyframe did not see, and `walls` takes them for walls. | `unseen` |
| `keyframe_distance` | How far from the keyframe a match has to lie, in metres, for its scan to become the new keyframe. With 0 every scan becomes the keyframe, whatever `keyframe_angle` is. | 0.0 |
| `keyframe_angle` | How far a match has to be turned from the keyframe, in radians, for its scan to become the new keyframe. With 0 every scan becomes the keyframe, whatever `keyframe_distance` is. | 0.0 |
| `start_from_previous_motion` | Starts each match where the sensor would be if it had kept its last speed and turning rate since the last scan that got a pose. While no previous motion is known, a match starts at the last pose. When it is off, each match starts at the pose of the keyframe, unless `start_from_wheel_odometry` is on. | `false` |
| `start_from_wheel_odometry` | Starts each match from the motion of the wheel odometry since the last scan that got a pose. The node reads it from the transform tree, as the place of the scan's frame in `odom_frame_id` at the stamp of each scan. A scan that the tree cannot place starts as `start_from_previous_motion` says, and so does the scan after it. While the tree holds no route between the two frames, a scan does not wait. | `false` |
| `odom_frame_id` | The frame of the wheel odometry. It is read only with `start_from_wheel_odometry`. | `odom` |
| `max_speed` | The fastest that the sensor can move, in metres per second. A match that moves it faster since the last scan that got a pose is refused. A scan whose stamp is not later than that of the last one is not checked. 0 sets no limit. | 0.0 |
| `max_turn_rate` | The fastest that the sensor can turn, in radians per second. A faster match is refused as with `max_speed`. 0 sets no limit. | 0.0 |

The shipped file needs a start from the previous motion or from the wheel odometry, because its keyframe can lie further away than `xy_bound`. If you switch both off, set `keyframe_distance` to half of `xy_bound` at most. [The start of a match and the keyframes](doc/parameters.md#the-start-of-a-match-and-the-keyframes) gives the reason.

### Amelioration mode only

| Parameter | Description | Default |
| --- | --- | --- |
| `map_topic` | The map to match against. | `/map` |
| `pose_estimate_input_topic` | The estimates to correct. | `/amcl_pose` |
| `map_scan_topic` | Where the scan cast from the map is published. An empty name publishes nothing. | `<node name>/map_scan` |
| `occupancy_threshold` | A cell at or above this value is blocked, on the scale of 0 to 100 of an occupancy grid. | 65 |
| `map_noise` | The standard deviation of the error of the map, in metres. Only the acceptance test that `range_noise` switches on uses it. | 0.0 |
| `covariance_source` | `estimate` copies the covariance of the incoming estimate. `match` publishes the covariance of the match. | `estimate` |
| `robot_frame_id` | The frame of the robot, which is what an incoming estimate places. | `base_footprint` |
| `estimate_frame_id` | The frame that receives the estimate as it arrived. | `<node name>/estimate` |
| `correction_frame_id` | The frame that receives the correction alone. | `<node name>/corrected` |

With `covariance_source: match`, the covariance takes the map as right, so it does not cover the errors of the map. [`covariance_source`](doc/parameters.md#covariance_source) gives the detail.

### Settings of the CHORD estimate

These settings belong to the matching method, and both modes read them. The defaults are those of the library, and both shipped files hold the same values. The node works without a change to any of them. [The settings](doc/chord_maintenance.md#the-settings) gives the reason for each default.

| Parameter | Description | Default |
| --- | --- | --- |
| `schedule` | The highest harmonic that each stage of a match compares, in order. The highest one of all sets the least number of rays. | [8, 12, 16, 24, 32, 48, 64] |
| `steps_per_stage` | The most steps that one stage takes. | 6 |
| `damping_start` | The damping of the steps at the start of a stage. | 0.001 |
| `damping_up` | The factor on the damping after a rejected step. | 100.0 |
| `damping_down` | The divisor of the damping after a kept step. | 5.0 |
| `damping_tries` | How often one step is solved before the stage ends. | 2 |
| `ridge` | What is added to the diagonal of the linear system of a step. | 1e-12 |
| `step_epsilon_xy` | A stage ends at a step that is shorter than this, in metres, and also turns by less than `step_epsilon_heading`. | 0.001 |
| `step_epsilon_heading` | The turn of such a step, in radians. | 0.0001 |
| `limit_deviations` | The limit on the difference between a measured range and the range cast from the reference, in robust deviations of these differences. A larger difference is cut to the limit. | 4.0 |
| `far_rays_below_harmonic` | A ray beyond the limit still steers the steps in the stages whose highest harmonic is below this one. | 16 |
| `widest_bridge` | The widest angle between two measured rays, in radians, across which the missing rays count as rays to a straight wall. | 0.09 |
| `bridges_below_harmonic` | The bridges hold in the stages whose highest harmonic is below this one. | 32 |
| `last_stage_steps` | The most steps of the last stage, which compares the ranges themselves. | 10 |
| `last_stage_tries` | How often one step of the last stage is solved before that stage ends. | 4 |
| `last_stage_tolerance` | The last stage ends at a step shorter than this share of one deviation of the estimate. | 0.1 |
| `acceptance_deviations` | The limit of the acceptance test, in deviations of the noise. | 4.0 |
| `acceptance_offset` | What is added to the limit of the acceptance test, in metres. | 0.001 |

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

A refused correction publishes no pose. The reason is a sentence. `correct_once` returns it as its message. For an estimate that arrived on the topic, the node logs it as a warning, at most every ten seconds. [Troubleshooting](doc/troubleshooting.md) lists every reason for a refused correction and for a scan without a pose. It also says how far you can rely on the warning about the bounds.

Odometry mode can lose its way without a warning. The shipped file was run on 216 simulated drives. At a range noise of 0.01, 0.03 and 0.10 m, 1, 9 and 16 of them ended more than 1 m from the truth (measured). [Limits of odometry mode](doc/odometry-limits.md) says when this happens and what each start of a match can and cannot do.

## Performance

These figures come from simulated scans with a range noise of 0.03 m. The median position error of a match is 2.4 mm against a right map and 4.4 mm against an earlier scan. Against a map whose corners are off by a noise of 0.05 m it is 24.8 mm. One match takes about 0.3 ms on one core of an i7-13700H (all measured). [Performance](doc/performance.md) compares these figures with two earlier methods, and [How accurate it is](doc/chord.md#how-accurate-it-is) gives the other noise levels. No figure in this repository comes from a real robot.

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
* [Parameters in detail](doc/parameters.md) gives the reasons behind several settings and the measurements that support them.
* [Troubleshooting](doc/troubleshooting.md) lists every reason for a refused correction and for a scan without a pose, and says what the warning about the bounds is worth.
* [Limits of odometry mode](doc/odometry-limits.md) says when the odometry loses its way, with the simulated drives.
* [Performance](doc/performance.md) compares CHORD with two earlier methods on simulated scans.
* [Licensing](doc/licensing.md) gives the licence of the sources, the obligations of a redistributed binary and the terms of the test data.
* [Coming from fsm_localisation](doc/coming-from-fsm-localisation.md) lists what a user of `fsm_localisation` has to change.
* [Maintaining CHORD](doc/chord_maintenance.md) gives the reasons and the numbers behind the code, for people who change it.
