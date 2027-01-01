# Coming from fsm_localisation

This page compares the package with version 1.1.0 of `fsm_localisation`. Version 1.0.0 lacks the keyframes, both starts from a motion, `odom_frame_id` and the speed limits, and always matches a scan against the one before it. Its odometry mode also publishes its transform for `base_laser_link` by default, and names that frame in the messages on `lo_topic`. Here the transform is for a frame of the node's own, and the messages name the frame of the scan. What this page says about these settings holds for 1.1.0 only.

## Swap the node

The node of this package takes the place of the node of [`fsm_localisation`](https://github.com/fourier-scan-matcher/fsm-localisation). The topics, the message types, the services, the transforms and the launch arguments are the same, with `chord_localisation` in every name where the other package has `fsm_localisation`. To swap one node for the other, use the parameter files of this package and carry your own topics and frames over.

Do not pass a parameter file of `fsm_localisation` to this node. The node starts with it and ignores the settings that it does not know, without a message (measured). The shipped odometry file of `fsm_localisation` leaves the keyframes and both starts from a motion off. A sensor that moves more than `xy_bound` from scan to scan then gets wrong steps, see [The bounds of the estimate](troubleshooting.md#the-bounds-of-the-estimate).

Unlike `fsm_localisation`, the package does not use CGAL.

## Parameters that only one package has

These parameters belong to the matcher of `fsm_localisation` and do not exist here: `min_magnification_size`, `max_magnification_size`, `num_iterations`, `max_counter`, `ray_search`, `enforce_early_gearup`, `enforce_translation_bound`, `recover_on_failed_sift` and `map_scan_method`.

These parameters exist only here: `corrects_sweep`, `range_noise`, `map_noise`, `covariance_source`, `jump_edges`, `keyframe_overlap`, `keyframe_seen_share`, `keyframe_replacement_share`, and those of the section [Settings of the CHORD estimate](parameters.md#settings-of-the-chord-estimate).

## The same name, another behaviour

The parameters, the inputs and the outputs of the table have the same name in both packages, but they do not behave the same:

| What | In `fsm_localisation` | Here |
| --- | --- | --- |
| Covariance on `lo_topic` | It is all zeros. | It is the covariance of the match, or the squares of the bounds when the match has none. |
| Covariance of a corrected pose | It is always that of the incoming estimate. | `covariance_source` chooses. The default is that of the incoming estimate. |
| Time at which a published pose holds | It is about the middle of the scan. | It is the stamp of the scan, unless `corrects_sweep` is off. The pose therefore holds half a turn of the scanner earlier. At 1 m/s and 10 scans per second it lies 0.05 m further back (derived). In amelioration mode it is the stamp of the estimate, when the wheel odometry is in the transform tree. |
| `odom_frame_id` | Only odometry mode reads it, with `start_from_wheel_odometry`. | Amelioration mode reads it too, with `corrects_sweep`. |
| `xy_bound` and `t_bound` | They bound the random poses from which a match recovers. | They bound every result around the start of its match, and the node warns of a result on a bound. The default of `t_bound` is 0.786 and not pi/4. |
| `max_recoveries` | A correction that uses up its recoveries is refused. | Restarts happen only with `range_noise`. The best result is published when all of them fail, with a warning. |
| `rng_seed` | It seeds one generator for each thread. | It seeds one generator for the node, which is used only with `range_noise`. |
| `size_scan` above 0 | A scan with fewer rays is refused. | A scan with fewer rays is laid out at that number, with the rest missing. A value below 130 or above 300000 is refused at start. |
| Missing ranges | They are filled in from the ranges beside them. | They take no part in the match, apart from the bridges of the early stages. |
| Ranges outside `range_min` to `range_max` | They are not checked against these two limits. | They count as missing. |
| A narrower scan in odometry mode | Its rays are spread over a whole turn. | Each ray keeps its own angle, and the rest is missing. |
| Unknown cells of the map | They stop a ray as a wall does. | A ray that meets one takes no part in the match. |
| `stop` | It answers at once, and the result of a running match can still follow. | It waits for the running match, and nothing follows. |
| Shipped odometry file | Every scan is a keyframe, and a match starts at the keyframe. | A keyframe comes every 0.50 m or 5 degrees, and a match starts from the previous motion. |
