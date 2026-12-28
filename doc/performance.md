# Performance

This page compares CHORD with two earlier methods on simulated scans, and gives the time of a match.

## Results in simulation

The table compares CHORD with two earlier methods, [FSM](https://doi.org/10.1109/IROS47612.2022.9981228) and [X1SMSM](https://doi.org/10.1016/j.array.2023.100288), on the same simulated scans. Each cell gives the median position error, and the share of the matches that end more than 0.1 m or 0.1 rad from the true pose. Each row holds about 10000 matches in the rooms of five public datasets, with 360 rays and a range noise of 0.03 m. The initial estimate is up to 0.2 m off along x and along y and up to 0.786 rad off in heading (all measured).

| Matched against | CHORD | FSM | X1SMSM |
| --- | --- | --- | --- |
| a right map | 2.4 mm, 0.00 % | 5.2 mm, 1.42 % | 6.0 mm, 2.26 % |
| a map whose corners are off by a noise of 0.05 m | 24.8 mm, 6.04 % | 32.3 mm, 9.97 % | 42.5 mm, 17.96 % |
| an earlier scan | 4.4 mm, 0.14 % | 7.9 mm, 2.32 % | 11.6 mm, 6.70 % |

Against the wrong map, the largest errors of CHORD are above those of FSM. The 99th percentile of the position error is 289 mm there, and that of FSM is 205 mm. One match of CHORD takes about 0.3 ms on one core of an i7-13700H (measured). [How CHORD works](chord.md#how-accurate-it-is) gives the other noise levels, and [Maintaining CHORD](chord_maintenance.md#how-the-figures-were-made) says how the figures were made. No figure in this repository comes from a real robot.

## When a match takes too long

`size_scan` is the setting to lower. [`size_scan`](parameters.md#size_scan) says what it does to a scan.
