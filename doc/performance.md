# Performance

This page compares CHORD with two earlier methods on simulated scans, and gives the time of a match.

## Results in simulation

The table compares CHORD with two earlier methods, [FSM](https://doi.org/10.1109/IROS47612.2022.9981228) and [X1SMSM](https://doi.org/10.1016/j.array.2023.100288), on the same simulated scans. Each cell gives the median position error, and the share of the matches that end more than 0.1 m or 0.1 rad from the true pose. Each row holds about 10000 matches in the rooms of five public datasets, with 360 rays and a range noise of 0.03 m. The initial estimate is up to 0.2 m off along x and along y and up to 0.786 rad off in heading (all measured). CHORD ran with the matching code of release 1.0.0. That code has changed since then, and nobody has measured these figures again.

| Matched against | CHORD | FSM | X1SMSM |
| --- | --- | --- | --- |
| a right map | 2.4 mm, 0.00 % | 5.2 mm, 1.42 % | 6.0 mm, 2.26 % |
| a map whose corners are off by a noise of 0.05 m | 24.8 mm, 6.04 % | 32.3 mm, 9.97 % | 42.5 mm, 17.96 % |
| an earlier scan | 4.4 mm, 0.14 % | 7.9 mm, 2.32 % | 11.6 mm, 6.70 % |

Against the wrong map, the largest errors of CHORD are above those of FSM. The 99th percentile of the position error is 289 mm there, and that of FSM is 205 mm. One match of CHORD takes about 0.3 ms on one core of an i7-13700H (measured). [How CHORD works](chord.md#how-accurate-it-is) gives the other noise levels, and [Maintaining CHORD](chord_maintenance.md#how-the-figures-were-made) says how the figures were made. No figure of this part comes from a real robot. [Experiments](experiments.md) has results from recordings of two trucks.

## The time of a scan in odometry mode

The table gives the time that odometry mode takes for one scan. It comes from the recordings of two trucks that [Experiments](experiments.md#the-recordings-of-the-trucks) describes, three drives with 3600 rays per scan and five with 9000. The shipped odometry file was used. Each version ran three times over every recording, one run at a time, on one core of an i7-13700H, with no other measurement and no build on the machine. The development version had the rules for sensors with a narrow view. It did not yet have the settled limit of the last stage and the correction for the motion during a scan. The three runs agree within 0.01 ms in each median of the table (all measured).

| Rays per scan | Median, release 1.0.0 | Median, development version | 99th percentile, release 1.0.0 | 99th percentile, development version |
| --- | --- | --- | --- | --- |
| 3600 | 1.44 ms | 1.61 ms | 2.4 ms | 3.1 ms |
| 9000 | 4.65 ms | 5.17 ms | 9.1 ms | 14.1 ms |

The development version takes longer. With 9000 rays that is mostly because it [matches some scans twice](non-panoramic.md#when-a-scan-is-matched-twice). It did so for 24.7 % of the scans, and these scans hold 97 % of the added time. The share differs much between drives. On the drive of 277 m, 51 % of the scans were matched twice, and the median time rose from 5.1 to 7.7 ms. With 3600 rays, 1.9 % of the scans were matched twice, and they hold 16 % of the added time. There, a scan that is matched once takes longer too, 1.61 ms in place of 1.44 ms in the median (all measured). The cause has not been measured.

A later development version was timed on another selection of the recordings, five with 3600 rays and two with 9000, so its times do not belong beside those of the table. The median was 1.86 ms with 3600 rays and 5.36 ms with 9000, and the 99th percentiles were 3.4 and 12.7 ms. In the same runs the development version took 1.58 and 4.78 ms in the median, so the later one takes 17 and 12 % longer (all measured). The later version also lowered the noise of the keyframe and drew the slanted walls of a grid as straight lines, which the finished version does not do.

The finished version and release 1.0.0 were timed one after the other on seven recordings, four with 3600 rays and three with 9000. One run went at a time, on one core of the same processor. No other measurement ran, but the desktop programs stayed open (all measured).

| Rays per scan | Median, release 1.0.0 | Median, finished version | 99th percentile, release 1.0.0 | 99th percentile, finished version |
| --- | --- | --- | --- | --- |
| 3600 | 1.39 ms | 1.71 ms | 2.3 ms | 3.3 ms |
| 9000 | 4.90 ms | 5.70 ms | 9.7 ms | 14.8 ms |

So the finished version takes 23 and 16 % longer than release 1.0.0 in the median. The drives differ much. On one of the three drives with 9000 rays the median rose from 5.2 to 8.9 ms (measured). A scan arrives every 20 ms from the first scanner and every 80 ms from the second one.

With a whole turn, too, a scan can be matched twice, because a wall beyond the greatest range leaves a wide run of missing rays. The body of the second truck leaves one as well.

## When a match takes too long

`size_scan` is the setting to lower. [`size_scan`](parameters.md#size_scan) says what it does to a scan.
