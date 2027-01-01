# Experiments

This page shows the paths that CHORD gives on long drives, on recordings of two trucks and in simulation, in both modes of the node. Every figure on this page is measured, unless the text says otherwise.

Table of contents
=================

* [The setup](#the-setup)
* [How to read a panel](#how-to-read-a-panel)
* [A truck with a Pepperl+Fuchs R2000 UHD](#a-truck-with-a-pepperlfuchs-r2000-uhd)
* [A truck with a SICK LRS-4000](#a-truck-with-a-sick-lrs-4000)
* [Simulated drives with a range noise of 0.01 m](#simulated-drives-with-a-range-noise-of-001-m)
* [Simulated drives with a range noise of 0.10 m](#simulated-drives-with-a-range-noise-of-010-m)
* [This version against release 1.0.0](#this-version-against-release-100)
* [What these experiments do not show](#what-these-experiments-do-not-show)

## The setup

Every run uses the matching code of version 1.0.0, unless a column names another version, and the two shipped parameter files, `params_odometry.yaml` and `params_amelioration.yaml`. A scan keeps all rays of its scanner, because `size_scan` is 0 in both files. One setting differs from the shipped files in the corrections on the trucks, and the sections on the trucks say which. The development version had the rules for sensors with a narrow view, but not yet the settled limit of the last stage and the correction for the motion during a scan. The runs call the library without the node, with the match function that the node uses. They were made without the correction for the motion of the sensor during a scan, except in the part [This version against release 1.0.0](#this-version-against-release-100). The shipped files now switch it on with [`corrects_sweep`](parameters.md#corrects_sweep), so the node of today can give other paths.

### The recordings of the trucks

Two trucks drove in a hall. One carries a Pepperl+Fuchs R2000 UHD, which gave 3600 rays per scan at 50 scans per second. The other carries a SICK LRS-4000, which gave 9000 rays per scan at 12.5 scans per second. On a standing truck with the first scanner, the range of one ray scatters with a standard deviation of 0.008 m in the median. There is no such figure for the second scanner.

There is no true pose for a truck. The reference of odometry mode is the pose that an earlier version of this matcher found in a map of the hall, so the reference is not independent of CHORD. Amelioration mode corrects the pose that the localisation of the truck logged, and a panel can only show how far a correction moved that pose.

### The simulated drives

There are 15 drives with a path of about 50, 100, 200, 500 and 1000 m, five in each of three maps. The first map is a warehouse with rows of racks, where the sensor drives along the aisles. The second is an open hall with pillars. The third is an office, which is a corridor with rooms behind open doors. The walls are polygons.

* The scanner has 3600 rays over a whole turn and gives 50 scans per second. It sees from 0.1 m to 60 m.
* Each range has Gaussian noise that is independent of every other range. Its standard deviation is 0.01 m in one set of runs and 0.10 m in the other.
* The sensor moves at up to 1.5 m/s. It turns in arcs and on the spot, and it stops on about a quarter of its legs.
* Odometry mode gets every scan.
* Amelioration mode gets every tenth scan, which is five scans per second. The map is an occupancy grid of the true walls with cells of 0.05 m. Each estimate lies off the true pose by a uniform draw within 0.2 m along x, within 0.2 m along y and within 0.786 rad. These are the bounds of the shipped file.

The time of a match comes from one core of an i7-13700H. Other programs ran on the machine at the same time, so the times are rough.

## How to read a panel

The header of an image gives the scanner where there is a real one, the number of rays of a scan and the standard deviation of the range noise. The title of a panel gives the length of the path, and then three worst figures of that drive.

* In odometry mode the title gives the largest distance and the largest heading difference between the pose of CHORD and the reference at any scan. Both paths start at the same pose.
* In amelioration mode in simulation the title gives the largest distance and heading difference that a corrected pose has from the true pose.
* In amelioration mode on a truck the title gives the largest correction, which is how far a correction moved the logged pose. It is not an error.
* The last figure is the longest time of one match.

The panels of an image stand in the order of the length of their paths, row by row. The simulated drives have one image for each map: the warehouse first, then the hall, then the office.

## A truck with a Pepperl+Fuchs R2000 UHD

Odometry mode ran with the shipped file on three drives. Every scan got a pose. The table gives the median position error over stretches of 20 m of path, beside that of the wheel odometry of the truck. The development version ran on the same recordings.

| Path | CHORD 1.0.0 | Development version | Wheel odometry |
| --- | --- | --- | --- |
| 39 m | 2.6 cm | 2.6 cm | 19.5 cm |
| 83 m | 3.8 cm | 3.7 cm | 103.5 cm |
| 112 m | 6.2 cm | 6.2 cm | 114.7 cm |

On the drive of 112 m, a second check compares the path between two scans from nearly the same place with a direct match of the two. The heading errors of 95 % of these pairs were at most 0.483 degrees with release 1.0.0 and 0.182 degrees with this version. Before the rules for sensors with a narrow view were added it was 0.163 degrees, so these rules made the largest heading errors of this drive larger (all measured). The cause has not been measured.

![Odometry mode on the truck with the Pepperl+Fuchs scanner](figures/truck_odometry_3600_rays.png)

Amelioration mode ran with `xy_bound` at 0.5 m, where the shipped file has 0.2 m. The logged pose of this truck lies about 0.3 m from where the scan fits the map. With 0.2 m most corrections ended on the bound, for example 4670 of the 5060 corrections of the longest drive. With 0.5 m none does. [The bounds of the estimate](troubleshooting.md#the-bounds-of-the-estimate) says what a result on a bound means.

![Amelioration mode on the truck with the Pepperl+Fuchs scanner](figures/truck_amelioration_3600_rays_bound_0.5.png)

## A truck with a SICK LRS-4000

Odometry mode ran with the shipped file on five drives. Ranges below 2 m were left out, because the body of this truck fills 8 % of the rays there. Every scan got a pose. The errors are larger than with the first scanner. On the drive of 190 m the heading is 14.8 degrees off at worst, and the end of that drive is no nearer to the reference than the wheel odometry is.

| Path | CHORD 1.0.0 | Development version | Wheel odometry |
| --- | --- | --- | --- |
| 77 m | 9.2 cm | 9.2 cm | 26.2 cm |
| 83 m | 10.6 cm | 10.6 cm | 34.8 cm |
| 190 m | 15.7 cm | 15.7 cm | 29.3 cm |
| 198 m | 5.5 cm | 5.1 cm | 70.0 cm |
| 277 m | 9.6 cm | 9.8 cm | 60.4 cm |

On the three drives of 190 m and more, the two versions are the same by a rule that was set before the runs. A difference counts there when it is larger than 10 % and its 95 % interval leaves out zero. The other drives of the two trucks are too short for such a comparison.

![Odometry mode on the truck with the SICK scanner](figures/truck_odometry_9000_rays.png)

Three of these drives hold a logged pose. Amelioration mode ran on them with `xy_bound` at 0.5 m. On the longest of the three, 32 of 2658 corrections still ended on the bound. The map of these three drives is older than the drives, and the corrected path is jagged in places. A correction takes about 33 ms in the median at 9000 rays, against about 5 ms at 3600 rays.

![Amelioration mode on the truck with the SICK scanner](figures/truck_amelioration_9000_rays_bound_0.5.png)

## Simulated drives with a range noise of 0.01 m

In the warehouse and in the hall the odometry stays within 0.7 to 5.1 cm of the true pose on every drive, also after 1 km. In the office the worst error is 17.9 to 115.1 cm. The heading error grows there when the sensor turns on the spot in a small room. Every scan of every drive got a pose.

![Odometry mode in the warehouse, range noise 0.01 m](figures/sim_noise_0.01_odometry_warehouse.png)

![Odometry mode in the hall, range noise 0.01 m](figures/sim_noise_0.01_odometry_hall.png)

![Odometry mode in the office, range noise 0.01 m](figures/sim_noise_0.01_odometry_office.png)

No correction against the map ends more than 3.2 cm from the true pose, over 32382 corrections. The orange dots are the estimates that the corrections started from.

![Amelioration mode in the warehouse, range noise 0.01 m](figures/sim_noise_0.01_amelioration_warehouse.png)

![Amelioration mode in the hall, range noise 0.01 m](figures/sim_noise_0.01_amelioration_hall.png)

![Amelioration mode in the office, range noise 0.01 m](figures/sim_noise_0.01_amelioration_office.png)

## Simulated drives with a range noise of 0.10 m

With ten times the noise the odometry drifts visibly. The worst error is 43 to 334 cm in the warehouse and in the hall. In the office the odometry is lost. On the drive of 1 km the heading goes 26 degrees wrong and the worst error is 14 m.

![Odometry mode in the warehouse, range noise 0.10 m](figures/sim_noise_0.10_odometry_warehouse.png)

![Odometry mode in the hall, range noise 0.10 m](figures/sim_noise_0.10_odometry_hall.png)

![Odometry mode in the office, range noise 0.10 m](figures/sim_noise_0.10_odometry_office.png)

The corrections against the map hardly change. The worst error is 3.6 cm.

![Amelioration mode in the warehouse, range noise 0.10 m](figures/sim_noise_0.10_amelioration_warehouse.png)

![Amelioration mode in the hall, range noise 0.10 m](figures/sim_noise_0.10_amelioration_hall.png)

![Amelioration mode in the office, range noise 0.10 m](figures/sim_noise_0.10_amelioration_office.png)

## This version against release 1.0.0

Before the release, both modes of this version ran once more beside those of release 1.0.0. The rules were written before the runs. After the runs of the odometry, two steps were taken out that change the map of a correction. The corrections then ran again, on new drives. The odometry has no map, and the matches against an earlier scan were run again to check that they stay the same. The simulated drives were made for this test, and no version had seen them. The shipped parameter files were used. Every figure of this part is measured, unless the text says otherwise.

A figure counts as kept when it is better, or when its whole 95 % interval says that it is at most 5 % worse. At a range noise of 0.10 m the bound for the long drives is 10 %. For the lost drives it is 1 in 72. A figure whose whole interval lies beyond the bound is worse, and one whose interval lies on both sides is undecided. No figure of the simulated drives came out worse.

### Long simulated drives

There are 12 drives of about 100, 200, 300 and 500 m in a warehouse, a hall and an office. The first three rows have scans that were taken at one instant. In the other rows the sensor moves while the scanner takes a scan, for 20 ms at 3600 rays and for 80 ms at 9000 rays. The table gives the position error over stretches of 20 m of path, as the median and as the 95th percentile.

| Scans | Range noise | Median, release 1.0.0 | Median, this version | 95th percentile, release 1.0.0 | 95th percentile, this version |
| --- | --- | --- | --- | --- | --- |
| 3600 rays, one instant | 0.01 m | 0.48 cm | 0.51 cm | 3.9 cm | 3.8 cm |
| 3600 rays, one instant | 0.03 m | 2.4 cm | 2.4 cm | 12.2 cm | 12.3 cm |
| 3600 rays, one instant | 0.10 m | 24.7 cm | 24.8 cm | 121 cm | 125 cm |
| 3600 rays in 20 ms | 0.01 m | 3.3 cm | 0.55 cm | 16.0 cm | 4.0 cm |
| 3600 rays in 20 ms | 0.03 m | 4.4 cm | 2.4 cm | 16.8 cm | 11.9 cm |
| 9000 rays in 80 ms | 0.01 m | 14.1 cm | 1.6 cm | 81.2 cm | 11.6 cm |
| 9000 rays in 80 ms | 0.03 m | 16.0 cm | 4.6 cm | 72.8 cm | 17.5 cm |

When a scan is taken at one instant, this version is about as accurate as release 1.0.0. The gain comes with a sensor that moves during a scan, because this version corrects the scan for that motion.

### Corrections against a map

The corrections ran on 12 other drives of the same kind, which no version had seen either. Every tenth scan was matched against an occupancy grid with cells of 0.05 m, in amelioration mode. The start of a match was up to 0.2 m off along x and along y and up to 0.786 rad off in heading. In the rows with an exact map, a cell is occupied when a wall passes through it, and the grid lies at a random slant to the walls. In the other rows, 80 simulated scans marked the cells, and a cell is occupied from a share of the hits on. The table gives the position error of the corrections.

| Scans or map | Range noise | Median, release 1.0.0 | Median, this version | 95th percentile, release 1.0.0 | 95th percentile, this version |
| --- | --- | --- | --- | --- | --- |
| 3600 rays, one instant, exact map | 0.01 m | 0.18 cm | 0.18 cm | 0.56 cm | 0.56 cm |
| 3600 rays, one instant, exact map | 0.03 m | 0.24 cm | 0.24 cm | 0.75 cm | 0.75 cm |
| 3600 rays, one instant, exact map | 0.10 m | 0.41 cm | 0.41 cm | 1.20 cm | 1.20 cm |
| 3600 rays in 20 ms, exact map | 0.01 m | 0.27 cm | 0.19 cm | 1.46 cm | 0.57 cm |
| 3600 rays in 20 ms, exact map | 0.03 m | 0.33 cm | 0.25 cm | 1.73 cm | 0.76 cm |
| 9000 rays in 80 ms, exact map | 0.01 m | 0.62 cm | 0.20 cm | 4.84 cm | 0.65 cm |
| 9000 rays in 80 ms, exact map | 0.03 m | 0.66 cm | 0.25 cm | 5.04 cm | 0.82 cm |
| Mapped, occupied from 10 % of the hits | 0.01 m | 0.51 cm | 0.51 cm | 1.24 cm | 1.24 cm |
| Mapped, occupied from 10 % of the hits | 0.03 m | 0.54 cm | 0.54 cm | 1.34 cm | 1.34 cm |
| Mapped, occupied from 25 % of the hits | 0.01 m | 0.38 cm | 0.38 cm | 1.05 cm | 1.05 cm |
| Mapped, occupied from 25 % of the hits | 0.03 m | 0.41 cm | 0.41 cm | 1.10 cm | 1.10 cm |
| Mapped, occupied from 50 % of the hits | 0.01 m | 0.77 cm | 0.77 cm | 1.98 cm | 1.98 cm |
| Mapped, occupied from 50 % of the hits | 0.03 m | 0.77 cm | 0.77 cm | 1.96 cm | 1.96 cm |

Every figure of the table is kept. When a scan is taken at one instant, the two versions are equal to within 1 %. The gain comes with a sensor that moves during a scan.

### Short simulated drives with a narrow view

There are 120 drives of at least 40 m with 360 rays to a whole turn, in rooms, halls, offices and recorded maps. Bare corridors are not among them, and [Sensors that do not see a whole turn](non-panoramic.md) says what happens there. A drive is lost when it ends more than 1 m off or never gets a pose. The three numbers of a cell are for a range noise of 0.01, 0.03 and 0.10 m. Release 1.0.0 gives no pose at 180 degrees and less.

| Field of view | Lost of 120, release 1.0.0 | Lost of 120, this version | Median error over 5 m, release 1.0.0 | Median error over 5 m, this version |
| --- | --- | --- | --- | --- |
| 360 degrees | 1, 10 and 22 | 1, 10 and 20 | 0.49, 1.71 and 8.92 cm | 0.49, 1.70 and 8.94 cm |
| 270 degrees | 2, 11 and 23 | 1, 11 and 23 | 0.60, 2.02 and 10.09 cm | 0.59, 2.01 and 9.99 cm |
| 180 degrees | all, no pose | 9, 19 and 31 | none | 0.80, 2.38 and 9.89 cm |
| 120 degrees | all, no pose | 36, 49 and 78 | none | 1.23, 3.62 and 13.10 cm |

### Undecided figures

These figures of the simulated drives are undecided.

| Undecided figure | Release 1.0.0 | This version | Ratio, with its 95 % interval |
| --- | --- | --- | --- |
| Odometry, median, 3600 rays at one instant, 0.01 m | 0.48 cm | 0.51 cm | 1.062 (0.975 to 1.153) |
| Odometry, 95th percentile, the same, 0.01 m | 3.92 cm | 3.83 cm | 0.978 (0.967 to 1.087) |
| Odometry, 95th percentile, the same, 0.03 m | 12.19 cm | 12.29 cm | 1.008 (0.938 to 1.081) |

Two counts of lost drives are undecided as well, both at a range noise of 0.10 m. With 360 degrees, this version loses 2 drives fewer, and the interval goes from 6 fewer to 2 more. With 270 degrees it loses as many, and the interval goes from 5 fewer to 6 more.

### Recordings of the trucks

The truck recordings are not fresh. Earlier versions ran on them, so they can only show whether this version got worse. The table gives the median position error over 20 m against the [reference](#the-recordings-of-the-trucks), which is not independent of CHORD.

| Scanner | Path | Release 1.0.0 | This version | Wheel odometry |
| --- | --- | --- | --- | --- |
| R2000 UHD | 83 m | 3.8 cm | 3.4 cm | 103.5 cm |
| LRS-4000 | 83 m | 10.6 cm | 6.4 cm | 34.8 cm |
| LRS-4000 | 198 m | 5.5 cm | 5.2 cm | 70.0 cm |
| LRS-4000 | 277 m | 9.6 cm | 5.3 cm | 60.4 cm |

Three more recordings of the first truck, two of them with a standing truck, have other accuracy figures only. The mean ratio of this version to release 1.0.0 over all accuracy figures of the odometry was 1.058 for the first scanner and 0.354 for the second one. That is the geometric mean over 62 and 90 figures. The bound was 1.05, so the first scanner is worse by the rule. For the corrections the mean ratio was 0.974 over 29 figures and 0.952 over 45. A single figure says little here. On two other recordings, a change of 1 % in one inner value of a development version moved the median error between two scans from the same place by 10 to 22 %.

Some single figures got worse. On a recording with a standing truck, the median error between two scans from the same place rose from 0.01 to 0.14 cm. On another recording of the same scanner it rose from 0.03 to 0.17 cm. Without the first of these two recordings, the mean ratio of the first scanner is 0.971 over 48 figures. That was computed after the test, so it does not change the result.

### Where this version is worse

This version is worse than release 1.0.0 among many thin things, such as the trunks of a forest, when the scanner has 720 rays to a turn. The drives of this test hold no such place. In a simulated forest with 720 rays, 51 % of single matches ended 50 mm or more off, against 33 % with release 1.0.0. With 360 rays it was 71 % against 73 %. [Troubleshooting](troubleshooting.md#a-path-that-goes-wrong-among-trunks) says how to notice it and what helps.

Odometry mode is worse by the rule of this test on the recordings of the truck with the R2000 UHD, as [the figures of the trucks](#recordings-of-the-trucks) say.

A match in odometry mode takes longer than with release 1.0.0. In the median it took 23 % longer with 3600 rays and 16 % longer with 9000 (measured), see [Performance](performance.md#the-time-of-a-scan-in-odometry-mode).

## What these experiments do not show

* The simulation is kinder than a real hall. Over 20 m of path the median error of the odometry is 0.2 to 5.4 cm in simulation at a noise of 0.01 m, and 2.6 to 15.7 cm on the trucks. The simulated walls are exact, the noise of each range is independent, and nothing else moves.
* The error of the odometry on a truck is a distance from a reference that the same method found in a map. It is not a distance from a true pose.
* The corrections on a truck have no error figure at all.
* Each drive is one recording or one simulated path. A drive is one sample, and another path through the same map can give another result. [Limits of odometry mode](odometry-limits.md) counts lost drives over 216 simulated drives.
* The node itself did not run. The runs called the library with the settings of the shipped files. Only the runs of this version had the correction of `corrects_sweep`.
