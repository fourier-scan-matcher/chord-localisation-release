# Maintaining CHORD

This page is for the people who change the code. It gives the reasons and the numbers behind the code, the settings and the tests. [How CHORD works](chord.md) explains the method first, and this page uses its words. [The README](../README.md) says how to build and run the package.

Each figure has a label. "Measured" means that a run of the matching code of release 1.0.0 gave the figure, in simulation. "Measured with this version" means that the code that this page describes gave it. The figures of odometry mode with this label come from the state just before the rules for sensors that do not see a whole turn were added. With these rules, 24 simulated drives of 100 to 500 m with 3600 rays had the same errors, at a range noise of 0.01, 0.03 and 0.10 m (measured with this version). "Measured on a development version" means that an earlier state of the matching code gave it, and the text says what differs where that matters. The parts on sensors that do not see a whole turn, and on when a scan can become the keyframe, describe rules that release 1.0.0 does not have. Their figures come from a development version with these rules, and "this version" stands for that one there. It did not yet have the settled limit and the correction for the motion during a scan. "Derived" means that the figure follows by arithmetic or algebra. "Inferred" means that the statement fits the measurements but is not proved by them, and the text names the measurement that would settle it. A figure after "+-" is two standard errors, unless the text says otherwise.

## How the figures were made

Most figures come from simulated matches whose true pose is known. This part says how a match was drawn, so that a reader can judge the figures and draw such matches again.

Most figures of this page were measured with release 1.0.0, and nobody has measured them again. The matching code has changed since then in three places. These are the cast, the limit of the last stage, and the rules for sensors that do not see a whole turn. A figure that was measured with this version says so where it stands.

### The simulated matches

The rooms come from five public datasets of 2D laser scans, which are aces, fr079, intel, mit_csail and mit_killian. [The note on the test data](../chord_localisation/test/data/README.md) gives their source. A dataset scan covers half a turn. Each simulated match was made in these steps:

1. A dataset scan is closed to a whole turn with its shortest range. Its end-points make a closed polygon, which is the room.
2. A scan is cast against that polygon from the pose of the dataset scan. Its end-points are the corners of the reference map. There are 180 corners for a match against a map, and 360 for a match against a scan.
3. The true pose is drawn evenly inside the room. It lies at least 0.5 m from each corner, and each range from it is longer than 0.5 m.
4. The initial estimate is drawn evenly within 0.2 m of the true pose along x and along y, and within 0.786 rad of its heading. The two rules of step 3 apply to it with 0.25 m.
5. The scan is cast from the true pose with 360 rays, and each range gets Gaussian noise. In the runs with missing rays, some rays are then lost.
6. A wrong map has Gaussian noise of 0.05 m on each corner, along x and along y. The matcher sees only this map. A right map has no such noise. Against a scan, a second scan with its own noise is cast from the initial estimate. Its end-points are the reference.

The checks on development versions also used the rooms of a sixth public dataset. It is the laserazos dataset of A. Censi, which the [X1SMSM paper](https://doi.org/10.1016/j.array.2023.100288) also uses and links.

A match is left out when no pose far enough from the walls is found in a million draws. That happens in 31 of 10000 matches against a map and in 35 of 10000 against a scan. No figure for the noise is given to CHORD, so no match has an acceptance test.

A match is called far off when it ends more than 0.1 m or 0.1 rad from the true pose. A robust deviation is 1.4826 times a median of absolute values, which is the standard deviation for Gaussian noise.

### The settings of FSM and X1SMSM

The two earlier methods ran on the same matches, each with the settings that its authors use for the same task.

| | X1SMSM | FSM against a map | FSM against a scan |
| --- | --- | --- | --- |
| Code | the public code of the paper | `fsm_localisation`, December 2026 | the same |
| Source of the settings | the published runs | the shipped parameter file for amelioration mode | the published scan matching runs |
| Translation steps | 2 | 2 | 5 |
| Bounds of the restarts | 0.2 m and pi/4 rad | 0.2 m and pi/4 rad | 0.2 m and 0.786 rad |
| Rays of the finest virtual scan | 16 times 360 | 8 times 360 | 8 times 360 |
| What it is told about the noise | the noise of the ranges and of the map | nothing | nothing |

X1SMSM is made for maps, and its paper has no settings for scan matching. In scan matching it had the settings for maps, and the noise of the earlier scan as the noise of the map. X1SMSM draws its restarts from the entropy of the machine, so its figures change a little from run to run.

### What the figures can and cannot show

No default of CHORD was chosen on the matches of the accuracy tables. One part is an exception. The second look of the search for the heading was added after wrong headings on these matches. For that part the tables are no independent check.

A run on 19940 fresh matches gave the same picture. At a range noise of 0.03 m, no match against a right map was far off. Against a wrong map it was 6.02 %, and against a scan 0.08 %. Against a scan at 0.10 m it was 2.61 % (measured).

The accuracy tables compare whole methods. They do not say which part of a method makes the difference.

## Casting a virtual scan

The caster finds the nearest edge that each ray meets. It runs about 13 to 23 times in a match (measured), so its cost matters.

The caster goes over the edges once. An edge can only meet the rays that point between the bearings of its two ends, so it is tested against those rays alone. In a room where no wall hides another, that makes about one test for each ray. A loop over all pairs would make one test for each pair of a ray and an edge (derived).

The caster works with inverse ranges until it has seen the last edge. Let d be the direction of a ray and t one end of an edge. Let e be the vector from there to the other end, and write `a x b` for `a.x * b.y - a.y * b.x`. The line of the edge then gives the ray this inverse range (derived):

```
1 / range = (d x e) / (t x e)
```

The right side is linear in d, so no ray needs a division. The nearest wall is the one with the largest inverse range. After the last edge, the caster turns the inverse range of each ray into a range.

- No edge spans more than half a turn. When the bearings of its ends differ by more, the edge passes behind ray 0, where the bearing jumps by a turn. The code then goes the short way round.
- The bearings of the corners come from a polynomial (Abramowitz and Stegun, formula 4.4.49), which is right to 2e-8 rad and has no branches. An approximate bearing cannot make a range wrong. It only chooses which rays are tested, and the test uses the exact coordinates.
- A ray must not be left out by a small error of a bearing. The span of each edge is therefore widened at both ends by 1/1000 of the angle between two rays. For 360 rays that is 1.7e-5 rad, about 870 times the error of the bearing. At 300000 rays the two are about equal (derived). This is why `most_rays_per_turn` is 300000.
- A ray through a corner has to meet one of the two edges there. The test accepts a ray that passes the end of an edge by up to 1e-12 of the length of the edge.
- An edge on one line with the sensor has the product `t x e = 0`, and no ray meets it. This holds only where the product is exactly 0. For a wall at an angle to the axes, rounding can leave about 1e-16 in its place. A ray that points exactly along such a wall then met it in about 30 % of 300000 casts. With release 1.0.0 it was about as often (measured on a development version). The ray and the wall have to agree to about 1e-16 rad for this.
- The directions of the rays are the same for each scan with the same number of rays, so each thread keeps them in a table. The corners are turned into the frame of the sensor and the rays stay as they are. The table holds one number of rays. A thread that changes between two numbers computes the table again at each cast.

At 3600 and 9000 rays, a cast against a map takes 12 to 25 % less time than with release 1.0.0. A cast against a ring with as many edges as rays does not gain. It takes 1 % more time at 3600 rays and 4 % more at 9000 (measured on a development version).

The ranges agree with those of release 1.0.0 to rounding. A match can still end elsewhere. When a match starts at the pose of its ring, each ray goes exactly through a corner. Rounding then decides whether a ray at the end of a jump counts. Of 4985 matches against a scan, 36 moved by more than 0.01 mm, and one of these moved by 177 mm (measured on a development version).

From outside the outline, a ray can miss each edge. It then gets an infinite range. A match tries a pose outside the reference only when the reference is the ring of one earlier scan and that ring has a gap. In every other case the function `solve` needs a start that lies inside. It does not check the start, so its caller has to give a right one.

A ray that stops at a gap of a map still gets the range to the gap. A step can bring a ray from a wall to a gap, and the slopes of the rays beside it need a range there. A gap in the ring of an earlier scan stops no ray, as [what the ring knows](#what-the-ring-of-an-earlier-scan-knows) explains.

## Occupancy grids

The code turns a grid into closed polygons once, when the map arrives. Each match then casts against edges, as with any other map.

It follows the boundary between the free cells and the others, with the free cell on its left. A corner is set where the boundary turns, and where the other side changes between occupied and unknown. A straight wall along a row therefore needs two corners, whatever its length is. A side beside an occupied cell is a wall. A side beside an unknown cell or at the end of the grid is a gap.

- A wall runs through the middle of its cells, half a cell behind their sides. The map says that the surface lies somewhere in the cell, and the middle is the mean of all places in it (derived). [The place of a wall in its cell](#the-place-of-a-wall-in-its-cell) compares this with walls on the sides. A wall of one cell in width becomes a line that is seen from both sides.
- A single occupied cell would shrink to a point and stop no ray, so it keeps its four sides.
- Two occupied cells can touch at a corner only, as in a thin wall that runs across the grid at 45 degrees. The boundary then turns left and stays beside the same free cell. The two cells belong to one wall, and no ray passes between them.
- Moving the walls into the cells shortens a wall by half a cell at a free end. A ray that just met this end can pass it (derived).
- A slanted wall becomes a staircase of cells, so its edges lie up to a part of a cell from the true wall (derived).

### The place of a wall in its cell

A wall could also run along the side of its cells that faces the free space. Both places are assumptions, because the grid only says that the wall lies somewhere in the cell. Two private copies of this version were compared on the same data, and they differ in this place only.

The first table is for simulated corrections at a range noise of 0.01 m, over 12 drives in each row. The drives are the [long simulated drives](experiments.md#long-simulated-drives) of Experiments. The first number of a cell is the median position error and the second one the 95th percentile (all measured).

| Grid | Walls in the middle | Walls on the sides |
| --- | --- | --- |
| Each cell that a wall touches, at a random slant | 0.19 and 0.59 cm | 1.46 and 3.17 cm |
| From 10 % of the hits on | 0.56 and 1.28 cm | 1.83 and 3.74 cm |
| From 25 % of the hits on | 0.36 and 0.98 cm | 1.31 and 2.68 cm |
| From 50 % of the hits on | 0.84 and 1.81 cm | 0.69 and 1.60 cm |

The second table is for three recorded maps. Nobody knows where the walls stood in the cells of these maps. The simulator drew a random depth for each cell, so the table holds under that assumption only (all measured).

| Map | Walls in the middle | Walls on the sides |
| --- | --- | --- |
| A hall, 143 corrections | 0.70 and 1.90 cm | 0.99 and 2.13 cm |
| A second hall, 2059 corrections | 1.54 and 4.57 cm | 1.91 and 4.43 cm |
| A third hall, 2112 corrections | 0.87 and 1.66 cm | 0.50 and 1.15 cm |

On 11 recordings of two trucks, each scan was corrected from two starts. The median distance between the two results was larger with walls on the sides in every recording, 1.83 times for the R2000 UHD and 1.89 times for the LRS-4000 (geometric means, measured). The 95th percentile of this distance was 1.60 and 1.01 times as large. It was smaller with walls on the sides on two recordings of the LRS-4000. There is no true pose on the trucks, and an error that is the same for both starts does not show.

## The harmonics and the transform

The code computes the harmonics with FFTW. The harmonics of a low stage are the first ones of a high stage, so one transform of the range differences serves all stages. It is repeated only when the pose moves or when other rays count.

In the cost, harmonic 0 has the weight 1 and the harmonics from 1 on have the weight 2. A real signal has a mirrored harmonic for each of the latter, and the weight 2 stands for the pair. With all harmonics, the cost is then the number of rays times the sum of the squared range differences (derived, Parseval's identity).

- The plan is made with `FFTW_ESTIMATE`. The other usual flag, `FFTW_MEASURE`, times several plans and takes the fastest one. The choice and the last bits of a result could then change from run to run. With `FFTW_ESTIMATE` a run repeats to the last bit on the same machine and build.
- FFTW allows only its transforms to run at the same time. No other call of FFTW is safe beside another one. The code therefore holds a lock of its own while it makes or destroys a plan. The lock is private to the library, so a program that calls FFTW itself has to keep its own calls apart.
- A schedule that ends at harmonic K needs at least `2 * (K + 1)` rays. The Jacobian of harmonic K uses harmonic K + 1, and a scan of n rays has harmonics up to n / 2. With K = 64 that is 130 rays (derived). The constructor of the estimator refuses a lower number, and a match refuses a scan with another number of rays.

## How a step finds its direction

The Jacobian says how the harmonics change when the pose changes. The code computes it from the slope of the virtual scan at each ray.

Take one ray with the unit vector u, and v, which is u after a quarter turn to the left. Let d be its range and t the change of the logarithm of d with the bearing. When the sensor moves by a small shift s and turns by a small angle a, the range changes by (derived)

```
change of d = (-u + t * v) . s + (change of d with the bearing) * a
```

To see this, write the wall point as `q + d * u`. Let `d'` be the change of d with the bearing. The wall runs along `d' * u + d * v`, so `d * u - d' * v` is normal to it. The new end-point has to stay on the wall. That gives the first term, with `t = d' / d`. On a wall, t is the tangent of the angle between the ray and the normal of the wall.

The harmonics of these changes make up the Jacobian. A product with u moves each harmonic by one place, so three transforms give the whole Jacobian. They are the transforms of the weights of the rays, of the weights times t, and of the weights times `d'`. No ray needs a sine or a cosine of its own.

### The jumps of the virtual scan

Where one wall hides another, the range jumps from one ray to the next. A move of the sensor carries the jump over the rays, and each ray that it passes changes its range by the whole jump. The cost cuts each range difference to the limit, so it sees only a change of the size of the limit. The slope therefore counts a jump only up to the limit, relative to the nearer of the two ranges. The jump moves with the end of the nearer wall, and that is why the nearer range counts.

A steep wall can also change the range by more than the limit from ray to ray, and this change must stay whole. The changes on both sides of it are then about as large. So a change is cut only to the largest of three values, which are the limit and the two changes beside it.

The cut decides whether the Jacobian fits the cost. The table compares three forms of the Jacobian with central differences of the limited harmonics 0 to 64. The limit is 0.12 m. The 59 poses lie in rooms of aces, 0.02 m and 0.005 rad from the true pose. Each cell is the size of the error divided by the size of the Jacobian, as the median and the 90th percentile (measured with a Python implementation used during development).

| Form | Columns of the position | Column of the heading |
| --- | --- | --- |
| The jumps are not cut | 1.54 and 2.24 | 5.54 and 11.5 |
| The jumps are cut to the limit, all rays | 1.29 and 1.94 | 5.38 and 11.4 |
| The jumps are cut, only rays within the limit | 0.034 and 0.118 | 0.18 and 0.25 |

### The last ray before a gap

The last ray before a ray with no range gets the slope of the straight line through the end-points of the two rays before it, when its own end-point lies on that line to within the noise and the line meets the ray by more than the noise explains. The first ray after a gap is treated the same way, with the two rays after it.

Along a wall that is seen at a flat angle, the range changes more from each ray to the next. The change to the last ray is therefore the largest one, and it has no change beyond it to compare with. The rule of the part before this one would take it for a jump. The last ray would then get the slope 0, and its range would seem to change by almost 1 m for each metre along a corridor, where the true change is 0 (derived).

Let s be the angle from one ray to the next, `d_1` the range of the ray before the last one, `d_2` the range of the ray before that, and `d_0` the range from the sensor to the line along the last ray. The inverse of the range to a straight line is a sine of the bearing, so (derived)

```
1 / d_0 = 2 * cos(s) / d_1 - 1 / d_2
t = -(cos(s) / d_0 - 1 / d_1) / sin(s) * d_0    change of d with the bearing = t * d_0
```

Here t is the relative slope at the last ray in the direction from the two rays to it. When the last ray lies on the wall, the change beside it is not cut, for the ray before it either. When it lies elsewhere, or the noise hides whether the line meets the ray at all, the code goes on as for a run of two rays. The change is then the whole slope of the last ray, and when it is cut the slope is 0.

Two conditions decide whether the last ray lies on the wall. The first one is that the inverse of its range r differs from `1 / d_0` by at most

```
limit / sqrt(2) * G + 1e-12 / r    G = sqrt(1 / r^4 + (2 * cos(s))^2 / d_1^4 + 1 / d_2^4)
```

An error of a range changes the inverse of that range by the error divided by the square of the range. The formula for `1 / d_0` passes on the change of `1 / d_1` with the factor `2 * cos(s)`, and that of `1 / d_2` with the factor 1. Together with the noise of the last range itself, the difference of the two inverses has G times the deviation of one range. The limit is made for the difference between a scan and a virtual scan, which has `sqrt(2)` times that deviation, so the factor `1 / sqrt(2)` keeps the number of deviations the same (all derived, to first order). The second term covers the rounding when a scan without noise makes the limit 0.

The second condition is that the line meets the last ray by more than the noise explains:

```
1 / d_0 > limit / sqrt(2) * H    H = sqrt((2 * cos(s))^2 / d_1^4 + 1 / d_2^4)
```

A line that runs along the last ray or away from it has a `1 / d_0` of 0 or less. H is G without the part of the last range, because `1 / d_0` comes from the other two ranges alone. The slope t is divided by `1 / d_0`. When the noise can bring `1 / d_0` to 0, the slope can have any size, so it is not known. With the condition, the size of t is below the larger of `1 / tan(s)` and `sqrt(2) * d_1 / (limit * sin(2 * s))` (derived). A limit of 0 leaves the condition that `1 / d_0` is positive. The rule has no setting of its own.

A true wall that is near can fail the second condition. Let a be the distance from the sensor to the wall. The margin is `1 / d_0` divided by its limit, and the wall passes when the margin is above 1. The margin is least where the wall is seen square, because there the three ranges are all close to a. It is then `sqrt(2) * a / (limit * sqrt(5))`. At an angle b between the ray and the normal of the wall it is larger by the factor `1 / cos(b)` (derived for a small s). A computation over all bearings with ranges up to 200 m, for a wall at 0.3, 1.2 and 5 m and for 360, 1200 and 3600 rays, gave the same least margins to within 0.2 %. Only beyond about `a / (2 * s^2)`, which is 1600 times the distance of the wall at 360 rays, does the margin fall below that value (derived).

| Limit | Least margin, wall at 0.3 m | Wall at 1.2 m | Wall at 5 m | Nearest wall that passes at every angle |
| --- | --- | --- | --- | --- |
| 0.17 m | 1.1 | 4.5 | 18.6 | 0.27 m |
| 0.57 m | 0.33 | 1.3 | 5.5 | 0.90 m |
| 1 m | 0.19 | 0.76 | 3.2 | 1.6 m |

A limit of 0.17 m stands for 4 deviations at a noise of 0.03 m in both scans, and 0.57 m for a noise of 0.10 m. The limit is 1 m when the median range difference is 0.17 m, as it can be at the start of a match with a poor initial pose. The last ray on a nearer wall then takes its slope from the change beside it, as long as that change is not cut. The relative slope is then wrong by about `s / (2 * cos(b)^2)`. For a wall at 1.2 m and a limit of 1 m that is at most 0.015 at 360 rays, because a wall seen at a flatter angle passes (all derived).

The inverses are compared because no part of G grows with `d_0`. A limit on the difference of the ranges themselves would grow with the square of `d_0`. Take the ranges 2, 3.95 and 5 m at 360 rays, where the first two rays meet two different walls. The line through their end-points meets the last ray 160 m away. With a limit of 0.04 m on a range difference, the limit in metres would be 203 m there, so each last ray of up to 363 m would pass (derived).

Both conditions assume that the wall is straight over three rays, that the noise is small beside the three ranges, and that a virtual range is as noisy as a range of the scan. A virtual range lies between two end-points of the earlier scan, so it is in truth 0.71 to 1 times as noisy. The default of 4 deviations is then 4 to 4.9 deviations of the difference. Against a map the virtual scan has no noise, and the limit is on the wide side (derived).

The table says how often the last ray of a run gets a slope other than 0 (all measured). A probe gave straight walls 1.5 and 5 m to the side to the function that computes the slopes, with the last ray at 10 and at 20 m. Every range had Gaussian noise of its own of 0.01, 0.03 or 0.10 m, and each case had at least 100000 runs of three rays. The limit was 4 times the noise, as when one of the two scans has noise, and 5.7 times, as when both have it. A jump moves the last ray away from the sensor, beyond the wall. Each cell gives the lowest and the highest share over its cases.

| Rays | Limit over noise | On the wall | 0.5 m beyond, noise 0.01 m | 0.5 m beyond, noise 0.03 m | 0.5 m beyond, noise 0.10 m | 2 m beyond |
| --- | --- | --- | --- | --- | --- | --- |
| 360 | 4 | 99.5 to 99.8 % | 0 % | 0.02 to 7.9 % | 84 to 94 % | 0 to 2.5 % |
| 360 | 5.7 | at least 99.99 % | 0 % | 1.3 to 40 % | 98.6 to 99.7 % | 0 to 21 % |
| 1200 | 4 | 99.6 to 99.8 % | 0 % | 0.01 to 0.1 % | 82 to 87 % | 0 to 0.01 % |
| 1200 | 5.7 | at least 99.99 % | 0 % | 0.6 to 3.4 % | 98 to 99 % | 0 to 0.4 % |
| 3600 | 4 | 99.8 to 99.9 % | 0 % | 0.01 to 0.02 % | 80 to 82 % | 0 % |
| 3600 | 5.7 | at least 99.99 % | 0 % | 0.4 to 0.8 % | 98 % | 0 to 0.09 % |

With a noise of 0.10 m, a jump of 0.5 m lies within the noise that the line carries on, so the rule cannot tell it from the wall. A jump towards the sensor makes the change beside the last ray smaller, and in some of these cases that change is then not cut. The last ray took its slope from it in up to 100 % of the runs, for 0.5 m at every number of rays and for 2 m at 360 and 1200 rays (measured).

A long last ray that meets another wall can still pass, because the inverse of a long range is small. It then gets the slope of a line that it does not lie on, and that slope has the bound of the second condition. For example, let the noise be 0.03 m in both scans, and the two rays before the last one 1 and 1.7 m long. At 360 rays, their line meets the last ray 5.7 m away. Each last ray from 3.1 to 33 m passes and gets the relative slope of that line, 134 (derived).

The next table counts such rays (all measured). A second probe drew 18 million runs of three ranges for each row, a third of them at each of 360, 1200 and 3600 rays, with the three noise levels and the two limits of the table before. The last ray met a wall of its own, at least 0.5 m off the line. Its range was drawn evenly over the logarithm, from 0.5 m to the greatest range, and so were the two ranges before it when those rays met two walls. When they met one wall, its distance was drawn in that way up to a quarter of the greatest range, and its angle evenly. A line within 1 degree of the ray has a relative slope above 57.

| Greatest range | The two rays before meet | Taken for a ray on the wall | Of all runs, line within 1 degree of the ray | Largest relative slope | Largest slope in m/rad |
| --- | --- | --- | --- | --- | --- |
| 20 m | one wall | 851071, 4.7 % | 85001, 0.5 % | 540 | 2.1e3 |
| 20 m | two walls | 351881, 2.0 % | 203145, 1.1 % | 9.1e3 | 9.0e5 |
| 60 m | one wall | 446692, 2.5 % | 42557, 0.2 % | 270 | 5.5e3 |
| 60 m | two walls | 200934, 1.1 % | 126149, 0.7 % | 1.5e4 | 1.3e7 |
| 200 m | one wall | 261665, 1.5 % | 23984, 0.1 % | 250 | 7.3e4 |
| 200 m | two walls | 119432, 0.7 % | 78609, 0.4 % | 2.3e4 | 2.2e8 |

Of the rays taken after one wall, 99 % had a noise of 0.10 m, and of those after two walls 80 % (measured). Every largest relative slope comes from 3600 rays, where the angle s is small and the bound is high. Drawn ranges are harsher than a room. In 18000 matches in a room of 8 by 6 m with five pillars, at 120, 180 and 270 degrees and a noise of 0.01 and 0.03 m, the rule took 414578 last rays for rays on the wall. None of them had a line within 1 degree of the ray, and the largest relative slope was 50 (measured).

### Rays beyond the limit

The cut range difference of a ray beyond the limit does not change when the pose moves a little. Its row of the exact Jacobian is therefore zero, as the last row of the table shows. Up to the stage with K = 12 the code keeps such a ray in the Jacobian all the same. The ray then pulls the pose towards its wall. Far from the true pose, these rays say where to go. In a corridor, only the few rays that meet the end walls fix the position along it. At the start they can all lie beyond the limit (derived).

On the simulated matches the effect is small. Without such rays from the first stage on, the mean position error changed by +0.4 to +2.1 %. With them in all stages it changed by -1.9 +- 1.1 % against a wrong map. In the other three groups it changed by -0.6 to +1.3 % (measured, see [the trial of the settings](#a-trial-of-the-settings)).

## The search for the heading

The search finds the heading at which the stages begin. It turns one virtual scan instead of casting one for each heading.

The first stage matches harmonics up to 8. Harmonic 8 has a period of 45 degrees, so its angle says something about the heading only within much less than half of that (derived). The initial heading can be 45 degrees off, so the search comes first.

A turn of the sensor by m rays moves the virtual scan by m places. This is exact, because the rays of the turned sensor are rays of the sensor before the turn (derived). The turns go in steps of `n / 130` rays, rounded down, for a scan of n rays. That gives the highest harmonic of the schedule two samples in each period. With 360 rays a step is 2 rays, and with 900 rays it is 6 rays.

### Why the search gives each turn two scores

The first score of a turn is the mean absolute range difference. It grows with the size of a difference and not with its square, so a few differences of many metres do not decide the heading.

The first score can be least at a wrong heading. The position of the initial estimate is up to 0.28 m off, so the range differences do not vanish at the true heading. In a room about 1 m wide, the wrong position can raise the score there above the score at a wrong heading. The code therefore gives a second score to some of the turns. These are each turn whose first score is no larger than that of its two neighbours, and the turn 0, which is the initial heading.

1. The turn with the least first score gives the limit on a range difference. The limit is `limit_deviations * 1.4826` times the median absolute range difference there. One limit holds for all turns.
2. For each candidate, the code solves two linear equations. They give the shift of the position that fits the range differences best to first order. Each difference is cut to the limit, and the shift is clamped to `bound_xy_m`.
3. The second score is the mean absolute range difference that is left after the shift. These differences are not cut.

The turn is chosen by the second scores alone. The first scores only name the candidates and give the limit. The shift is thrown away, because the stages find the position better than one linear step does. The second look needs no further cast.

An early version chose the heading by the first score alone. In four rooms of the datasets of about that size, 704 of its 12000 matches ended at a wrong heading. With the second score it was 330 (measured on development versions). The fault is smaller now and not cured. In a room of 1 m by 1.1 m, 97 of 2511 starts still ended at a wrong pose (measured).

### The limit below which two turns fit equally well

In a room that looks the same after a turn, several turns fit the scan equally well. The turn with the least score would then be a choice made by the noise. The code asks instead whether the scan really speaks for another heading, and keeps the turn nearest to the initial heading when it does not.

The limit follows from the scan. The score of a turn is the mean of the absolute range differences of the n rays that count there. Let these absolute differences have the deviation s. The errors of different rays are independent, so the score has the deviation `s / sqrt(n)`. At two turns that fit equally well, s is the same. Both scores hold the noise of the same scan, which moves them the same way, so their covariance is not negative. The deviation of the difference of the two scores is then at most `s * sqrt(1 / n_1 + 1 / n_2)` (derived). Two turns fit equally well when their scores lie closer together than

```
limit = limit_deviations * s * sqrt(1 / n_1 + 1 / n_2)
s     = 1.4826 * median of |a_i - median of a|
```

Here `a` holds the absolute range differences at the candidate with the least second score. `n_1` and `n_2` are the numbers of rays that count at the two turns. The code takes the candidate nearest to the turn 0 among those within the limit of the least score. Of two that are equally near, it takes the one with the lower score.

- The value s comes from a median, so a few rays that show a real difference do not widen the limit.
- The rule has no setting of its own. `limit_deviations` already says from how many deviations on the library takes a range difference for real. A very large value makes all turns equal, and the search then keeps the initial heading.
- With noise alone, one comparison goes wrong with a probability of at most 3.2e-5, the tail of a Gaussian beyond 4 deviations. With 360 rays at most 45 turns are compared. So noise moves the search away from the initial heading in at most 0.14 % of the matches in such a room (derived).
- The rule keeps a wrong heading when too few rays show the right one. Take a room with eight equal walls, 720 rays, a range noise of 0.03 m, and a niche of 0.5 m depth in one wall. The limit is 0.0037 m, and m rays that see the niche raise the score by `0.5 m * m / 720`. The rule needs about 6 such rays (derived).

The next table shows the rule in rooms that look the same after a turn. Each match starts at the true heading, up to 0.1 m off along x and along y. The corners lie 3 m from the centre, where the scanner stands. Each cell holds three shares, at a range noise of 0, 0.01 and 0.03 m. A share counts the matches whose heading ends more than one step of the search from the true one, of 2000 matches (measured). A step is 2 degrees with 360 rays and 2.5 degrees with 720.

| Room | The search alone | The whole match | The stages without the search |
| --- | --- | --- | --- |
| 8 walls, 720 rays | 0 | 0 | 0 |
| 12 walls, 360 rays | 0 | 37, 53 and 55 % | 37, 53 and 55 % |
| 180 walls, 360 rays | 0 | 25, 90 and 90 % | 25, 90 and 90 % |
| 2000 walls, 360 rays | 0 | 21, 87 and 86 % | 20, 87 and 86 % |

So the search keeps the heading, and in three of the rooms the stages turn it away by themselves. The low harmonics say next to nothing about the heading there, so a step in the heading is noise divided by nearly nothing (inferred). The normal equations of the first stage, printed for such a room, would settle it. A cure would have to change the stages.

## The stages

A stage takes damped Gauss-Newton steps on harmonics 0 to K. The order of the harmonics is what makes the method find the pose from farther away.

- The limit on the range differences and the weights of the rays are set at the current pose. They stay the same while a step is tried. A ray that has no range at the trial pose is left out of both costs. The costs before and after a step are therefore sums over the same rays.
- The damping starts anew in each stage. After a rejected step it is multiplied by `damping_up`, and after a kept step it is divided by `damping_down`.
- `ridge` keeps the linear system solvable when the rays do not fix the pose.
- Two rays beside a jump share its slope. From K = 16 on, one of the two is often beyond the limit and leaves the Jacobian. Half of the slope of the jump is then lost (derived).

One stage with K = 64 in place of the seven stages shows what the order is worth. In scan matching at a range noise of 0.10 m, the share of matches far off rose from 2.6 % to 15.7 %. At 0.03 m it rose from 0.08 % to 2.05 %. Against a right map the mean position error rose by 5.3 +- 4.1 %. Against a wrong map it fell by 4.5 +- 1.9 % (all measured, about 5000 matches in each group). So scan matching needs the coarse stages.

The schedule ends at K = 64 because more harmonics gain little. The table gives the error that the harmonics 0 to K allow at best, divided by the least error that all rays allow. It is the median over 300 poses in rooms of aces (computed from the Jacobians of the scans, with a Python implementation used during development).

| K | 1 | 2 | 4 | 8 | 16 | 32 | 64 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Position | 21.1 | 2.23 | 1.68 | 1.33 | 1.15 | 1.06 | 1.00 |
| Heading | 429 | 6.44 | 3.67 | 2.22 | 1.48 | 1.13 | 0.96 |

The first column shows why one harmonic cannot fix a pose. The last ratio is below 1 because the two sides use different Jacobians. The one of the harmonics counts the jumps of the scan, and the one of the rays does not.

### The choice of the pose

Each stage lowers a cost of its own, with a limit that follows the pose. The last pose therefore need not be the best one. The candidates are the pose at which the stages began and the pose at the end of each stage that moved.

One limit has to hold for all candidates, because two costs with different limits cannot be compared. The least median of the absolute range differences among the candidates gives this limit. The candidate with the least mean of the squared range differences, each cut to the limit, wins. When a candidate fits without any difference, the limit is zero and all costs are zero. The candidate with the least median then wins, so a perfect fit is not lost.

## The last stage

The stages leave three things undone. They leave out what the harmonics above 64 say. They take no step shorter than 1 mm and 0.0001 rad. They also let a ray beyond the limit pull. The last stage does these three things with Gauss-Newton steps on the ranges themselves:

- The limit is computed at the chosen pose, before the first step, and [it settles there](#the-limit-that-settles). It then stays the same, so all steps lower one function of the pose. That function is the mean of the squared range differences, each cut to the limit.
- Only the rays within the limit enter the normal equations. A ray beyond the limit does not pull at all.
- A step has no damping until a try fails to lower the cost. The next try then has the damping `max(damping, damping_start) * damping_up`.
- The stage ends when `sqrt(step' * H * step) / deviation` is below `last_stage_tolerance`. Here `H` is the matrix of the normal equations, and `deviation` is the limit divided by `limit_deviations`. `H` divided by the square of the deviation is the inverse of the covariance of a least-squares estimate. The figure is therefore the length of the step in deviations of the estimate (derived). It needs no setting in metres or radians.
- The stage does not run when the limit is zero or infinite. That happens at a perfect fit, and when no ray counts.

Without its steps, the median heading error grows by 1 to 10 %. The mean position error grows by 2.7 +- 0.8 % against a right map and by 1.5 +- 0.5 % against a wrong map. In scan matching it falls instead. The fall is 1.9 +- 0.8 % at a range noise of 0.03 m and 0.8 +- 0.4 % at 0.10 m (measured). So the last stage pays against a map, and in scan matching it trades a little position for heading. The covariance needs the last stage, because it takes the rays and the limit of that stage.

### The limit that settles

The code takes the limit of the last stage again from the rays within the limit, until it falls no further. This keeps rays that meet things which the reference lacks from widening the limit.

Let a share e below one half of the rays be wrong by more than the limit that is taken once. The median of all sizes is then the quantile `0.5 / (1 - e)` of the sizes of the right ones. With Gaussian noise the limit grows by the factor (derived)

```
factor = 1.4826 * inverse of the normal distribution at (0.5 + 0.25 / (1 - e))
```

| Wrong rays | 0 | 10 % | 20 % | 30 % | 40 % | 45 % | 49 % |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Limit taken once, times the right one | 1.00 | 1.13 | 1.32 | 1.58 | 2.05 | 2.51 | 3.46 |
| Settled limit, times the right one | 1.00 | 1.00 | 1.01 | 1.01 | 1.02 | 1.03 | 1.03 |

The first row follows from the formula, and the second one was computed from drawn Gaussian numbers. The errors of the wrong rays were drawn evenly between -100 and 100 deviations of the right ones. So 4 % of the wrong rays lie within the right limit, and they widen the settled one a little. When every wrong ray lies beyond the limit that is taken once, the settled limit is 1.00 times the right one at 10, 30 and 45 % of wrong rays (measured on drawn numbers).

- The code leaves out the rays beyond the limit and takes the median of the others. The limit cannot rise by this, and each round that goes on leaves out at least one ray. So the rounds end (derived).
- For Gaussian noise the cut at four deviations leaves the median nearly where it was. A scan without wrong rays therefore keeps its limit (derived). In nine groups of simulated matches the mean position error changed by -0.17 to +0.15 % (measured on a development version).
- The rule has no setting of its own. When more than half of the rays are wrong, no rule that begins with the median of all rays can work (derived).
- Only the last stage uses the rule, because the pose has to be near. At a wrong pose the right range differences have a long tail, and the settled limit cuts it off. The rule in all stages was tried on two recordings of a truck with a SICK LRS-4000. Each scan was corrected from several starts. Then 37 and 21 % of the starts ended more than 5 cm away from the result of the first start. Without the rule it was 16 and 12 % (measured on a development version, over 69 and 62 scans).

The next table shows what the rule does. The wrong rays lie in eight blocks around the turn, and they end at 20 to 90 % of the way to the wall. The corridor is 30 by 2.4 m. The hall has the shape of an L of up to 40 by 25 m, with five pillars. Both have 720 rays. The room is the example room with 360 rays. The range noise is 0.01 m, and the start is up to 0.05 m and 0.05 rad off. A cell gives how many of 3000 matches ended more than 30 mm off. The first number is that with the limit taken once, and the second one that with the settled limit (measured with this version).

| Wrong rays | Corridor | Hall | Room |
| --- | --- | --- | --- |
| 0 | 0 and 0 | 0 and 0 | 0 and 0 |
| 15 % | 21 and 33 | 0 and 0 | 0 and 0 |
| 20 % | 161 and 185 | 0 and 0 | 0 and 0 |
| 25 % | 319 and 344 | 0 and 0 | 1 and 1 |
| 30 % | 497 and 520 | 0 and 0 | 1 and 1 |
| 35 % | 647 and 632 | 3 and 0 | 3 and 2 |
| 40 % | 812 and 729 | 43 and 6 | 150 and 64 |
| 45 % | 996 and 851 | 347 and 38 | 792 and 278 |
| 50 % | 1742 and 1209 | 2528 and 307 | 1892 and 784 |

From 35 % on the rule gains in all three. In the corridor it loses below that. [Where the settled limit loses](#where-the-settled-limit-loses) says why.

## Missing rays and bridges

The code gives each ray the weight 1 or 0, and bridges short runs of missing rays in the early stages. The weights are set at the current pose and hold for the tries of the step from it.

Let a and b be the ranges of the two measured rays beside a run. Take a ray between them, at the angle s from the first and t from the second. It meets the edge between their end-points at the range `a * b * sin(s + t) / (a * sin(s) + b * sin(t))` (derived). That is the range of a bridge.

Two settings control the bridges. `widest_bridge_rad` says which run is short, in the scan and in the ring of an earlier scan. `bridges_below_harmonic` says how long the bridges in the scan hold. The trial below had a range noise of 0.03 m, and each of the two scans lost its own rays at random. Each cell gives the change of the mean position error, and the share of matches far off. It covers about 5000 fresh matches (measured).

| Change | Against a scan, 10 % missing | Against a scan, 30 % missing |
| --- | --- | --- |
| the defaults, 0.09 rad and 32 | 0, 0.28 % | 0, 0.86 % |
| no bridge at all | +16.0 +- 4.7, 0.60 % | +40.8 +- 6.4, 2.75 % |
| `widest_bridge_rad` for 1 ray of 360 | +1.0 +- 2.6, 0.24 % | +10.8 +- 5.2, 1.59 % |
| `widest_bridge_rad` for 2 rays | -0.9 +- 1.3, 0.24 % | +3.1 +- 3.6, 1.08 % |
| `widest_bridge_rad` for 8 rays | 0.0 +- 0.0, 0.28 % | +1.3 +- 2.1, 0.96 % |
| no bridges in the scan, but in the ring | +2.4 +- 2.9, 0.40 % | +5.7 +- 4.3, 1.30 % |
| bridges in the scan up to K = 48 | +1.2 +- 1.1, 0.30 % | -0.5 +- 1.2, 0.94 % |
| bridges in the scan in all stages | +1.2 +- 1.2, 0.30 % | -0.9 +- 1.4, 0.94 % |

The bridges in the ring are worth the most. Without them, each missing ray of the earlier scan leaves a gap. The rays of the new scan that pass through this gap find no wall there. In release 1.0.0, which gave the table, these rays stopped at the gap and did not count either. The bridges in the scan itself lower the error only when many rays are missing. How long they hold changes the mean error by about 1 % at most. Runs of 2, 4 and 8 rays cannot be told apart. The default of 0.09 rad stands for 4 rays of 360. The bridges end before the detail is matched, because a straight bridge cuts the corners of a room. Against a map no change moves the mean error by more than 1 % (measured).

At some poses no ray counts. All range differences then have the weight 0, the step is zero, and the stages end where they began. The median and the cost of such a candidate are infinite, so each other candidate is better. When the spread of the result is infinite, the match has no result.

The next table gives the errors with missing rays, at a range noise of 0.03 m and with a right map. In scan matching each of the two scans loses its own rays. Each cell holds the median and the 99th percentile of the position error in millimetres, and the share of matches far off. It covers about 5000 matches (measured).

| Missing | Against a map | Against a scan |
| --- | --- | --- |
| none | 2.4 and 16, 0.00 % | 4.4 and 49, 0.14 % |
| 10 % at random | 2.5 and 17, 0.04 % | 4.9 and 60, 0.24 % |
| 30 % at random | 2.8 and 20, 0.02 % | 6.2 and 96, 0.92 % |
| 10 % in one block | 2.5 and 19, 0.06 % | 4.9 and 77, 0.48 % |
| 25 % in one block | 3.0 and 24, 0.02 % | 6.6 and 162, 2.29 % |

## Three steps that were left out

A development version had three more steps, and the finished version does not have them. The first one moved the end-points of an earlier scan onto straight walls that fit their neighbours, before they became the ring. This lowered the noise of the ring. The second one drew a slanted wall of a grid as one straight line in place of a staircase. The third one moved all walls of a grid together, by up to half a cell, to where they fitted the scan best.

The second and the third step changed the map, each by an assumption of its own. CHORD takes a map as it is given, so they are gone although they made the corrections more accurate.

The first step did harm among many thin things. In the forest of [the part on thin things](#many-thin-things-and-few-rays), 93 % of the matches with 720 rays ended 50 mm or more off with it. Without it that was 51 % (measured at a range noise of 0.01 m).

Leaving the steps out costs accuracy. The table compares the two versions on the same data (measured). [Experiments](experiments.md#this-version-against-release-100) describes the drives.

| Figure | With the steps | Without them |
| --- | --- | --- |
| Odometry in simulation, median over 20 m, 3600 rays at one instant, noise of 0.01, 0.03 and 0.10 m | 0.26, 0.99 and 5.2 cm | 0.51, 2.4 and 24.8 cm |
| Corrections against an exact grid in simulation, median, the same noise | 0.05, 0.09 and 0.24 cm | 0.19, 0.25 and 0.42 cm |
| Corrections against mapped grids in simulation, median, noise of 0.01 m, occupied from 10, 25 and 50 % of the hits | 0.34, 0.37 and 0.40 cm | 0.56, 0.35 and 0.84 cm |
| Lost drives of 120 with a whole turn and 360 rays, the same noise | 1, 6 and 8 | 1, 10 and 20 |
| Odometry on the trucks, median over 20 m, R2000 UHD and LRS-4000 | 3.4 and 5.4 cm | 3.4 and 5.4 cm |

On the trucks, the error over 20 m does not change. Over all accuracy figures of the odometry, the mean ratio of the version without the steps to the one with them is 1.18 for the R2000 UHD and 1.10 for the LRS-4000 (geometric means over 62 and 90 figures).

## The jumps of an earlier scan

The ring of an earlier scan joins the end-points of neighbouring rays. Where the scan jumped from a near wall to a far one, the edge between the two end-points is no wall. The function `scanToReference` marks such an edge as a jump.

### The rule for a jump of an earlier scan

The code leaves the missing rays out first. For each measured ray i it takes the change of the range from the measured ray before it. The edge between the two is a jump when

```
|r_i - r_(i-1)| > limit + beside
limit = limit_deviations * sqrt(2) * s
s     = 1.4826 * median of |r_(i-1) - 2 * r_i + r_(i+1)| / sqrt(6)
```

Here `beside` is the larger of the two changes beside this one that have its sign, and 0 when neither has.

The value s is the deviation of the noise of one range, and it comes from the scan itself. On a straight wall the range changes almost evenly from ray to ray. The second difference `r_(i-1) - 2 * r_i + r_(i+1)` is therefore close to zero there, and holds hardly anything but noise. Let the noise on each range be independent, with the deviation s. The second difference then has the variance `(1 + 4 + 1) * s^2` and the deviation `sqrt(6) * s`. The change between two ranges has the variance `2 * s^2` and the deviation `sqrt(2) * s` (derived). With 4 deviations and a range noise of 0.03 m, the limit is 0.17 m.

- The term `beside` is there for a wall seen at a flat angle. Such a wall can change the range by more than the limit from ray to ray, and the changes beside it are about as large.
- A change of the other sign does not excuse a change. So one ray that is far nearer than both its neighbours gives two jumps. Without the condition on the sign, neither edge would be a jump. A single false near range could then hide a part of the ring behind it.
- A ring of four measured rays or fewer has no jump, because the rule looks at four rays.
- An edge over a run of missing rays can be a jump too. When it is also a gap, it counts as a gap.
- The rule for the slopes of the virtual scan differs. It takes the larger of the limit and the changes beside a change, and here the two are added. With the larger of the two, the steepest change of a slanted wall would be a jump as soon as it exceeds the limit (derived).

A jump is named by the corner at the end of its edge, as a gap is. For example, take a scan of 360 rays. From ray 100 on, 60 rays meet a wall at 2 m, and the others meet a wall at 5 m. Its jumps are 100 and 160 (measured).

### What a cast makes of a jump

With `JumpEdges::unseen`, a ray that stops at a jump becomes unknown. Each run of such rays gets the range of the farther of the two rays beside the run. The range of an unknown ray matters, because the slopes of the virtual scan come from neighbouring rays. With the farther range the virtual scan jumps where the near wall ends, and the slopes cut that jump to the limit.

- A ray through the end of a jump stops at the wall that ends there, because the end-point of a measured ray lies there.
- The search for the heading casts with `JumpEdges::walls`, whatever `jump_edges` says.
- With several earlier scans, a ray that stops at a jump of one ring shows no wall of that ring. Another ring can still give its range.
- A map has no jumps, so a match against a map does not depend on `jump_edges`.

### Why the default is `unseen`

When the scanner moves, some rays see past the end of the near wall, and the virtual rays stop at the jump. The match then moves away from the earlier scan to make the ranges agree, and a path of such matches comes out too long. Simulated drives with a range noise of 0.03 m show this. Two scans that lie 5 m apart came out 22.0 +- 6.1 mm too far apart with the jumps as walls. With the jumps unseen it was 8.6 +- 4.9 mm (measured on a development version, 95 % intervals).

The table compares the two values on single matches against a scan. A negative difference means that `unseen` is better (measured).

| Range noise | Matches | Far off, `unseen` and `walls` | Difference | Mean position error |
| --- | --- | --- | --- | --- |
| 0.01 to 0.10 m | 39860 | 0.84 % and 0.90 % | -0.055 +- 0.077 points | -4.0 +- 0.9 % |
| 0.20 m | 9965 | 15.19 % and 15.80 % | -0.602 +- 0.396 points | -0.8 +- 0.7 % |

The default was chosen earlier by a rule that was written down before the comparison ran. Of twelve comparisons on fresh simulated matches and drives, `unseen` won five and `walls` won none (measured on a development version).

In one simulated case, the RMS position error with the jumps unseen was 0.82 of that with the jumps as walls (measured on a development version).

### Limits of the treatment

- A thin post that one ray meets gives two jumps, although it is a real thing. The rays that stop at these jumps do not count (derived).
- The last edge of a wall seen at a flat angle can be marked when a corner follows. The change after it then has the other sign (derived).
- An edge between two walls stays unmarked when its change lies below the limit. The rays that meet it still count, and the limit on the range differences bounds their pull (derived).
- The rule takes the two measured rays beside a missing ray as neighbours. A wall changes the range about twice as much over two spacings as over one. On a steep wall, the edge across the missing ray can therefore be marked (derived).
- At a range noise of 0.10 m, the treatment can make the heading of a path worse. Over 5 m of path, the heading error was 1.15 +- 0.07 times that with the jumps as walls. On a second set of 120 simulated drives it was 1.06 +- 0.07 times (measured on development versions, 95 % intervals). The second figure does not tell the two apart. The cause is not known.
- When a sensor turns in equal steps, the heading errors of the single matches have the same sign and add up. A virtual range between two points of the ring is a mean of two noisy ranges. At the share t of the edge, its variance is `(1 - t)^2 + t^2` times that of one range, when the noise of the two is independent (derived). Noise therefore favours a pose at which the rays fall midway between those of the keyframe. At a range noise of 0.03 m, a match underestimated a turn by 0.0021 degrees for each degree. When the steps were unequal it was 0.0004 degrees (measured on a development version). At 3600 rays and a range noise of 0.01 m it was 0.00041 degrees (measured on a development version).

## Several earlier scans

A match against several earlier scans joins one virtual scan from each ring, ray by ray. The rule is that the farthest wall counts, and so does each wall at most a margin nearer.

The space in front of the farthest wall was seen to be free. A nearer wall is therefore an edge where no wall stands, or a thing that has moved. The mean of the walls that count takes out a part of the noise of the earlier scans. With three earlier scans of one place, the error from noise falls to `sqrt((1 + 1/3) / 2)` of that with one. This is 0.82, for end-points that keep the noise of their rays (derived).

The margin is the limit that the search for the heading finds from its first scores. That limit is the first measure of the noise that a match has. The virtual scan of the search itself is cast before the limit is known, with a margin of zero. All casts after the search have the same margin, also those of a restart. With a margin that follows the pose, the choice of the pose would compare virtual scans made by different rules.

With more than one ring, the estimate has to lie inside the first one. A ring that does not contain the tried pose takes no part. For both questions a straight edge closes each gap of a ring (`isInsideOneOfSeveral`). The node matches against one keyframe. The covariance has not been checked against several earlier scans.

## The covariance

The code computes a covariance of x, y and heading after the last stage, from the rays within the limit of that stage. It changes no pose and needs no figure for the noise.

### The form of the covariance

The covariance is

```
C   = inverse(A) * B * inverse(A)'
A   = sum of J_i * D_i'
B   = sum of r_i^2 / (1 - h_i) * J_i * J_i'
h_i = J_i' * inverse(sum of J_k * J_k') * J_i
```

`J_i` holds how the range of ray i changes with x, y and heading, from the slopes of the virtual scan. `D_i` holds the same from the slopes of the scan. `r_i` is the range difference of the ray, and `h_i` is its leverage, which the part on the leverage explains. The sums go over the rays within the limit. In the code, `A` is called `bread` and `B` is called `meat`, after the usual name of this shape, which is a sandwich.

The form follows from where the last stage ends. The sum of `J_i * r_i` is zero there. Let e be the error of the pose and `n_i` the noise of the range difference of ray i. Let `D_i` stand for the derivative that its range really has. To first order `r_i = n_i - D_i' * e`, so `e = inverse(A) * sum of J_i * n_i`. For noise that is independent from ray to ray, the covariance of e is `inverse(A) * B * inverse(A)'`. Here `B` sums the variance of `n_i` times `J_i * J_i'` (derived). The true derivative and the variances are not known. The next two parts say what stands in for them.

### The slopes come from two scans

In scan matching the virtual scan is cast against a noisy ring, so its slopes are noisy. With `J_i` in both places, `A` would hold the squares of that noise, and their mean is positive. `A` would then be too large, and the covariance too small. The noise of the scan does not depend on the noise of the ring. It therefore adds nothing to the mean of `J_i * D_i'` (derived). With `J_i` in both places, the errors in x and y were 2.2 times what the covariance predicted. With the slopes of the two scans they were 0.95 and 0.96 times that (measured on a development version).

The slopes of the scan also need a range at a missing ray. On a bridge, the ray takes the range of the bridge. In a wider gap it takes the range of the virtual scan, when that scan has one there. The slopes at the edge of a wide gap then have the noise of the ring in both factors. With many wide gaps, the covariance comes out too small (derived).

### The leverage of a ray

The match moves the pose until the range differences are small, so a part of the noise of each ray goes into the pose. Let J hold the rows `J_i'`, and let `P = J * inverse(J'J) * J'`. The range differences are then `(I - P) * n`. The leverage `h_i` is the entry of ray i on the diagonal of P. When the noise has the same variance on each ray, the mean of `r_i^2` is `1 - h_i` times that variance (derived). The code therefore divides by `1 - h_i`. This correction is known as HC2 (MacKinnon and White, Journal of Econometrics 29, 1985).

The leverages of all rays add up to 3, because a pose has three unknowns. With 360 rays a leverage is 0.008 on average, and with 10 rays it is 0.3 (derived). So the correction matters with few rays.

### When there is no covariance

- The limit is zero or infinite. The last stage does not run then either.
- The rays within the limit do not fix the pose. The code reduces the matrix `J'J` by elimination with full pivoting. A result has no covariance when the least pivot is at most 1.5e-8 times the greatest one, with the heading in the unit that is explained below, or when the matrix `A` has no inverse.
- `1 - h_i` of a ray is below 1.5e-8. Such a ray alone fixes a direction. Its range difference is zero whatever its noise is, and rounding hides what is left. This also covers three rays that fix the pose, because each of them has the leverage 1 (derived). A covariance therefore needs at least four rays.

A second ray can fix the direction too, but only weakly. The leverage of the first ray is then near 1 and not 1, and the result has a covariance. It rests on almost one range difference, so a single one can be far off (derived, not measured).

Both limits are the constant `least_rest`, the square root of the precision of a double. The rounding error of a pivot can be as large as that precision times the greatest pivot, and the one of `1 - h_i` as large as the precision. Of a share below the square root of the precision, less than half of the digits can then be right (derived).

The pivots of x and y have no unit, and the pivot of the heading is in square metres. It grows with the square of the ranges. Before the test, the code therefore gives the heading the unit in which its entry of `J'J` is the mean of the entries of x and y. The size of the room then does not change the share. The entries of x and y keep one common unit. A wall along the x axis leaves nothing but rounding in the entry of x. A unit of its own would make that rounding as large as the other entries, and the match would get a covariance.

Release 1.0.0 compared the least pivot of `J'J` itself with the default limit of Eigen, about 7e-16. The rounding of the sums in `J'J` is larger than that. When all rays met one straight wall, some matches therefore got a covariance made of rounding. The table shows the matches of [the tables with a narrow view](#narrow-matches-against-a-map) without the present limit. All shares are measured, in the unit of the present test.

| Matches with a covariance | Least pivot over the greatest one |
| --- | --- |
| Impossible covariances, with a negative variance or a correlation above 1 | At most 7.0e-14 |
| Covariances that a Cholesky factorisation refuses | At most 9.4e-11 |
| All matches with 180 and 360 degrees against a map, and with 90 degrees against an earlier scan | At least 4.6e-5 |

The present limit takes the covariance from 670 of 18001 matches with 90 degrees, from 326 of 9669 with 120 degrees and from 177 of 9952 with 150 degrees. When no ray is missing at random, none of the matches with 180 degrees or more loses it (all measured).

Of these 1173 matches, 40 had a share above 9.4e-11. The rays fixed their pose weakly, and rounding had changed their variances by 0.5 % at most (measured against sums with more digits). The limit costs them a covariance that was right to that precision. A test of the result instead of the pivots would drop only the 95 impossible covariances. The other 1078 would stay (derived).

### How well the covariance predicts the errors

The error ratio divides each error by the deviation that the covariance of its own match predicts, and takes the robust deviation of these values. It is 1 when the covariance is right, and above 1 when the errors are larger than it predicts. The figure `d2 = e' * inverse(C) * e` takes the three errors together. Its median is 2.37 for Gaussian errors and a covariance that is known exactly (derived). All figures of the table are measured. The standard error of a ratio is 0.01 to 0.03, and up to 0.07 against a wrong map.

| Group | Matches | Ratio in x | In y | In heading | Median of `d2` |
| --- | --- | --- | --- | --- | --- |
| Right map, range noise 0.03 and 0.20 m | 19938 | 0.98 | 0.98 | 0.87 | 2.36 |
| Scan matching, 0.01 m | 9965 | 1.06 | 1.07 | 1.10 | 2.92 |
| Scan matching, 0.03 m | 9965 | 0.86 | 0.88 | 1.04 | 2.69 |
| Scan matching, 0.05 m | 9965 | 0.81 | 0.82 | 0.98 | 2.69 |
| Scan matching, 0.10 m | 9965 | 0.83 | 0.84 | 0.85 | 3.02 |
| Scan matching, 0.20 m | 9965 | 1.09 | 1.09 | 0.81 | 4.98 |
| Scan matching, 0.01 to 0.10 m, `jump_edges` at `walls` | 39860 | 0.95 | 0.95 | 0.99 | 2.94 |
| Scan matching, 0.03 and 0.10 m, 20 % missing at random in both scans | 9970 | 0.90 | 0.90 | 0.97 | 3.10 |
| Scan matching, 0.03 and 0.10 m, 50 % missing at random in both scans | 9970 | 1.06 | 1.06 | 0.98 | 3.90 |
| Right map, 0.03 m, 90 % missing at random, about 36 rays left | 4984 | 1.00 | 0.96 | 0.97 | 3.42 |
| Right map, 0.03 m, 97 % missing at random, about 10 rays left | 4984 | 1.00 | 1.02 | 1.15 | 5.23 |
| Wrong map, range noise 0.03 m | 9969 | 3.04 | 3.07 | 4.62 | 60.7 |
| Wrong map, range noise 0.20 m | 9969 | 1.44 | 1.42 | 1.78 | 12.1 |

- In scan matching the covariance can be wrong in both directions. At a range noise of 0.03 to 0.10 m it is too large. The errors that it predicts in x and y are then 13 to 24 % above the real ones. With the jumps as walls it is about 5 %, over 0.01 to 0.10 m. At 0.01 m it is too small, with ratios of 1.06 to 1.10. At 0.20 m it is too small in x and y, with 1.09, and too large in the heading (all derived from measured ratios). The cause has not been looked for.
- Against a right map, the covariance of the heading is too large by about 15 %. The jumps of the virtual scan are the likely cause. A ray that passes the end of a wall holds the heading more firmly than the slopes say (inferred). Matches in rooms without any jump would settle it.
- Against a wrong map the covariance is far too small, for two reasons (derived). All rays on one wall share the error of that wall, and the covariance counts them as independent. The match also takes up the part of the error of the map that looks like a shift or a turn. No form that sees only the range differences can find that part.
- 109 of the 4984 matches with about 10 rays left had no covariance (measured on a development version that also lowered the noise of the ring).

## The worst matches against a wrong map

The code has no cure for an error of the map. Against a wrong map the largest errors of CHORD are above those of FSM. The covariance shows a caller which results to trust less.

The matches are those of the accuracy tables against a map, 9969 for each group. A worst match ends more than 0.15 m from the true position. The covariance has one direction in the plane along which it predicts the largest deviation. "The tenth" is the tenth of the matches with the largest such deviation, and the nine tenths are the others.

| | Range noise 0.03 m | Range noise 0.20 m |
| --- | --- | --- |
| Noise on the corners of the map | 0.05 m | 0.05 m |
| Position error of CHORD, median, 95th and 99th percentile | 2.5, 11.3 and 28.9 cm | 3.3, 13.4 and 24.0 cm |
| The same over the nine tenths | 2.3, 7.4 and 13.1 cm | 3.2, 11.4 and 19.0 cm |
| Position error of FSM | 3.2, 13.5 and 20.5 cm | 4.6, 16.3 and 22.0 cm |
| The same over the nine tenths | 3.0, 11.5 and 18.0 cm | 4.5, 15.8 and 21.1 cm |
| Worst matches of CHORD | 331 | 384 |
| Of these, in the tenth | 262 | 163 |
| Of these, on the bounds | 199 | 142 |
| Angle between the error and the direction of the largest deviation, worst and other matches | 5 and 35 degrees | 5 and 29 degrees |
| Worst matches of FSM | 366 | 659 |

All figures of the table are measured. The cause is the scene. In a place such as a long corridor, the walls hardly fix the position along one direction. A small error of the map then moves the best fit far along it (derived). Two measurements support this:

- The error of a worst match lies along the direction in which the covariance is largest. At a range noise of 0.03 m, 262 of the 331 worst matches are in the tenth. At 0.20 m it is 163 of 384, which is less than half.
- The search is not at fault. A Python implementation used during development ran 1000 other matches on intel and 1000 on aces. Each worst match among them was run again from the true pose, and 83 % of them ended more than 0.15 m off again. The result of a worst match had a lower cost than the true pose in 96 % of them on intel, and in 93 % on aces (measured).

So a caller can rank its results by that deviation. It cannot read the size of the error from it, because the covariance stays too small against a wrong map. On its worst matches at 0.03 m, CHORD is 22.8 cm off in the median. FSM is 10.0 cm off on them, and the initial estimate 14.1 cm (measured). So on these matches CHORD ends farther from the truth than it began. The library gives no threshold for the deviation, and no part of the code reads it.

## The acceptance test and the restarts

The test exists only for a caller who gives the noise of a range difference. It changes nothing in the first attempt of a match.

- The threshold is `acceptance_deviations` times the noise plus `acceptance_offset_m`. The offset matters only when the noise figure is zero or very small (derived).
- The spread is a mean against a map and a median against a scan. In scan matching, some rays meet places that the earlier scan did not see. Take 240 cases of aces at the true pose, with a range noise of 0.01 m and the jumps as walls. The mean failed the test in 12 % of them, and the median in none (measured with a Python implementation used during development).
- A restart skips the search for the heading, because its pose brings a heading of its own. The bounds stay around the initial estimate.
- The restarts are compared by the least spread, and not by the cost that chooses the pose within one attempt.
- The mean of the test is not cut to a limit. With 360 rays, a range noise of 0.03 m and a right map, the threshold is 0.121 m. Let 5 % of the rays meet things that the map lacks, and be 3 m too short. They alone raise the mean by 0.15 m (derived). Such a match uses up its restarts.

## Results on the bounds

The matcher cuts each step at the bounds around the start of the match. When the pose that fits best lies beyond a bound, the result therefore mostly ends on it.

The node compares each result with the start of its match, and warns when the two are a bound apart along x, along y or in heading. The matcher puts a coordinate on the bound itself, so only rounding lies between the two. The node allows 1e-9 for it, in metres or radians. A bound of 0 is there to hold the result at the start, so no result counts as lying on it. The library does not make this check.

The first measurement asks how often a match ends on the bound when the true pose is out of reach. It has 80000 matches in the example room, a room with a partition, a room of 8 by 5 m and a hall of 30 by 4 m. Half of them ran against a right map and half against an earlier scan, at a range noise of 1 cm. The start is off along x or along y (measured).

| Start off by | Results on the bound | Lowest share of a room |
| --- | --- | --- |
| 0.10 and 0.18 m | 0 of 32000 | 0 |
| 0.25 m | 16000 of 16000 | 100 % |
| 0.35 m | 93 % of 16000 | 78.5 %, in the hall |
| 0.50 m | 92 % of 16000 | 75.3 %, in the hall |

All other results with the start 0.35 m or 0.50 m off were more than 3 cm off and lay within the bounds. Nothing tells them from a good result. The heading bound was not measured in this way.

The second measurement asks the opposite, which is how often a result lies on a bound although the true pose is within reach. It uses the matches of the accuracy tables, whose start is never farther off than the bounds. Each row has about 10000 matches (measured).

| Matched against | Range noise | Results on a bound | Their position error, median |
| --- | --- | --- | --- |
| a right map | 0.03 m | 0.9 % | 0.3 cm |
| a right map | 0.20 m | 6.6 % | 1.7 cm |
| a wrong map | 0.03 m | 12.6 % | 3.7 cm |
| a wrong map | 0.20 m | 15.1 % | 4.0 cm |
| a scan | 0.03 m | 1.9 % | 0.5 cm |
| a scan | 0.10 m | 5.6 % | 2.0 cm |
| a scan | 0.20 m | 8.7 % | 4.2 cm |

With a right map and a range noise of 0.03 m, the start of each result on `bound_xy_m` was at least 0.18 m off. The true pose lay close to the bound, and the noise put the result on it. With a wrong map it is different. Of the 1242 results on `bound_xy_m` at 0.03 m, 273 had a start less than 0.15 m off. The wrong map had moved the best fit to the bound or beyond it.

So a result on a bound is a reason to doubt the pose. It does not prove that the true pose lies beyond the bound, and a result within the bounds proves nothing.

## The keyframe odometry

The class `Odometry` holds the rules that turn single matches into a path. It takes any matcher, so its tests run without the estimator.

- A scan becomes the keyframe when its match lies far enough from the keyframe. The decision uses the result of the match. A result whose error points forward passes the distance a little earlier, so the path can come out a little too long (inferred). A run that decides by the start of the match in place of its result would show how much.
- A keyframe needs a wall, which joins the end-points of two neighbouring rays. Two rays count as neighbours when the angle between them is at most `widest_bridge`. Without a wall no ray of a later scan can count, and each match after it would fail. The caller of the class makes this check, and the node uses `hasWall` for it.
- The first keyframe also has to see enough. A range on the share `keyframe_seen_share` of the rays of its sensor is enough, and so are ranges that go around the sensor (`goesAroundSensor`). Something can cover a sensor at its first scan. As the keyframe, that scan leaves the scans after it a few rays to match, and the error of their matches stays in the path.
- Each later keyframe needs at least the share `keyframe_replacement_share` of the number of ranges of the newest keyframe. A scan that something covers has far fewer, so it does not become the keyframe, and the old one stays. The rule is the same for every field of view. [Which scan can be the keyframe](#which-scan-can-be-the-keyframe) gives the figures behind this rule and the one before it.
- The previous motion is continued along an arc, at the same speed and turning rate. It lasts for the time since the last scan with a pose. Take an arc of unit length that turns by the angle w. Its end lies at `sin(w) / w` along the first heading, and at `(1 - cos(w)) / w` to the left of it (derived). The code finds the length of the arc from the motion, and scales the length and the turn by the ratio of the two times.
- After a match with no result, the previous motion is forgotten. With the start from the previous motion, the next match then begins at the last pose. The wheel pose is not forgotten, so with the start from the wheels the next match begins from the wheels again. Without either, each match begins at the keyframe as always. The rule is needed because a match has no result when its start lies outside the ring of a keyframe without a gap. The continued motion would put each later start still farther out. Without this rule, no scan got a pose after a gap of 10 s with the shipped file. With it, all scans but the first one did (measured).
- After a refused match, nothing changes. The next motion is counted from the last scan with a pose, and so is the time.
- A stamp that does not move forward gives no time between two scans. The match of that scan does not start from a motion and has no speed limit. The scan is not corrected for the sweep either, because the previous motion may belong to another drive. The match begins at the last pose when a start from a motion is switched on, and at the keyframe otherwise. Its stamp becomes the new base. When recordings are played again from their beginning, the wheels jump back with the stamps, and that is why the wheels are left out too.
- When a start from the wheels has no result, the scan is matched once more from the last pose. The wheels can lead out of the ring, for example when the wheel odometry begins anew elsewhere. None of the 300 scans after such a jump got a pose without this rule, and all of them did with it (measured). The odometry then goes on, but the motion beyond the bounds is lost. `leftWheelsOut` tells the caller. The part on [the second match](#when-a-scan-is-matched-a-second-time) gives the other cases.

When each match begins at the keyframe, a scan has to lie within the bounds around the keyframe. So a match can follow a step between two scans only up to `bound_xy_m` less the distance already gone from the keyframe. In the worst case that is `bound_xy_m` less the keyframe distance. When the sensor keeps an even step, the keyframe distance can be half of the bound at most. A shorter step than the keyframe distance then never leads farther than twice that distance, and a longer step makes each scan a keyframe (all derived).

A result within the bounds of a wrong start looks like any other result. After a gap in which the sensor slowed down, the continued motion starts too far on. The match then ends on the bounds or in a wrong place, and the error stays in the path. The node warns of a result on the bounds, and the library leaves that check to its caller. A speed limit does not catch this, because the wrong step is no faster than the drive before the gap. [Limits of odometry mode](odometry-limits.md#the-start-from-the-previous-motion) gives measured examples. The start lies too far on by the change of the speed times the gap. For example, when a sensor stops from 1 m/s at the beginning of a gap of 0.3 s, the start is 0.3 m too far on. That is beyond the bound of 0.2 m (derived).

### Which scan can be the keyframe

The first keyframe has to see enough, and a later one needs enough ranges beside the keyframe before it. This part gives the figures behind the two rules. All of them are measured in simulation, unless they are marked otherwise. A turn has 360 rays, the range noise is 0.03 m, the keyframe settings are those of the shipped file, and the matches start from the previous motion.

The share of the rays of the sensor that have a range cannot tell a covered sensor from a sensor in an open place. Two sets of drives looked for such a share.

- In the first set, nothing covers the sensor, but it drives out of a hall into an open place and sees little there. It has a field of view of 120 to 360 degrees and a range of 5 to 20 m. In 39 of the 84 kinds of drive nearly every drive is lost whatever the rule is, so these kinds say nothing. When a scan below a share of 0.20 could not become the keyframe, no kind lost its path more often. With 0.25 two kinds did, and with 0.50 it was 31 kinds.
- In the second set, something covers a sensor of 180 to 360 degrees for one scan, which is the first scan or one where a keyframe is due. As the keyframe, a covered scan with a range on 40 % of its rays spoiled the path more often in 2 of 32 kinds of drive. With 50 % it did so in none.

So a scan with a range on 20 to 50 % of its rays can be either. The first keyframe asks for the upper end, 0.5, because a sensor that waits for its first keyframe loses time and not its path. A later keyframe cannot ask for it. A narrower sensor that leaves a room would then keep a keyframe that its scans no longer meet.

The number of ranges that the keyframe has does tell the two apart. Something that covers the sensor takes many ranges away at once. A sensor that drives into an open place loses them over several keyframes.

- *Good scans.* Nothing covers the sensor in 72 kinds of drive, with 72 drives each. They lead out of the hall into four places, with fields of view of 120 to 270 degrees and ranges of 5, 10 and 20 m. In 37 kinds more than 7 of the 72 drives keep their path. In these kinds a scan was due as the keyframe 89879 times. It never had less than 0.636 of the ranges of the keyframe before it.
- *Covered scans.* These are the 16 kinds of the second set above in which a later keyframe is covered. As the keyframe, a scan with a range on 33 % of its rays spoiled the path more often than the old keyframe did in 3 of them, and with 40 % in none.

The setting `keyframe_replacement_share` ships as 0.518, the middle between 0.40 and 0.636. It was fixed before this version ran on the drives of the tables below, and it was not changed after them.

Release 1.0.0 has another rule. It asks every keyframe to go around its sensor, so that a covered scan never becomes the keyframe. The same rule loses a narrower sensor that leaves a hall. The next two tables hold both sides, with 72 drives for each figure.

A drive out of a hall and along the front of a building goes on for 18 m, with a range of 10 m. It is lost when it ends more than 1 m off.

| Field of view | Lost with release 1.0.0 | Lost with this version |
| --- | --- | --- |
| 220 degrees | 72 | 0 |
| 200 degrees | 72 | 0 |
| 190 degrees | 72 | 0 |
| 180 degrees | 72, because it gets no keyframe | 0 |

A drive in which one scan is covered goes on for 3 m, and it is lost when it ends more than 0.1 m off. Each cell holds the lost drives when the covered scan keeps a range on 2, 5, 20, 60 and 120 neighbouring rays.

| Place and field of view | Lost with release 1.0.0 | Lost with this version | Lost with a share of 0 |
| --- | --- | --- | --- |
| Room, 360 degrees | 6, 13, 17, 4 and 0 | the same | not run |
| Room, 270 degrees | 4, 19, 7, 6 and 0 | 4, 20, 7, 6 and 0 | 65, 70, 58, 14 and 0 |
| Room, 200 degrees | 7, 14, 7, 0 and 0 | 7, 16, 8, 0 and 0 | 66, 67, 52, 0 and 0 |
| Room, 180 degrees | 72 each, because it gets no keyframe | 4, 15, 8, 0 and 0 | 66, 67, 51, 0 and 0 |
| Corridor, 360 degrees | 15, 24, 21, 9 and 1 | the same | not run |
| Corridor, 270 degrees | 16, 19, 18, 8 and 0 | 17, 18, 18, 8 and 0 | 65, 64, 58, 25 and 0 |
| Corridor, 200 degrees | 15, 21, 16, 8 and 0 | 15, 21, 16, 8 and 0 | 65, 62, 51, 17 and 0 |
| Corridor, 180 degrees | 72 each, because it gets no keyframe | 20, 29, 21, 5 and 0 | 59, 66, 50, 15 and 0 |

The rule does not see a slow cover. In another set of drives, something covers the sensor little by little until 5 neighbouring rays have a range, over 2, 4 or 8 keyframes. A drive goes on for 6 m in a corridor or in a hall, and it is lost when it ends more than 0.1 m off. Every version loses at least 30 of 72 drives in each kind of cover. In one kind of cover this version does worse than release 1.0.0. A sensor that sees the whole turn loses its ranges over 8 keyframes, by the same ratio each time. Each scan that is due as the keyframe then has 0.59 of the ranges of the one before it (derived), so it passes the rule. Of 288 such drives this version lost 282 and release 1.0.0 lost 263. With the rule of release 1.0.0 in its place, this version lost 264. A sensor of 200 degrees in the hall, which lost the same number of rays each time over 4 keyframes, was also worse in one run, with 57 of 72 drives against 46. In a second run it was 56 against 53, so chance can explain that row.

The rule has no way back when ranges go away at once and do not return. The newest keyframe sets the bar, and nothing lowers the bar later. When every later scan has fewer ranges than the bar asks for, the old keyframe stays for as long as the odometry runs. The path is lost when the sensor leaves what that keyframe saw. The next table holds drives of 18 m out of the hall, with a range of 20 m. From the sixth scan on, the named rays have no range. Each cell gives the drives of 144 that ended more than 1 m off.

| Place, field of view and what is left | Lost with release 1.0.0 | Lost with this version | Lost with a share of 0 |
| --- | --- | --- | --- |
| Front, 360 degrees, every second ray | 0 | 115 | 0 |
| Front, 360 degrees, three blocks of 60 rays | 0 | 0 | 0 |
| Front, 360 degrees, three blocks of 66 rays | 0 | 0 | 0 |
| Front, 360 degrees, all but 200 rays around the heading | 144 | 85 | 0 |
| Front, 360 degrees, all but 200 rays behind | 144 | 144 | 0 |
| Front, 270 degrees, every second ray | 0 | 144 | 0 |
| Front, 270 degrees, all but 150 rays around straight behind | 1 | 0 | 0 |
| Yard, 360 degrees, every second ray | 0 | 140 | 0 |
| Yard, 360 degrees, three blocks of 60 rays | 0 | 140 | 0 |
| Yard, 360 degrees, three blocks of 66 rays | 0 | 0 | 0 |
| Yard, 360 degrees, all but 200 rays around the heading | 144 | 130 | 0 |
| Yard, 360 degrees, all but 200 rays behind | 144 | 129 | 29 |
| Yard, 270 degrees, every second ray | 6 | 138 | 0 |
| Yard, 270 degrees, all but 150 rays around straight behind | 55 | 113 | 113 |

In the rows that lose more than half of their drives with this version and few or none with a share of 0, the odometry had one keyframe from the beginning of the drive to its end. With a share of 0 it had 33 to 35 (mean of each row). Release 1.0.0 has the same weakness where one large block goes away, because no later scan goes around the sensor. It does not have it where rays are left on all sides. In the last row of the table the rule plays no part, because both shares give the same drives.

A sensor that starts in an open place can wait for its first keyframe for long. In front of the building, a sensor of 180 to 200 degrees with a range of 10 m saw a share of 0.45 to 0.47. None of the 72 drives of 10 m along the front got a keyframe. In a yard with seven boxes of 1 m, a sensor of 180 or 190 degrees saw a share of 0.39 to 0.42, and none of its drives got one either. Release 1.0.0 gives these sensors no keyframe there as well. Of 1728 drives that start in an open place, each one without a keyframe had none with release 1.0.0 either. A `keyframe_seen_share` of 0.35 lies below each of these shares, so with it the first scan becomes the keyframe (derived). A sensor that sees the whole turn drove along the front of a building with that value, with nothing on its other side and a range of 10 m. Its first scan had a range on 44 to 45 % of its rays. After 25 m none of 24 drives was more than 1 m off, and the median error was 0.06 m.

In two places, a narrower sensor loses its path more often than with release 1.0.0 although nothing covers it. The next table has two runs of 72 drives in each cell. Each drive leaves the hall and goes on for 18 m, and it is lost when it ends more than 1 m off. The last column shows this version with the rule of release 1.0.0, by which each later keyframe goes around its sensor.

| Place, field of view and range | Lost with release 1.0.0 | Lost with this version | Lost with the rule of release 1.0.0 |
| --- | --- | --- | --- |
| One bare straight wall, 270 degrees, 10 m | 49 and 50 | 70 and 70 | 64 and 67 |
| Yard with seven boxes, 220 degrees, 10 m | 41 and 28 | 47 and 53 | 14 and 14 |
| Yard with seven boxes, 220 degrees, 20 m | 42 and 29 | 53 and 51 | 20 and 18 |

In the yard, the rule for a later keyframe causes the loss. With the rule of release 1.0.0, this version loses fewer drives there than release 1.0.0 does.

Along the bare wall, no range tells the position along it, and every version loses that position soon after the last corner is out of range. Each of the 72 drives of the first run was more than 1 m off at some scan, with release 1.0.0, with this version and with the rule of release 1.0.0. The poses wander after that, so the count at the last scan depends on where they happen to be. Over the last 5 m, 60, 67 and 65 of the 72 drives were off on average, in the order of the table. A single match is no worse than in release 1.0.0. At the first match of each drive that was more than 0.1 m off along the wall, this version was 0.19 m off, and release 1.0.0 was 0.18 m off from the same start (medians). The size of the error at the end is what differs. This version takes new keyframes along the wall, and the errors add up. After 18 m their median is 24 m, against about 6 m with release 1.0.0 and with its rule.

For a sensor that sees the whole turn, with the same range of 10 m, this version is worse than release 1.0.0 along this wall. The rule for the comparison was set before the drives, and this version did not pass it here. Such a sensor loses its position after about 15 m with both versions, and with this version it then goes wrong faster. The next table holds four runs of 72 drives. The last column shows this version with the rule of release 1.0.0 for a later keyframe.

| Figure for the four runs | Release 1.0.0 | This version | With the rule of release 1.0.0 |
| --- | --- | --- | --- |
| Lost drives of 72 | 62, 56, 61 and 58 | 69, 71, 68 and 70 | 67, 68, 68 and 67 |
| Median error at the end | 2.7, 2.5, 3.1 and 3.1 m | 9.3, 10.7, 10.0 and 10.6 m | 5.2, 6.0, 5.1 and 5.6 m |

The rule for a later keyframe makes the error at the end larger. With the rule of release 1.0.0, the sensor kept its keyframe from about 14.5 m on until the end of the drive. This version took 18 to 21 new ones in the last 5 m (medians of the first three runs). No match fixes the position along the wall there, so each new keyframe carries the error of the one before it and adds its own (inferred). The drives agree with that. The more keyframes a drive took there, the farther off it ended, with a rank correlation of 0.81 to 0.87.

The start of the matches also makes the drives worse than with release 1.0.0. When a match starts outside the ring of the keyframe, with its gaps closed by straight lines, release 1.0.0 gives the scan no pose. This version matches it. A trial took this version, gave such scans no pose and used the rule of release 1.0.0 for a later keyframe. It lost 51, 55 and 51 drives in the first three runs. The match of such scans keeps the path in other open places, as the next table shows for 72 drives in each cell and a sensor that sees the whole turn.

| Drive and range | Lost with release 1.0.0 | Lost with this version | Lost in the trial |
| --- | --- | --- | --- |
| Out of the hall, along a front 8 m away, 10 m | 72 | 0 | 72 |
| Out of the hall, along a front 16 m away, 20 m | 35 | 0 | 17 |
| Out of the hall, along the near front, 10 m | 19 | 0 | 26 |
| Start before the near front, 10 m | 38 | 0 | 42 |
| Out of the hall, along the bare wall, 10 m | 56 | 71 | 55 |

The covariance does not tell of a lost position along a wall. The noise of the keyframe makes the bare wall look rough, so about 100 rays of such a match seem to fix the position along it. The covariance then gives a deviation of 0.05 m in the median, and release 1.0.0 gives the same. With a keyframe without noise, this version gives 66 m.

Drives that start in the yard have the same weakness. With 220 degrees and 10 m, release 1.0.0 lost 42 and 41 of 72 drives and this version 52 and 49. Chance can explain the difference in each of these two runs.

Two kinds of test in `test_odometry.cpp` drive the real matcher to hold the rule for a later keyframe. The errors below are those over 100 seeds of the noise, and the tests use one seed.

- A sensor of 360, 270 or 200 degrees is covered for one scan and ends at most 0.006 m off. With a share of 0 it ends 0.23 to 0.24 m off in the median. A covered scan can get a good pose by chance, so in 6, 3 and 2 of the 100 seeds it then ends less than 0.02 m off, which the test allows. With the seed of the test it ends 0.08 m off.
- A sensor of 200 degrees that leaves a hall ends at most 0.19 m off, also with a share of 0.8. With a share of 0.9 it keeps an old keyframe and ends at least 2.4 m off. With the rule of release 1.0.0 it is at least 0.58 m. The test allows 0.5 m.

### When a scan is matched a second time

The odometry matches a scan from the last pose too when the start from a motion can be wrong. This part says when it does so, and [the next part](#the-choice-between-two-matches) says which match it keeps (both read from the code).

- The start from the wheels or from the previous motion lay outside the ring of the keyframe (`starts_outside`), and the first match has a result. Such a result can be right. A sensor that does not see behind itself can drive backwards out of the area that its keyframe saw. The result can also be wrong, because a match from a wrong start can end near that start.
- The first match started from the wheels and has no result. A match from the previous motion without a result gets no second match. The scan then gets no pose, and the odometry forgets that motion.

A match that is faster than the limits is left out before the choice. When every match with a result is too fast, the scan gets no pose.

The settings `match_reach_m` and `match_reach_rad` say how far a match can move its start. The node sets them from `xy_bound` and `t_bound`. They decide only whether `leftWheelsOut` or `leftPreviousMotionOut` tells of a scan whose second match was kept. A kept pose within reach of the first start agrees with the motion as far as a match can tell. `leftWheelsOut` also tells of a scan whose match from the wheels had no result.

A second match costs the time of a match and is seldom kept. On four recordings of two trucks, 47 % of the scans were matched twice with a view cut to 270 degrees, and 51 % with 180. The share is 4 to 46 % on the truck with 3600 rays and 81 to 96 % on the truck with 9000 rays. One second match of 13237 was kept. The shipped file was also run on 216 simulated drives at a range noise of 0.03 m. With 360 degrees, 5.8 % of the scans were matched twice. It was 9.2 % with 270 degrees and 18.7 % with 90. The match from the last pose was kept in 0, 7 and 234 of about 256000 scans (all measured on a development version).

The table shows what the second match gains. The same 216 drives ran with a private copy of the code that matches a scan again only when the match from the wheels has no result. The wheel odometry is exact. In the rows with a jump, it jumps backwards once, at half of the drive. A drive is lost when it ends more than 1 m off, and the range noise is 0.03 m (all measured).

| Field of view and start | Lost without the second match | Lost with it |
| --- | --- | --- |
| 270 degrees, the shipped file | 27 | 27 |
| 180 degrees, the shipped file | 38 | 38 |
| 120 degrees, the shipped file | 80 | 78 |
| 90 degrees, the shipped file | 173 | 164 |
| 270 degrees, from exact wheels | 18 | 18 |
| 180 degrees, from exact wheels | 24 | 24 |
| 270 degrees, from wheels that jump by 1 m | 69 | 19 |
| 180 degrees, from wheels that jump by 1 m | 75 | 23 |
| 270 degrees, from wheels that jump by 5 m | 216 | 18 |
| 180 degrees, from wheels that jump by 5 m | 214 | 23 |

So the second match protects a start from the wheels when a jump leads backwards into the blind sector. Jumps in other directions were not run, and neither were wheels that jump under a sensor that sees the whole turn. With 270 degrees, release 1.0.0 lost 18, 61 and 27 drives without a jump, with 1 m and with 5 m (measured). With the shipped file, which starts from the previous motion, only the row with 90 degrees differs beyond its 95 % interval.

The previous motion can lead too far on when the scans have a gap. The next table has the shipped file and one gap at half of the drive. In the first two columns of results the sensor stops at once and stands still during the gap. In the last one it drives on. Each cell gives the lost drives of 216 without and with the second match, at a range noise of 0.03 m (all measured).

| Field of view | Stands still for 2 s | Stands still for 10 s | Drives on for 2 s |
| --- | --- | --- | --- |
| 360 degrees | 116 and 115 | 129 and 123 | 45 and 45 |
| 270 degrees | 128 and 116 | 128 and 116 | 68 and 65 |
| 180 degrees | 139 and 118 | 138 and 115 | 81 and 81 |

When the sensor stands still, the difference lies beyond its 95 % interval in every row but the one of 360 degrees and 2 s. When it drives on, no difference does. So the second match saves some drives with the shipped file too. More than half of the drives in which the sensor stands still are lost all the same. With the second match, 349 drives of the first column were lost. In 331 of them, the scan after the gap was matched once and got a pose (measured). Its start therefore lay inside what the keyframe saw (derived). Release 1.0.0 is no better after such gaps. With 360 and 270 degrees it lost 117 and 127 drives in the first column, 127 and 128 in the second, and 45 and 64 in the third (measured).

### The choice between two matches

When a scan was matched twice, the code keeps the match from the motion unless the one from the last pose fits better by more than the noise of the scan explains. This part gives the two limits behind that sentence.

The first match starts from the motion and the second from the last pose. The noise of the scan always makes one of the two figures a little lower. In a bare corridor whose ends are out of range, both matches fit equally well at different places. A choice by the lower figure alone would then take the last pose in about half of the scans, and the motion of those scans would be lost.

Let n be the number of rays of the scan with a range. The spread m of a match is the median of its n absolute range differences `a_i`, and a ray that does not count has an infinite one. The overlap p is the share of the n rays that count. The second match fits better when

```
m_1 - m_2 > sqrt(M_1^2 + M_2^2)    M = limit_deviations * 1.4826 * median of |a_i - m| / sqrt(n)
```

When fewer than half of the rays count in both matches, both spreads are infinite. The second match then fits better when

```
p_2 - p_1 > sqrt(P_1^2 + P_2^2)    P = limit_deviations * sqrt(p * (1 - p) / n)
```

A finite spread always beats an infinite one, because then most of the rays speak for one match and not for the other. With equal deviations the first limit is `limit_deviations * s * sqrt(1 / n_1 + 1 / n_2)`, the form that the search for the heading has. The rule has no setting of its own.

Both formulas take the two figures as independent. They are not, because both come from the same scan. The variance of a difference is the sum of the two variances less twice their covariance, so the sign of the covariance says in which direction the formula errs (derived).

- The two medians hold the noise of the same rays. Where the same rays count in both matches, this noise moves both medians the same way and the covariance is positive. The limit is then too wide, and the code keeps the motion a little more often than the noise asks for.
- The covariance of the two shares is `(p_12 - p_1 * p_2) / n`, where `p_12` is the share of the rays that count in both matches. When mostly the same rays count, it is positive and the limit is again too wide. When different rays count, it is negative and the limit is too narrow, so the code leaves the motion too easily. With both shares below one half, the true deviation is at most `sqrt(2)` times the one of the formula. The 4 deviations of the default are then at least 2.8.

Two more assumptions make the limits too narrow. The median of the absolute values of Gaussian noise with the deviation d has the deviation `0.79 * d / sqrt(n)`, and the formula gives `0.59 * d / sqrt(n)`. The 4 deviations of the default are therefore 3.0 deviations of the median (derived). The formulas also take the rays as independent of each other. Neighbouring rays often count or fail to count together, for example behind one corner, so fewer than n of them speak for themselves. How many fewer has not been measured.

Two tests drive the real matcher through a bare corridor, once from the wheels and once from the previous motion. They allow at most 5 % of the scans to keep the match from the last pose. Over 100 seeds of the noise, the greatest number was 1 of 101 scans from the wheels and 1 of 251 from the previous motion. With the lower spread alone as the rule, the least number was 47 and 66 (all measured). The bound lies between the two.

### Distance lost in corridors, compared with release 1.0.0

In some kinds of corridor drive, this version reports a distance that is more than 10 % off more often than release 1.0.0 does. This part gives the figures. The comparison was made with an earlier form of this version, before the rule for the last ray before a gap and the rules for a covered sensor had their present form. The cause of these losses is not known.

Both versions went through the same simulated drives (all figures of this part are measured). The corridors were straight, with a sensor of 360 rays, a range of 20 m and a range noise of 0.01, 0.03 or 0.10 m. In one family no end of the corridor was ever in range. The second family was the same, with one niche in each long wall near the start, 1 m wide and 0.3 m deep. The third had corridors of 15 to 40 m. The sensor saw 360 or 270 degrees and looked ahead or back. The matches started from the previous motion, from exact wheels, or from wheels whose steps are 5 % too long. This makes 36 kinds of drive, with 108 or 288 drives each and 6048 in all. In such corridors the scans say little about the position along the corridor, so many drives fail with both versions.

The rule was set before the drives were run. A kind counts as worse when more of its drives fail, or when its median error is higher, by more than two standard errors over the paired drives and by more than a least size. Eight kinds and one group of kinds, where a loss was most likely, had a test of their own, and none of them was worse. Of the other 28 kinds, three were worse. The rule allowed two, because chance alone gives three or more in only 2.1 % of the cases. So the earlier form did not pass.

The three kinds have the niches and a start from the wheels. Each has 108 drives, and the brackets are 95 % intervals of the change that the earlier form brought.

| Drive | Drives more than 10 % off, release 1.0.0 | Earlier form | Change in points | Present form |
| --- | --- | --- | --- | --- |
| 270 degrees, looking back, exact wheels | 92 | 99 | +6.5 (0.9 to 12.0) | 98 |
| 270 degrees, looking back, wheels 5 % too long | 89 | 96 | +6.5 (0.0 to 13.9) | 95 |
| 360 degrees, looking ahead, wheels 5 % too long | 67 | 79 | +11.1 (1.9 to 20.4) | 80 |

Over all 6048 drives, 2883 were more than 10 % off with release 1.0.0, 2906 with the earlier form and 2900 with the present form. By the rule above, the present form is worse than release 1.0.0 in the last two of the three kinds. These drives had been used once already when the present form went through them, so its figures are no second test.

### Why the shipped file starts from the previous motion

The shipped file takes a new keyframe every 0.50 m or 5 degrees and starts each match from the previous motion. Four settings were compared on the same simulated scans, and this part gives the figures (all measured).

There are 216 drives of at least 40 m, with 10 scans per second, 360 rays and no speed limit. They are spread evenly over nine families of maps. These are two kinds of room, halls, five kinds of corridor, and rooms made from public datasets. One kind of corridor has bare walls, and another has small rooms behind open doors. The top speed of a drive is 0.2 to 1.5 m/s. The sensor turns on the spot and in arcs, and stops now and then. A drive is lost when its last pose lies more than 1 m from the truth. A step is wrong when it is longer than twice the true step plus 5 cm, or turns more than twice the true turn plus 2 degrees.

Each cell of the table holds three figures, for a range noise of 0.01, 0.03 and 0.10 m. The position error is that of the motion over 5 m of path, as the median and the 90th percentile.

| Setting | Lost drives | Drives with three wrong steps in a row | Position error over 5 m |
| --- | --- | --- | --- |
| Previous motion, 0.50 m, as shipped | 1, 9 and 16 | 0, 2 and 14 | 0.4 and 1.3 cm, 1.6 and 5.0 cm, 7.7 and 21.9 cm |
| Keyframe, 0.10 m | 8, 1 and 17 | 0, 2 and 9 | 0.9 and 3.3 cm, 2.4 and 8.0 cm, 12.0 and 33.3 cm |
| Keyframe, 0.15 m | 42, 36 and 40 | 2, 2 and 15 | 1.7 and 64.7 cm, 4.4 and 51.9 cm, 15.1 and 59.9 cm |
| Previous motion, 0.10 m | 1, 10 and 30 | 0, 2 and 19 | 0.9 and 3.3 cm, 2.8 and 9.8 cm, 16.4 and 43.9 cm |

Every scan after the first one got a pose with each setting. A result on the bounds, of which the node warns, does not tell the lost drives apart. With the shipped setting, 5 of the 26 lost drives had one, and so had 27 of the 622 others. With the start at the keyframe every 0.10 m it was 20 of 26 lost drives and 270 of 622 others. With 0.15 m it was all 118 lost drives and 417 of 530 others. No run of wrong steps went on to the end of a drive. The longest one had 13 steps.

The shipped setting has the least position error of the four at each noise. The fourth row has the same start with a keyframe every 0.10 m, and its errors are about twice as large. So the longer keyframe distance is worth having, and it needs a start from a motion.

The start at the keyframe has a ceiling on the speed. The next table gives the lost drives of 72 of these drives at 5, 20 and 40 scans per second. The range noise is 0.03 m.

| Setting | 5 scans per second | 20 | 40 |
| --- | --- | --- | --- |
| Previous motion, 0.50 m, as shipped | 1 | 2 | 1 |
| Keyframe, 0.10 m | 11 | 1 | 1 |
| Keyframe, 0.15 m | 28 | 1 | 1 |
| Previous motion, 0.10 m | 1 | 2 | 2 |

All 11 drives that the start at the keyframe with 0.10 m lost at 5 scans per second had a top speed above 1 m/s. That setting also falls behind in corridors with bare walls at a range noise of 0.01 m. The distance came out 2.9 % too short there, and 6 of 24 drives were lost. The shipped setting lost none of them. A keyframe distance of 0.15 m fails at 10 scans per second, because it is more than half of the bound (derived).

The shipped setting has two weak points. The first one is a gap in the scans in which the sensor brakes, or a long gap in which it stands still. The next table compares it with the start at the keyframe every 0.10 m. Each row has 60 drives, at a range noise of 0.03 m. The error is that of the motion since the last scan before the gap, 5 s after the gap. Each cell holds the median and the 90th percentile.

| In the gap the sensor | Gap | As shipped | Keyframe, 0.10 m |
| --- | --- | --- | --- |
| keeps its speed | 1 s | 1.7 and 5.9 cm | 62 and 126 cm |
| keeps its speed | 2 s | 1.3 and 8.1 cm | 179 and 331 cm |
| keeps its speed | 5 s | 5.1 and 26 cm | 428 and 697 cm |
| keeps its speed | 10 s | 31 and 102 cm | 860 and 1417 cm |
| brakes to a stop at 1 m/s^2 | 1 s | 25 and 35 cm | 17 and 68 cm |
| brakes to a stop at 1 m/s^2 | 2 s | 120 and 174 cm | 17 and 76 cm |
| brakes to a stop at 1 m/s^2 | 5 s | 378 and 593 cm | 18 and 76 cm |
| brakes to a stop at 1 m/s^2 | 10 s | 675 and 1220 cm | 17 and 75 cm |
| stands still throughout | 10 s | 0.5 and 67 cm | 0.5 and 1.2 cm |
| stands still throughout | 60 s | 105 and 445 cm | 0.3 and 1.1 cm |

The second weak point is turning on the spot in small rooms. In the drives through small rooms at a range noise of 0.03 m, the shipped setting turned 0.31 % of the true turn too far. The start at the keyframe with 0.10 m turned 0.07 % too far. The shipped setting lost 8 of these 24 drives, and they are 8 of its 9 lost drives at that noise. In these drives each about-turn goes the same way round, so the errors add up in one direction. With the direction of each about-turn drawn at random, it lost 4 of 24, and the start at the keyframe with 0.10 m lost none.

The start from the wheel odometry was not part of this comparison.

## A sensor that moves during a scan

The function `scanFromOnePose` takes the motion of the sensor out of a scan. The class `Odometry` calls it when `corrects_sweep` is on, and the node calls it itself in amelioration mode. The part [A scanner that moves during a scan](chord.md#a-scanner-that-moves-during-a-scan) explains the idea.

The figures of this part come from two development versions. "On the library" means the matching code of version 1.0.0 with this correction added. "On the node" means a node that has this correction. The figures of both come from simulation, unless the text names recordings.

### Where an end-point goes

Take a ray with the unit vector u and the range r. Let t be its time, counted from the instant whose pose the scan gets. The sensor has the velocity v along its own axes and turns at the rate w, counter-clockwise. Between the instant and the ray it moves by `t * v` and turns by `t * w`. Seen from the pose at the instant, the end-point lies at (derived)

```
p = t * v + turned(r * u, t * w)
```

An end-point that was measured after the instant moves the same way as the sensor. One that was measured before it has a negative t and moves the other way.

The code does this along the axes of the rays. Ray 0 points straight behind the sensor, so the x axis of the rays points against the heading. That frame is the frame of the sensor after half a turn. Half a turn changes the sign of each vector and leaves the turning rate as it is. So the code moves an end-point by `-t * v` and turns it by `+t * w` (derived).

Let `a` be the part of the moved end-point along its turned ray, and `b` the part to the left of it. For a scan of n rays the end-point then has (derived)

```
range = sqrt(a^2 + b^2)
place = i + (t * w + atan2(b, a)) * n / (2 * pi)
```

- The place is hardly ever a whole number. The end-point goes to the nearest ray, and its range changes along the wall by the rest of the way.
- The slope of the wall is the smaller of the two changes of the range beside the ray, and 0 when their signs differ. It therefore does not reach across a jump, and it needs no threshold.
- When several end-points go to one ray, the nearest one counts, because it hides the others. A ray to which none goes is missing.

The end-points have to be laid out again. A correction that changes the ranges and leaves each ray in its place gains almost nothing. Single matches without noise, with a turn of the scanner in 80 ms, gave these mean position errors (measured on the library):

| Form of the correction | Mean position error |
| --- | --- |
| None | 2.58 cm |
| Only the ranges change | 2.55 cm |
| Each end-point goes to the nearest ray | 0.031 cm |
| The range also follows the wall to that ray | below 0.001 cm |

### What the velocity leaves out

A sensor that drives and turns at once follows an arc. `scanFromOnePose` takes the motion until a ray as `t * v`, which is a straight line. The end of the arc lies beside the end of that line. To first order the distance is half of `t^2` times the speed times the turning rate (derived).

The node knows the places of the sensor at two times and needs the velocity between them. The chord of an arc points the way that the sensor faces after half of the turn. The node therefore turns the motion back by half of the turn and divides it by the time. This half-turn form takes the chord to be as long as the arc. The chord is shorter by the squared turn over 24, as a share of the arc. That is 0.04 % at 0.1 rad (derived). `Odometry` computes the velocity between two poses from the arc itself, without this error.

A sensor that is mounted upside down sees the mirror image of its surroundings. The function `sensorInWheelOdometry` gives the motion in that image, while amelioration mode takes the angles of the rays as seen from above. The node therefore changes the sign of y and of the turning rate before it corrects the scan.

### How the times become one line

`RayTimes` holds the time of ray 0 and the time from each ray to the next one counter-clockwise. The times of all laid-out rays are therefore one straight line. A scan that begins straight ahead would break this line at its first ray, by the time of a whole turn.

The function `layOutWithTimes` of the node turns the layout until the line has no break. The first ray of the scan becomes ray 0. When the scan runs clockwise, its first ray becomes the last ray of the layout, and the time from ray to ray is negative. The turn goes into `turn_rad` of the layout, and the node takes it off the heading of the result. The velocity goes into the same turned frame. For a scan without times, the layout is the one of `layOutScan`, whose turn is at most half the angle between two rays.

In amelioration mode the layout can have any turn, because each correction stands alone. In odometry mode the turn has to stay the same from scan to scan. `Odometry` sees the heading of the sensor plus the turn of the layout. It takes a change of that turn for a motion of the sensor, and corrects the next scan by that motion. This is why an `angle_min` that changes from scan to scan harms the odometry.

### Why the odometry counts the times from the middle

`Odometry` takes the velocity from its last two poses. An error of a pose therefore enters the correction of the next scan, and can grow from scan to scan. The choice of the instant decides whether it does.

Let `e_k` be the error of pose k in one direction. Let c be the mean time of the rays after the instant, as a share of the time between two scans. Each ray counts in this mean by its weight in the match for that direction. A wrong velocity moves the pose by its error times the mean time. Without noise this gives (derived)

```
e_k = -c * (e_(k-1) - e_(k-2))
```

The error dies out when c lies between -1 and 1/2. At c = 1/2 one root of the equation is -1, so an error changes its sign from scan to scan and keeps its size. Above 1/2 it grows.

- Times that count from the first ray give c = 1/2 when all rays have the same weight. In each direction in which the late rays have more weight, c is larger and the odometry runs away.
- Times that count from the middle give c = 0 when all rays have the same weight. Let a turn of the scanner take no longer than the time between two scans. No weights can then bring c outside of -1/2 to 1/2, so the error dies out for all weights (derived).

The next table shows both. The node ran on a simulated circle at 1 m/s and 0.5 rad/s. The sensor stood still for 0.3 s and then drove at full speed at once. There were 10 scans per second with 360 rays and a range noise of 1 cm. The instant is given as a share of the turn, from the first ray at 0 to the last ray at 1. The error is the largest position error over the drive, against the true pose at that instant. With scans that a standing sensor took it was 0.0043 m (all measured on the node).

| Instant | 0 | 0.1 | 0.2 | 0.3 | 0.4 | 0.5 | 0.6 | 0.8 | 1 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Largest error, m | 8.061 | 2.327 | 0.033 | 0.023 | 0.013 | 0.0044 | 0.009 | 0.028 | 0.047 |

At the instant 0.1, equal weights would give c = 0.4, and the error would die out. It did not, so the late rays had more weight in some direction on that drive (inferred). The weights of the rays on that drive would settle it.

The noise of the poses also goes into the velocity. For independent noise the variance of a pose grows by the factor `(1 - c) / ((1 + c) * (1 - 2 * c))` (derived). On two recordings of a truck that stands, c was at most 0.18 in size (measured on the library). That gives at most 9 % more variance (derived).

`Odometry` therefore returns the pose in the middle of the scan, and the node takes it back to the stamp. The way back is the arc from the last pose at a stamp to the pose in the middle, at constant velocity. `Odometry` never sees the pose at the stamp, so this step feeds nothing back. Three kinds of poses stay in the middle of their scan. For two of them no velocity is known. One is the pose of the first scan. The other is the pose of a scan whose stamp is not later than the last one. The node takes the middle of the scan as the time of such a pose, so the velocity of the next message covers the right time. The third is the pose of a scan whose ray times fail the check of the next part. The node then knows no right time for the middle, and takes the stamp.

The middle as the time of such a pose has a price, which shows after a stamp that jumps back. On the circle of the table the stamps jumped back by 5 s at one scan. The next table gives the errors of that scan and of the two after it, with the stamp and with the middle as the time of its pose (measured on the node).

| Time of the pose | Error of the three poses, mm | Speed in the three messages, m/s |
| --- | --- | --- |
| Its stamp | 39.2, 3.6, 1.3 | 0, 0.64, 0.95 |
| The middle of its scan | 39.2, 12.5, 6.6 | 0, 0.97, 1.06 |

The true speed is 1 m/s. The node takes the middle, because a speed that is a third too low misleads whoever reads it, and an error of 12.5 mm is a quarter of what the sensor drives in half a turn of the scanner. The errors have one cause. Both the scan at the jump and the scan after it are matched as they came. The first held at about 0.39 of its turn and the second at about 0.36, while the node takes both for the middle (derived from the figures of the table). So it takes the second pose back too far. With the stamp as the time of the first pose it took the second one back by less, and the two faults nearly cancelled in the pose but not in the speed.

Amelioration mode has no such loop, because its velocity comes from the wheel odometry. There the times count from the stamp.

### Ray times that are too long

Rays that take longer than the time between two scans can bring c beyond 1/2, and then the odometry runs away. A driver that writes `time_increment` in another unit gives such times. The next table gives the largest position error on the simulated circle, with a `time_increment` that is too large by a factor and without the check that follows (all measured on the node). With the setting off the error was 0.051 m. The drive is one simulated drive, and c depends on the rays that carry the match, so the odometry can run away at another factor elsewhere.

| Factor | 1 | 1.5 | 2 | 2.5 | 3 | 4 | 5 | 9 | 1000 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Largest error, m | 0.007 | 0.021 | 0.060 | 1.55 | 3.45 | 3.93 | 6.83 | 5.27 | 3.88 |

In odometry mode the node therefore compares the time that the rays of a scan take with the time since the stamp of the scan before it. When the first is more than `greatest_sweep_intervals` times the second, the node warns and matches the scan as it came. The constant is 2. Above it, half of the rays' time is also longer than the time between two scans, so the pose of the first scan would come after the second scan (derived). That is not what makes the odometry run away. With the pose of the first scan at its stamp and no check, the drives with the factors 2.5 and 3 gave the same errors (measured). Right times stay below the constant when the stamps are even enough. On recordings of two trucks the rays took up to 1.00 and 1.59 times the time between two stamps, over 13754 and 5540 scans (measured). The second driver stamps its scans unevenly.

A right scan above the limit loses its correction. Its pose stays near the middle of the scan, about half a turn of the scanner ahead of the poses beside it, and the velocity of the next messages is wrong. On the simulated circle at 1 m/s, one scan was matched as it came among scans that were corrected. The error went from 1 mm to 39 mm, and then to 13, 4 and 3 mm. The velocities of that scan and of the next three were 1.39, 0.74, 0.90 and 0.98 m/s. With right ray times and every 20th stamp late by 55 ms, the scan after a late one came 0.045 s after it by the stamps. The node matched that scan as it came. Its pose was 50 mm off and its velocity was 3.10 m/s. Without the check the same scan was 23 mm off, and its velocity was 1.46 m/s. So more than half of that error comes from the check (derived). With the setting off the scan was 26 mm off, and its velocity was 2.23 m/s. The mean error over the drive was 5.5 mm with the check, 3.4 mm without it and 18.1 mm with the setting off (all measured on the node).

The first scan has no scan before it, so its wrong times show at the second one. By then the node has placed the pose of the first scan in the middle of that scan, which can lie long after the second one. The node therefore moves the time of that pose back to the stamp. When a stamp is not later than the one before it, no time lies between the two scans, and the node checks nothing. `Odometry` matches such a scan as it came, so wrong times do not reach the match. The exception is a scan whose stamp is not later than that of a scan which `max_speed` or `max_turn_rate` has just refused, but later than that of the last scan with a pose. `Odometry` counts from the latter, so it finds a time between the two and corrects the scan. After a gap or a lost scan the time between the two stamps is longer, and wrong times that are shorter than twice that time pass the check. [The parameter page](parameters.md#corrects_sweep) gives the errors.

### What an uncorrected scan does to the odometry

A scan and its keyframe are bent alike when the sensor moves at the same velocity and with the same heading. The two bends then cancel. They do not cancel when the sensor turned by the angle b since the keyframe.

Let T be the time of one turn of a scanner that turns counter-clockwise. A direction in the room then comes earlier in the new scan than in the keyframe, by `T * b / (2 * pi)`. The match is off by the motion of the sensor in that time. With a turning rate w the angle b grows as `w * t`. The heading therefore drifts at the rate `-T * w^2 / (2 * pi)` (derived). This rate has the same sign for left and right curves, so the drift adds up. It holds no fitted number.

The table compares this rate with recordings of two trucks, whose scanners both turn counter-clockwise. It gives the heading error at the end of each drive. The reference is a match of the scans against a map, and it is not a true pose. The columns with the errors are measured on the library.

| Scanner | Derived drift | Error without the correction | Error with it |
| --- | --- | --- | --- |
| 3600 rays, 50 scans per second | -0.70 degrees | -0.72 degrees | +0.05 degrees |
| 9000 rays, 12.5 scans per second, first drive | -2.15 degrees | -1.60 degrees | +0.06 degrees |
| 9000 rays, 12.5 scans per second, second drive | -17.37 degrees | -14.38 degrees | +0.39 degrees |

A second check on these three drives needs no map. It takes two scans from nearly the same place, and compares the path between them with a direct match of the two. The scans of that match are corrected with the wheel odometry. The median position error was 3.32, 8.41 and 19.63 cm without the correction, and 0.32, 1.39 and 2.80 cm with it (measured on the library).

### What the correction gains

The first table gives single matches with the true velocity, at random speeds up to 1.5 m/s and random turning rates up to 1 rad/s. The range noise is 0.01 m, and each row has 900 matches. A cell holds the median and the 95th percentile of the position error (measured on the library).

| One turn of the scanner | Against | Without the correction | With it |
| --- | --- | --- | --- |
| 20 ms, 3600 rays | a map | 0.66 and 1.82 cm | 0.029 and 0.073 cm |
| 20 ms, 3600 rays | a keyframe | 0.69 and 2.75 cm | 0.035 and 0.113 cm |
| 80 ms, 9000 rays | a map | 2.33 and 6.90 cm | 0.013 and 0.037 cm |
| 80 ms, 9000 rays | a keyframe | 2.41 and 10.11 cm | 0.011 and 0.079 cm |

The second table gives the odometry on simulated drives of up to 500 m, with the velocity from its last two poses. A cell holds the median and the 95th percentile of the position error over 20 m of path (measured on the library). "Standing" means the same drive with scans that hold no motion.

| One turn of the scanner | Range noise | Drives | Standing | Without the correction | With it |
| --- | --- | --- | --- | --- | --- |
| 20 ms, 3600 rays | 0.01 m | 9 | 0.43 and 6.36 cm | 3.50 and 12.42 cm | 0.54 and 5.44 cm |
| 80 ms, 3600 rays | 0.01 m | 12 | 0.45 and 7.69 cm | 15.89 and 72.79 cm | 1.87 and 10.41 cm |
| 80 ms, 3600 rays | 0.03 m | 12 | 2.73 and 14.61 cm | 14.84 and 66.90 cm | 3.65 and 16.79 cm |
| 80 ms, 9000 rays | 0.01 m | 9 | 0.70 and 8.05 cm | 14.25 and 55.84 cm | 2.24 and 7.91 cm |

At 80 ms the last column stays above the standing one. The simulated sensor starts and ends a turn within 20 ms, so the motion of the last scan is a poor guide there (inferred). Drives with a bounded turning acceleration would settle it.

The third table gives the node, on the drive round the circle and on a robot at the same speed. A cell holds the position and the heading error. For odometry they are the largest over 149 scans (measured on the node).

| Case | Without the correction | With it |
| --- | --- | --- |
| Odometry, the scan begins straight behind | 50.0 mm and 25.0 mrad | 4.5 mm and 2.0 mrad |
| Odometry, the scan begins straight ahead | 58.6 mm and 25.3 mrad | 6.5 mm and 1.8 mrad |
| Odometry, the scanner turns clockwise | 152.5 mm and 76.2 mrad | 8.6 mm and 3.0 mrad |
| Amelioration, upright sensor | 51.5 mm and 21.1 mrad | 1.7 mm and 0.8 mrad |
| Amelioration, sensor upside down | 46.0 mm and 28.4 mrad | 0.8 mm and 0.0 mrad |
| Amelioration, three quarters of a turn | 24.8 mm and 18.4 mrad | 2.1 mm and 0.2 mrad |

A standing sensor gains nothing. In simulation its root mean square position error was 1.013 times the one without the correction. The 95 % interval is 0.974 to 1.053, so the two cannot be told apart (measured on the library).

The correction costs little time. `scanFromOnePose` takes 0.26 ms at 3600 rays and 0.67 ms at 9000 rays in the median (measured on the library). The machine ran other programs at the same time. A match of odometry mode at 3600 rays took 1.9 to 2.0 ms in the median, with the correction and without it (measured on the node). The time of a correction in amelioration mode was not measured on its own.

## Sensors that do not see a whole turn

This part gives the derivations and the numbers behind the page [Sensors that do not see a whole turn](non-panoramic.md). It uses the words of that page. In the formulas, F is the field of view and n is the number of rays to a whole turn. The standard deviation of the noise on one range is s. A wide run of missing rays of a keyframe is a gap in its ring.

### How the narrow matches were made

The measurement calls the match function of the library, without the node. It takes the matches of [the accuracy tables](#the-simulated-matches) and removes the rays of the blind sector.

- There are 9969 matches against a right map and 9965 against a scan for each field of view and each range noise. The noise is 0.03 or 0.10 m, and a scan has 360 rays to a whole turn.
- The blind sector is fixed to the sensor and lies straight behind it. A ray is visible when its angle from the heading is at most F / 2.
- Against a scan, both scans have the same blind sector. The earlier scan is taken at the initial estimate, so the two scans are up to 0.786 rad apart in heading.
- The matches are the same at each field of view and for both versions of the code. Two versions can therefore be compared match by match.

The tables use these terms:

| Term | Meaning |
| --- | --- |
| Far off | The result lies more than 0.1 m or 0.1 rad from the true pose. |
| Bad | The match has no result, or it ends far off. |
| Bound of the visible rays | The least covariance that the visible rays allow, taken at the true pose. The next part derives it. |
| The rays fix the pose | The bound gives a deviation of at most 0.02 m in position and at most 0.02 rad in heading. |
| Error over the bound | 1.4826 times the median of the absolute error divided by the deviation of the bound. It is 1 when Gaussian errors reach the bound. It leaves out the matches that end far off and those without a bound. |

The slopes of the ranges in the bound come from small moves of the sensor in the true room. A ray at a corner of the room is left out, because its range has no single slope there. Against a scan, the bound takes only the visible rays that the ring of an earlier scan without noise knows. It takes `2 s^2` for the variance of a range difference. This is an approximation, because the noise of the ring is not modelled further.

### The least error that the visible rays allow

No unbiased estimator can go below a least error that the visible rays set. The code does not compute this bound. It serves to judge the results.

Ray i measures `z_i = r_i(p) + e_i`. Here `r_i(p)` is the range to the first wall from the pose p, and `e_i` is Gaussian noise that is independent from ray to ray. Let `g_i` hold the change of `r_i` with x, y and the heading, which [the direction of a step](#how-a-step-finds-its-direction) derives. The information of a set of rays V, and the bound on the covariance C of an unbiased estimate, are

```
I_V = (1 / s^2) * sum over the rays i of V of  g_i * g_i'
C  >= inverse(I_V)
```

This is the Cramer-Rao bound for a range finder (A. Censi, "On achievable accuracy for range-finder localization", ICRA 2007). Three things follow (all derived):

- The information is a sum over the rays, and no term is negative. A blind sector therefore takes information away and adds none. In a closed room it always costs something, because the first two numbers of `g_i` make a vector of length 1 or more. That length is `1 / cos(a)`, where a is the angle between the ray and the normal of the wall.
- In surroundings that look alike in every direction, the information is in proportion to the number of visible rays. The deviation then grows by `sqrt(360 / F)`, with F in degrees.
- When all visible rays meet one straight wall, a move along that wall changes no range. The matrix `I_V` then has rank 2, and nothing bounds the error along the wall.

The loss is not the same along each direction. Take a round room with the sensor at its centre. The information on the position is `n / (2 pi s^2) * (F / 2 + sin(F) / 2)` along the heading and `n / (2 pi s^2) * (F / 2 - sin(F) / 2)` across it. For a whole turn it is `n / (2 s^2)`. The table gives the factors by which the deviation grows (derived). Those of the simulated rooms are medians over the matches against a map that do not end far off.

| Field of view | Alike in every direction | Round room, along and across the heading | Simulated rooms, x, y and heading |
| --- | --- | --- | --- |
| 270 degrees | 1.15 | 1.30 and 1.05 | 1.15, 1.15 and 1.13 |
| 210 degrees | 1.31 | 1.41 and 1.23 | 1.40, 1.42 and 1.64 |
| 180 degrees | 1.41 | 1.41 and 1.41 | 1.59, 1.61 and 2.11 |
| 150 degrees | 1.55 | 1.42 and 1.72 | 1.85, 1.88 and 2.82 |
| 120 degrees | 1.73 | 1.46 and 2.26 | 2.20, 2.25 and 3.83 |
| 90 degrees | 2.00 | 1.56 and 3.32 | 2.76, 2.82 and 5.67 |

### Narrow matches against a map

Against a map, the result has the error of the bound, so no change was needed there. All 600 files of results against a map are the same as those of release 1.0.0, byte for byte (measured, at both noises).

Let d hold the range differences over the whole turn. Let W be the diagonal matrix with 1 for a ray that counts and 0 for each other ray. The cost of a stage is then `n * d' * W * P_K * W * d`, where `P_K` projects on the harmonics 0 to K (Parseval's identity). The matrix `W * P_K * W` has no negative eigenvalue, so a stage is a weighted least squares problem for each W. At the true pose d is noise alone, so the expected step is zero and a blind sector adds no bias. In the last stage `P_K` is the identity, and the matrix of the normal equations is `s^2 * I_V`. When the stages lead to the right place, the result therefore has the covariance of the bound (derived).

The table has a range noise of 0.03 m and 9969 matches for each row. The errors are measured, and the bounds and the places are derived from them.

| Field of view | Position error, median and 99th percentile | Error over the bound, x, y and heading | Far off | Places where the rays fix the pose | Far off there | Far off at the other places |
| --- | --- | --- | --- | --- | --- | --- |
| 360 degrees | 2.4 and 16.4 mm | 1.02, 1.03 and 1.09 | 0.00 % | 100.0 % | 0.00 % | |
| 270 degrees | 2.9 and 22.9 mm | 0.99, 1.02 and 1.08 | 0.04 % | 99.2 % | 0.04 % | 0.00 % |
| 210 degrees | 3.5 and 28.7 mm | 0.99, 1.02 and 1.05 | 0.12 % | 98.3 % | 0.10 % | 1.21 % |
| 180 degrees | 4.0 and 33.4 mm | 1.00, 1.01 and 1.04 | 0.32 % | 97.6 % | 0.14 % | 7.38 % |
| 150 degrees | 4.7 and 188 mm | 0.98, 1.01 and 1.03 | 2.25 % | 92.6 % | 0.24 % | 27.3 % |
| 120 degrees | 5.9 and 278 mm | 0.95, 0.99 and 1.01 | 6.29 % | 83.9 % | 0.44 % | 36.8 % |
| 90 degrees | 8.0 and 338 mm | 0.95, 0.94 and 1.01 | 12.39 % | 71.9 % | 0.91 % | 41.7 % |

At a range noise of 0.03 m, 1301 of the 9969 matches had no covariance with 90 degrees, 626 with 120 degrees, 194 with 150 degrees and 2 with 180 degrees. From 210 degrees on, each match had one. At 0.10 m and 90 degrees it was 1306 (all measured). [When there is no covariance](#when-there-is-no-covariance) gives the rule.

### The number of equations of a stage

Each stage uses the same harmonics at each field of view, so a narrow scan gives it fewer equations.

The eigenvalues of `W * P_K * W` lie between 0 and 1. For one block of visible rays, about `(2K + 1) * F / 360` of them are near 1 and the others near 0. This is the number of degrees of freedom of a signal that is limited in band and in time (D. Slepian, "Prolate spheroidal wave functions, Fourier analysis, and uncertainty V: the discrete case", Bell System Technical Journal 57, 1978). The first stage, with K = 8, has these numbers of equations for its three unknowns (derived):

| Field of view | 360 | 270 | 180 | 120 | 90 | 60 |
| --- | --- | --- | --- | --- | --- | --- |
| Equations of the first stage | 17 | 12.8 | 8.5 | 5.7 | 4.3 | 2.8 |

A program counted the eigenvalues above 0.5 for each stage from 360 to 90 degrees. The count follows the formula to within one. Down to 90 degrees the schedule can therefore stay as it is. Below that, the first stage has too few equations to fix a pose alone, and no match there has been measured. Harmonics of the visible arc alone would not help, because the number of equations at a given angular detail is the same product (derived).

### What the ring of an earlier scan knows

An earlier scan saw a wall between the end-points of two neighbouring rays, and free space between that wall and the sensor. Where many rays in a row are missing, it saw neither. The code follows one rule:

> Unseen space does not stop a ray and proves nothing. A wall of the ring was seen from one side. A ray counts when the first wall on its way is met from the side from which the earlier scan saw it. A ray that meets a wall from behind, or meets no wall, does not count.

The code does this as follows (read from the code):

- The end-points of a scan run counter-clockwise around its sensor. The seen side of the edge from end-point a to end-point b is therefore its left. A sensor at c is on that side when the cross product of `a - c` and `b - c` is positive (derived).
- `castScan` leaves out each gap of such a ring. A ray without a wall gets an infinite range, and `limitedSlopes` leaves out a change to an infinite range. The last ray on a wall takes its slope from that wall alone, as [the last ray before a gap](#the-last-ray-before-a-gap) describes.
- In each gap, the place of the sensor is a corner of the ring between the two end-points. The ring then encloses what the scan saw and nothing else. The cast does not need this corner. It serves `isInside`, which says whether a match started outside the area that the keyframe saw. The place of the sensor itself counts as inside.
- A match against one ring with a gap may start and end anywhere. Against any other reference, a pose has to lie inside.
- `hasWall` asks for one edge that is neither a gap nor a jump. [The keyframe odometry](#the-keyframe-odometry) says what it decides.
- A jump still stops a ray, and such a ray does not count. The rules for [the jumps](#the-jumps-of-an-earlier-scan) are the same as in release 1.0.0.

A virtual range that crosses unseen space is the longest range that the sensor can measure on that ray, because something unseen can stand in the way. The limit cuts the range difference of such a ray, as it does for each thing that the reference does not hold (derived).

Release 1.0.0 closed a gap with an edge that stopped rays (read from the code). With equal ranges r at the two ends of a blind sector B, that edge lay `r * cos(B / 2)` behind the sensor. That is 0.71 r with 270 degrees, 0.50 r with 240 and 0.17 r with 200. With 180 degrees it is zero, and below that the edge passed in front of the sensor (derived). A match that started beyond the edge had no result. With 170 degrees and less that was so in each of the 9965 matches, and with 180 degrees in 5353 of them (measured).

The next table compares the two versions at a range noise of 0.03 m. Each row has 9965 matches. "Worse" counts the matches that are bad with this version only. "Better" counts those that are bad with release 1.0.0 only. The errors cover the matches with a result (all measured, with derived places).

| Field of view | Bad, release 1.0.0 | Bad, this version | Worse and better | Position error of release 1.0.0, median and 99th percentile | Position error of this version | Places where the rays that count fix the pose | Bad there, this version |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 360 degrees | 0.14 % | 0.14 % | the same files | 4.4 and 49 mm | 4.4 and 49 mm | 98.8 % | 0.04 % |
| 300 degrees | 0.59 % | 0.59 % | 13 and 13 | 5.1 and 79 mm | 5.1 and 78 mm | 95.0 % | 0.08 % |
| 270 degrees | 0.87 % | 0.88 % | 16 and 15 | 5.6 and 92 mm | 5.7 and 88 mm | 93.2 % | 0.09 % |
| 240 degrees | 1.20 % | 1.29 % | 34 and 25 | 6.2 and 111 mm | 6.2 and 114 mm | 91.2 % | 0.14 % |
| 210 degrees | 1.70 % | 1.60 % | 38 and 48 | 7.0 and 126 mm | 7.0 and 124 mm | 88.8 % | 0.19 % |
| 190 degrees | 6.62 % | 2.77 % | 79 and 463 | 9.3 and 197 mm | 7.8 and 181 mm | 85.8 % | 0.27 % |
| 180 degrees | 80.57 % | 3.80 % | 66 and 7716 | 120 and 271 mm | 8.2 and 206 mm | 83.7 % | 0.29 % |
| 170 degrees | 100 % | 4.95 % | 0 and 9472 | no result | 8.7 and 256 mm | 81.4 % | 0.31 % |
| 150 degrees | 100 % | 7.60 % | 0 and 9208 | no result | 9.9 and 294 mm | 75.8 % | 0.41 % |
| 120 degrees | 100 % | 13.37 % | 0 and 8633 | no result | 13.1 and 344 mm | 64.1 % | 0.69 % |
| 90 degrees | 100 % | 21.66 % | 0 and 7807 | no result | 21.2 and 379 mm | 43.5 % | 1.25 % |

- Each match of this version has a result. In release 1.0.0, 53.86 % of the matches with 180 degrees had none (measured).
- From 300 down to 210 degrees, no row differs by more than chance explains. The 95 % interval of the change is -0.10 to +0.12 points with 270 degrees. It is -0.06 to +0.24 with 240 degrees and -0.28 to +0.08 with 210 (derived from the matches).
- The error over the approximate bound is 1.20 to 1.28 with 360 degrees. With 90 degrees it is 0.98 to 1.08 (measured over derived).
- At a range noise of 0.10 m, 5.22 % of the matches are bad with 270 degrees, 10.81 % with 180 and 34.09 % with 90. With release 1.0.0 it was 5.17, 81.03 and 100 % (all measured).

### A trial step is judged on the rays that count before and after it

A step moves the end of the known walls over the scan, so some rays have no range at the trial pose. A stage takes the cost before the step and the cost after it over the rays that have a range on both sides (`costsOfTrial`). A ray that leaves is left out of both.

A development version charged each such ray the full limit. The charge comes from a model of the noise. A range has Gaussian noise with the deviation s or, with a small probability, any value up to the greatest range R. A ray without a wall then costs `2 * ln(R / (s * sqrt(2 * pi)))` in units of `s^2`. For R = 30 m and s = 0.03 m that is `(3.5 * s)^2`, which is near the limit of four deviations (derived). The charge failed for two reasons (derived):

1. The limit of the code is four deviations of the range differences at the current pose. At the start of a match these differences are mostly the error of the pose, and the limit is far above `4 * s`. A charge of the limit then overstates the loss of a ray.
2. A stage compares harmonics and not rays. The noise of independent rays spreads evenly over all n harmonics, so a stage sees the share `(2K + 1) / n` of it. A block of neighbouring rays with the same charge lies mostly in the low harmonics. For 20 rays of 360 and K = 8, three quarters of its energy lie there. Such a block weighs 16 times as much against the noise as in a sum over rays.

One match on fr079 with 270 degrees shows the fault. The first step lowered the cost on the common rays from 0.006729 to 0.000517. Of the 241 rays with a weight, 20 lost their range. Their charge raised the cost of the trial to 0.014610, and the correct step was refused. With this charge, 1.13 % of the matches with 270 degrees were bad (all measured on the development version). With release 1.0.0 it was 0.87 % (measured).

A smaller charge was tried too, in private copies of a development version. A ray without a wall cost what a ray beyond the limit costs, with the scale taken from the rays that count on both sides. It was applied in the stages, in the last stage and in the choice of the best pose. The share of bad matches was then higher than with the rule that the code has. The rise was 0.21 points with 270 degrees, 0.32 with 210, 0.37 with 120 and 1.48 with 90. The rise is larger than two standard errors in each of these but 120 degrees. The charge in the stages alone made no field of view better by more than chance (all measured). It was therefore refused.

All 38 matches with 270 degrees that this charge made worse ended with more rays that count than the true pose has (measured). The likely reason is that a wall goes on past the end that the earlier scan knows. A start that is off finds a wall for rays that pass this end at the true pose. The correct step has to give these rays up, and the charge makes that step dear (inferred). Only the first decision that differs was traced in these matches, and a trace of all decisions would settle it.

The rule that the code has leaves one weak point. A ray that leaves costs nothing, so a pose can lose rays along a direction that few rays fix. For example, a match in a corridor with one end in view ended 0.397 m off. It had 42 rays that count there, and 105 count at the true pose (measured on a development version).

### Poses that are compared on different rays

Three parts of a match take a mean over the rays that count at each pose. These are the search for the heading, the choice of the best pose on the way, and the trials of the last stage. None of them asks for a least number of rays (read from the code). With 90 degrees, the search for the heading goes down to half of the rays (derived).

A mean does not favour a pose for its number of rays, but a pose with few rays can win by chance. Nobody has measured how often this happens. A count of the rays at each chosen pose, over the matches above, would show it.

### Drives with a narrow field of view

The drives are the 216 of [the comparison of the starts](#why-the-shipped-file-starts-from-the-previous-motion), with a greatest range of 20 m and the shipped file. A drive counts as lost when its last pose lies more than 1 m from the truth, or when it has no pose at all. The three figures of a cell are for a range noise of 0.01, 0.03 and 0.10 m. The last two columns give the median position error over 5 m of path, over all pairs of scans that have a pose. All figures are measured, and the brackets are 95 % intervals over the drives.

| Field of view | Lost, release 1.0.0 | Lost, this version | Change at 0.03 m | Error of release 1.0.0 | Error of this version |
| --- | --- | --- | --- | --- | --- |
| 360 degrees | 1, 9 and 16 | 0, 9 and 16 | 0 (0 to 0) | 0.43, 1.58 and 7.65 cm | 0.43, 1.59 and 7.57 cm |
| 270 degrees | 17, 25 and 60 | 16, 27 and 66 | +2 (0 to +5) | 0.64, 2.10 and 10.26 cm | 0.63, 2.11 and 10.09 cm |
| 240 degrees | 18, 27 and 66 | 19, 28 and 68 | +1 (-2 to +4) | 0.66, 2.19 and 11.55 cm | 0.66, 2.20 and 11.95 cm |
| 210 degrees | 23, 31 and 77 | 23, 34 and 71 | +3 (-2 to +8) | 0.67, 2.23 and 12.30 cm | 0.69, 2.31 and 12.28 cm |
| 190 degrees | 26, 36 and 82 | 25, 39 and 88 | +3 (-3 to +9) | 0.73, 2.27 and 11.91 cm | 0.73, 2.35 and 12.33 cm |
| 180 degrees | all, no pose | 32, 38 and 88 | -178 (-189 to -167) | none | 0.75, 2.40 and 12.21 cm |
| 170 degrees | all, no pose | 32, 37 and 82 | -179 (-189 to -168) | none | 0.76, 2.46 and 12.03 cm |
| 150 degrees | all, no pose | 40, 41 and 99 | -175 (-185 to -164) | none | 0.80, 2.65 and 12.14 cm |
| 120 degrees | all, no pose | 66, 78 and 156 | -138 (-152 to -124) | none | 0.97, 3.07 and 13.55 cm |
| 90 degrees | all, no pose | 150, 164 and 188 | -52 (-64 to -40) | none | 1.45, 4.29 and 16.81 cm |

- From 360 to 190 degrees no count of lost drives moves beyond its interval, at any of the three noises. With 190 degrees the single matches are better than those of release 1.0.0, and the drives do not show it.
- With 210 and 190 degrees and a noise of 0.03 m, the error of this version is higher. The reason is that it places scans that release 1.0.0 leaves without a pose. On the pairs of scans that both versions place, release 1.0.0 and this version have 2.23 and 2.24 cm with 210 degrees. With 190 degrees both have 2.27 cm.
- With 240 degrees and a noise of 0.10 m, the error is higher on the common pairs too. The change is +0.40 cm, with an interval of +0.09 to +0.70.
- With release 1.0.0 the odometry stops for good in some drives, which then have no pose up to their end. With 210 degrees it was 12, 10 and 2 drives, and with 190 degrees 13, 15 and 19. With this version it was none at any field of view.
- With this version, five scans had no pose, not counting the first scan of each drive. All five were in one drive, at 90 degrees and a noise of 0.10 m.

The bare corridors of 15 to 40 m are 24 of the 216 drives. With 360 degrees this version lost none of them. With 270 degrees it lost 15, 19 and 20 of them, and 1, 8 and 46 of the 192 others. The end behind the sensor lies in the blind sector there, and the end ahead is out of range on a part of the way. Release 1.0.0 lost 16, 17 and 21 of these 24 drives with 270 degrees. With a greatest range of 60 m in place of 20 m it lost 0, 0 and 12 (all measured).

A match does not leave the position along such a corridor at its start. Take a sensor of 270 degrees in corridors whose ends were never in range, with a start from exact wheels. When it looked ahead, this version reported 0.92 of the true distance in the median. When it looked back, it was 0.51 (measured, 108 drives each, from the set of [the corridor comparison](#distance-lost-in-corridors-compared-with-release-100)). The cause is not known. The rays that pass the end of the known walls may pull the pose. Single matches in a bare corridor, with and without these rays, would show it.

### Other rules for a new keyframe

The setting `keyframe_overlap` makes a scan the keyframe when the overlap of its match is below the setting. It ships as 0, so the shipped file still takes a keyframe every 0.50 m or 5 degrees. This part gives the figures of other rules in simulation, and of one of them on the trucks.

The drives are those of the part before this one. Each cell first gives the lost drives of 216 at a range noise of 0.01, 0.03 and 0.10 m. It then gives the median position error over 5 m at 0.03 m (measured). The rules in the last four columns have an overlap of 0.9 and no rule for the angle. A `keyframe_angle` of 4 rad switches that rule off, because a turn is measured up to pi. The last rule has no distance either.

| Field of view | Shipped, 0.50 m or 5 degrees | 0.50 m or overlap | 1.0 m or overlap | 2.0 m or overlap | Overlap alone |
| --- | --- | --- | --- | --- | --- |
| 360 degrees | 0, 9, 16, 1.59 cm | 0, 1, 6, 1.05 cm | 0, 1, 4, 0.84 cm | 0, 0, 4, 0.76 cm | 4, 6, 10, 0.71 cm |
| 270 degrees | 16, 27, 66, 2.11 cm | 18, 19, 45, 1.65 cm | 17, 17, 40, 1.44 cm | 18, 20, 39, 1.30 cm | 17, 27, 43, 1.27 cm |
| 210 degrees | 23, 34, 71, 2.31 cm | 23, 24, 63, 1.91 cm | 24, 27, 61, 1.61 cm | 22, 25, 54, 1.48 cm | 23, 23, 48, 1.46 cm |
| 180 degrees | 32, 38, 88, 2.40 cm | 29, 29, 78, 2.01 cm | 27, 33, 66, 1.71 cm | 29, 29, 64, 1.61 cm | 26, 27, 52, 1.51 cm |
| 120 degrees | 66, 78, 156, 3.07 cm | 69, 71, 147, 2.94 cm | 74, 77, 141, 2.53 cm | 72, 71, 135, 2.37 cm | 61, 62, 94, 2.29 cm |
| 90 degrees | 150, 164, 188, 4.29 cm | 158, 165, 197, 4.53 cm | 152, 158, 197, 4.02 cm | 142, 145, 183, 3.71 cm | 121, 135, 165, 3.56 cm |

- Each rule with a distance and an overlap loses fewer drives than the shipped rule with 360 and 270 degrees, at a noise of 0.03 and 0.10 m. The difference lies beyond the 95 % interval.
- With 90 degrees, two of these rules do worse than the shipped one, beyond the interval. The rule of 0.50 m or overlap has a larger error at a noise of 0.01 and 0.03 m. The rule of 1.0 m or overlap has a larger error at 0.01 m and loses more drives at 0.10 m.
- With 360 degrees, the overlap alone loses 4, 5 and 4 of the 24 bare corridors, where the rules with a distance lose none. So a rule for the distance is still needed there.
- With 360 degrees, a large part of the gain comes from leaving out the angle rule, which release 1.0.0 could do already. With a keyframe every 0.50 m and no other rule, release 1.0.0 lost 0, 1 and 5 of the 216 drives. Its error at 0.03 m was 1.04 cm. With 270 degrees the same rule lost 27, 24 and 72 drives, which is not better than the shipped rule. A narrow sensor therefore needs a rule for the turn.

The rule of 1.0 m or overlap also ran on the four recordings of [the trucks](non-panoramic.md#scans-of-a-real-scanner-cut-to-a-narrow-view). Before the runs, a change of 10 % in the median error was set as the smallest that counts, and only the drive of 190 m was long enough for a comparison. The rule makes no such difference there, over 5 m and over 20 m of path, with 360, 270 and 180 degrees. Over 5 m the errors of the shipped rule are 10.0, 10.0 and 10.1 cm, and those of the other rule are 9.7, 9.8 and 9.9 cm (all measured). So the gain of the simulation is not shown on a truck, and the shipped rule stays.

A simple model asks for a lower overlap than the drives do. Take a pure turn, far walls, and information in proportion to the rays that count. The error of a keyframe that is made after a turn by `psi` has a variance in proportion to `1 / (F - psi)`. A turn needs `1 / psi` keyframes for each radian. The variance for each radian is then least at `psi = F / 2`, which is an overlap of one half (derived). In the drives, an overlap of one half did badly. This was tried with 270 degrees and the matches of release 1.0.0, on the 192 drives outside the bare corridors. The overlap alone lost 31, 43 and 71 drives at 0.5, and 0, 3 and 28 at 0.9 (measured). The model leaves out that a match with fewer common rays fails more often, and that one wrong keyframe can cost the whole drive (inferred). The share of bad matches by the overlap of the two scans, at one field of view, would settle the first part.

### What the code does not do for a narrow sensor

- Several rings do not add up to a wider view. The farthest wall on a ray counts, and that rule holds only when the pose lies inside each ring. For a pose outside, the rule has to say on which stretch of the ray each ring saw free space (derived).
- A ray starts at the one place of the sensor. The rays of two sensors start at two places. The search for the heading could then not turn their scans by moving one list along (derived).

## Noise-free scans

A simulator without noise can stop a match, because the library takes every limit from the median range difference.

A sensor that moves along two long parallel walls measures the same ranges to them before and after. When more than half of the rays meet these walls, the median range difference is zero to within rounding, and so is the limit. Each range difference is then cut to nothing, the cost is zero, and no step can lower it. The match returns the pose at which its stages began.

The figures below come from matches against an earlier scan in simulated rooms (measured). In the random rooms, a match counts as one with no motion when its pose moved by less than a tenth of the true way.

| Range noise | One room, 400 matches | Random rectangular rooms, 4000 matches |
| --- | --- | --- |
| 0 | 400 with no motion | 4000 with no motion |
| 1 mm | 122 | 246 |
| 2 mm | 6 | 76 |
| 3 mm | 0 | 37 |
| 5 mm | 0 | 6 |
| 10 mm | 0 | 0 |

In 400 of 400 noise-free matches the median was below 1e-12 m (measured). A least limit would remove the fault, but it would be a setting that depends on the sensor. The code does not have one. The simulated scans of the node tests carry a noise of 10 mm for this reason.

## Known weak points

- Among many thin things, odometry with 720 rays or fewer often ends at a wrong place, and at 720 rays more often than with release 1.0.0. [Many thin things and few rays](#many-thin-things-and-few-rays) gives the figures and the cause.
- Take a long corridor in which 15 to 30 % of the rays meet things that the map lacks. More matches end at a wrong place there than with a limit that is taken once, as in release 1.0.0. The settled limit also costs accuracy against an earlier scan whose ranges come in coarse steps. [Where the settled limit loses](#where-the-settled-limit-loses) gives the figures.
- The steps of a slanted wall can feign a hold along the wall. A sensor that sees nothing but one such wall gets a covariance, although nothing fixes its place along the wall. The table is for a wall at 10 degrees to the rows, cells of 0.05 m and a view of 90 degrees. The sensor stood 2 to 4 m before the wall, and each row has 200 matches (measured with this version). Release 1.0.0 gave the same figures. The code does not look for this case.

  | Rays and range noise | Median error along the wall | Median deviation that the covariance gives |
  | --- | --- | --- |
  | 720 rays, 0.01 m | 108 mm | 102 mm |
  | 3600 rays, 0.01 m | 114 mm | 24 mm |
  | 3600 rays, 0.03 m | 124 mm | 11 mm |

- The search for the heading fails from some starts in a room about 1 m wide.
- In a room that looks the same after a turn, the stages can turn the heading away from the true one.
- Against a wrong map, the largest position errors are above those of FSM.
- A thin post that one ray meets gives a jump on both sides of that ray in the virtual scan. The rule for the slopes does not cut these jumps, because each excuses the other (derived).
- A match with one to three measured rays returns a pose, although so few rays cannot fix it. Such a result has no covariance.
- Turning on the spot in small rooms: each match turns a little too far, and the errors add up over many turns. The comparison of the starts gives the figures.
- The correction of a scan trusts the times that the driver writes. The code does not find a wrong stamp. In odometry mode it finds rays that take more than twice the time between two scans, and no smaller fault. [The parameter page](parameters.md#corrects_sweep) gives the errors.
- The correction does not look at the time since the last scan. After a pause, the first scan is still corrected with the velocity from before the pause. [Limits of odometry mode](odometry-limits.md#a-sensor-that-moves-during-a-scan) gives the error.
- The correction is late by one scan when the velocity changes, and the first two scans have none. A sensor that already moves at its first scan keeps an error, see [Limits of odometry mode](odometry-limits.md#a-sensor-that-moves-during-a-scan).
- A sensor can lose its path when something covers it for one scan, as often as with release 1.0.0. A slow cover that takes about eight keyframes costs more paths than with that release. The part on [the keyframes](#which-scan-can-be-the-keyframe) gives the figures.
- A sensor that suddenly loses about half of its ranges for good keeps its old keyframe for good, and loses its path when it leaves what that keyframe saw. The same part gives the figures.
- A sensor that sees less than the whole turn can lose its path in an open yard, and along a bare wall. The same part gives the figures.
- A sensor that sees the whole turn loses its position when one bare straight wall is all that lies in its range. It goes wrong faster there than with release 1.0.0. The same part gives the figures.
- Without noise and along parallel walls, a match returns the pose at which its stages began.
- With a narrow field of view, more matches end far off and more drives are lost. [Sensors that do not see a whole turn](#sensors-that-do-not-see-a-whole-turn) gives the figures.
- In two kinds of corridor drive, more drives report a distance that is over 10 % off than with release 1.0.0. [Distance lost in corridors](#distance-lost-in-corridors-compared-with-release-100) gives the figures.
- The library does not mark a result that lies on the bounds. The node does, and the part on [results on the bounds](#results-on-the-bounds) says what its warning is worth.

### Many thin things and few rays

Among many thin things, many matches of a scanner with few rays against an earlier scan end at a wrong place. At 720 rays this happens more often than with release 1.0.0, because the limit of the last stage settles.

The scene is a simulated forest. It has 500 round trunks with a radius of 0.05 to 0.15 m, spread at random over 60 by 60 m. A wall goes around them. The second scan was taken up to 0.15 m away along x and along y and up to 0.3 rad further. The match started at the pose of the earlier scan. The table gives how many of 2000 matches ended 50 mm or more from the truth. The three numbers of a cell are for a range noise of 0.01, 0.03 and 0.10 m. The first column was measured with release 1.0.0 and the second one with this version.

| Rays | Release 1.0.0 | This version |
| --- | --- | --- |
| 360 | 1466, 1464 and 1458 | 1422, 1446 and 1397 |
| 720 | 654, 640 and 584 | 1024, 1042 and 864 |
| 3600 | 37, 35 and 113 | 36, 31 and 100 |

At 720 rays this is 29 to 33 % with release 1.0.0 and 43 to 52 % with this version. The next figures show which change does it, at 720 rays and a noise of 0.01 m. With the new cast and without the settled limit, 30 % of 1000 matches ended 50 mm or more off. With the settled limit added it was 52 % (measured on development versions).

After a small move of the sensor, a ray often meets another trunk than before. When this happens to more than half of the rays, the median range difference says nothing about the noise. At 720 rays and a noise of 0.01 m, the first limit of the last stage was 2.5 m in the median. It settled at 0.28 m, and 47 % of the rays stayed within it (measured on a development version with the same ring). The last stage then follows these rays to a wrong place (inferred). A count of the rays within the limit that meet the same trunk in both scans would settle it.

The rule for a jump does not work in such a scene either. The code reads the noise of the earlier scan from the second differences of its ranges. When neighbouring rays meet different trunks, these differences hold the distances between the trunks. At 720 rays the code read a noise of 5.9 m in the median, and at 360 rays 9.6 m, whatever noise the ranges had. At 3600 rays it read 16, 45 and 149 mm for a noise of 10, 30 and 100 mm. The limit for a jump follows this reading. At 720 rays 0.3 % of the edges were marked as jumps, and at 3600 rays it was 13 % (all measured on a development version with the same rule).

Open racks do not show this loss. The scene has a post every 0.9 m along four rows, and goods behind the posts in 60 % of the bays. The scans had 360 rays and a range noise of 0.01, 0.03 and 0.10 m. The median position error was 3.1, 7.0 and 12.4 mm with release 1.0.0, and 2.8, 6.6 and 12.4 mm with this version (measured with each version on 2000 matches).

A scanner with 3600 rays avoids the fault in the forest. No number of rays between 720 and 3600 was measured. A lower `size_scan` takes rays away, so it can bring the fault to a scanner that has enough of them (derived). These figures are single matches. No drive was run in such a scene, so nobody has measured how far a path goes wrong.

### Where the settled limit loses

The limit settles at the pose at which the last stage starts, before that stage has moved the pose. This costs accuracy in a few scenes.

In a long corridor, only the rays that meet the end walls fix the position along it. When the start of the last stage is 5 cm off along the corridor, the range differences of these rays are about 5 cm. With 20 % of wrong rays, the limit was 53 mm when it was taken once, and 40 mm after it had settled (measured on a development version). The settled limit leaves these rays out, and then nothing pulls the pose along the corridor (inferred). A count of the rays to the end walls within the limit would settle it. [The table of the settled limit](#the-limit-that-settles) counts the matches that ended more than 30 mm off. Some of them do so only because the limit settles. At 15, 20, 25 and 30 % of wrong rays these were 12, 24, 25 and 32 of 3000 matches (measured with this version).

Ranges in coarse steps are the second case. The sensor was in the hall of the same table, and 30 % of the rays were wrong. The match ran against the ring of the scan before. Between the two scans the sensor moved by 20 mm along x and by 10 mm along y. The table gives the RMS position error over 1000 matches (measured on a development version that also lowered the noise of the ring).

| Step of the ranges | Range noise | Limit taken once | Settled limit |
| --- | --- | --- | --- |
| 10 mm | 1 mm | 0.33 mm | 1.12 mm |
| 10 mm | 3 mm | 0.47 mm | 0.55 mm |
| 10 mm | 5 mm | 0.70 mm | 0.66 mm |
| 50 mm | 3 mm | 1.83 mm | 13.5 mm |
| 50 mm | 10 mm | 2.20 mm | 13.4 mm |

- Without wrong rays, steps of 10 mm and a noise of 1 mm gave 0.65 mm and 1.27 mm. Steps of 50 mm gave 22.4 mm with both limits. That is the whole way that the sensor had moved, so no match saw the motion (measured on a development version that also lowered the noise of the ring).
- A sensor that stands still can get a covariance of nearly 0. This happens when more than half of the rays within the limit have the same range as in the scan before. The limit is then the rounding error of the cast, and it is not exactly 0. Take steps of 10 mm, a noise of 3 mm and 30 % of wrong rays. With the limit taken once, the reported deviation of the position was 0.46 mm in the median. With the settled limit it was below 1e-12 mm. Without wrong rays it was below 1e-12 mm with both limits (measured on a development version that also lowered the noise of the ring). The pose itself had an RMS error of 0.2 mm at most in these two cases. A caller that weighs the pose by such a covariance trusts it without limit.
- When the noise grows with the range, the median comes from the near walls. The settled limit then drops good rays to far walls, and the covariance is too small. An example is a corridor of 12 m, with a noise of 1 mm plus 1 % of the range and 20 % of wrong rays. The RMS position error was 9.7 mm there. With the limit taken once it was 8.3 mm (measured on a development version, over the matches that ended within 30 mm).

## The settings

The struct `Parameters` holds all settings of a match. The node has a parameter for each of them but `acceptance_spread`, which follows its mode. [Settings of the CHORD estimate](parameters.md#settings-of-the-chord-estimate) lists those names.

| Setting | Default | What it does | Reason |
| --- | --- | --- | --- |
| `schedule` | 8, 12, 16, 24, 32, 48, 64 | The highest harmonic K of each stage. | See [the stages](#the-stages). |
| `steps_per_stage` | 6 | The most steps of a stage. | Trial below. |
| `damping_start` | 1e-3 | The damping at the start of a stage. After a failed try in the last stage, the damping is at least this value times `damping_up`. | Trial below. |
| `damping_up` | 100 | The factor on the damping after a rejected step. | Chosen on simulated matches during development. |
| `damping_down` | 5 | The divisor of the damping after a kept step. | The same. |
| `damping_tries` | 2 | How often one step is solved before the stage ends. | The same. |
| `ridge` | 1e-12 | What is added to the diagonal of the linear system. | It keeps the system solvable, and is too small to move a result that the rays fix. |
| `step_epsilon_xy_m` | 1e-3 m | A stage ends at a shorter step, if the turn is small too. | The last stage takes the shorter steps. |
| `step_epsilon_heading_rad` | 1e-4 rad | A stage ends at a smaller turn, if the step is short too. | The same. |
| `limit_deviations` | 4 | The limit on a range difference in robust deviations, wherever the code needs one. It also says when two headings fit equally well and when an edge is a jump. | Trial below. |
| `far_rays_below_harmonic` | 16 | The first stage in which a ray beyond the limit does not steer the step. | See [rays beyond the limit](#rays-beyond-the-limit). |
| `widest_bridge_rad` | 0.09 rad | The widest angle between two measured rays that is bridged. | See [missing rays and bridges](#missing-rays-and-bridges). |
| `bridges_below_harmonic` | 32 | The first stage without bridges. | The same. |
| `jump_edges` | `unseen` | What a match makes of the jumps of an earlier scan. | See [the default](#why-the-default-is-unseen). |
| `last_stage_steps` | 10 | The most steps of the last stage. | With 6 steps no error changes by more than 0.2 % (measured), so the stage nearly always ends by its own rule. |
| `last_stage_tries` | 4 | How often one step of the last stage is solved. | With 2 tries no error changes by more than 0.1 % (measured). |
| `last_stage_tolerance` | 0.1 | The last stage ends at a step shorter than this share of one deviation. | The noise changes the result by more than such a step does. |
| `bound_xy_m` | 0.2 m | The bound along x and along y. | It is the bound that X1SMSM and FSM put on their restarts. |
| `bound_heading_rad` | 0.786 rad | The bound on the heading. | The same. |
| `acceptance_spread` | mean | What the acceptance test takes. | See [the acceptance test](#the-acceptance-test-and-the-restarts). |
| `acceptance_deviations` | 4 | The factor on the noise in the threshold. | It comes from the acceptance test of X1SMSM. |
| `acceptance_offset_m` | 0.001 m | The constant in the threshold. | The same. |
| `max_restarts` | 10 | The most restarts of a match. | It equals `max_recoveries` of FSM. |

CHORD was tested with the default bounds only. A larger bound lets a match reach farther, and it also gives a wrong pose more room.

### A trial of the settings

Of the 18 changes below, 15 moved the mean position error by less than 4 % in each group (measured). The trial changed one setting at a time on the same fresh matches, about 5000 in each of four groups. Each cell gives the change of the mean position error in per cent (measured).

| Change | Right map, 0.03 m | Wrong map, 0.03 m | Scan, 0.03 m | Scan, 0.10 m |
| --- | --- | --- | --- | --- |
| `schedule` 64 alone | +5.3 +- 4.1 | -4.5 +- 1.9 | +84.6 +- 8.9 | +109.1 +- 5.3 |
| `schedule` from K = 16 on | +0.4 +- 0.8 | -0.9 +- 1.3 | +2.4 +- 3.4 | +6.9 +- 2.5 |
| `schedule` 8, 16, 32, 64 | -0.2 +- 0.7 | 0.0 +- 0.6 | +1.2 +- 1.6 | +0.5 +- 1.2 |
| `schedule` up to K = 32 | +1.0 +- 0.8 | +0.2 +- 1.0 | +1.7 +- 2.5 | +3.2 +- 1.9 |
| `schedule` up to K = 128, with stages 96 and 128 added | -0.6 +- 0.4 | -0.4 +- 0.6 | +2.3 +- 1.7 | +1.5 +- 1.5 |
| `limit_deviations` 3 | +1.0 +- 0.8 | +3.4 +- 1.5 | +1.0 +- 2.2 | +0.8 +- 1.5 |
| `limit_deviations` 6 | +0.1 +- 0.6 | -0.8 +- 1.6 | +7.3 +- 2.5 | +1.6 +- 1.6 |
| `far_rays_below_harmonic` 0, so never | +0.4 +- 0.6 | +0.4 +- 1.3 | +1.9 +- 2.4 | +2.1 +- 1.8 |
| `far_rays_below_harmonic` 12 | 0.0 +- 0.3 | +0.3 +- 0.6 | -0.3 +- 1.1 | -0.2 +- 0.8 |
| `far_rays_below_harmonic` 24 | -0.2 +- 0.3 | -0.5 +- 0.5 | +0.5 +- 1.1 | 0.0 +- 0.5 |
| `far_rays_below_harmonic` 1000, so always | -0.6 +- 0.4 | -1.9 +- 1.1 | +1.3 +- 1.5 | +0.2 +- 0.7 |
| `damping_start` 1e-2 | +0.5 +- 0.6 | +0.1 +- 0.7 | +1.6 +- 1.9 | +1.5 +- 1.5 |
| `damping_start` 1e-4 | +0.2 +- 0.6 | 0.0 +- 0.5 | -0.1 +- 1.1 | +0.4 +- 1.2 |
| `steps_per_stage` 4 | +0.3 +- 0.6 | -0.1 +- 0.3 | 0.0 +- 1.2 | -0.4 +- 0.6 |
| `steps_per_stage` 10 | -0.3 +- 0.3 | -0.1 +- 0.3 | -0.3 +- 0.5 | 0.0 +- 0.2 |
| `last_stage_steps` 0 | +2.7 +- 0.8 | +1.5 +- 0.5 | -1.9 +- 0.8 | -0.8 +- 0.4 |
| `last_stage_steps` 6 | 0.0 +- 0.0 | 0.0 +- 0.0 | -0.2 +- 0.1 | -0.1 +- 0.0 |
| `last_stage_tries` 2 | 0.0 +- 0.1 | +0.1 +- 0.1 | +0.1 +- 0.1 | 0.0 +- 0.0 |

The schedule 8, 16, 32, 64 gives the same errors with 14 to 26 % fewer virtual scans (measured).

Three changes stand out. A single stage doubles the error in scan matching. A schedule that begins at K = 16 raises it at a range noise of 0.10 m. A limit of 6 deviations raises it at 0.03 m.

## The tests

The tests check what a caller sees, through the public headers and the running node. Some tolerances cover rounding. Some are the size of the step at which the method itself stops. The others are error bounds, which the comment above the test derives.

### The library

| What is checked | Against what | Tolerance |
| --- | --- | --- |
| The ranges of a cast | The walls of a rectangle, of a room with a partition and of the example room, computed from their corners | 1e-9 m for rounding |
| The ranges of a cast against walls drawn as 4000 short edges each | The walls of a rectangle, computed from its corners | 1e-13 m for rounding. The largest error over 200 other poses was 4.4e-14 m. A cast that loses digits on short edges was 1.7e-12 m off (both measured) |
| Rays that meet nothing, a gap or a jump | Infinity, the end-points of the rays, and the range of the farther ray beside a run | none, or 1e-9 m |
| Gaps and jumps of a ring | Gaps and jumps that were counted by hand | none |
| A cast against the ring of a narrow scan | The ranges that the room itself gives, from behind the place of that scan and from beyond its blind sector | 1e-9 m |
| Which scan can become a keyframe | Scans with no measured ray, one ray, two neighbouring rays and two rays far apart | none |
| Casting against several references | The walls of two rooms of different width, on both sides of the margin | 1e-9 m |
| The harmonics | The sum of the definition, added term by term | 1e-12 of the largest possible sum |
| The slopes of a scan | The tangent of the angle to a flat wall | The error of a central difference, which is `s^2 / 6` times the largest third derivative at the spacing s |
| The slope at the last ray before a gap | The slope of the straight wall that the ray meets, computed from its distance and its angle | 1e-9 of the slope for rounding |
| The Jacobian | Central differences of the harmonics of cast scans | The error of sampling at the corners of the room |
| The Jacobian beside a pillar | Central differences of the limited range differences | The same, and one ray for each jump |
| Transforms on several threads | Harmonic 0 of a list of ones, which is their number | 1e-6 for rounding |
| The polygons of a grid | Rectangles drawn through the middle of the occupied cells | 1e-9 m |
| A match without noise | The pose at which the scan was cast | 1 mm and 0.0001 rad, the step at which a stage ends |
| A match of two narrow scans, with 180, 120 and 90 degrees, and one that starts beyond the blind sector | The pose at which the scan was cast | The same |
| The search for the heading in rooms that look the same after a turn | The initial heading, which a match without any step returns | 1e-12 rad |
| The last stage | The true pose, from a start 0.5 mm away, which no stage of the schedule leaves | A tenth of that distance |
| Bridges | The first step on the complete scan, and the error with bridges in all stages | A tenth of the error without bridges, and 1 mm |
| The limit | The error of the stages without the limit, with 12 ranges 5 m too long | A tenth of that error |
| The choice of the pose before the limit settles, with 35 % of the ranges 0.2 m too short | The fit of the start and of the end of one stage, by the first limit and by the limit that settles at the start, computed by the test | none. The two limits choose differently in each of the 100 draws. With a limit that settled before the choice, 99 of the draws failed (both measured with this version) |
| The settled limit, with up to 45 % of wrong rays | The true pose, over 100 noisy draws | Four deviations of a least-squares fit to the right rays alone |
| The covariance | The RMS error of many noisy scans over the RMS deviation that the covariances give | 0.85 to 1.15, and 0.75 to 1.3 with half of the rays missing in both scans |
| The covariance in front of two walls that are nearly in line, in a room and in one ten times as large | The same ratio | 0.85 to 1.15 |
| No covariance | None when one ray alone fixes a direction, none from three rays, and none from 100 noisy scans of one straight wall of a polygon, at a slant to the axes and along one | none |
| Three earlier scans | The error against one of them, over 200 noisy draws. The derived ratio is 0.82. | 0.9 of that error |
| A match that sees past the end of a wall | The mean error across the wall over 1000 noisy draws, which is 0. Without the jumps of the ring it is not. | Three standard errors |
| The bounds, the restarts and the acceptance test | The bounds around the initial estimate, the order of the given poses, and the result with the least spread | 1e-12 for rounding |
| The rules of the odometry | A matcher that returns its start or a fixed motion, so that each start is known | 1e-9 m and 1e-12 rad for rounding |
| The choice between two matches in a bare corridor, with the real matcher | The share of the scans that keep the match from the last pose | 5 %, as [the choice](#the-choice-between-two-matches) explains |
| A sensor of 360, 270 or 200 degrees that is covered for one scan, with the real matcher | The true poses of the drive | 0.02 m |
| The layout of a scan over a whole turn | Ranges that are the numbers of their rays | The single precision of the message |
| The stored matches | The poses in the data files | 1e-6 m and 1e-6 rad in 99 % of the matches |

Two choices in the tests need a reason:

- The tests of the Jacobian cast 36000 rays, a hundred times more than a usual scan. The formula holds for an endless number of rays. A sum over evenly spaced rays misses the integral by at most half of each jump of the derivative at a corner of the room. This error does not grow with the number of rays, and the harmonics do. With many rays the test is therefore strict (derived).
- The test with three earlier scans allows 0.9 where the theory gives 0.82. The room between them covers the noise of 200 draws.

### The stored matches

The folder `test/data` holds 240 matches with the poses at which a Python implementation of the method ended. [Its README](../chord_localisation/test/data/README.md) gives their origin and their format. The implementation is separate code in another language. The test can therefore find a slip that the library and its other tests share.

All 240 poses agree, and the largest difference is 1.5e-12 m and 3.6e-15 rad (measured). The test asks for 99 %, which is 238 matches, because rounding can send a match down another path.

The poses were made again when the limit of the last stage began to settle. The Python implementation got the same change for that. Release 1.0.0 does not have it, and 154 of its poses agree with the new ones. The largest difference is 13.4 mm and 4.8 mrad (measured).

The test sees a fault that touches many matches. Without the steps of the last stage, 61 of the 240 agree (measured). A fault that changes few matches can pass. When the search for the heading took its limit from the turns on one side only, all 240 still agreed (measured with release 1.0.0 and its own stored poses). The stored references have no jumps, so tests of their own cover the jumps, the gaps, the restarts, several references and the covariance.

A change of the method moves the result of many matches. The stored poses then have to be made again, with an implementation that has the same change. The Python implementation is not part of this repository.

### The node

The launch tests start the node and drive it through its topics and services. They check what the README says about it:

- They check which settings the node refuses. The node has to name the setting and exit with code 1.
- They check the topics, the services and the frames of each mode, and the two modes side by side. The messages on `lo_topic` have to name the frame of the scan, and the transform the frame of the node's own.
- They run the odometry on simulated drives with known poses. Some drives begin with a scan of a third of a turn, or have wheel odometry that begins anew elsewhere. Others have a sensor that sees half a turn or a third of a turn, or one of 200 degrees that drives backwards.
- They correct a displaced estimate, also with a sensor that is turned, moved or mounted upside down on the robot.
- `test_corrections_asked_for_at_once_do_not_disturb_each_other` can fail with "the node did not answer 4 calls at once". This is a known fault and not a new one. About 1 % of the rounds of four calls leave a call waiting until the next message (measured), and the test has 10 rounds, so about 1 of 10 runs of the suite can fail (derived). [Calls that wait](troubleshooting.md#calls-of-correct_once-that-wait) has the figures. The likely cause lies in Fast DDS: taking one request clears the flag that says that more are waiting (inferred from its source).
- They run both modes on scans of a sensor that moves during each scan, on ROS domain 86. The scans begin behind or ahead, run either way round, or cover three quarters of a turn. One drive starts its matches from the wheel odometry alone, with `xy_bound` at 0.05 m and scans that begin ahead. Another lays its scans out at half of their rays. One case reads the first speed of a sensor that already moves, and another the speed after a stamp that jumps back. The bounds are 15 mm and 6 mrad. The largest error with the correction is 8.6 mm and 3.0 mrad, and the smallest one without it is 24.8 mm and 18.4 mrad (measured). A scan with a `time_increment` of 0 has to give the same pose as a node with the setting off, to the last bit, when the estimate has the stamp of the scan. In odometry mode the same holds for a drive with a `time_increment` in milliseconds, for its poses and its velocities, and the node has to warn with both times. It also has to warn of a `time_increment` that is 2.5 times too large. It may not warn when a right scan comes 0.6 of a period after the scan before it, nor at the first scan. One case sends a scan with times in milliseconds after one that `max_speed` refuses, and reads the speed. In amelioration mode the estimates also come 0.05 s before the scan and 0.05 and 0.20 s after it. The corrected pose and the map scan have to be those at the stamp of the estimate. At 0.20 s the robot has gone further than `xy_bound` allows, together with the error of the estimate, so the match has to begin at the place of the sensor at the scan. Two of the sensors are turned by 2.5 rad on the robot, one of them upside down, so that a motion in the frame of the robot shows. An estimate for which the tree has no wheel odometry has to give the pose at the stamp of the scan, with a warning. So does a scan that is stamped zero, on a node of its own, because a node gives this warning only once in ten seconds. `test_covariance.py` corrects one scan at its stamp and at a later one, and compares the two covariances. Four tests in `test_scan_layout.cpp` call `scanFromOnePose` on its own. They check that the scan of a standing sensor stays as it came, and that eight motions of the sensor each lead back to the scan of a standing one. They also check that a turn moves a missing ray along, and that the nearer of two end-points on one ray counts.
- They run both modes and the start from the wheel odometry on one robot, whose transform tree places the sensor. The odometry may not cut the sensor off from the robot.
- They move the sensor, or displace the estimate, by a little more than a bound. The node has to warn and to name the bound, in both modes. After a step within the bound no warning may come.
- They check the covariance of each mode, and the squares of the bounds when a match has none.
- They run matches with `range_noise` and without it.

The tests compute the simulated scans themselves, from the walls of a room. They do not use the caster of the library, so a fault of the caster cannot hide in them. The tests run on ROS domains from 81 to 89.
