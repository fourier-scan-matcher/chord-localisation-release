# Maintaining CHORD

This page is for the people who change the code. It gives the reasons and the numbers behind the code, the settings and the tests. [How CHORD works](chord.md) explains the method first, and this page uses its words. [The README](../README.md) says how to build and run the package.

Each figure has a label. "Measured" means that a run of the released matching code gave the figure, in simulation. "Measured on a development version" means that an earlier state of the matching code gave it, and the text says what differs where that matters. "Derived" means that the figure follows by arithmetic or algebra. "Inferred" means that the statement fits the measurements but is not proved by them, and the text names the measurement that would settle it. A figure after "+-" is two standard errors, unless the text says otherwise.

## How the figures were made

Most figures come from simulated matches whose true pose is known. This part says how a match was drawn, so that a reader can judge the figures and draw such matches again.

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

- No edge spans more than half a turn. When the bearings of its ends differ by more, the edge passes behind ray 0, where the bearing jumps by a turn. The code then goes the short way round.
- The bearings of the corners come from a polynomial (Abramowitz and Stegun, formula 4.4.49), which is right to 2e-8 rad and has no branches. An approximate bearing cannot make a range wrong. It only chooses which rays are tested, and the test uses the exact coordinates.
- A ray must not be left out by a small error of a bearing. The span of each edge is therefore widened at both ends by 1/1000 of the angle between two rays. For 360 rays that is 1.7e-5 rad, about 870 times the error of the bearing. At 300000 rays the two are about equal (derived). This is why `most_rays_per_turn` is 300000.
- A ray through a corner has to meet one of the two edges there. The test accepts a ray that passes the end of an edge by up to 1e-12 of the length of the edge.
- The directions of the rays are the same for each scan with the same number of rays, so each thread keeps them in a table. The corners are turned into the frame of the sensor and the rays stay as they are. The table holds one number of rays. A thread that changes between two numbers computes the table again at each cast.

From outside the outline, a ray can miss each edge. It then gets an infinite range. A match never tries a pose outside the reference. The function `solve` does not check its start, so its caller has to give one that lies inside.

A ray that stops at a gap still gets the range to the gap. A step can bring a ray from a wall to a gap, and the slopes of the rays beside it need a range there.

## Occupancy grids

The code turns a grid into closed polygons once, when the map arrives. Each match then casts against edges, as with any other map.

It follows the boundary between the free cells and the others, with the free cell on its left. A corner is set where the boundary turns, and where the other side changes between occupied and unknown. A straight wall therefore needs two corners, whatever its length is.

- A wall runs through the middle of its cells, half a cell behind their sides. The map says that the surface lies somewhere in the cell, and the middle is the mean of all places in it (derived). A wall of one cell in width becomes a line that is seen from both sides.
- A single occupied cell would shrink to a point and stop no ray, so it keeps its four sides.
- Two occupied cells can touch at a corner only, as in a thin wall that runs across the grid at 45 degrees. The boundary then turns left and stays beside the same free cell. The two cells belong to one wall, and no ray passes between them.
- Moving the walls into the cells shortens a wall by half a cell at a free end. A ray that just met this end can pass it (derived).
- A slanted wall becomes a staircase of cells, so its edges lie up to a part of a cell from the true wall (derived).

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

- The limit on the range differences and the weights of the rays are set at the current pose. They stay the same while a step is tried, so the costs before and after a step are sums over the same rays.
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

- The limit is computed once, at the chosen pose, so all steps lower one function of the pose. That function is the mean of the squared range differences, each cut to the limit.
- Only the rays within the limit enter the normal equations. A ray beyond the limit does not pull at all.
- A step has no damping until a try fails to lower the cost. The next try then has the damping `max(damping, damping_start) * damping_up`.
- The stage ends when `sqrt(step' * H * step) / deviation` is below `last_stage_tolerance`. Here `H` is the matrix of the normal equations, and `deviation` is the limit divided by `limit_deviations`. `H` divided by the square of the deviation is the inverse of the covariance of a least-squares estimate. The figure is therefore the length of the step in deviations of the estimate (derived). It needs no setting in metres or radians.
- The stage does not run when the limit is zero or infinite. That happens at a perfect fit, and when no ray counts.

Without its steps, the median heading error grows by 1 to 10 %. The mean position error grows by 2.7 +- 0.8 % against a right map and by 1.5 +- 0.5 % against a wrong map. In scan matching it falls instead. The fall is 1.9 +- 0.8 % at a range noise of 0.03 m and 0.8 +- 0.4 % at 0.10 m (measured). So the last stage pays against a map, and in scan matching it trades a little position for heading. The covariance needs the last stage, because it takes the rays and the limit of that stage.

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

The bridges in the ring are worth the most. Without them, each missing ray of the earlier scan leaves a gap, and the rays of the new scan that stop there do not count. The bridges in the scan itself lower the error only when many rays are missing. How long they hold changes the mean error by about 1 % at most. Runs of 2, 4 and 8 rays cannot be told apart. The default of 0.09 rad stands for 4 rays of 360. The bridges end before the detail is matched, because a straight bridge cuts the corners of a room. Against a map no change moves the mean error by more than 1 % (measured).

At some poses no ray counts. All range differences then have the weight 0, the step is zero, and the stages end where they began. The median and the cost of such a candidate are infinite, so each other candidate is better. When the spread of the result is infinite, the match has no result.

The next table gives the errors with missing rays, at a range noise of 0.03 m and with a right map. In scan matching each of the two scans loses its own rays. Each cell holds the median and the 99th percentile of the position error in millimetres, and the share of matches far off. It covers about 5000 matches (measured).

| Missing | Against a map | Against a scan |
| --- | --- | --- |
| none | 2.4 and 16, 0.00 % | 4.4 and 49, 0.14 % |
| 10 % at random | 2.5 and 17, 0.04 % | 4.9 and 60, 0.24 % |
| 30 % at random | 2.8 and 20, 0.02 % | 6.2 and 96, 0.92 % |
| 10 % in one block | 2.5 and 19, 0.06 % | 4.9 and 77, 0.48 % |
| 25 % in one block | 3.0 and 24, 0.02 % | 6.6 and 162, 2.29 % |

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

- A ray through the end of a jump stops at the wall that ends there, because that end is a measured point.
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

### Limits of the treatment

- A thin post that one ray meets gives two jumps, although it is a real thing. The rays that stop at these jumps do not count (derived).
- The last edge of a wall seen at a flat angle can be marked when a corner follows. The change after it then has the other sign (derived).
- An edge between two walls stays unmarked when its change lies below the limit. The rays that meet it still count, and the limit on the range differences bounds their pull (derived).
- The rule takes the two measured rays beside a missing ray as neighbours. A wall changes the range about twice as much over two spacings as over one. On a steep wall, the edge across the missing ray can therefore be marked (derived).
- At a range noise of 0.10 m, the treatment can make the heading of a path worse. Over 5 m of path, the heading error was 1.15 +- 0.07 times that with the jumps as walls. On a second set of 120 simulated drives it was 1.06 +- 0.07 times (measured on development versions, 95 % intervals). The second figure does not tell the two apart. The cause is not known.
- When a sensor turns in equal steps, the heading errors of the single matches have the same sign and add up. A virtual range between two points of the ring is a mean of two noisy ranges. At the share t of the edge, its variance is `(1 - t)^2 + t^2` times that of one range (derived). Noise therefore favours a pose at which the rays fall midway between those of the keyframe. At a range noise of 0.03 m, a match underestimated a turn by 0.0021 degrees for each degree. When the steps were unequal it was 0.0004 degrees (measured on a development version).

## Several earlier scans

A match against several earlier scans joins one virtual scan from each ring, ray by ray. The rule is that the farthest wall counts, and so does each wall at most a margin nearer.

The space in front of the farthest wall was seen to be free. A nearer wall is therefore an edge where no wall stands, or a thing that has moved. The mean of the walls that count takes out a part of the noise of the earlier scans. With three earlier scans of one place, the error from noise falls to `sqrt((1 + 1/3) / 2)` of that with one. This is 0.82 (derived).

The margin is the limit that the search for the heading finds from its first scores. That limit is the first measure of the noise that a match has. The virtual scan of the search itself is cast before the limit is known, with a margin of zero. All casts after the search have the same margin, also those of a restart. With a margin that follows the pose, the choice of the pose would compare virtual scans made by different rules.

The estimate has to lie inside the first ring. A ring that does not contain the tried pose takes no part. The node matches against one keyframe. The covariance has not been checked against several earlier scans.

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

The slopes of the scan also need a range at a missing ray. On a bridge, the ray takes the range of the bridge. In a wider gap it takes the range of the virtual scan. The slopes at the edge of a wide gap then have the noise of the ring in both factors. With many wide gaps, the covariance comes out too small (derived).

### The leverage of a ray

The match moves the pose until the range differences are small, so a part of the noise of each ray goes into the pose. Let J hold the rows `J_i'`, and let `P = J * inverse(J'J) * J'`. The range differences are then `(I - P) * n`. The leverage `h_i` is the entry of ray i on the diagonal of P. When the noise has the same variance on each ray, the mean of `r_i^2` is `1 - h_i` times that variance (derived). The code therefore divides by `1 - h_i`. This correction is known as HC2 (MacKinnon and White, Journal of Econometrics 29, 1985).

The leverages of all rays add up to 3, because a pose has three unknowns. With 360 rays a leverage is 0.008 on average, and with 10 rays it is 0.3 (derived). So the correction matters with few rays.

### When there is no covariance

- The limit is zero or infinite. The last stage does not run then either.
- The matrix `J'J` or the matrix `A` has no inverse, because the rays within the limit do not fix the pose.
- `1 - h_i` of a ray is below the square root of the precision of a double, about 1.5e-8. Such a ray alone fixes a direction. Its range difference is zero whatever its noise is, and rounding hides what is left. This also covers three rays that fix the pose, because each of them has the leverage 1 (derived). A covariance therefore needs at least four rays.

A second ray can fix the direction too, but only weakly. The leverage of the first ray is then near 1 and not 1, and the result has a covariance. It rests on almost one range difference, so a single one can be far off (derived, not measured).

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
- 103 of the 4984 matches with about 10 rays left had no covariance.

## The worst matches against a wrong map

The code has no cure for a wrong map, and there the largest errors of CHORD are above those of FSM. The covariance shows a caller which results to trust less.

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
- A keyframe needs a ring that goes around its sensor. A match has no result when its start lies outside the reference. The ring of a scan that misses about half a turn in one block does not contain the sensor. As a keyframe it would end the odometry, because each match after it would fail. `goesAroundSensor` tests this with the same rule that a match uses. Before this rule, none of 299 whole scans after such a first scan got a pose. With the rule, 298 did (measured).
- The previous motion is continued along an arc, at the same speed and turning rate. It lasts for the time since the last scan with a pose. Take an arc of unit length that turns by the angle w. Its end lies at `sin(w) / w` along the first heading, and at `(1 - cos(w)) / w` to the left of it (derived). The code finds the length of the arc from the motion, and scales the length and the turn by the ratio of the two times.
- After a match with no result, the previous motion is forgotten. With the start from the previous motion, the next match then begins at the last pose. The wheel pose is not forgotten, so with the start from the wheels the next match begins from the wheels again. Without either, each match begins at the keyframe as always. The rule is needed because the start of the match lay outside the ring of the keyframe. The continued motion would put each later start still farther out. Without this rule, no scan got a pose after a gap of 10 s with the shipped file. With it, all scans but the first one did (measured).
- After a refused match, nothing changes. The next motion is counted from the last scan with a pose, and so is the time.
- A stamp that does not move forward gives no time between two scans. That scan has no previous motion, no wheel motion and no speed limit. It begins at the last pose when a start from a motion is switched on, and at the keyframe otherwise. Its stamp becomes the new base. When recordings are played again from their beginning, the wheels jump back with the stamps, and that is why the wheels are left out too.
- When a start from the wheels has no result, the scan is matched once more from the last pose. The wheels can lead out of the ring, for example when the wheel odometry begins anew elsewhere. None of the 300 scans after such a jump got a pose without this rule, and all of them did with it (measured). The odometry then goes on, but the motion beyond the bounds is lost. `leftWheelsOut` tells the caller.

When each match begins at the keyframe, a scan has to lie within the bounds around the keyframe. So a match can follow a step between two scans only up to `bound_xy_m` less the distance already gone from the keyframe. In the worst case that is `bound_xy_m` less the keyframe distance. When the sensor keeps an even step, the keyframe distance can be half of the bound at most. A shorter step than the keyframe distance then never leads farther than twice that distance, and a longer step makes each scan a keyframe (all derived).

A result within the bounds of a wrong start looks like any other result. After a gap in which the sensor slowed down, the continued motion starts too far on. The match then ends on the bounds or in a wrong place, and the error stays in the path. The node warns of a result on the bounds, and the library leaves that check to its caller. A speed limit does not catch this, because the wrong step is no faster than the drive before the gap. [Limits of odometry mode](odometry-limits.md#the-start-from-the-previous-motion) gives measured examples. The start lies too far on by the change of the speed times the gap. For example, when a sensor stops from 1 m/s at the beginning of a gap of 0.3 s, the start is 0.3 m too far on. That is beyond the bound of 0.2 m (derived).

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

- The search for the heading fails from some starts in a room about 1 m wide.
- In a room that looks the same after a turn, the stages can turn the heading away from the true one.
- Against a wrong map, the largest position errors are above those of FSM.
- A thin post that one ray meets gives a jump on both sides of that ray in the virtual scan. The rule for the slopes does not cut these jumps, because each excuses the other (derived).
- A match with one to three measured rays returns a pose, although so few rays cannot fix it. Such a result has no covariance.
- Turning on the spot in small rooms: each match turns a little too far, and the errors add up over many turns. The comparison of the starts gives the figures.
- Without noise and along parallel walls, a match returns the pose at which its stages began.
- The library does not mark a result that lies on the bounds. The node does, and the part on [results on the bounds](#results-on-the-bounds) says what its warning is worth.

## The settings

The struct `Parameters` holds all settings of a match. The node has a parameter for each of them but `acceptance_spread`, which follows its mode. The README lists those names.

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
| Rays that meet nothing, a gap or a jump | Infinity, the end-points of the rays, and the range of the farther ray beside a run | none, or 1e-9 m |
| Gaps and jumps of a ring | Gaps and jumps that were counted by hand | none |
| Casting against several references | The walls of two rooms of different width, on both sides of the margin | 1e-9 m |
| The harmonics | The sum of the definition, added term by term | 1e-12 of the largest possible sum |
| The slopes of a scan | The tangent of the angle to a flat wall | The error of a central difference, which is `s^2 / 6` times the largest third derivative at the spacing s |
| The Jacobian | Central differences of the harmonics of cast scans | The error of sampling at the corners of the room |
| The Jacobian beside a pillar | Central differences of the limited range differences | The same, and one ray for each jump |
| Transforms on several threads | Harmonic 0 of a list of ones, which is their number | 1e-6 for rounding |
| The polygons of a grid | Rectangles drawn through the middle of the occupied cells | 1e-9 m |
| A match without noise | The pose at which the scan was cast | 1 mm and 0.0001 rad, the step at which a stage ends |
| The search for the heading in rooms that look the same after a turn | The initial heading, which a match without any step returns | 1e-12 rad |
| The last stage | The true pose, from a start 0.5 mm away, which no stage of the schedule leaves | A tenth of that distance |
| Bridges | The first step on the complete scan, and the error with bridges in all stages | A tenth of the error without bridges, and 1 mm |
| The limit | The error of the stages without the limit, with 12 ranges 5 m too long | A tenth of that error |
| The covariance | The RMS error of many noisy scans over the RMS deviation that the covariances give | 0.85 to 1.15, and 0.75 to 1.3 with half of the rays missing in both scans |
| No covariance | None when one ray alone fixes a direction, and none from three rays | none |
| Three earlier scans | The error against one of them, over 200 noisy draws. The derived ratio is 0.82. | 0.9 of that error |
| A match that sees past the end of a wall | The same 200 matches against the ring without its jumps. The draws give a ratio of 0.83. | 0.9 of that error |
| The bounds, the restarts and the acceptance test | The bounds around the initial estimate, the order of the given poses, and the result with the least spread | 1e-12 for rounding |
| The rules of the odometry | A matcher that returns its start or a fixed motion, so that each start is known | 1e-9 m and 1e-12 rad for rounding |
| The layout of a scan over a whole turn | Ranges that are the numbers of their rays | The single precision of the message |
| The stored matches | The poses in the data files | 1e-6 m and 1e-6 rad in 99 % of the matches |

Two choices in the tests need a reason:

- The tests of the Jacobian cast 36000 rays, a hundred times more than a usual scan. The formula holds for an endless number of rays. A sum over evenly spaced rays misses the integral by at most half of each jump of the derivative at a corner of the room. This error does not grow with the number of rays, and the harmonics do. With many rays the test is therefore strict (derived).
- The two tests with 200 noisy draws allow 0.9 where the draws or the theory give 0.82 and 0.83. The room between them covers the noise of 200 draws.

### The stored matches

The folder `test/data` holds 240 matches with the poses at which a Python implementation of the method ended. [Its README](../chord_localisation/test/data/README.md) gives their origin and their format. The implementation is separate code in another language. The test can therefore find a slip that the library and its other tests share.

All 240 poses agree, and the largest difference is 1.1e-12 m and 3.6e-15 rad (measured). The test asks for 99 %, which is 238 matches, because rounding can send a match down another path.

The test sees a fault that touches many matches. Without the steps of the last stage, 61 of the 240 agree (measured). A fault that changes few matches can pass. When the search for the heading takes its limit from the turns on one side only, all 240 still agree (measured). The stored references have no jumps, so tests of their own cover the jumps, the gaps, the restarts, several references and the covariance.

A change of the method moves the result of many matches. The stored poses then have to be made again, with an implementation that has the same change. The Python implementation is not part of this repository.

### The node

The launch tests start the node and drive it through its topics and services. They check what the README says about it:

- They check which settings the node refuses. The node has to name the setting and exit with code 1.
- They check the topics, the services and the frames of each mode, and the two modes side by side. The messages on `lo_topic` have to name the frame of the scan, and the transform the frame of the node's own.
- They run the odometry on simulated drives with known poses. Some drives begin with a scan of a third of a turn, or have wheel odometry that begins anew elsewhere.
- They correct a displaced estimate, also with a sensor that is turned, moved or mounted upside down on the robot.
- They run both modes and the start from the wheel odometry on one robot, whose transform tree places the sensor. The odometry may not cut the sensor off from the robot.
- They move the sensor, or displace the estimate, by a little more than a bound. The node has to warn and to name the bound, in both modes. After a step within the bound no warning may come.
- They check the covariance of each mode, and the squares of the bounds when a match has none.
- They run matches with `range_noise` and without it.

The tests compute the simulated scans themselves, from the walls of a room. They do not use the caster of the library, so a fault of the caster cannot hide in them. The tests run on ROS domains from 81 to 89.
