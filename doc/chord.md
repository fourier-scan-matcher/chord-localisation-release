# How CHORD works

CHORD stands for Coarse-to-fine Harmonic Optimisation of Range Data. It finds the pose at which a 2D laser scanner took a scan. It needs a first guess of that pose, and something to match the scan against. That can be a map or an earlier scan. This page explains the method to a reader who is new to it. [The README](../README.md) shows how to run the node, and the page [Use the library from C++](using-the-library.md) shows how to call the library. [The maintenance page](chord_maintenance.md) gives the reasons and the numbers behind each part.

CHORD is made for a robot that already knows roughly where it is, for example from its last pose or from its wheels. It compares the scan with the scan that the scanner would take at the guessed pose, and it moves the guess until the two agree. It does not pair points of the scan with points of the map.

One room is the example throughout. Its corners lie at (0, 0), (5, 0), (6, 2.5), (3.5, 4.5) and (0.5, 3.5), in metres. The scanner really stands at x = 2.6 m and y = 1.9 m, with a heading of 0.4 rad. The robot believes that the scanner stands at x = 2.75 m and y = 1.75 m, with a heading of 0.1 rad. This belief is the initial estimate, and it is 0.21 m and 0.3 rad away from the truth. The scan has 360 rays, and each range has a noise of 0.03 m. The program on the page [Use the library from C++](using-the-library.md#a-program) runs this example.

Each figure on this page has a label. "Measured" means that a run of the matching code of release 1.0.0 gave the figure, in simulation. "Measured with this version" means that the code that this page describes gave it. The figures of odometry mode with this label come from the state just before the rules for sensors that do not see a whole turn were added. "Measured on a development version" means that a state of the code between the two gave it. "Derived" means that the figure follows by arithmetic or algebra.

## The words of this page

- A pose is a position in metres and a heading in radians.
- A scan is a list of ranges, one for each ray. The rays are spread evenly over a whole turn. Ray 0 points straight behind the scanner, and the other rays follow counter-clockwise. With 360 rays, ray 180 points straight ahead. In the example, the wall ahead is 2.95 m away.
- A ray is missing when the scanner has no range for it, for example because the wall is too far away.
- The reference is what the scan is matched against. It is one closed polygon, or several of them when pillars and other free-standing things leave holes in the free space. For the example room it is the list of the five corners.
- A virtual scan is the scan that the scanner would take at some pose if the reference were the room. The library computes it by ray casting. For each ray it finds the first edge of the reference that the ray meets.
- A range difference is the range of a ray in the scan less the range of the same ray in the virtual scan. At the initial estimate of the example, the mean size of the 360 range differences is 0.28 m (measured). At the true pose only the noise is left.
- A ray counts when it has a range and its virtual ray stops at a known wall. Only such a ray has a range difference that means something.

## What goes in

| Input | Meaning | Unit |
| --- | --- | --- |
| Scan | The ranges of one whole turn, with at least 130 rays at the default settings. | m |
| Reference | The corners of a map, the outlines of the walls of an occupancy grid, or the end-points of an earlier scan. | m, in the frame of the reference |
| Initial estimate | The pose at which the search starts. The bounds of the result lie around it. | m and rad, in the frame of the reference |
| Noise of a range difference | This input is optional. It is the standard deviation of a range difference at the true pose. It switches on the acceptance test and changes nothing else. | m |
| Source of restarts | A function that gives another start after a failed acceptance test. It can be empty when there is no noise figure. | m and rad, in the frame of the reference |
| Settings | Each setting has a default. [The maintenance page](chord_maintenance.md#the-settings) lists them with their reasons. | given there |

No part of the search needs a figure for the noise. CHORD takes every limit that it needs from the scan itself.

## What comes out

| Output | Meaning | Unit |
| --- | --- | --- |
| Pose | The result. | m and rad, in the frame of the reference |
| Covariance | How far the noise of the ranges moves the pose, in x, y and heading. It can be absent. | m^2, m rad and rad^2 |
| Virtual scan | The scan that the reference gives at the resulting pose. A ray that stops at a place where no wall is known is missing in it. | m |
| Spread | The mean or the median size of the range differences at that pose. | m |
| Counts and time | The virtual scans that were cast, the restarts, and the time spent on casts. | counts and s |

A match can also end with no result. This happens when no ray counts from any start. It also happens when the initial estimate lies outside the reference, unless the reference is one earlier scan with a [wide run of missing rays](non-panoramic.md#the-words-of-this-page). A match may start anywhere around such a scan.

## How a match runs

A match first finds the heading. It then matches harmonics from low to high, and chooses the best pose on the way. It ends with a stage on the ranges themselves. This table shows the parts on the example (measured):

| After | x | y | Heading | Position error | Virtual scans so far |
| --- | --- | --- | --- | --- | --- |
| the initial estimate | 2.7500 m | 1.7500 m | 0.1000 rad | 212 mm | 0 |
| the search for the heading | 2.7500 m | 1.7500 m | 0.4142 rad | 212 mm | 1 |
| harmonics 0 to 8 | 2.6012 m | 1.9012 m | 0.3998 rad | 1.7 mm | 4 |
| harmonics 0 to 64 | 2.6020 m | 1.9013 m | 0.3995 rad | 2.3 mm | 7 |
| the last stage | 2.6017 m | 1.9015 m | 0.3996 rad | 2.3 mm | 8 |

The noise sets how near the result comes to the truth. After harmonics 0 to 8 the error is already as small as the noise allows. The later stages move the pose by less than a millimetre. Over 2000 scans with fresh noise, the position error of the result is 2.4 mm in the median and 6.6 mm in the 99th percentile. The heading error is 0.0008 rad and 0.0032 rad (measured).

### The harmonics of a scan

The ranges of a scan, written one after the other, form a wave that repeats after one turn. The discrete Fourier transform splits this wave into harmonics:

```
harmonic k = sum over all rays i of range_i * exp(-j * 2 * pi * k * i / n)
```

Harmonic 0 is the sum of all ranges, so it gives the mean range. Harmonic k says how strongly the ranges rise and fall k times in one turn, and at which rays the peaks lie. Each harmonic from 1 on is a complex number, which has a length and an angle. In the example the mean range is 2.52 m, so harmonic 0 is 360 times that, 907 m. Harmonic 2 has a length of 66 m and harmonic 4 a length of 17 m (measured).

A turn of the scanner changes the angle of harmonic k by k times the turn. It leaves the lengths almost as they are. A move of the scanner changes both. So the harmonics say where the scanner is and which way it faces. For example, turn the scanner by 0.1 rad in the example room, without noise. The angles of harmonics 1, 2 and 3 then change by 0.1, 0.2 and 0.3 rad, and their lengths by less than 0.01 m (measured).

One harmonic is not enough. Harmonic 1 is one complex number, which is two equations, and a pose has three unknowns. A whole curve of poses therefore gives the same harmonic 1 (derived). X1SMSM, an earlier method of the same family, works with harmonic 1. CHORD uses harmonics 0 to K together.

### The heading comes first

The low harmonics can only guide the pose when the heading is roughly right. CHORD therefore first looks for the best heading at the position of the initial estimate.

One virtual scan is enough for this. When the scanner turns on the spot by one ray, each ray takes the range of its neighbour. The virtual scan of a turned scanner is therefore the same list of ranges, moved along. CHORD casts the virtual scan once and moves it along, up to the bound on both sides. With 360 rays it does this in steps of 2 rays. For each turn it computes the mean size of the range differences. In the example the mean is 0.282 m without a turn. It is least after a turn by 18 rays, with 0.163 m. That turn gives a heading of 0.414 rad (measured).

The mean alone can point to a wrong heading, because the position is still wrong too. In a small room a wrong position can make the right heading look worse than a wrong one. CHORD therefore looks a second time at each turn that is better than its neighbours, and at the initial heading. It computes the small shift of the position that removes most of the range differences, and then the mean that is left. In the example, 0.034 m is left for the turn by 18 rays and 0.241 m without a turn (measured). The shift only serves to compare the turns. The next part starts at the position of the initial estimate.

Several headings can fit a scan equally well. In a room with eight equal walls, the scan looks the same after a turn by 45 degrees. Only noise tells the two headings apart. CHORD computes how far noise alone can move two means apart. Among the turns that lie within that limit of the best one, it takes the turn nearest to the initial heading. In the example the limit is 0.006 m, so the turn by 18 rays wins clearly (measured).

### From coarse to fine

CHORD now looks for the pose at which harmonics 0 to K of the virtual scan equal those of the scan. It solves for x, y and heading at the same time. `D_k` is harmonic k of the range differences, and the size of the disagreement is the cost:

```
cost = |D_0|^2 + 2 * (|D_1|^2 + |D_2|^2 + ... + |D_K|^2)
```

K grows in stages, which are 8, 12, 16, 24, 32, 48 and 64. The low harmonics hold the coarse shape of the room. They change slowly when the pose changes, so they guide the estimate from farther away. The high harmonics hold the detail, which makes the result accurate once the estimate is near.

Each stage takes up to six steps. For a step, CHORD computes how each harmonic of the virtual scan changes with x, y and heading. A formula gives this from the slope of the virtual scan, which is how fast the range changes from ray to ray. No further virtual scan is needed for it. CHORD then solves three linear equations for the change of the pose that would remove the disagreement. This is a Gauss-Newton step. The step has a damping, which is a number that shortens it when the formula is a poor guide.

1. If the step is shorter than 1 mm and turns by less than 0.0001 rad, the stage ends.
2. Otherwise CHORD casts a virtual scan at the new pose. If the cost is lower there, the step is kept and the damping falls. A ray that has no virtual range at the new pose is left out of both costs.
3. If the cost is not lower, the step is thrown away. A step out of the reference is thrown away too, unless the reference is one earlier scan with a wide run of missing rays. The damping rises a hundredfold, and the step is solved once more. After a second failure the stage ends.

### Large range differences

A few rays can be wrong by far more than the noise, for example where a map misses a wall. The cost grows with the square of each difference, so a few such rays could decide the result. CHORD cuts each range difference to a largest size, the limit, before it computes the harmonics:

```
limit = 4 * 1.4826 * median size of the range differences
```

For Gaussian noise, 1.4826 times this median is the standard deviation, so the limit is four standard deviations (derived). A few very large differences hardly move a median. In the example the limit is 0.12 m in the stages. When 12 of the 360 ranges are made 5 m too long, the result is still 3.0 mm from the truth (measured). Without the limit, a match ran to the bounds and ended 0.14 m and 0.23 rad off. It even started nearer to the truth, 0.14 m and 0.2 rad off (measured).

A ray beyond the limit still helps to choose the direction of a step up to the stage with K = 12. From K = 16 on it does not, because such a ray most often meets something that the reference does not hold.

### The best pose on the way, and the last stage

The last pose of the stages is not always the best one. CHORD keeps the pose at which the stages began and the pose at the end of each stage that moved. It compares them by one measure, which is the mean of the squared range differences, each cut to the same limit. The pose with the least mean goes on. So the chosen pose never fits worse, by this measure, than the pose at which the stages began (derived). The last stage then moves the chosen pose, with a limit of its own.

Harmonics up to 64 leave out the finest detail. The last stage therefore works on the ranges themselves. It takes only the rays whose range difference lies within the limit, so a ray beyond the limit does not pull at all. It ends when a step is shorter than a tenth of one deviation of the result. The noise changes the result by more than such a step does.

The limit of the last stage settles before the first step. Rays that meet things which the map lacks raise the median of the range differences, and the limit rises with it. CHORD therefore leaves out the rays beyond the limit and computes the limit again from the other rays. It repeats this until the limit falls no further. For example, let 40 % of the rays be wrong by far more than the noise. The first limit is then about eight standard deviations of the noise. The settled limit is about four, as it is without wrong rays (derived).

Against an occupancy grid, the last stage can also find how deep the walls lie in their cells. The part on [an occupancy grid](#an-occupancy-grid) explains this.

### Missing rays

A missing ray has no range difference, so it gets no say in any part of a match. In the example, 90 of the 360 rays can be missing in one block, and the result is still 1.8 mm from the truth. With 220 rays missing in one block the error is the same (measured).

Single missing rays here and there need more care, because the holes in the range differences disturb the low harmonics. CHORD bridges a short run of missing rays in the early stages. It joins the end-points of the two rays beside the run with a straight edge. Each ray between them gets the range to that edge. A bridge is a guess, so all bridges are dropped from the stage with K = 32 on. A run is short when the two rays beside it are at most 0.09 rad apart, which is four missing rays at 360 rays.

### The bounds

The result stays within 0.2 m of the initial estimate along x and along y, and within 0.786 rad (45 degrees) of its heading. A step that would leave these bounds ends on them. The bounds keep a match from running away.

They also mean that CHORD cannot repair a worse initial estimate. When the initial estimate of the example is 0.5 m off along x, the result lies on the bound and is 0.30 m off (measured). A result on a bound is therefore a sign that something may be wrong. The library does not check for it, and a caller can. The node makes this check and logs a warning. The sign is not a proof in either direction. A match whose true pose is out of reach can also end at a wrong pose within the bounds. With a wrong map or much noise, a result can lie on a bound although the true pose is within reach. [The maintenance page](chord_maintenance.md#results-on-the-bounds) gives the figures.

### The covariance

The noise of the ranges moves the result. A second scan from the same place gives a slightly different pose. The covariance says how large such differences are. It is a matrix of 3 by 3 numbers for x, y and heading. The square root of its first number is the standard deviation of x.

In the example the covariance gives standard deviations of 2.6 mm in x, 1.9 mm in y and 0.0013 rad in heading. Over the 2000 scans with fresh noise, the RMS error is 2.3 mm, 1.8 mm and 0.0012 rad. The covariances predict 2.4 mm, 1.8 mm and 0.0013 rad (measured).

The covariance has limits that a caller must know:

- It takes the reference as right. It does not allow for an error of a map. With a map whose corners are off by a noise of 0.05 m, it is too small. The errors in x, y and heading are then 2.0, 2.1 and 2.8 times what it predicts (measured on 19938 matches).
- Against an earlier scan it can be wrong in both directions. At a range noise of 0.03 to 0.10 m it is too large. The errors that it predicts in x and y are then 13 to 24 % above the real ones. At 0.01 m it is too small. The errors in x, y and heading are then 1.06 to 1.10 times what it predicts. At 0.20 m it is too small in x and y, with 1.09 times (all derived from measured ratios).
- It does not say whether a match ended in a wrong place. It describes the noise around the pose that was found.
- It is absent when the rays do not fix the pose, for example when all of them meet one straight wall of a polygon, or one wall along the rows or the columns of a grid. A wall at a slant to the rows of a grid is drawn in steps. The steps look like something that fixes the place along the wall, so such a match has a covariance, and it is far too small. Against an earlier scan, the noise of that scan bends the wall, and the covariance is then very large instead. It is also absent when one ray alone fixes a direction, or when three rays or fewer agree with the reference. A scan that fits to the last bit has none either.

A covariance that is large along one direction is still useful. In a long corridor the two walls fix the position across the corridor and say little about the position along it. The covariance is then large along the corridor. With a wrong map, large errors come from such places. Take the matches that ended more than 0.15 m off, and the tenth of all matches with the largest covariance. At a range noise of 0.03 m that tenth held 262 of the 331 large errors. At 0.20 m it held only 163 of 384 (measured). [The maintenance page](chord_maintenance.md#the-worst-matches-against-a-wrong-map) shows how far the covariance finds them.

### The acceptance test

A caller who knows the noise of a range difference can give it to the match. CHORD then tests at the end whether the result explains the scan. It compares the spread with a threshold:

```
threshold = 4 * (noise of a range difference) + 0.001 m
```

Above the threshold, the match starts again from another pose, at most 10 times. That pose comes from the caller. The library brings a source that draws poses within the bounds at random. When no result passes, the match returns the one with the least spread. The match does not say that its result failed, so a caller has to compare the spread with the threshold itself. The node does this and logs a warning.

Without a noise figure there is no test and no restart. A result in a wrong place then looks like any other.

## What a scan is matched against

The method is the same for a map, for an occupancy grid and for an earlier scan. The reference and the acceptance test differ:

| | Against a map | Against an earlier scan |
| --- | --- | --- |
| Noise of a range difference | `sqrt(range noise^2 + map noise^2)` | `sqrt(2) * range noise`, because both scans have noise |
| Spread in the acceptance test | the mean | the median |

For example, a range noise of 0.03 m and a map noise of 0.05 m give 0.058 m against a map. Against an earlier scan, a range noise of 0.03 m gives 0.042 m (derived). The mean would fail in scan matching, because some rays meet places that the earlier scan did not see. Their large range differences raise the mean even at the right pose, and hardly move the median.

### An occupancy grid

An occupancy grid is a map of small square cells. Each cell is free, occupied or unknown. CHORD does not walk through the cells. It follows the boundary of the free cells once, when the map arrives, and turns it into closed polygons.

No wall is known at the boundary to an unknown cell and at the end of the grid. Such a boundary is a gap, and a ray that stops at a gap does not count.

A grid only says that a wall lies somewhere in its occupied cell, and CHORD takes the middle of the cell. With cells of 0.05 m, a wall that fills the cells from 2.00 m to 2.05 m is placed at 2.025 m.

### An earlier scan

To match against an earlier scan, CHORD joins its end-points in order into a ring, and the ring takes the place of the map. The result then says how far the scanner has moved since that scan. In the example, take a second scan with fresh noise at the initial estimate as the earlier scan. The match against it ends 6.0 mm and 0.0006 rad from the truth (measured). This is a larger error than against the map, because both scans have noise.

Two kinds of edges in the ring are no walls:

- A gap is an edge across a wide run of missing rays. The earlier scan saw nothing there, so a gap in the ring stops no ray.
- A jump is an edge between a near wall and a far wall behind it. Neighbouring rays of the earlier scan met the two walls, and no wall stands between them. For example, 60 neighbouring rays meet a wall at 2 m and the other 300 meet a wall at 5 m. The ring then has two jumps, one at each end of the near wall (measured).

The earlier scan saw each wall of the ring from one side. A ray that meets a wall from the other side does not count. When the earlier scan has a wide run of missing rays, a match therefore also works from outside the area that this scan saw. This matters for a scanner that does not see a whole turn, see [Sensors that do not see a whole turn](non-panoramic.md).

A match that takes a jump for a wall is pulled to one side. When the scanner moves, some rays pass the end of the near wall and reach the far one. The same rays of the virtual scan stop at the jump. CHORD therefore finds the jumps when it makes the ring, from the earlier scan alone. A ray that stops at a jump does not count. Only the search for the heading takes the jumps for walls. With this treatment the mean position error in scan matching is 4.0 +- 0.9 % lower than with the jumps as walls. This holds at a range noise of 0.01 to 0.10 m (measured on 39860 matches, with two standard errors after the "+-"). The setting `jump_edges` switches the treatment off.

### Several earlier scans

The library can match a scan against several earlier scans at once. For each pose that it tries, it casts one virtual scan against each ring, and joins them ray by ray. The farthest wall counts, because the space in front of it was seen to be free. A wall that lies only a little nearer counts too, and the ray gets the mean of the walls that count. A wall that is much nearer does not count. It is an edge where no wall stands, or a thing that has moved away.

For example, three rings show a wall at 4.00 m, 4.02 m and 2.70 m on one ray, and the margin is 0.05 m. The ray gets 4.01 m (derived). The node matches against one earlier scan at a time.

## Odometry with keyframes

Odometry follows a sensor by matching one scan after another. The class `Odometry` of the library does this, and so does the odometry mode of the node. Each scan is matched against the keyframe, which is an earlier scan that is kept with its pose. When a match lies far enough from the keyframe, its scan becomes the new keyframe. The error of a match stays in the path only when its scan becomes a keyframe, so fewer keyframes add fewer errors (derived).

The result of a match never leaves the bounds around its start, so the start decides whether a match can succeed. There are three kinds of start:

| Start | Where the match starts | What it needs |
| --- | --- | --- |
| The keyframe | At the pose of the keyframe. | Each scan lies within the bounds around the keyframe. The keyframe distance is then half of the bound at most. A step between two scans is no longer than the bound less the distance already gone from the keyframe (derived). |
| The previous motion | Where the sensor is if it kept its speed and its turning rate since the last scan with a pose. | The sensor does not change its speed much while no scan comes. |
| The wheels | At the last pose, moved by the motion of the wheel odometry. | Wheel odometry that does not jump. |

The odometry also handles these cases:

- After a match with no result, the previous motion is forgotten. With the start from the previous motion, the next match begins at the last pose. With the start from the wheels, it begins from the wheels again. Without either, it begins at the keyframe as always.
- When a stamp is not later than the one before it, the time between the two scans is unknown. The match of that scan does not start from the previous motion or from the wheels, and has no speed limit. The scan is not corrected for the motion during its turn either. It begins at the last pose when a start from a motion is switched on, and at the keyframe otherwise.
- When the start from the wheels gives no result, the scan is matched once more from the last pose. The motion beyond the bounds is then lost.
- When a start from a motion lies outside what the keyframe saw and its match has a result, the scan is matched from the last pose too. The match from the motion is kept, unless the other one fits better by more than the noise of the scan explains, or the match from the motion is faster than the limits.
- A scan without a wall never becomes a keyframe. A wall needs two neighbouring rays that meet it. The first keyframe also needs a range on enough rays, or ranges on all sides of the sensor. A later keyframe needs about half as many ranges as the keyframe before it, so the scan of a covered sensor does not become one.
- A match that moves faster than the limits is refused, when the caller sets such limits.

The start from the previous motion with a keyframe every 0.50 m is what the odometry file of the node ships. This version was run with it on 120 simulated drives of a scanner that sees a whole turn. At a range noise of 0.01, 0.03 and 0.10 m, 1, 10 and 20 of them ended more than 1 m off (measured). Every scan after the first one got a pose in these drives. The warning about the bounds does not find most of the lost drives. With a development version, only 5 of 25 lost drives had a result on a bound (measured). The page [Limits of odometry mode](odometry-limits.md) lists the limits of each start, and the maintenance page [compares the starts](chord_maintenance.md#why-the-shipped-file-starts-from-the-previous-motion).

## A scanner that moves during a scan

A scanner takes the rays of a scan one after the other. The parts of this page so far treat a scan as if all its rays started from one pose. That is right for a scanner that stands still. A scanner that moves takes each ray from another place, and the scan comes out bent.

For example, a scanner drives at 1 m/s towards a wall that is 3.00 m ahead, with another wall 3.00 m behind it. It turns 10 times per second. The first ray points straight behind and measures 3.00 m. The ray that points straight ahead comes 0.05 s later. The scanner is then 0.05 m nearer to the wall ahead, so this ray measures 2.95 m. The last ray comes after another 0.05 s and points almost straight behind again. It measures 3.10 m. The first and the last ray are neighbours, so the scan shows a step of 0.10 m in a flat wall (all derived).

A match of a bent scan gives a pose near the one in the middle of the turn. A part of the bend stays in that pose as an error. In odometry this error adds up, because it turns the heading to the same side in left curves and in right curves (derived).

CHORD can take the bend out before the match. It needs the time of each ray and the velocity of the scanner, and computes the scan that a scanner at one pose would take:

1. The caller chooses the instant whose pose the scan gets, for example the time of the first ray.
2. CHORD moves each end-point by the motion of the scanner between that instant and the time of the ray. In the example, the end-point straight ahead was 2.95 m from the scanner. The scanner was 0.05 m ahead of the first pose then, so this end-point lies 3.00 m ahead of that pose.
3. The moved end-points do not lie on evenly spread rays any more. Each one goes to the nearest ray, and its range follows the wall to that ray.
4. When several end-points go to one ray, the nearest one counts, because it hides the others. A ray to which none goes is missing.

The scan itself does not tell the velocity. Against a map the caller has to give it, and the node reads it from the wheel odometry. In odometry it is the velocity between the last two poses, so no other input is needed. The odometry chooses the middle of the turn as its instant, because an error of the velocity then hardly moves the pose. [The maintenance page](chord_maintenance.md#why-the-odometry-counts-the-times-from-the-middle) gives the derivation.

In simulation a scanner drove round a circle at 1 m/s and 0.5 rad/s, with 10 scans per second. The pose of the node was 50 mm off at most without the correction and 4.5 mm with it. With scans that the scanner took standing still at each pose, it was 3.9 mm (all measured on a development version).

The node corrects its scans unless [`corrects_sweep`](parameters.md#corrects_sweep) is off. The library does so only when [the caller asks for it](using-the-library.md#a-scan-of-a-lidar-that-moves). [Limits of odometry mode](odometry-limits.md#a-sensor-that-moves-during-a-scan) says what the correction cannot do.

## How accurate it is

The figures of this section come from simulated scans in the rooms of five public datasets of 2D laser scans. These are aces, fr079, intel, mit_csail and mit_killian, and [the note on the test data](../chord_localisation/test/data/README.md) gives their source. Each row holds about 10000 matches with 360 rays. The initial estimate is up to 0.2 m off along x and along y, and up to 0.786 rad off in heading. Two earlier methods ran on the same cases. X1SMSM and FSM are listed under [Earlier work](#earlier-work). FSM and CHORD were told nothing about the noise, and X1SMSM was told the noise that it asks for. [The maintenance page](chord_maintenance.md#how-the-figures-were-made) says how the cases were drawn and which settings each method had.

The first table gives the position error in millimetres, as the median and the 99th percentile (measured):

| Matched against | Range noise | Noise on the corners of the map | CHORD | FSM | X1SMSM |
| --- | --- | --- | --- | --- | --- |
| a map | 0.03 m | none | 2.4 and 16.4 | 5.2 and 114 | 6.0 and 130 |
| a map | 0.20 m | none | 13.7 and 99.4 | 28.8 and 191 | 46.0 and 256 |
| a map | 0.03 m | 0.05 m | 24.8 and 289 | 32.3 and 205 | 42.5 and 307 |
| a map | 0.20 m | 0.05 m | 33.2 and 239 | 46.0 and 220 | 61.0 and 293 |
| a scan | 0.01 m | | 1.5 and 17.6 | 3.3 and 106 | 6.0 and 307 |
| a scan | 0.03 m | | 4.4 and 49.0 | 7.9 and 142 | 11.6 and 241 |
| a scan | 0.05 m | | 7.4 and 78.6 | 12.4 and 167 | 17.0 and 234 |
| a scan | 0.10 m | | 16.2 and 143 | 26.0 and 197 | 34.9 and 260 |
| a scan | 0.20 m | | 41.6 and 221 | 60.1 and 248 | 76.5 and 302 |

The second table gives the share of the matches that end more than 0.1 m or 0.1 rad from the truth (measured):

| Matched against | Range noise | Noise on the corners of the map | CHORD | FSM | X1SMSM |
| --- | --- | --- | --- | --- | --- |
| a map | 0.03 m | none | 0.00 % | 1.42 % | 2.26 % |
| a map | 0.20 m | none | 0.98 % | 10.01 % | 22.95 % |
| a map | 0.03 m | 0.05 m | 6.04 % | 9.97 % | 17.96 % |
| a map | 0.20 m | 0.05 m | 8.97 % | 17.11 % | 30.70 % |
| a scan | 0.01 m | | 0.01 % | 1.18 % | 7.83 % |
| a scan | 0.03 m | | 0.14 % | 2.32 % | 6.70 % |
| a scan | 0.05 m | | 0.51 % | 3.53 % | 9.28 % |
| a scan | 0.10 m | | 2.71 % | 8.40 % | 17.65 % |
| a scan | 0.20 m | | 15.19 % | 25.65 % | 39.24 % |

CHORD falls behind in its worst matches against a wrong map. With noise on the corners of the map, the 99th percentile of its position error is above that of FSM, as the first table shows. The median, the 90th percentile and the mean are below those of FSM at each noise and in each dataset.

The heading has one weak case too. Take the wrong map at a range noise of 0.03 m. The median heading error of CHORD is 2.25 mrad there, and that of FSM is 2.08 mrad. In the eight other rows, the median heading error of CHORD is the lower one (measured).

One part of CHORD was added after wrong headings on these same matches. It is the second look of the search for the heading. For that part the tables are no independent check, and the maintenance page gives a run on fresh matches.

A match takes a fraction of a millisecond. The next table gives the median match time on one core of an i7-13700H (measured). It covers 100 matches with 360 rays for each noise and dataset. CHORD was compiled with `-O3`, and the two other methods with `-Ofast`. The three methods ship ray casters of different speed. The last column gives the times with the ray caster of CHORD in all three.

| Matched against | Method | With its own ray caster | With the ray caster of CHORD |
| --- | --- | --- | --- |
| a map | CHORD | 0.24 ms | 0.24 ms |
| a map | FSM | 4.0 ms | 2.0 ms |
| a map | X1SMSM | 59 ms | 3.8 ms |
| a scan | CHORD | 0.29 ms | 0.29 ms |
| a scan | FSM | 7.2 ms | 2.8 ms |
| a scan | X1SMSM | 117 ms | 4.3 ms |

All of these scans are simulated. This page makes no statement about the accuracy on a real robot.

## What CHORD does not do

- It does not follow a scanner well among many thin things, such as the trunks of a forest, when the scanner has few rays. In a simulated forest, 2000 scans with 720 rays were each matched against an earlier scan. With this version, 51 % of them ended 50 mm or more from the truth, and with release 1.0.0 it was 33 %. With 360 rays it was 71 % and 73 %. With 3600 rays it was 2 % for both (all measured with the version that the sentence names, at a range noise of 0.01 m). The limit of the last stage settles in this version, and this causes the loss at 720 rays. It raised the share there from 30 to 52 % (measured on development versions). A scanner with more rays helps. [Troubleshooting](troubleshooting.md#a-path-that-goes-wrong-among-trunks) says how to notice the fault.
- It can place a scanner wrongly along a corridor when many rays meet things that the map lacks. Only the few rays to the end walls fix the position along a corridor. A corridor of 30 by 2.4 m was simulated with 720 rays and a range noise of 0.01 m. With 20 % of the rays on such things, 185 of 3000 matches ended more than 30 mm off. With 30 % it was 520. In a room and in a hall it was at most 1 of 3000 (all measured with this version).
- It does not search a map. It only looks within the bounds around the initial estimate, so it does not find a robot that is lost.
- It does not say that a result is wrong. The library returns a result on the bounds, or in a wrong place, like any other. The node warns of a result on the bounds. The acceptance test finds some of these results, and only when the caller gives the noise.
- It does not spread the rays of a narrower scanner over a whole turn. The caller has to lay the rays out by their angles and mark the others as missing. The library has a function for this, `layOutScan`, and the node uses it.
- It does not win back what a scanner does not see. With a narrower field of view the errors grow, and more matches end in a wrong place. [Sensors that do not see a whole turn](non-panoramic.md) gives the figures.
- It does not work on scans without noise when the scanner moves along long parallel walls. More than half of the ranges then do not change at all. Their median difference is zero, so the limit is zero too, and each range that did change counts as wrong. In 400 such matches the pose stayed at the start each time. With a noise of 10 mm none of 4000 matches did so (measured in simulated rooms). Only a simulator gives such scans.
- It does not always find the right pose in a very small room. A scan without noise was matched from 2511 starts within the bounds. In a room of 1 m by 1.1 m, 97 of them ended at a wrong pose. In the example room none did (measured).
- It does not always keep the heading in a room that looks the same from many headings, such as a round one. The search for the heading keeps the initial heading there, but the stages after it can turn the pose. Take 2000 matches that start at the right heading, with a range noise of 0.03 m. In a room with 12 equal walls and with 360 rays, 55 % of them ended more than 2 degrees off. In a room with 8 equal walls and with 720 rays, none ended more than 2.5 degrees off (measured).
- It does not always return the right pose against a wrong map. A wrong pose can then fit the scan better than the true one.

## Earlier work

Two earlier methods also match whole scans without pairing their points. There is no paper about CHORD, and this page is its description.

- X1SMSM matches a scan with a map: A. Filotheou, A. L. Symeonidis, G. D. Sergiadis, A. G. Dimitriou, "Correspondenceless scan-to-map-scan matching of 2D panoramic range scans", Array 18, 100288, 2023, [doi:10.1016/j.array.2023.100288](https://doi.org/10.1016/j.array.2023.100288).
- FSM matches two scans: A. Filotheou, G. D. Sergiadis, A. G. Dimitriou, "FSM: Correspondenceless scan-matching of panoramic 2D range scans", IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2022, [doi:10.1109/IROS47612.2022.9981228](https://doi.org/10.1109/IROS47612.2022.9981228). Its ROS 2 package is [`fsm_localisation`](https://github.com/fourier-scan-matcher/fsm-localisation).
