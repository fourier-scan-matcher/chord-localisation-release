# Background

This page says in short how CHORD matches scans. [How CHORD works](chord.md) explains the method with one example, and its section [Earlier work](chord.md#earlier-work) names the two methods before it.

## Matching without correspondences

CHORD does not pair points of the scan with points of the reference. It casts a virtual scan, which is the scan that the lidar would have taken in the reference from the pose estimate, and casts it again whenever the estimate moves. It compares the harmonics of the two scans. A harmonic is the part of a scan that repeats a given number of times over a whole turn, so the low harmonics hold the coarse shape of the surroundings and the high ones hold the detail. CHORD matches harmonics 0 to K together and solves for x, y and heading at the same time. K grows in stages, so the coarse shape is matched before the detail. A last stage then matches the ranges themselves. No stage needs a figure for the noise of the lidar.
