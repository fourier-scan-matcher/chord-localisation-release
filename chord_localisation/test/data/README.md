# Stored matches

The six text files of this folder hold 240 matches, 40 in each file. Each match has a scan, a reference to match it against, an initial estimate, and the pose at which the match ended. The test `test_reference_agreement.cpp` runs the matches through the library and compares its poses with the stored ones.

## Where the matches come from

The scans and the references are simulated. The rooms in which they were simulated come from four public datasets of 2D laser scans, which the file names give. No file holds a recorded scan as it was recorded.

| File | Dataset | Matched against | Noise on each range | Noise on the corners of the map |
| --- | --- | --- | --- | --- |
| `map_aces_clean.txt` | aces | a map | 0.03 m | none |
| `map_fr079_corrupted.txt` | fr079 | a map | 0.03 m | 0.05 m |
| `map_intel_corrupted.txt` | intel | a map | 0.20 m | 0.05 m |
| `scan_aces.txt` | aces | a second scan | 0.03 m | none |
| `scan_aces_noiseless.txt` | aces | a second scan | none | none |
| `scan_mit_csail.txt` | mit_csail | a second scan | 0.10 m | none |

The noise is Gaussian, and each figure is its standard deviation. The noise on a corner of a map is added along x and along y. In the files whose names begin with `scan_`, both scans have the noise.

Each match was made in these steps:

1. The 40 matches of a file use 40 scans that are spread evenly over the dataset. A dataset scan covers half a turn. It was closed to a whole turn with its shortest range, and its end-points make the room.
2. The corners of the reference map are the end-points of a scan that was cast in this room from the pose of the dataset scan. There are 180 corners for a map, and 360 for the room of a second scan.
3. The true pose was drawn at random inside the room, away from its walls. When a room had no such place, the pose of the dataset scan was taken. The initial estimate was drawn within 0.2 m of it along x and along y, and within 0.786 rad of its heading.
4. The scan was cast from the true pose with 360 rays, and got its noise. In the files whose names begin with `scan_`, a second scan was cast from the initial estimate. Its end-points are the reference.
5. A Python implementation of the method, which was used during development, matched the scan. It was told nothing about the noise. The pose at which it ended is the stored result. That implementation is not part of this repository.

The stored result is not the true pose. The true pose is not in the files.

## Format

A file is plain text, with numbers that are separated by white space. Lengths are in metres and angles in radians. The first line holds the number of matches. Each match then takes five lines:

| Line | Content |
| --- | --- |
| 1 | The number of the dataset scan, the number of rays, and the number of corners of the reference. |
| 2 | The initial estimate, as x, y and heading. |
| 3 | The ranges of the scan, one for each ray. Ray 0 points straight behind the sensor, and the other rays follow counter-clockwise at equal angles. |
| 4 | The corners of the reference in order, as x and y of each corner. The last corner joins the first one. |
| 5 | The stored result as x, y and heading. Two more numbers follow, which are the steps and the virtual scans that the Python implementation took. No test reads these two. |

For example, a file begins with the line `40`, and a match against a second scan begins with the line `0 360 360`. No ray is missing in these files.

## The datasets

The files were made from the copies of the datasets that come with the public code of [X1SMSM](https://doi.org/10.1016/j.array.2023.100288). The X1SMSM paper names their source, which is the page [SLAM Benchmarking](http://ais.informatik.uni-freiburg.de/slamevaluation/datasets.php) of the Department of Computer Science of the University of Freiburg. That page names the people who provided the recordings:

| Dataset | Place | Provided by |
| --- | --- | --- |
| aces | ACES Building, Austin | Patrick Beeson |
| fr079 | Freiburg Indoor Building 079 | Cyrill Stachniss |
| intel | Intel Research Lab, Seattle | Dirk Haehnel, and Dieter Fox as Radish names him |
| mit_csail | MIT CSAIL Building | Cyrill Stachniss |

The experiments that the pages in [`doc`](../../../doc/chord.md) report also use mit_killian, which is the dataset of the MIT Killian Court from the same page. Mike Bosse and John Leonard provided it. This folder holds nothing made from it.

The page thanks the people who made their datasets public on Radish, the Robotics Data Set Repository. It says that these datasets are under the Creative Commons Attribution License, and links to [version 1.0](http://creativecommons.org/licenses/by/1.0/) of that licence. The page itself did not answer in December 2026. This statement comes from the [copy of the page](https://web.archive.org/web/20200223173309/http://ais.informatik.uni-freiburg.de/slamevaluation/datasets.php) that the Internet Archive took on 23 February 2020. Radish says the same on its [front page](http://web.archive.org/web/20130131213338/http://radish.sourceforge.net/index.php), and asks for this acknowledgement: These data sets were obtained from the Robotics Data Set Repository (Radish), A. Howard and N. Roy, 2003, http://radish.sourceforge.net/. Thanks go to Patrick Beeson, Cyrill Stachniss, Dirk Haehnel and Dieter Fox for providing this data. The MIT licence of this package does not cover what these files take from the datasets. The file `LICENSE` in this folder says so.

The simulated scans and references of this folder are changed from the datasets in the way that the steps above describe.
