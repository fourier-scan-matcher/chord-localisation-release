# Use the library from C++

The matcher is also a C++ library that you can use without the node. It takes one scan, a reference to match the scan against, and an initial estimate of the pose. The reference is a map made of polygons, an occupancy grid, or an earlier scan. The result is a corrected position in x and y and a corrected heading. When the rays allow it, the result also has a covariance.

## A program

The program below matches one scan twice, first against a map and then against an earlier scan. The function `takeScan` stands in for a lidar and adds noise to the ranges it casts. To build the program, make it a target of your own package, as the section [As a dependency of your own package](building.md#as-a-dependency-of-your-own-package) describes.

```cpp
#include <cstddef>
#include <cstdio>
#include <optional>
#include <random>
#include <vector>

#include "chord_localisation/geometry.hpp"
#include "chord_localisation/joint_estimator.hpp"

using namespace chord_localisation;

std::vector<double> takeScan(const Pose& pose, const Reference& map,
  std::mt19937_64& engine)
{
  const std::size_t ray_count = 360;
  const double range_noise_m = 0.03;
  std::normal_distribution<double> noise(0.0, range_noise_m);
  std::vector<double> scan(ray_count);
  std::vector<double> known(ray_count);
  castScan(pose, map, scan, known);
  for (double& range : scan)
  {
    range += noise(engine);
  }
  return scan;
}

void print(const char* name, const std::optional<Estimate>& estimate)
{
  if (!estimate)
  {
    std::printf("%s: no result\n", name);
    return;
  }
  std::printf("%s: x %.3f m, y %.3f m, heading %.3f rad\n", name,
    estimate->pose.x, estimate->pose.y, estimate->pose.heading);
}

int main()
{
  const Reference map{
    {{0.0, 0.0}, {5.0, 0.0}, {6.0, 2.5}, {3.5, 4.5}, {0.5, 3.5}}};
  const Pose truth{2.6, 1.9, 0.4};
  const Pose initial{2.75, 1.75, 0.1};

  std::mt19937_64 engine(1);
  const std::vector<double> scan = takeScan(truth, map, engine);

  const Parameters parameters;
  JointEstimator estimator(parameters, scan.size());
  print("map", estimator.match(scan, map, initial, std::nullopt, {}));

  const Pose earlier = initial;
  const Reference ring = scanToReference(
    takeScan(earlier, map, engine), earlier, parameters);
  print("scan", estimator.match(scan, ring, earlier, std::nullopt, {}));
}
```

The program prints one line for each match, and both poses lie close to `truth`. The second match uses the ring of the earlier scan as its reference and the pose of that scan as its initial estimate. `scanToReference` makes this ring from the end-points of the scan. [An earlier scan](chord.md#an-earlier-scan) says which edges of the ring are no walls.

## What goes in

A scan covers a whole turn and holds one range per ray, in metres. Ray 0 points straight behind the lidar and the other rays follow counter-clockwise at equal angles. A missing ray keeps its place in the scan. A range that is zero, negative, infinite or not a number marks it as missing.

An estimator is made for one number of rays, which has to be at least 130 with the default settings. The constructor throws `std::invalid_argument` for a lower number, and `match` throws it for a scan with another number of rays than the estimator was made for.

Every pose is in the frame of the reference, in metres and radians. A map is one closed polygon or several, and a polygon inside another one is a hole. An occupancy grid, laid out as in the ROS message of that name, becomes a reference through `gridToReference` in `chord_localisation/occupancy_grid.hpp`. Its walls run through the middles of the occupied cells, along the rows and the columns.

The initial estimate has to be near the true pose, because the result never leaves the bounds around it. By default the bounds are 0.2 m along x, 0.2 m along y and 0.786 rad in heading. The settings `bound_xy_m` and `bound_heading_rad` change them.

The fourth argument of `match` is the standard deviation of the noise on the difference between a measured range and the range cast from the reference, in metres. It is optional, and the example leaves it out. Without it, `match` returns the pose it ends at and does not test it. With it, `match` tests its result and starts again from another pose when the test fails. The fifth argument then has to supply those poses, and `uniformRestarts` makes a source of them. When every start fails the test, `match` still returns the one that fits best.

Compile the library without `-Ofast` and `-ffast-math`. With `-Ofast`, a match in which more than half of the rays were infinite did not end within 20 s, and with `-fno-finite-math-only` added it did (measured).

## What comes out

`match` returns an empty `std::optional` when no ray has both a range and a known wall to compare it with, from any start. It also does so when the initial estimate lies outside the reference, unless the reference is one earlier scan with a [wide run of missing rays](non-panoramic.md#the-words-of-this-page). A match may start anywhere around such a scan, so it can return a wrong pose for a start behind a wall.

The covariance is a 3 by 3 matrix in x, y and heading, in square metres, metres times radians and square radians. It says how far the noise of the ranges moves the pose. It takes the reference as right, so it does not include the errors of a map. The covariance is an `std::optional` too, and it is empty when the rays do not fix the pose, for example when three rays or fewer agree with the reference.

## A scan of a lidar that moves

A lidar takes the rays of a scan one after the other. When the lidar moves meanwhile, each range starts from another place, and the scan comes out bent. The library matches a scan as it is, and corrects it only when you ask for that. [How CHORD works](chord.md#a-scanner-that-moves-during-a-scan) explains the correction.

For a single match, call `scanFromOnePose` of `chord_localisation/scan_layout.hpp` before `match`. It needs the velocity of the lidar and the times of the rays:

```cpp
const double turn_s = 0.1;
const double spacing_s = turn_s / static_cast<double>(scan.size());
const Pose velocity{1.0, 0.0, 0.5};
const RayTimes ray_times{0.0, spacing_s};

const std::vector<double> still =
  scanFromOnePose(scan, velocity, ray_times);
```

The velocity is in the frame of the lidar, in metres and radians per second. In the example the lidar drives straight ahead at 1 m/s and turns to the left at 0.5 rad/s. `first_s` of `RayTimes` is the time of ray 0, and `spacing_s` is the time from each ray to the next one counter-clockwise. Both are in seconds, and they count from the instant whose pose you want. With 0 for ray 0, a match of `still` gives the pose at the first ray.

The times are one line over the whole turn. The lidar therefore has to begin its turn at ray 0, which points straight behind. When it turns clockwise, it has to begin at the last ray, and `spacing_s` is negative. For a lidar that begins elsewhere, the scan and the velocity have to be turned first. [Maintaining CHORD](chord_maintenance.md#how-the-times-become-one-line) says how the node does this.

The class `Odometry` of `chord_localisation/odometry.hpp` corrects each scan by the motion between its last two poses when `corrects_sweep` is set. This setting is off by default in the library, and on in the node. Give each scan its times in `ray_times`, counted from the middle of the turn:

```cpp
OdometrySettings settings;
settings.corrects_sweep = true;

const StampedScan stamped{stamp_s, scan, std::nullopt,
  {-0.5 * turn_s, spacing_s}};
```

The pose that `process` returns is then the one in the middle of the turn. Do not count from the first ray here, because the error of the odometry can then grow from scan to scan. [Maintaining CHORD](chord_maintenance.md#why-the-odometry-counts-the-times-from-the-middle) gives the reason. By default all times are 0, and such a scan is matched as it is.

## Threads

Each thread needs a `JointEstimator` of its own. Threads may make and destroy their estimators at the same time. A program that also calls FFTW itself has to keep its own calls apart from that, as the section [FFTW and threads](#fftw-and-threads) says.

## FFTW and threads

A `JointEstimator` belongs to one thread, so two threads need two of them. Threads may make and destroy their estimators at the same time. FFTW itself does not allow this, so the library holds a lock of its own while it makes or destroys one. The node keeps one estimator and matches one scan at a time.

The lock is inside the library and covers only the calls that the library makes. A program that also makes or destroys FFTW plans itself has to keep those calls apart from the making and the destroying of estimators. The same holds for a program that runs the node of this package in its own process (all read from the code).

"Read from the code" means that nobody has measured it.
