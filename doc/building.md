# Building

This page describes the container in detail and how to use this package as a dependency of your own package. [Installation](../README.md#installation) in the README gives the normal build.

## The container

The folders `docker/shared-input` and `docker/shared-output` on the host are mounted into the container, as `/home/chord_localisation/shared-input` and `/home/chord_localisation/shared-output`. Use them to give the container a recording and to take one back. At every start, the container makes everything in these two folders readable and writable for every user of the host.

The main process of the container is a shell and not the node. Start the container, and then open a shell in it:

```bash
docker compose -f docker/docker-compose.yml up -d
docker compose -f docker/docker-compose.yml exec --user chord_localisation \
  chord_localisation bash
```

`--user chord_localisation` is needed because `exec` opens a shell as root without it, and only the shell of that user has the workspace on its path. The commands of the section [Run](../README.md#run) work in that shell.

To launch the node without opening a shell first, use `bash -lc`. The ROS environment comes from the profile of the user, and `-l` makes bash read that profile:

```bash
docker compose -f docker/docker-compose.yml exec --user chord_localisation \
  chord_localisation bash -lc \
  'ros2 launch chord_localisation chord_localisation.launch.xml'
```

The container uses the network of the host, but it does not take over the `ROS_DOMAIN_ID` of the host. Without that variable, ROS 2 uses domain 0. If your robot uses another domain, for example 10, give it to `exec` each time that you open a shell or launch the node:

```bash
docker compose -f docker/docker-compose.yml exec --user chord_localisation \
  -e ROS_DOMAIN_ID=10 chord_localisation bash
```

## As a dependency of your own package

The matcher is usable without the node. Name this package in the manifest of your own package:

```xml
<depend>chord_localisation</depend>
```

Then link the target that you want. `chord_localisation::chord_localisation_core` is the matcher on its own and links no ROS library. `chord_localisation::chord_localisation_interface` is the class of the node, `chord_localisation::Interface`, and links the core and the ROS libraries that the class uses.

```cmake
find_package(chord_localisation REQUIRED)

target_link_libraries(your_target chord_localisation::chord_localisation_core)
```

Each target carries the headers of this package, the C++20 requirement and Eigen, so you do not have to find Eigen on your side. FFTW stays inside the library. Your package builds without its headers and without looking for it. Only the FFTW runtime library has to be installed, both to link your program and to run it, and `rosdep` installs it with this package.
