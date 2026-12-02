# Raio Navigation2

This package builds the Nav2 1.3.14 algorithms used by the
[TurtleBot3 NavigateToPose example](../README.md). It includes AMCL, NavFn,
the layered costmaps, the MPPI controller, the behavior tree, the
velocity smoother, collision monitoring, and recovery behaviors.

## Build

On Linux with CMake 3.24+ and C and C++ compilers:

```bash
python3 -m pip wheel --no-deps .
```

[CMake](CMakeLists.txt) fetches pinned, checksummed upstream sources.
The scripts in [cmake/](cmake) prepare build copies by adapting ROS
interfaces to the example's native adapters. The wheel includes the
upstream notices and pertinent source files, including the LGPL 2.1
license for AMCL components.

## Layout

- [native/](native) contains the C++ adapters and C interfaces.
- [src/raio_navigation2/](src/raio_navigation2) contains the Python bindings and Raio nodes.
- [tests/](tests) exercises the native AMCL and NavFn entry points.
- [validation/](validation) groups reference captures, fixtures, and replays by component.

| Validation | What it checks |
| --- | --- |
| [Costmap inflation](validation/costmap) | Matches the stock grid cell for cell. |
| [Obstacle and voxel layers](validation/observation) | Matches composed costmaps, rolling window origins, and voxel columns. |
| [MPPI](validation/mppi) | Matches commands and the blocked-map result using identical local paths and costmaps. |
| [Velocity smoother](validation/smoother) | Matches the stock open-loop commands and timeout behavior. |

Each component replay supports `--diagram` to export its Raio graph.
