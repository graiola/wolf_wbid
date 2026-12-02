# wolf_wbid

Whole-body inverse dynamics for WoLF quadrupeds, with ROS 2 task wrappers.
The RBDL model, task/constraint interfaces and solver abstraction are independent
of OCS2 and ANYbotics packages. The coordinated workspace targets ROS 2 Jazzy.

The package provides Cartesian, center-of-mass, momentum, postural and wrench
tasks; dynamics, friction and joint/force constraints; and the `IDProblem`
assembly. `qpOASES` is the default solver. The additional GPL `eiQuadProg` solver
is an explicit build option.

The supported deployment uses the compiled Docker image built by
[wolf-setup](https://github.com/graiola/wolf-setup), which includes the controller
and planner. The following source-build checks are for maintainers inside a
prepared builder/development container:

```bash
colcon build --packages-up-to wolf_wbid
source install/setup.bash
colcon test --packages-select wolf_wbid
# Optional additional solver:
colcon build --packages-select wolf_wbid --cmake-args -DWOLF_WBID_ENABLE_EIQUADPROG=ON
```

ROS 1 wrappers/build paths and the RT GUI/logger dependencies are removed.
ROS 2 transport depends on the standard TF, message, service, parameter and
interactive-marker packages plus `wolf_msgs` and `wolf_controller_utils`.
RBDL and qpOASES remain in `external/` with their original attribution and
licenses. The local RBDL build uses the ROS 2/system URDF parser and Eigen's
imported CMake target. Compatibility edits avoid Eigen private APIs and use the
RBDL math-backend flag instead of Eigen's internal header guard.
The embedded RBDL copy no longer creates standalone CPack/Debian package targets;
its libraries, headers and pkg-config metadata still install with WBID for the
application image. The upstream license and historical documentation remain
unchanged.

Interactive-marker visuals use the robot's local URDF geometry, including visual
origins and fixed-joint transforms. They never block construction on TF or share
a process-wide transform listener. A generic sphere is used when a visual would
require traversing a movable joint. The geometry test covers that fallback and
the composed local transforms.

[External MPC references](docs/external_mpc_references.md) describes the ten WBID
reference streams, named-joint mapping, frame validation and reset generations.
Task construction, parameter loading and executor creation occur before runtime
activation. Concrete task destructors stop their executor before member storage
is released. `invalidateExternalReferences()` clears every MPC channel and its
planned-contact ownership when the controller lifecycle is reset.
