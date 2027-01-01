# wolf_wbid

Whole-body inverse dynamics for WoLF quadrupeds, with ROS 2 task wrappers.
The RBDL model, task/constraint interfaces and solver abstraction are independent
of OCS2 and ANYbotics packages. The coordinated workspace targets ROS 2 Jazzy.

The package provides Cartesian, center-of-mass, momentum, postural and wrench
tasks; dynamics, friction and joint/force constraints; and the `IDProblem`
assembly. `qpOASES` is the default solver. The additional GPL `eiQuadProg` solver
is an explicit build option.

Arm chains with fewer than six actuated joints contribute translation rows
to the Cartesian objective. This applies to the four-joint Spot+Kinova arm.
All arm joints remain in the full RBDL dynamics, and foot contacts retain their
existing constraints. The QP projects arm position and velocity limits over
the measured controller step. Continuous joints retain their velocity bounds
and have unbounded position coordinates. The combined arm effort uses the
URDF effort limits after solver and impedance commands are summed.

The arm takes stamped `wolf_msgs/msg/Cartesian` commands on
`reference/<end_effector>` in the controller namespace. Commands must use the
model base frame, with stamps in the active control clock. For Spot+Kinova this
is `base_link`. The URDF arm chain provides an outer reach bound that rejects
targets beyond full extension. The arm command also rejects tool origins
inside a base collision box. Targets that pass these checks still require
joint, whole-arm collision and swept-path feasibility checks. Only the ACTIVE WPG session accepts commands. After an active
stream exceeds the 250 ms freshness window, the arm holds its measured pose
and requires a new stand-up before accepting references. Stand-down and
emergency stop clear arm authority through the controller lifecycle.

The supported deployment uses the compiled Docker image built by
[wolf-setup](https://github.com/graiola/wolf-setup), which includes the controller
and planner. The following source-build checks are for maintainers inside a
prepared builder/development container:

```bash
colcon build --packages-up-to wolf_wbid --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select wolf_wbid
# Optional additional solver:
colcon build --packages-select wolf_wbid --cmake-args -DWOLF_WBID_ENABLE_EIQUADPROG=ON
```

ROS 2 transport depends on the standard TF, message, service, parameter and
interactive-marker packages plus `wolf_msgs` and `wolf_controller_utils`.
RBDL and qpOASES remain in `external/` with their original attribution and
licenses. The local RBDL build uses the ROS 2/system URDF parser and Eigen's
imported CMake target. Compatibility edits avoid Eigen private APIs and use the
RBDL math-backend flag instead of Eigen's internal header guard.
The embedded RBDL libraries, headers and pkg-config metadata install with WBID
for the application image. The vendored sources retain their original licenses
and attribution.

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

For simulation timing evidence, set `WOLF_WBID_PROFILE_TIMING=1` on the
controller process. The shutdown records report fixed-bin wall-clock
percentiles for the QP backend and the full inverse-dynamics calculation.
Each record includes the sample count, exact maximum and number of solves
that exceeded their cycle period. Profiling is opt-in and its accumulators
use fixed storage.
