# arm6-moveit

A six-axis arm, planned and executed with MoveIt 2 over a mock `ros2_control` system, where the thing
measured at the end is where the joints actually went rather than whether the planner agreed with
itself.

The target pose is built from the arm's `ready` state through a forward-kinematics model written out in
`include/arm6_moveit/fk.hpp`, offset by five centimetres. That model is the same geometry as the URDF,
joint for joint and origin for origin, and it does not use ROS, MoveIt or the planner: the node plans to
the pose, executes the trajectory, reads the six joint positions back from the mock system, and puts
them through that model to get the tool position and orientation it actually reached. The printed error
is the difference between that and the pose it asked for.

## What is in it

| Path | What it is |
| --- | --- |
| `urdf/arm6.urdf.xacro` | the arm: six revolute joints, a spherical wrist, a tool flange, and the mock `ros2_control` block |
| `srdf/arm6.srdf` | the planning group (the whole chain), and the two named states `home` and `ready` |
| `include/arm6_moveit/fk.hpp` | the forward kinematics and the orientation error, with no ROS in them |
| `src/plan_and_execute.cpp` | the node: plan, execute, measure, print |
| `launch/plan_and_execute.launch.py` | the mock system, the joint state broadcaster, the trajectory controller, move_group, and the demo |
| `config/` | kinematics, joint limits, the `ros2_control` controllers, and what move_group executes with |
| `test/test_fk.cpp` | the gtest: the model against closed forms, and the error measure against a quarter and a half turn |
| `test/test_plan_and_execute.py` | the launch test: one real run, from the launch file above |
| `Dockerfile` | the same image the workflow builds in |

## Run it

```bash
docker build -t arm6-moveit .
docker run --rm arm6-moveit bash -lc '
  . /opt/ros/jazzy/setup.sh && cd /ws && colcon test --event-handlers console_direct+ &&
  colcon test-result --verbose'
```

Or on a machine that already has ROS 2 Jazzy with MoveIt 2:

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
. install/setup.sh
ros2 launch arm6_moveit plan_and_execute.launch.py     # the run, printed as one RESULT line
colcon test                                            # the gtest and the launch test
```

The `RESULT` line carries the position error in millimetres, the orientation error in degrees, and how
many points the executed trajectory had. The node exits non-zero if the arm does not reach the pose
inside five millimetres and two degrees, and the launch test fails with it.

## What the run measured

One plan and execute on the CI runner (`ros:jazzy-ros-base`), from the `ready` state to a pose 50 mm
further out in x and 30 mm lower in z, at commit `9f38800`:

| | |
| --- | --- |
| position error | 0.091 mm |
| orientation error | 0.052 deg |
| trajectory points | 15 |
| gtest | 6 of 6 |
| launch test | passed |

A second run of the same code, at `c84bc31`, printed 0.087 mm and 0.053 deg with the same 15 points.
The last printed digit moves between runs, so read the table as one run's numbers rather than a
constant. What the check enforces is the bound: five millimetres and two degrees, which both runs
clear by two orders of magnitude.

The error is where the tool frame actually ended up, measured through `include/arm6_moveit/fk.hpp`,
against the pose that was asked for. It is small because the plant is a mock system that holds every
setpoint exactly: the number says the chain from a pose target through OMPL, the time parameterisation,
the trajectory controller and the joint interfaces lands where it was told to, and it says nothing about
a real arm.

## Why the mock system, and what that costs

`mock_components/GenericSystem` takes a position command and reports it as the joint position, with no
mass, no gearbox, no friction and no controller between the command and the joint. It is the smallest
thing that lets MoveIt 2's planning and execution path be exercised end to end without a simulator,
which is the point: what is checked here is the chain from a pose target through OMPL, the trajectory
controller and the joint interfaces, and the measurement of where it ended. What is not checked is
anything about a real arm.

## Limits

- **The mock system has no dynamics.** A joint goes where the controller says, instantly. Nothing here
  models inertia, gravity, friction, backlash, a gearbox, a current limit or a following error, so a
  real arm would not reach the pose as exactly and nothing in this repository says how far off it would
  be.
- **The collision model is primitives.** Cylinders and one sphere, checked by MoveIt against each
  other. A real arm's links are not cylinders, so a clearance this planner reports is a clearance
  between the shapes in `urdf/arm6.urdf.xacro`, not between the parts of a machine.
- **The inverse kinematics is KDL's**, from `config/kinematics.yaml`, with its default search. The
  arm's kinematics are not analytic here and no attempt was made to close them; a pose KDL cannot solve
  in the configured time is a planning failure, not a proof that the pose is unreachable.
- **The tolerances are chosen, not measured.** Five millimetres and two degrees are what the node
  declares a success; they were picked as a plausible bench figure and nothing in this repository
  measures what a real arm of this size would hold.
- **The trajectory controller is run open loop** (`open_loop_control: true`), so it interpolates the
  planned points and never corrects against the measured state. With the mock system that is exact by
  construction.
- **Nothing here has run on hardware, in a simulator, or in Gazebo.** The mock system is the only
  plant. There is no sensor, no camera, no force sensing, and no perception of any kind.
- **The CI is the proof.** The build, the gtest and the launch test run inside `ros:jazzy-ros-base`;
  the sandbox this was written in has no ROS installation, so the workflow is where the code is
  compiled and run, and the badge is that run rather than a claim about it.

## Licence

MIT, see [LICENSE](LICENSE).
