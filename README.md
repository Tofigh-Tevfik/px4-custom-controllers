# PX4 Custom Controllers: DFBC, MPC/CMPC, and INDI

This repository is an unofficial research fork of PX4-Autopilot for testing
custom multirotor control laws. It adds DFBC, MPC, CMPC, and INDI-related
controller paths while preserving the surrounding PX4 flight-stack structure.

This is not an official PX4 project. Use it as research software, validate in
SITL first, and do not fly it on real hardware without a full safety review.

## PX4 Base

This repository is based on PX4-Autopilot commit:

```text
e0137fe7a7a1be179db7d04b8703ef77c71a656e
```

Only the controller-related source changes, uORB messages, work-queue wiring,
SITL/CubeOrange/CubeOrange+ board configs, and trajectory files are added to the
PX4 base, together with the logs of the flight experiments. Development logs,
result archives, local editor files, and manuscript files are not included.

## Flight-Tested Version

This is the firmware flown in the flight experiments of the associated paper
(CubePilot CubeOrange+, October 2026). It includes:

- a thrust-cone envelope (tilt limit, minimum vertical thrust, and maximum
  thrust) on the commanded acceleration of the position MPC and CMPC, enforced
  by a closed-form projection in the ADMM slack update
  (`src/lib/custom_pos_control/thrust_cone.hpp`, `MPC_CONE_EN`);
- CMPC stage weights through a finite-horizon Riccati pass before every solve,
  with the terminal Riccati solution recomputed on the board (`CMPC_FHR_EN`,
  `CMPC_RIC_FULL`);
- ADMM iteration caps for the position and attitude MPC that bound the CPU load
  (`CST_POS_MAXIT`, `CST_ATT_MAXIT`);
- a flatness-based body-rate reference for the attitude MPC
  (`src/lib/custom_pos_control/flatness_rate_reference.hpp`).

## Flight Experiment Logs

`experiments/real_flight_2026-10/` contains the ULog files and tracking logs of
the flight experiments (23 and 26 October 2026) and an index of all runs
(`runs.csv`); see its README. The flown trajectories are
`trajectories/id_43.traj` to `id_46.traj` (Loop, Hairpin, Lemniscate, Kidney;
40 degree tilt set) and `id_53.traj` to `id_56.traj` (the same shapes, 45 degree
tilt set).

## Added Components

- `src/lib/custom_pos_control`: DFBC position/attitude control, position MPC,
  and conic/time-varying CMPC support.
- `src/lib/custom_att_control`: attitude MPC and INDI attitude-control support.
- `src/modules/custom_pos_control`: Offboard custom controller module.
- `src/modules/trajectory_reader`: trajectory and position-reference publisher.
- `src/modules/tracking_logger`: CSV logger for tracking experiments.
- `msg/MultiTrajectorySetpoint.msg`: horizon setpoints for MPC/CMPC.
- `msg/TrackingLogSample.msg`: tracking samples for experiment logging.
- `src/modules/mc_rate_control`: INDI rate-setpoint correction path.
- `src/lib/matrix`: small Matrix/Vector API additions needed by the embedded
  TinyMPC-style solver code.

## Controller Selection

The main runtime parameters are:

```text
CST_POS_CTRL_EN       0/1 enable flag for custom position control
CST_POS_CTRL_TYP      0 none, 1 DFBC, 2 MPC, 3 CMPC, 4 PX4_DEFAULT
CST_INDI_GAIN         gain for INDI rate-setpoint correction
CST_POS_MAXIT         ADMM iteration cap of the position MPC/CMPC
CST_ATT_MAXIT         ADMM iteration cap of the attitude MPC
```

The custom controllers consume `multi_trajectory_setpoint` and publish body-rate
setpoints through the Offboard path. `PX4_DEFAULT` forwards the first trajectory
sample as a normal PX4 `trajectory_setpoint`.

Additional tuning parameters are defined in the custom controller libraries:

```text
DFBC_*                DFBC gains and thrust/tilt limits
MPC_*                 position MPC weights and thrust/tilt limits
MPC_CONE_EN           thrust-cone envelope on/off (MPC and CMPC)
CMPC_*                CMPC weight bounds and scheduling parameters
CMPC_FHR_EN           CMPC stage weights through a finite-horizon Riccati pass
CMPC_RIC_FULL         CMPC terminal Riccati solution recomputed on the board
MPC_ATT_*             attitude MPC weights
```

## Build And Usage

Clone with submodules:

```sh
git clone --recursive <this-repository-url>
cd PX4-Autopilot
```

Build the tested SITL target:

```sh
make px4_sitl_default
```

Build the flight-tested CubePilot CubeOrange+ target:

```sh
make cubepilot_cubeorangeplus_default
```

or the CubePilot CubeOrange target:

```sh
make cubepilot_cubeorange_default
```

The SITL, CubeOrange, and CubeOrange+ board configs enable:

```text
CONFIG_MODULES_CUSTOM_POS_CONTROL=y
CONFIG_MODULES_TRAJECTORY_READER=y
CONFIG_MODULES_TRACKING_LOGGER=y
```

For CubeOrange and CubeOrange+, `CONFIG_MODULES_UXRCE_DDS_CLIENT` is disabled to keep the NuttX
firmware image within the board flash limit after adding the custom controller
modules. MAVLink-based offboard workflows remain available.

Example PX4 shell commands:

```sh
custom_pos_control start
custom_pos_control enable
custom_pos_control set mpc        # none | dfbc | mpc | cmpc | px4_default

trajectory_reader start
trajectory_reader set_traj_id 4
trajectory_reader set_mode trajectory

tracking_logger start
```

Trajectory files are expected under the PX4 storage directory as:

```text
trajectories/id_<number>.traj
```

## Tested Targets

The CubeOrange+ image of this version was flown in the experiments:

```sh
make cubepilot_cubeorangeplus_default
```

```text
build/cubepilot_cubeorangeplus_default/cubepilot_cubeorangeplus_default.px4
```

The same code builds for SITL (`make px4_sitl_default`), which was used to check
it before flight. The board images use nearly all of the available flash; review
any additional modules against the board flash limit.

## Safety Notes

- This code can command body rates and thrust through Offboard control.
- Validate controller behavior, estimator reset handling, actuator limits, and
  failsafe behavior in simulation before hardware tests.
- The modified hover-thrust estimator default `HTE_THR_RANGE` is part of the
  experimental tuning state and should be reviewed for each vehicle.

## Associated Paper

This firmware accompanies the paper:

```text
Real-Time Onboard Deployment of Model Predictive Control and
Differential-Flatness-Based Control for Quadrotor Tracking on
Resource-Constrained PX4-Compatible Flight Controllers
```

Authors: Seyed Tofigh Hosseini Moghaddam, Erdem Arslan, and Melih Ersen.

The paper PDF is not committed here by default. If a PDF is distributed with
the repository, use an author-permitted preprint/manuscript version and keep
publisher copyright constraints in mind.

## Licensing

PX4-Autopilot is distributed under the BSD 3-Clause license. The new controller
and module code in this fork is also marked BSD 3-Clause unless otherwise noted.

The TinyMPC-derived embedded solver code is marked MIT and is documented in
`THIRD_PARTY_LICENSES.md`.

Do not use the PX4 name or marks to imply endorsement of this fork.
