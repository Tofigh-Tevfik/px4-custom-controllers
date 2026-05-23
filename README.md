# PX4 Custom Controllers: DFBC, MPC/CMPC, and INDI

This repository is an unofficial research fork of PX4-Autopilot for testing
custom multirotor control laws. It adds DFBC, MPC, CMPC, and INDI-related
controller paths while preserving the surrounding PX4 flight-stack structure.

This is not an official PX4 project. Use it as research software, validate in
SITL first, and do not fly it on real hardware without a full safety review.

## PX4 Base

The clean public branch is based on PX4-Autopilot commit:

```text
e0137fe7a7a1be179db7d04b8703ef77c71a656e
```

Only the controller-related source changes, uORB messages, work-queue wiring,
SITL board config, and intended trajectory files are included in this branch.
Flight logs, generated result archives, local editor files, manuscript files,
and private traces are intentionally excluded.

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
```

The custom controllers consume `multi_trajectory_setpoint` and publish body-rate
setpoints through the Offboard path. `PX4_DEFAULT` forwards the first trajectory
sample as a normal PX4 `trajectory_setpoint`.

Additional tuning parameters are defined in the custom controller libraries:

```text
DFBC_*                DFBC gains and thrust/tilt limits
MPC_*                 position MPC weights and thrust/tilt limits
CMPC_*                CMPC weight bounds and scheduling parameters
MPC_ATT_*             attitude MPC weights
```

## Basic SITL Usage

Clone with submodules:

```sh
git clone --recursive <this-repository-url>
cd PX4-Autopilot
```

Build the tested target:

```sh
make px4_sitl_default
```

The SITL board config enables:

```text
CONFIG_MODULES_CUSTOM_POS_CONTROL=y
CONFIG_MODULES_TRAJECTORY_READER=y
CONFIG_MODULES_TRACKING_LOGGER=y
```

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

This clean branch claims SITL support only:

```sh
make px4_sitl_default
```

Hardware board configs are intentionally not claimed in this public branch until
they are rebuilt and flight-safety reviewed separately.

## Safety Notes

- This code can command body rates and thrust through Offboard control.
- Validate controller behavior, estimator reset handling, actuator limits, and
  failsafe behavior in simulation before hardware tests.
- The modified hover-thrust estimator default `HTE_THR_RANGE` is part of the
  experimental tuning state and should be reviewed for each vehicle.

## Licensing

PX4-Autopilot is distributed under the BSD 3-Clause license. The new controller
and module code in this fork is also marked BSD 3-Clause unless otherwise noted.

The TinyMPC-derived embedded solver code is marked MIT and is documented in
`THIRD_PARTY_LICENSES.md`.

Do not use the PX4 name or marks to imply endorsement of this fork.
