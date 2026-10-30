# Real-flight experiments (October 2026)

Flight logs of the experiments reported in the associated paper. The vehicle is an F450 quadrotor with a CubePilot
CubeOrange+ flight controller and a Here3+ GNSS receiver (CAN), running the firmware of this repository with every
controller on board.

- `2026-10-23/`: PX4 default controller (gains autotuned in flight) and DFBC.
- `2026-10-26/`: MPC and CMPC, plus two DFBC runs.

Each folder holds the ULog files written by the flight controller (`*.ulg`) and the tracking logs written by the
`tracking_logger` module (`tracking_logs_session_<id>.csv`, one per flight). `runs.csv` lists every run.

## Flights

| Date | ULog | Tracking log | Controllers | Runs (used) |
|---|---|---|---|---|
| 2026-10-23 | `2026-10-23_12_50_00.ulg` | `tracking_logs_session_137954b3.csv` | PX4 | 11 (8) |
| 2026-10-23 | `2026-10-23_13_06_04.ulg` | `tracking_logs_session_5c15deb.csv` | PX4, DFBC | 5 (3) |
| 2026-10-23 | `2026-10-23_13_12_18.ulg` | `tracking_logs_session_7d8514e.csv` | DFBC, PX4 | 14 (11) |
| 2026-10-26 | `2026-10-26_13_00_09.ulg` | `tracking_logs_session_13f6bab8.csv` | MPC, CMPC | 15 (15) |
| 2026-10-26 | `2026-10-26_13_10_31.ulg` | `tracking_logs_session_96d08e5.csv` | CMPC, DFBC | 12 (12) |

`tracking_logs_session_3a76da9b.csv` (23 Oct) is a short hover test (trajectory id 0) and is not analysed. The other
ULog files of each day are short sessions before the experiment flights; `2026-10-23_12_48_02.ulg` is the in-flight
autotune of the PX4 rate and attitude loops.

## Trajectories

The trajectory ids are those of the files in `../../trajectories/`: the tens digit is the tilt set (4: 40 degrees,
5: 45 degrees, 6: 50 degrees), the units digit the shape (3 Loop, 4 Hairpin, 5 Lemniscate, 6 Kidney). The paper uses
ids 43 to 46 and 53 to 56; the Lemniscate at 45 degrees (id 55) was flown three times with every controller to measure
repeatability. Ids 63 and 64 were flown only with PX4 and are not used. A trajectory file holds one sample every 10 ms
of 11 float32 values: position, velocity and acceleration (NED, m, m/s, m/s^2), yaw and yaw rate.

## Tracking log columns

| Column | Meaning |
|---|---|
| `timestamp_us` | sample time since boot [us] |
| `setpoint_timestamp_us`, `actual_timestamp_us` | time of the reference sample and of the position estimate it is paired with [us] |
| `battery_timestamp_us` | time of the battery sample [us] |
| `traj_id`, `run_id` | trajectory id and run number within the flight |
| `ref_x`, `ref_y`, `ref_z` | reference position, NED [m] |
| `pos_x`, `pos_y`, `pos_z` | estimated position, NED [m] |
| `battery_voltage_v`, `battery_current_a` | battery voltage [V] and current [A] |
| `controller` | controller of the run |

## runs.csv

One row per run. `complete` is false when the run ended before the end of the trajectory (several 23 Oct runs were
stopped by a low-battery failsafe). `used_in_paper` marks the runs on the eight trajectories that are complete, or whose
reference was already stationary over the missing end. Metrics: `rmse_m` is the position RMSE between the reference and
the estimate at the same time, without the first and last 0.5 s; `lag_ms` is the time shift of the flown path that best
matches the reference; `frechet_m` is the discrete Frechet distance between the flown and reference paths; `energy_Wh` is
the electrical energy from battery voltage and current; `cpu_load_pct` is the mean CPU load of the flight controller.

The ULog files report the firmware's development commit `96309455ce` (built with local changes); the flown source code is
the content of this repository.
