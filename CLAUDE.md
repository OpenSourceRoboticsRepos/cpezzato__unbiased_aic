# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Code for *Unbiased Active Inference for Classical Control* (Baioumy, Pezzato, Ferrari, Hawes; IROS 2022, arXiv:2207.13409). Two parts:

- **ROS 1 catkin package `unbiased_aic`** (C++): a 1 kHz joint-torque controller for the Franka Emika Panda implementing both the classic active inference controller (AIC) and the unbiased AIC (u-AIC). Needs a running torque interface on the real robot (franka_ros); there is no simulator in the repo.
- **`matlab/`**: the paper's 2-DOF planar-arm simulation study (Fig. 6, Table I).

## Architecture

- `include/uAIC.h`, `src/classes/uAIC.cpp`: class `uAIC`. Parameters come from the ROS parameter server (`config/*.yaml`, loaded by the launch files). `is_unbiased` selects the law:
  - `0` AIC: beliefs `mu, mu', mu''` pulled toward the goal prior `mu_d`; action `u` integrates the sensory prediction errors (`k_a`).
  - `1` u-AIC: beliefs follow sensors + Euler prediction (unbiased); action is a PID-like law `K_p(mu_d-mu) + K_d(mu_p_d-mu_p) + K_i*I`, the integral term saturated at `max_i` (so the max integral torque is `k_i*max_i`, 2 Nm with the shipped configs).
- `src/uAIC_controller.cpp`: node `unbiased_aic_uAIC`. Waits 1000 cycles, locks the current joint state as goal (`setGoalCurrentState`), then runs `minimiseF()` at 1 kHz.
- Topics: subscribes `/franka_state_controller/joint_states` (JointState, 7 joints) and `/desired_state` (JointState); publishes `/panda_joint_effort_controller/command` (Float64MultiArray, 7 torques), `/beliefs_mu`, `/beliefs_mu_p`.
- Note: `setDesiredState()` sets `mu_d = jointPos` (it ignores the message's position) and only takes the velocity reference, so the `scripts/*.py` goal publishers do not change the position goal as written.
- `launch/aic.launch` loads `config/AIC_tuning.yaml`; `launch/unbiased_aic.launch` loads `config/config_iros_tracking.yaml`. `config/uAIC_tuning.yaml` is unused by the launch files.
- `msg/reference.msg` is generated into `unbiased_aic/reference.h`. The library target does not depend on message generation, so a parallel `catkin_make` from scratch can fail with `unbiased_aic/reference.h: No such file`. Build `unbiased_aic_generate_messages_cpp` first.
- `matlab/active_inference_2DOF.m`: one reaching task with a 3 s blocking collision; `isUnbiased` switch at the top. `matlab/statistical_analysis.m`: 100 random reaching tasks from `randomized_data_no_collision.mat` (the paper's collision rows use `randomized_data_collision.mat`; you have to change the `load` line). `RealrobotDynamics.m` is the 2-DOF plant, and `generate_poses.m` regenerates the .mat files. They use `random('norm',…)` (Statistics Toolbox) and `stepinfo` (Control Toolbox).

## Commands

```bash
# in a catkin workspace (ROS Noetic)
catkin_make unbiased_aic_generate_messages_cpp && catkin_make
roslaunch unbiased_aic unbiased_aic.launch      # or aic.launch; real Panda with torque interface
rosrun unbiased_aic test_controller.py
```

## Docker

`Dockerfile` (base `ros:noetic-ros-base-focal`, plus `octave`) builds the catkin workspace in `/ws`. The repo is copied to `/ws/src/unbiased_aic`. Usage is in its header. The default command `docker/run_demo.sh` prints `[demo] RESULT: PASS|FAIL` and runs:

1. **Octave** (`docker/octave_demo.m`): runs the upstream MATLAB scripts unchanged via `docker/run_matlab_sim.m`. That driver text-substitutes `isUnbiased`, drops `clear all` and the `%% Graphics` section, and caps `n_samples` and swaps the .mat dataset. `docker/octave_shims/` provides `random.m` (normal only) and `stepinfo.m`. It prints the single-run blocked-arm beliefs and the four rows of Table I next to the paper's values. Use `N_SAMPLES` to set the number of tasks per row (default 20, paper 100; about 5 s per task). Traces are written to `/tmp/out/active_inference_2DOF.csv`.
2. **ROS** (`docker/demo.launch` + `docker/fake_panda.py`): the compiled C++ node, run through the upstream launch files, in closed loop with a decoupled 7-DOF gravity-compensated stand-in for the Panda at 1 kHz. A constant external load step is applied 4 s after the controller starts, and the holding error is checked over 30 s.

Use `RUN_OCTAVE=0` or `RUN_ROS=0` to run only one part. ROS 1 runs its own master inside the container, so it is isolated from other containers.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/cpezzato__unbiased_aic:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/cpezzato__unbiased_aic:demo osrr/cpezzato__unbiased_aic:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
