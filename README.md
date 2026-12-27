# ros2-multi-drone-task-allocation

A centralized ROS 2 framework for **fault-tolerant multi-drone task allocation**, with a lightweight physics layer, automated fault injection and a reproducible experiment pipeline.

The ROS 2 package is called `swarm_research`.

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E)
![Python](https://img.shields.io/badge/Python-3.10-3776AB)

One task manager assigns prioritized tasks to two simulated drones through ROS 2 actions. When a task fails it is retried; when a drone dies, it is removed from the pool and its task is re-queued and finished by the survivor. A batch runner executes 105 runs across 7 conditions and a script turns the logs into figures and tables.

<p align="center">
  <img src="docs/images/fig_timeline_midtask.png" width="520" alt="Timeline of a run in which drone1 dies mid-task and drone2 finishes the mission">
</p>

*A run in which drone1 dies (X). The task manager re-queues its task and drone2 finishes the mission.*

## Contents

- [How it works](#how-it-works)
- [Results](#results)
- [What the results do and do not show](#what-the-results-do-and-do-not-show)
- [Quick start](#quick-start)
- [Running the experiments](#running-the-experiments)
- [Repository layout](#repository-layout)
- [Engineering notes](#engineering-notes)

## How it works

```mermaid
flowchart LR
    TM[task_manager] -- "TaskAssign action: goal" --> C1[drone_controller1]
    TM -- "TaskAssign action: goal" --> C2[drone_controller2]
    C1 -- "feedback, result" --> TM
    C2 -- "feedback, result" --> TM
    C1 -- "heartbeat, battery" --> TM
    C2 -- "heartbeat, battery" --> TM
    C1 -- cmd_vel --> P1[drone1_physics]
    C2 -- cmd_vel --> P2[drone2_physics]
    P1 -- odometry --> C1
    P2 -- odometry --> C2
    TM -- "swarm/task_events" --> DL[data_logger]
    CS[comm_simulator] -. "link quality (passive)" .-> DL
    DL --> OUT[("events and telemetry CSV, summary JSON")]
```

**Allocation.** `task_manager` keeps a priority queue of tasks and runs the allocation loop at 1 Hz. The highest-priority pending task goes to an available drone chosen greedily by remaining battery. Each task carries a time budget; a controller aborts a task that exceeds it.

**Two-tier fault model.**

| Level | Trigger | Response |
|---|---|---|
| Task | A task fails or times out | Retry, up to 3 attempts, then `PERMANENTLY_FAILED` |
| Drone | A controller reports `DRONE_DEAD` | Drone is excluded from allocation immediately; its task is re-queued without using up a retry |

**Lightweight physics.** Instead of a full simulator, `drone1_physics` and `drone2_physics` integrate `cmd_vel` into odometry at 10 Hz, so the whole pipeline runs on a laptop or VM. Drones fly at 2 m/s; drone1 starts at (0, 0) and drone2 at (25, 0).

**Link model.** `comm_simulator` runs a Gilbert-Elliott two-state (GOOD/BAD) channel and records packet-loss probability and latency per state. It is **passive**: it does not drop or delay any ROS 2 traffic.

**Fault injection.** `inject_fault.py` publishes to `/droneX/inject_death`. Mid-task mode waits until the drone has accepted a task and then kills it about 5 s later; startup mode kills it 2 s after the injector starts. A dead drone stops publishing heartbeats, aborts its mission and reports `DRONE_DEAD`.

**Logging.** Every assignment, acceptance, completion and failure is published as JSON on `swarm/task_events` and written by `data_logger` as `events_<condition>_<timestamp>.csv` with columns `sim_time, event_type, drone_id, task_priority, detail`. Telemetry and a per-run summary JSON are written alongside.

## Results

105 runs: 7 conditions, 15 runs each, one mission of 3 tasks per run, code and configuration frozen before collection. Values are mean ± SD.

| Condition | Tasks completed | Makespan (s) | Extra assignments |
|---|---|---|---|
| Baseline (2 drones) | 45 / 45 | 114.0 ± 4.9 | 0 |
| Moderate link model | 45 / 45 | 113.1 ± 3.9 | 0 |
| Severe link model | 45 / 45 | 112.1 ± 2.7 | 0 |
| Single drone | 45 / 45 | 149.2 ± 9.8 | 0 |
| Low battery (drone1 at 15%) | 45 / 45 | 200.2 ± 5.2 | 0 |
| Drone death at startup | 45 / 45 | 201.2 ± 7.6 | 15 |
| Drone death mid-task | 45 / 45 | 201.9 ± 4.6 | 15 |

Makespan is the time from the first assignment to the last completion.

- **Every task completed in every run** (315 / 315), including all 30 runs with a drone death.
- **Two drones are 1.31x faster than one** (149.2 s to 114.0 s). The long task cannot be split, so it sets a floor on the makespan.
- **Recovery is capacity-bound.** After a drone dies, the orphaned task is assigned again after 107.7 ± 4.9 s (mid-task) or 115.2 ± 6.6 s (startup) and completes after 145.7 ± 4.8 s or 152.9 ± 6.7 s. The survivor is busy with its own long task first. The resulting makespan equals that of drone2 flying the whole mission alone (200.2 s, the low-battery condition), so recovery adds no measurable overhead beyond the lost drone.
- **Low battery:** the greedy allocator gave all 45 tasks to drone2 and none to the weak drone1.

<p align="center">
  <img src="docs/images/fig_makespan_by_condition.png" width="460" alt="Makespan per condition, 15 runs each">
</p>

## What the results do and do not show

- The link-model conditions are a **repeatability control**, not a robustness test. The model is passive, so the three makespans agree within run-to-run noise as expected.
- Deaths are **fail-stop with an explicit report**. Detecting a silent crash through heartbeat timeouts is not measured, and both injected deaths happen in the first seconds of the mission.
- No battery fault or preemption occurred in the final data, so that code path is **not exercised** by the experiments.
- Scale is small: 2 drones, 3 tasks, one mission, kinematic point-mass drones, one VM. Statistics are descriptive.
- The central task manager is a single point of failure and is not replicated.

## Quick start

Tested on Ubuntu 22.04 (ARM64 VM) with ROS 2 Humble.

```bash
git clone https://github.com/shivam-robotics/ros2-multi-drone-task-allocation.git ~/ros2_work
cd ~/ros2_work
colcon build --symlink-install
source install/setup.bash
ros2 launch swarm_research swarm.launch.py condition:=baseline
```

The scripts in the repository root expect the workspace at `~/ros2_work`.

Launch arguments: `condition`, `battery1`, `battery2`, `single_drone`.

## Running the experiments

```bash
# all seven conditions, 15 runs each (several hours)
python3 run_experiments.py \
  --conditions baseline moderate severe drone_death_midtask drone_death_startup low_battery single_drone \
  --runs 15 --duration 650

# quick check
python3 run_experiments.py --conditions baseline drone_death_midtask --runs 3 --duration 650

# figures and tables from the logs
python3 make_figures_v2.py
```

A run ends as soon as all three tasks reach a terminal state; `--duration` is only a safety ceiling. The runner cleans up ROS processes between runs, refuses to start if leftovers are detected, and records every run in `experiment_manifest.csv`.

`make_figures_v2.py` writes four figures plus `results_table.csv` and `results_table.tex` to `src/swarm_research/data/result/plots_v2/`.

The final dataset (event logs and summaries of all 105 runs) is in `src/swarm_research/data/`. Telemetry CSVs are not committed; the runs regenerate them.

## Repository layout

```text
.
├── run_experiments.py              batch runner with early exit
├── inject_fault.py                 fault injector (midtask / startup)
├── make_figures_v2.py              figures and tables from the logs
├── docs/images/                    figures used in this README
└── src/
    ├── my_robot_interfaces/        custom messages and the TaskAssign action
    └── swarm_research/
        ├── swarm_research/
        │   ├── nodes/              task_manager, drone controllers, physics, comm_simulator, data_logger
        │   ├── utils/              task definitions and task launchers
        │   └── launch/             swarm.launch.py
        └── data/                   run logs and results
```

## Engineering notes

- **A tight time budget looked like a fault-tolerance problem.** In early runs about 10% of task attempts failed, always at exactly 110 s. The cause was a fixed budget on the long task combined with drone2 starting 25 m away, so it often needed longer than the budget. I raised the budget to 180 s and re-ran the whole experiment set on frozen code instead of mixing data from two configurations.
- **Event identity matters.** A positional-argument mistake once put the failure reason into the task column of the event log, which silently broke the recovery-time analysis and the runner's early-exit detection. I now run a short smoke test and inspect its logs before every full batch.
- **Reproducibility.** All 105 reported runs come from one code snapshot and one configuration.

## Author

Shivam Solanki, MITS Gwalior.