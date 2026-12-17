# Sim-to-real tools (#37, #53)

Sends the same motion in Gazebo and on the real arm, records both, and compares them per joint.
Two kinds of run:

- **Trajectory runs (#37):** one hand-written trajectory, `trajectory.yaml`, sent straight to
  `arm_controller`. The report is [`../sim_to_real_v1.md`](../sim_to_real_v1.md).
- **Goal runs (#53):** the three MoveIt goals of `goals.yaml`, planned live by Pilz PTP with
  `positronic_moveit_config`'s `send_goals.py`. Pilz gives the same plan for the same start and
  goal, so both worlds get the same route every run. The report is
  [`../README.md`](../README.md). See [Goal runs (#53)](#goal-runs-53).

| File | What it is |
|---|---|
| `trajectory.yaml` | The one trajectory both worlds run: home, 5 points, back home, 20 s. Radians. |
| `run_trajectory.py` | Checks the file (URDF names, 10 deg inside the limits, peak speed at most 15 deg/s), moves to home, sends the trajectory as one goal, prints the result. Ctrl-C cancels the goal. `--check-only` sends nothing. `--first-move` sends only the 5 deg test move from the current pose. |
| `goals.yaml` | The three #53 goals (also 3 of #44's 20): a pose of `tcp` in `g_base` and the `ik_joints` they are sent as. Radians and metres. |
| `record_run.sh` | One run, one folder: `record_run.sh <sim\|real> <n>` waits for data, records `/joint_states` and `/arm_controller/controller_state` while `run_trajectory.py` runs, writes `run_info.txt`. With `--goal NAME` the sender is `send_goals.py --goal NAME`, with `--platform gazebo` for sim and `--platform arm` for real (#261), and the folder is `runs/<NAME>_<world>_<n>`. A failed run is renamed `_FAILED`. |
| `compare_runs.py` | Lines up two or more runs, prints per joint max, mean, signed mean, RMS and final gap in degrees, and each run's tracking error. `--plot` writes a PNG. Warns when the runs used different trajectories, goals or `goals.yaml` files. |
| `report_figures.py` | The #53 report's figures from the goal runs in `runs/`: overview heatmap of the real - sim gap, the gap next to both noise floors, tracking error against speed with the fitted lag, and a histogram of real - sim. Without real runs it writes only the Gazebo parts. |
| `test_run_trajectory.py`, `test_compare_runs.py`, `test_report_figures.py` | Unit tests, no ROS 2 needed: `python3 -m pytest docs/03_verification/sim_to_real/tools` |

Run everything from the repo root (`/ws` in the container). The world is picked by
`ROS_DOMAIN_ID`: **18 = Gazebo, 17 = the real arm**. `record_run.sh` refuses a run on the wrong
domain.

## Gazebo runs

Two shells, both opened with `ROS_DOMAIN_ID=18 make shell` and `source install/setup.bash`:

```bash
# shell 1
ros2 launch positronic_bringup gazebo.launch.py

# shell 2
ros2 control list_controllers      # arm_controller and joint_state_broadcaster: active
bash docs/03_verification/sim_to_real/tools/record_run.sh sim 1
```

Repeat with `sim 2`, `sim 3`, ... with the arm standing still between runs. Each run takes
about 30 s and ends with `error_code 0 Goal successfully reached!`.

## Real arm runs

**This moves the arm.** Follow the safety protocol of
[`../../jtc_on_the_arm/README.md`](../../jtc_on_the_arm/README.md) before the launch: two
people, one with a hand on the power plug for the whole session, bench clear, a 5 deg test move
first.

The test move is the first goal of the session, without recording: joint 1 moves 5 deg from
where the arm rests (towards the middle of its range) in 3 s, holds 1 s and comes back, 7 s in
all. Nothing else moves.

```bash
python3 docs/03_verification/sim_to_real/tools/run_trajectory.py --first-move
```

Only then the recorded runs. Each one starts with a move to home (all joints at 0), at most
15 deg/s: from the usual rest pose that is about 16 deg on joint 1 and 13 deg on joint 4.

Record on the Jetson, inside the container, so Wi-Fi cannot drop messages:

```bash
# shell 1 (laptop)
NANO=<user@jetson> make nano-build
NANO=<user@jetson> make nano-shell
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
ros2 launch positronic_bringup driver.launch.py

# shell 2, second SSH session into the same container
ssh -t <user@jetson> docker exec -it positronic-arm bash
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
export ROS_DOMAIN_ID=17
RUNS_DIR=/ws/runs bash docs/03_verification/sim_to_real/tools/record_run.sh real 1
```

**Copy the runs to your laptop right away.** `make nano-sync`, `nano-build` and `nano-shell`
mirror the laptop onto the Jetson with `rsync --delete`, which deletes them:

```bash
scp -r <user@jetson>:positronic/<you>/runs/real_1 runs/
```

At the end: `ros2 control set_controller_state arm_controller inactive`, then close the launch.

## Compare

```bash
python3 docs/03_verification/sim_to_real/tools/compare_runs.py runs/sim_2 runs/sim_3 runs/sim_4 \
  --plot runs/sim_vs_sim.png        # noise floor of Gazebo
python3 docs/03_verification/sim_to_real/tools/compare_runs.py runs/real_1 runs/real_2 runs/real_3
                                    # repeatability of the arm
python3 docs/03_verification/sim_to_real/tools/compare_runs.py runs/sim_2 runs/real_1 runs/real_2 \
  runs/real_3 --plot runs/real_vs_sim.png
```

The first folder is the baseline A; every other one is compared with it (B - A). Runs are lined
up where the reference leaves the home pose, using the header stamps (simulation time in Gazebo,
the Jetson's clock on the arm), so the two worlds' clocks never have to agree. A `_FAILED` run or
runs made with different `trajectory.yaml` files print a warning.

Bags are ignored by git (`/runs/`). Commit the numbers and the figures (`../figures/`), not the
bags.

## Goal runs (#53)

Same domains, same safety protocol and same comparison as above; what changes is the sender.
`record_run.sh --goal NAME` first runs `send_goals.py --plan-only` (plans and checks every goal,
moves nothing), then records while `send_goals.py --goal NAME --platform gazebo|arm` moves:
current pose → home, home → the goal, a 2 s hold, the goal → home. Each plan is checked before
it runs (10 deg inside the limits, at most 15 deg/s) and runs at scaling 1.0, the team's speed
(#247). `move_group` and `planning_scene.py` must be running on the same domain; without the #42
scene objects the goal is refused. The servo temperatures are read only once the recording runs:
with a servo at 55 °C or more nothing moves, and the run is left as an empty `_FAILED` folder.
Let the arm cool and use the next run number (#261).

**Gazebo**, two shells with `ROS_DOMAIN_ID=18 make shell` and `source install/setup.bash`:

```bash
# shell 1: Gazebo, move_group, planning_scene.py and RViz
ros2 launch positronic_moveit_config gazebo_moveit.launch.py

# shell 2
ros2 run positronic_moveit_config send_goals.py \
  --goals docs/03_verification/sim_to_real/tools/goals.yaml --plan-only   # twice: same digests
bash docs/03_verification/sim_to_real/tools/record_run.sh sim 1 --goal G1
```

**Real arm.** **This moves the arm.** The safety protocol above first, and the 5 deg test move
(`run_trajectory.py --first-move`) as the first goal of the session. Nobody else may use
domain 17 during the session: `ros2 node list` must show only your nodes. MoveIt and the
recording run on the laptop, connected to the Jetson. The session of 10 December ran on Wi-Fi.
A wired link, as in [`../../moveit_on_the_arm/README.md`](../../moveit_on_the_arm/README.md), is steadier:

```bash
# Jetson
NANO=<user@jetson> make nano-shell ROS_DOMAIN_ID=17
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
ros2 launch positronic_bringup supervised.launch.py

# laptop, every shell: ROS_DOMAIN_ID=17 make shell, then source install/setup.bash
ros2 launch positronic_moveit_config move_group.launch.py use_sim_time:=false
ros2 lifecycle set /safety_supervisor activate                   # bench clear
python3 docs/03_verification/sim_to_real/tools/run_trajectory.py --first-move
bash docs/03_verification/sim_to_real/tools/record_run.sh real 1 --goal G1
```

Three runs per goal and world: `sim 1..3` and `real 1..3` for each of `G1`, `G2`, `G3`. Then, per
goal:

```bash
python3 docs/03_verification/sim_to_real/tools/compare_runs.py runs/G1_sim_1 runs/G1_sim_2 \
  runs/G1_sim_3                                       # noise floor of Gazebo
python3 docs/03_verification/sim_to_real/tools/compare_runs.py runs/G1_real_1 runs/G1_real_2 \
  runs/G1_real_3                                      # repeatability of the arm
python3 docs/03_verification/sim_to_real/tools/compare_runs.py runs/G1_sim_1 runs/G1_real_1 \
  runs/G1_real_2 runs/G1_real_3 --plot docs/03_verification/sim_to_real/figures/G1_real_vs_sim.png
```

`compare_runs.py` needs no option for goal runs. When every run folder is a goal run, it compares
each move on its own: **home -> goal** from where the arm leaves home (the move to home at the
start stays under the 5 deg threshold), and **goal -> home** from where it leaves the goal. The
return is a second plan sent after a 2 s wall-clock hold, so it starts one or two control periods
(34 ms) apart from run to run; lined up once, that showed as up to 1.06 deg on J3 between two
Gazebo runs, per move it is 0.06 deg at most. The figure draws both moves on the first run's time
axis.

The report's figures, after all the runs:

```bash
python3 docs/03_verification/sim_to_real/tools/report_figures.py --runs runs \
  --out docs/03_verification/sim_to_real/figures
```

`ik_joints` are what the goals are sent as. They were solved once with `send_goals.py --solve-ik`
on the tcp of #233 and reviewed; a later tcp change (#200) does not change these runs.

## If something goes wrong

| Message | Cause |
|---|---|
| `ROS_DOMAIN_ID is '17', but sim uses 18.` | the shell was opened without `ROS_DOMAIN_ID=18` |
| `No message on /joint_states for 30 s` | the launch is not running, still starting, or on another domain |
| `REFUSED trajectory.yaml:` | a position or a speed is outside the limits; the lines below say which |
| `The arm did not answer within 1000 ms` (driver log) | the arm's power is off, or its board needs a reset: power-cycle the arm, not the Jetson, and launch again. Check first that nothing else uses the port: `sudo fuser -v /dev/ttyTHS1` on the Jetson |
| `ModuleNotFoundError: No module named 'control_msgs'` | `compare_runs.py` read a bag outside the container: run it in `make shell` |
| `ERROR: the reference never leaves the home pose` | the trajectory did not run in that bag (cancelled before it started) |
| `Refused:` or `the plan was refused, nothing sent:` (`send_goals.py`) | a goal or a plan broke a check (no `ik_joints`, limits, speed); the lines below say which. Nothing moved |
| `no /plan_kinematic_path service after ... s: is move_group running?` | no `move_group` on this domain, or it is still starting |
| `move_group has no ... (#42): is planning_scene.py running?` | the scene objects are missing: `move_group.launch.py` was started with `planning_scene:=false` |
