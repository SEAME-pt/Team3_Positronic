# Positronic
Repository for our work at @seame-pt: ROS 2 Jazzy control of a myCobot 280 (Jetson Nano).

The Jetson runs everything that touches or guards the arm: the ros2_control driver on the serial
link (30 Hz), the safety supervisor and the thermal park. The laptops run MoveIt 2, the mission
node, RViz and the Gazebo simulation. They talk over CycloneDDS on `ROS_DOMAIN_ID` 17. How it fits
together: [architecture](docs/02_architecture/architecture.md).

## Packages

| Package | What it is |
|---|---|
| [`positronic_protocol`](src/positronic_protocol/) | Encodes and decodes the arm's serial frames: pure functions, no I/O |
| [`positronic_hardware`](src/positronic_hardware/) | The driver: the ros2_control hardware interface, its serial thread, joint limits, faults and servo temperatures |
| [`positronic_safety`](src/positronic_safety/) | The safety supervisor: halts the arm on a stop request, a lost mission heartbeat or a driver fault, keeps it stopped until a person resumes |
| [`positronic_mission`](src/positronic_mission/) | The mission node: serves `/mission/go_to_pose`, plans and executes through MoveIt, sends the mission heartbeat |
| [`positronic_moveit_config`](src/positronic_moveit_config/) | MoveIt 2 configuration, the planning scene and the goal tools (`go_to_point.py`, `send_goals.py`) |
| [`positronic_description`](src/positronic_description/) | URDF and meshes of the arm |
| [`positronic_bringup`](src/positronic_bringup/) | Launch files (driver, supervised, mission, mirror, Gazebo, wrist camera), controller configs, and the scripts `thermal_park.py` and `record_session.py` |
| [`positronic_interfaces`](src/positronic_interfaces/) | Our action, messages and service: `GoToPose`, `Heartbeat`, `SafetyStatus`, `StateTrigger` |
| [`positronic_hil`](src/positronic_hil/) | Hardware-in-the-loop tests: the real driver against the real arm, started by hand (`hil.yml`) |

## Docs

- [Architecture](docs/02_architecture/architecture.md): layers, nodes, interfaces, timing and the
  safety view; the decisions are in [ADRs](docs/02_architecture/adr/)
- [Verification](docs/03_verification/): one folder per measurement on the arm or in simulation,
  with its tools
- [HIL runner](docs/05_operations/hil_runner.md): the self-hosted runner on the Jetson
- [M1 plan](docs/M1_plan.md): epics, user stories and split by pairs
- [Sprints](docs/06_project_management/sprints/): one file per sprint, goals, review, notes
- [Standups](docs/06_project_management/standups/): one file per day in `sprint_NN/`, copied from
  the template, committed to the sprint file issue's branch, then merged to dev weekly.
- [Build and run](docs/build.md): `make` targets, laptop and Jetson workflow
- [Hardware specs](docs/00_specs/hardware/): the arm, Jetson Nano, gripper, camera, pinouts,
  serial protocol
- [Board](https://github.com/orgs/SEAME-pt/projects/116): Backlog, Sprint backlog,
  In progress, In review, Done, Epics

## Setup (Ubuntu)

```bash
sudo apt install -y git make curl x11-xserver-utils
curl -fsSL https://get.docker.com | sudo sh
sudo usermod -aG docker $USER      # then log out and back in
```

## Daily use

```bash
make image           # build the dev image (first time: a few minutes up to 20)
make doctor          # check the environment
make shell           # shell in the container, repo mounted at /ws
make build           # colcon build
make test            # colcon test (unit tests + linters)
make coverage        # line coverage of src/ per package, fails if one is below 80 % (report in coverage/)
make tidy            # clang-tidy on src/, warns only, bugprone only on test/ files as in CI (run make build first)
make tidy-strict     # clang-tidy on hardware, protocol, mission and safety, warnings are errors (CI, on dev)
make tidy-changed    # tidy-strict on only the files your branch can affect (CI, on PRs)
make format-check    # ROS lint on src/ (uncrustify, cpplint, cppcheck, copyright...), changes nothing
make format          # format the C/C++ in src/ (clang-format, then ROS uncrustify), changes your files
make help            # all targets
```

A run on the real arm: power on the Jetson, `make launch`, then `make activate`; `make stop` and
`make status` while it runs ([docs/build.md](docs/build.md#a-run-on-the-real-arm)).
On the Jetson, from your machine: `make nano-build`, then `make nano-shell` (the arm's serial
port; it stops the boot service first); `make nano-deploy` builds `origin/dev` for the boot
service, `make nano-service` installs it. See [docs/build.md](docs/build.md). The
`nano-*` targets reach the Jetson as the ssh host `nano` (user `er`): a `Host nano` entry in
`~/.ssh/config`, or `make NANO=er@<Jetson IP> nano-build`.

To run the arm or the simulation: [Arm in Gazebo](src/positronic_bringup/README.md#arm-in-gazebo)
and [Real arm under the safety supervisor](src/positronic_bringup/README.md#real-arm-under-the-safety-supervisor).

Every session on the real arm is recorded: `ros2 run positronic_bringup record_session.py --issue <n> --who <you> --what "<what you run>"`,
started before the safety supervisor is activated (a ros2 process that starts next to an active
supervisor can halt the arm), see [Recording a session](src/positronic_bringup/README.md#recording-a-session).

Per-machine settings live in `.env`: `cp .env.example .env`, then set `POSITRONIC_DDS_INTERFACE`
(your network interface, from `ip -br addr`: without it every ROS 2 node in the container fails at
start-up), `GPU` (see [docs/build.md](docs/build.md), "GPU for Gazebo and RViz") and `ARM_IP` (the
Jetson's IP: `make doctor` then also checks that the Jetson is reachable).

## Errors and warnings in your editor (dev container)

Open the repo **inside our dev image**. The editor's clangd then shows compiler errors and
clang-tidy warnings as you type, with the same ROS headers, compiler and flags as `make build`.
Nothing extra is installed on your machine: `.devcontainer/devcontainer.json` reuses the image
from `make image`.

1. `make image` (once, and again when the Dockerfile changes).
2. Open the repo in the container:
   - **VS Code:** install the **Dev Containers** extension, then run **Dev Containers: Reopen in Container**.
   - **Zed:** accept **Open in Container** when Zed asks, or run **project: open remote** → **Connect Dev Container**.
3. In the editor's terminal (now inside the container, at `/ws`): `make build`.
4. Open a `.cpp` in a package: `#include "rclcpp/rclcpp.hpp"` has no error and Ctrl+click opens the header.

In the editor's terminal, `make build`, `make test`, `make coverage`, `make format`,
`make format-check`, `make tidy` and `make doctor` run directly in that container. Run
`make image`, the `nano-*` targets, `git` and GUI apps (RViz through `make shell`) from a normal
terminal on your machine. The editor's container doesn't read `.env`: for `ros2` commands there,
`export POSITRONIC_DDS_INTERFACE=<yours>` before opening the editor.

After a Dockerfile change: `make image`, then stop the old container (`docker ps`,
`docker kill <id>`) and reopen. Zed doesn't rebuild it on its own; VS Code has **Rebuild Container**.

| Symptom | Cause | Fix |
|---|---|---|
| Every ROS include is "file not found" | The file isn't in a package, or `make build` hasn't run since the package was created. clangd only knows files listed in `build/compile_commands.json` | Put the file in a package under `src/`, run `make build` |
| Still red after `make build` | clangd started before `compile_commands.json` existed | Restart the language server once (VS Code: **clangd: Restart language server**; Zed: **editor: restart language server**) |
| `make: docker: No such file or directory` | You ran `make image` inside the container | Run it from a terminal on your machine |
| `make: rsync: No such file or directory`, or `ssh: Could not resolve hostname nano` | You ran a `nano-*` target inside the container | Run it from a terminal on your machine |

## Workflow

Issue → "Create a branch" from the issue (base `dev`) → PR to `dev` with 2 approvals (pair partner + one from another pair), squash merge → `dev` to `main` at the end of the sprint. Full rules: [docs/CONTRIBUTING.md](docs/CONTRIBUTING.md).

Before asking for reviews, you can comment `@claude` on the PR for an automated first pass
(`.github/workflows/claude.yml`, rules in [CLAUDE.md](CLAUDE.md)). It is not one of the two
approvals and none of its points block the merge (CONTRIBUTING §2.6).
