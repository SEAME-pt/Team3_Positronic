# Building and running

Everything runs inside Docker, through `make`. Run every command from the repository root, either in a
terminal on your machine or in your editor's dev container terminal (see the README).
`make help` lists the commands; this page explains when to use each one and what to watch out for.

## Where things run

- **Your Machine**: you edit code in `src/`, and build, test and format it in the `positronic-dev:jazzy` container.
- **The Jetson** (`ssh nano`): only code that needs the arm runs there, in the `positronic-runtime:nano` container.
  Each person has their own copy of the repo in `~/positronic/<your machine username>`.
- Both containers use ROS 2 Jazzy, CycloneDDS and `ROS_DOMAIN_ID=17`, so nodes on your machine and the Jetson see each other.
  CycloneDDS uses one network interface only: set yours in `.env` as `POSITRONIC_DDS_INTERFACE` (see `.env.example`;
  why: [pauses.md](03_verification/rt_profile/pauses.md), #142).

**What runs where on the real arm.** The Jetson runs the driver, `controller_manager` and the joint trajectory
controller: the loop that talks to the servos. Your machine runs MoveIt (`move_group`), RViz and Gazebo.
MoveIt sends each planned trajectory once over the network to the controller on the Jetson, so a Wi-Fi hiccup
delays the next plan but never stalls the control loop. It also keeps MoveIt's memory use and size off the
Jetson (4 GB RAM, small disk). Two consequences:

- The clocks of your machine and the Jetson must agree (NTP). MoveIt rejects `/joint_states` that look old
  ("didn't receive robot state with recent timestamp").
- If your machine dies mid-motion, the Jetson's controller still finishes the trajectory it already has.
  The e-stop must never depend on your machine.

Why, and when to revisit: [ADR 0003](02_architecture/adr/0003-moveit-on-laptops.md).

Always edit on your machine. Every `nano-*` command first mirrors your machine's repo onto the Jetson, so anything
you change directly on the Jetson is overwritten.

## Docker images

One `docker/Dockerfile`, three targets that share their lower layers (why: [ADR 0001](02_architecture/adr/0001-one-dockerfile-three-targets.md)):

| Target | Image | Used by | Has |
| --- | --- | --- | --- |
| `runtime` | `positronic-runtime:nano` | The Jetson (`make nano-image`) | ros2_control, pymycobot, ROS lint set |
| `ci` | `positronic-dev:jazzy` in CI, pulled from `ghcr.io/seame-pt/team3_positronic-ci` | GitHub Actions | `runtime` + clang tools + MoveIt |
| `dev` | `positronic-dev:jazzy` | Your machine (`make image`) | `ci` + Gazebo, RViz, rqt |

**Adding a package:** put it in the lowest stage that needs it (rules at the top of the Dockerfile),
then `make image`. Only that stage's layer is downloaded again. CI builds, lints and tests `src/` in
`ci`, and builds the Jetson's packages (`NANO_PACKAGES`, see `make nano-build`) in `runtime`, so a
package in the wrong stage fails in CI, not on your laptop or the Jetson. CI runs on amd64, so it can't
catch a package that only fails on the Jetson's arm64. A PR that only changes `docs/` or `.md` files skips
all of this: only the `CI` check runs, and it passes. Build one target by hand with
`docker build --target <name> docker`.

## First time

```bash
cp .env.example .env          # your per-machine settings (git-ignored): set GPU=, see "GPU for Gazebo and RViz"
make image                    # build the dev image (a few minutes up to 20, depending on your connection)
make doctor                   # every line should say [ok]
```

Get the Jetson's IP with `ssh nano "hostname -I"` (the first address) and put it in `.env` as `ARM_IP=<ip>`,
so `make doctor` also checks that the Jetson is reachable. The Jetson image is built by
one person, not by everyone (see *Jetson commands*).

For errors and warnings in your editor, open the repo in the dev container: README,
"Errors and warnings in your editor". Nothing is installed on your machine.

## Daily workflow

```bash
# On your machine: write code, then
make build          # compile
make test           # unit tests
make format         # fix formatting before committing

# On the Jetson, when the code needs the arm
make nano-build     # copy your code to the Jetson and compile it there
make nano-shell     # open a shell there, with the arm's serial port
ros2 run <package> <node>
```

In a second terminal, `make shell` on your machine gives you `ros2 topic echo`, `ros2 service call`
and RViz, all talking to the nodes on the Jetson.

## A run on the real arm

The Jetson's side starts at boot ([Jetson boot service](#jetson-boot-service)): the driver and the
safety supervisor, both inactive. The arm holds still until a person runs `make activate` (#45).

```bash
# Power on the Jetson (and the arm). Nothing to do there.
make build          # on your machine, once after a pull
make launch         # move_group, the mission node and RViz; the mission node configures and activates by itself
make activate       # second terminal: prints the status, then activates the safety supervisor. Now the arm may move
make jog            # move it by typed points (go_to_point.py): goes to the jog zero first
make status         # any time: the supervisor's state and mode, why it last stopped, whether the hardware stopped
make stop           # halt the arm through the supervisor (a software halt, not an e-stop)
```

`make status`, `make activate` and `make stop` only call the supervisor's services and topics
(`/safety_supervisor/status`, its lifecycle, `/safety_supervisor/stop`), the ones any other tool
uses: they hold no logic of their own. `make status` prints the latched status message as it is:

| Field | Values (`positronic_interfaces/msg/SafetyStatus.msg`) |
| --- | --- |
| `mode` | 0 stopped, 1 resuming, 2 monitoring (the arm may move), 3 halting |
| `reason` (of the last halt) | 0 none, 1 `make stop`, 2 mission heartbeat lost, 3 driver fault, 4 fault data lost, 5 supervisor deactivated, 6 resume failed |
| `fault_code` | the driver's last fault code, 0 none, `.nan` before the first one |
| `hardware_stopped` | `true`: the hardware confirmed the halt |

**After a halt**, whatever stopped it (`make stop`, a lost heartbeat, a driver fault), the supervisor is
inactive again. `make status` says why; fix the cause, then `make activate` again. If the supervisor refuses,
`make activate` says so and fails; the reason is in its log:
`ssh nano journalctl -u positronic-driver -n 20` (for example "No mission heartbeat": `make launch` isn't
running, or the mission node is not active).

`make launch` (and `make doctor`) first warn, without stopping, when your dev image was built from another
`docker/Dockerfile` or `docker/setup-user.sh` than `origin/dev` (as of your last `git fetch`): run `make image`.

The Jetson runs `origin/dev` as `make nano-deploy` last built it. To try your own branch on the arm, use
`make nano-shell` ([Jetson commands](#jetson-commands)): it stops the boot service first.

## Dev commands

**`make image`**: builds `positronic-dev:jazzy`, the `dev` target of `docker/Dockerfile`. Run it once, and again whenever
someone changes the Dockerfile. It doesn't compile our code.

**`make shell`**: opens a terminal inside a fresh container. Your repo is at `/ws`, and ROS is already
loaded. Use it for anything interactive: `ros2 topic list`, `ros2 topic echo /joint_states`, `rviz2`.
For RViz, don't run it over SSH, it needs to be able to open windows.
`exit` leaves; the container is deleted, but your files stay because the container uses your real repo folder.

**`make build`**: runs `colcon build` on every package in `src/`. The output goes to `build/`,
`install/` and `log/` (ignored by Git). It also writes `build/compile_commands.json`, which `make tidy`
and the editor's clangd use to understand the code (see the README, "Errors and warnings in your editor").
To build only one package, use `make shell` and run `colcon build --packages-select <package>`.

**`make test`**: runs every package's tests plus linters and prints a summary. Read the last lines: they say how
many tests failed. Run `make build` first, since the tests run against the last build. Tests run 4 at a time
inside each package (`make test TEST_JOBS=1` for one at a time). `ROS_DOMAIN_ID` is unset for them, so each
test registered with `ament_add_ros_isolated_gtest` gets a free domain: a new test that starts ROS should use it.

**`make coverage`**: measures which lines of `src/` (C++ and Python) the tests run. It builds and tests
everything a second time with coverage on, in `build_cov/` and `install_cov/`, so your normal build
is untouched; expect it to take about as long as `make build` plus `make test`. It prints one line per
package and fails if any package is below 80 % (the total is only for information). The data goes to
`coverage/`. CI runs it on every PR: the table is in the job summary, and a package below 80 % blocks the
merge (ADR 0005, #46).

**`make format`**: rewrites C++ files in `src/` with clang-format (`.clang-format`), then ROS's uncrustify. It changes files, so check
`git diff` afterwards. **`make format-check`** only reports problems, without changing anything; use
it to check before pushing.

**`make tidy`**: runs clang-tidy (static analysis, rules in `.clang-tidy`) on our code. Needs
`make build` first. Warnings don't fail the command; read them and fix what's real.

**`make tidy-strict`**: the same, but only on the packages that talk to the arm or command it
(`positronic_hardware`, `positronic_protocol`, `positronic_mission`, `positronic_safety`), and every
warning is an error. Test files (`test/`) get the `bugprone-*` checks only (ADR 0007). CI runs it after
each merge to `dev`. Needs `make build` first.

**`make tidy-changed`**: `make tidy-strict` on only the files your branch can affect since
`origin/dev`: the `.cpp` files you changed, every file that includes a header you changed, a whole
package if you changed its `CMakeLists.txt` or `package.xml`, and everything if you changed
`.clang-tidy` or the Dockerfile. CI runs this on PRs, so run it before you push changes to those
packages. Needs `make build` first. Uncommitted changes count; new files only once you `git add` them.

**`make doctor`**: checks the environment: ROS, tools, write access to the repo, ROS 2 messaging.
With `ARM_IP=<jetson ip>` it also checks the Jetson is reachable. Run it first when something is
broken. On your machine it also checks the dev image was built from `origin/dev`'s `docker/Dockerfile`
and `docker/setup-user.sh` (the files CI hashes for its image): `make image` records their hash on the image.

**`make clean`**: deletes `build/`, `install/` and `log/`, and the coverage outputs (`build_cov/`,
`install_cov/`, `coverage/`). Use it when a build behaves strangely, then `make build` again.

## Jetson commands

**`make nano-sync`**: copies your repo to `~/positronic/<you>` on the Jetson. It mirrors: files you
deleted on your machine are deleted there too. `.git`, `build/`, `install/` and `log/` are not copied, since
the Jetson builds its own. You rarely call it directly; the two commands below run it first.

**`make nano-build`**: syncs, then compiles on the Jetson in a throwaway container. It compiles only the
packages in `NANO_PACKAGES` (top of the Jetson section of the Makefile) and what they depend on, 2 at a
time at most, because the Jetson has 4 GB of RAM. Slower than our machines; that's normal. A new package
the Jetson must run goes into `NANO_PACKAGES`; laptop-only packages (MoveIt config, mission node, Gazebo
launch) stay out, so they can depend on MoveIt and Gazebo. `make nano-packages` prints the list; CI builds
exactly that list in the Jetson image.

**`make nano-shell`**: syncs, stops the boot service if it runs (the serial port takes one user; it
says so, and sudo may ask for the Jetson's password), then opens a shell in a Jetson container that can use
the arm (`/dev/ttyTHS1`). The service stays stopped until the next boot, `make nano-deploy`, or
`ssh -t nano sudo systemctl start positronic-driver`. Only one person at a time: if someone already has it open, you get
`The container name "/positronic-arm" is already in use`. Your built packages are loaded automatically,
so `ros2 run` works straight away. If you rebuild inside the shell, run `source install/setup.bash`
afterwards.

**`make nano-deploy`**: builds `origin/dev` (after a `git fetch`) on the Jetson into `~/positronic/deploy`,
the one folder the boot service runs, then restarts the service on it (sudo). It copies what git has at
`origin/dev`, not your working tree, so the service always runs a known commit, written in
`~/positronic/deploy/COMMIT` and printed by the service at each start. It builds in a new folder while the
old build keeps running, then swaps them; the old build stays in `~/positronic/deploy.old`. Run it after a
merge to `dev` that changes what the Jetson runs, and tell the group: it restarts the arm's driver.

**`make nano-image`**: builds the slim Jetson image (`runtime` target, `positronic-runtime:nano`) on the
Jetson. Only needed when the Dockerfile changes, and only by one person: tell the group when you run it.
Then run `make nano-service`, because the unit names the image: restarting the old unit would start the old
image. The old `positronic-dev:nano` stays on the Jetson as a rollback; remove it later with
`ssh nano docker rmi positronic-dev:nano`.

## Jetson boot service

The Jetson starts a container called `positronic-driver` at boot, with nobody logged in, through
a systemd unit: [`docker/jetson/positronic-driver.service`](../docker/jetson/positronic-driver.service).
It runs `ros2 launch positronic_bringup supervised.launch.py` from `~/positronic/deploy`, the build of
`make nano-deploy` (mounted read-only): the driver and the safety supervisor come up configured and inactive,
and the arm does not move until `make activate` (#304, #45). Before the first `make nano-deploy` that
folder doesn't exist and the service fails to start. The service holds the serial port, so `make nano-shell`
stops it first. Both containers start with `--ulimit rtprio=99`,
so the control loop and the driver's serial thread can get the real-time priority they ask for (#186).
Both also reach the GPU, without `--privileged` or `SYS_ADMIN` ([#270](03_verification/tensorrt_in_container/README.md)).

**Install or update it** (needs the Jetson's sudo password, once per change of the unit file):

```bash
make nano-service
```

It copies the unit to `/etc/systemd/system/`, `docker/cyclonedds.xml` and `docker/jetson/seccomp.json`
to `/etc/positronic/`, enables the unit at boot and (re)starts it.
The file in the repo is the source of truth: never edit the copy on the Jetson.

**Wi-Fi power saving.** Before the container starts, the unit turns Wi-Fi power saving off
(#147): with it on, `wlan0` has 0.2-0.4 s gaps that the safety supervisor reads as a lost link.
It sets `802-11-wireless.powersave 2` (off) on the connection active on `wlan0`, so it stays off
across reconnects and reboots, and runs `iw dev wlan0 set power_save off` for the link that is up.
Ubuntu's NetworkManager config turns power saving on for every profile, so a Wi-Fi network
joined later without restarting the unit keeps that default (on): run
`sudo systemctl restart positronic-driver` after joining it. If `wlan0` has no active connection
the step is skipped and the container starts anyway; `journalctl -u positronic-driver` says why.

**Serial port.** `make nano-service` disables `nvgetty`, NVIDIA's serial console: it runs a getty
on the arm's port. That getty makes the port `root:tty 620`, which the driver can't open, and when
it exits (~10 s after the driver opened the port at boot) it hangs the port up, so every write of
the driver fails and the first `make activate` is refused with `The arm stopped answering`.
Without it the port stays `root:dialout`, and the container user is in `dialout`.

```bash
ssh nano iw dev wlan0 get power_save                                 # Power save: off
ssh nano nmcli -g 802-11-wireless.powersave connection show SEAME    # disable (= 2)
```

**Check it:**

```bash
ssh nano systemctl status positronic-driver               # running? since when? last log lines
ssh nano journalctl -u positronic-driver -n 50            # its logs and every start, stop and crash
ssh nano "docker exec positronic-driver bash -c 'source /opt/ros/jazzy/setup.bash && ros2 topic list'"
```

| Command (on the Jetson) | Effect |
| --- | --- |
| `sudo systemctl stop positronic-driver` | Stops it until the next boot |
| `sudo systemctl disable positronic-driver` | No longer starts at boot (still running until stopped) |
| `sudo systemctl restart positronic-driver` | Restarts it with the current unit. After `make nano-image`, run `make nano-service` instead (the unit names the image) |

Why systemd and not a Docker restart policy: systemd starts a fresh container from the current
image on every boot, waits for the network, keeps start/crash/stop history in one log, and
stopping it never disables it for the next boot. Never add `--restart` to this container:
two supervisors fight over it.

## GPU for Gazebo and RViz

Gazebo needs OpenGL 3.3. How the container reaches the GPU depends on the machine, so `make` picks a
mode from `GPU` in your `.env` (each mode is a file in `docker/gpu/`; why: [ADR 0002](02_architecture/adr/0002-gpu-mode-per-machine.md)):

| `GPU=` | Use it on | What it does |
| --- | --- | --- |
| `dri` | Intel, AMD, laptops with two GPUs (it uses the Intel one) | Passes `/dev/dri` into the container and adds your `video` and `render` groups. Their numbers are read from your machine, because they differ per machine |
| `nvidia` | NVIDIA-only machines. Needs the NVIDIA Container Toolkit on the host | Gives the container the NVIDIA GPU (`gpus: all`) and the variables laptops with two GPUs need |
| `sw` | A Mac VM, or any machine where the others crash Gazebo | Software rendering (llvmpipe): slow, but works everywhere |
| empty | | No GPU file, so no GPU in the container: Mesa falls back to software rendering and `make doctor` says `[warn]`. This is how it was before |

1. `cp .env.example .env`, then set `GPU=` (one line, no quotes, no spaces; comments on their own lines).
2. `make doctor`: the `OpenGL` line must be `[ok]`. `[fail]` means Gazebo would crash; `[warn]` means
   software rendering without `GPU=sw` (works, but slow).
3. One run with another mode: `make GPU=sw shell`. Not `GPU=sw make shell`: a value in `.env` beats the environment.

A new mode is a new file `docker/gpu/<name>.yaml`; the Makefile finds it by name. The editor's dev container
terminal doesn't get the GPU (it runs the image directly): start Gazebo and RViz with `make shell` from a normal
terminal. The test outputs of the six team machines are attached to issue #82.

## Changing the defaults

Put per-machine values in `.env` (copy `.env.example`), or override one run with `make VAR=value target`:

| Variable | Default | Example |
| --- | --- | --- |
| `NANO` | `nano` (from `~/.ssh/config`) | `make NANO=10.20.118.0 nano-shell` if `nano.local` doesn't resolve |
| `NANO_DIR` | `positronic/<your username>` | `make NANO_DIR=positronic/test nano-build` for a separate copy |
| `ROS_DOMAIN_ID` | `17` | Must be the same on both sides, and different from other teams |
| `POSITRONIC_DDS_INTERFACE` | empty (`wlan0`) | `POSITRONIC_DDS_INTERFACE=wlp0s20f3` in `.env`: your interface, from `ip -br addr` |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` in `.env` goes back to Fast DDS (also change the boot service) |
| `ARM_IP` | empty | `ARM_IP=10.20.118.0` in `.env`, or `make ARM_IP=10.20.118.0 doctor` |
| `GPU` | empty | `GPU=sw` in `.env`, or `make GPU=sw shell` (see above) |

## When something goes wrong

| Problem | Fix |
| --- | --- |
| Anything strange | `make doctor` first |
| `ros2 topic echo` on your machine shows nothing from the Jetson | Same `ROS_DOMAIN_ID` on both sides? |
| Every ROS 2 node fails with `rmw_create_node: failed to create domain` | `POSITRONIC_DDS_INTERFACE` in `.env` is missing or wrong: `make doctor` |
| `positronic-arm` is already in use | Someone has the arm. Ask before running `ssh nano docker rm -f positronic-arm` |
| `Could not resolve hostname nano.local` | Use the IP: `NANO=<ip> make ...`, or put the IP in `~/.ssh/config` |
| `Permission denied` on the Jetson's `/ws` | The Jetson image is out of date: `make nano-image` |
| Build fails after pulling someone's Dockerfile change | `make image` (and `make nano-image` for the Jetson) |
| `make tidy` finds nothing | Run `make build` first |
| `make tidy-changed` says `git failed` | In a git worktree, git can't run in the dev container: use `make tidy-strict` |
| `positronic-driver` shows `failed` | `ssh nano journalctl -u positronic-driver -n 50`. Usual causes: image missing (`make nano-image`), no build yet (`make nano-deploy`), serial port missing |
| `make status` says `No status from /safety_supervisor in 10 s` | The Jetson's side isn't up: `ssh nano systemctl status positronic-driver`. Stopped by `make nano-shell`? `ssh -t nano sudo systemctl start positronic-driver` |
| Temperatures never show after a boot, the log says `Cannot open /dev/ttyTHS1: Permission denied` | `nvgetty` is still enabled (its getty makes the port `root:tty 620`): `make nano-service` |
| The first `make activate` after a power cut is refused: `The arm stopped answering on /dev/ttyTHS1` | `nvgetty` is still enabled on the Jetson (`ssh nano systemctl is-enabled nvgetty`): `make nano-service` |
| `make activate` says `Refused` | The reason is in `ssh nano journalctl -u positronic-driver -n 20`. "No mission heartbeat": run `make launch` and wait for `mission_node configured: activating it` |
| `make launch`: the mission node logs `MoveIt not available, staying inactive` | move_group wasn't up yet: `ros2 lifecycle set /mission_node activate` in `make shell` |
| `make launch` or `make doctor` warns about the `dev image` | `git pull`, then `make image` |
| `apt-get update` fails with `Release file ... is not valid yet` | The VM's clock is behind (a Mac VM after sleep): `sudo systemctl restart systemd-timesyncd`, then build again |
| CI fails but the same command passes on your laptop | The package is in a stage `ci` doesn't include (`sim` only?). Move it to `tools` or `core` |
| CI's "Build the Jetson packages in the Jetson image" fails | A package in `NANO_PACKAGES`, or one they depend on, needs something that isn't in `core`. If the Jetson really needs it, add it to `core`. If it's MoveIt or Gazebo, that code belongs on your machine: take it out of the Jetson's packages |
| `make nano-build` or CI says a package `specified with --packages-up-to` wasn't found | A name in `NANO_PACKAGES` doesn't match a package in `src/` (typo, or a renamed package) |
| Gazebo closes with `OpenGL 3.3 is not supported` | `make doctor`, then set `GPU=` in `.env` (`sw` if nothing else works) |
| `GPU=sw make shell` seems to do nothing | A value in `.env` beats the environment: use `make GPU=sw shell` |
| `could not select device driver "nvidia"` with `GPU=nvidia` | The NVIDIA Container Toolkit isn't installed on the host: install it, or use `GPU=dri` or `sw` |
| Laptops don't see the Jetson's topics after a reboot | The service started before the Wi-Fi: `ssh -t nano sudo systemctl restart positronic-driver`, then open an issue |
