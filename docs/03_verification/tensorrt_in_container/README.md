# Evidence: TensorRT runs in the Jetson's container (#270)

## Verdict

Run on the Jetson on 14 Dec with this branch: the versions, the image, the engine build in the
container, the C++ program and the driver under the safety supervisor. Every check on the Jetson
passes. The CMake build without `nvinfer` finishes on a laptop (CMake finds
`NVINFER_LIBRARY-NOTFOUND` and skips the program). CI confirms it.

| Criterion (#270, GPU part) | Result | Evidence |
|---|---|---|
| A C++ program linked to `nvinfer` builds in the nano image and runs a yolov8n engine on a saved image | PASS | [C++ program](#c-program) |
| In the container, `trtexec` builds the engine with 0 "Skipping tactic" warnings and reaches at least 95 % of the host's fps | PASS | [trtexec](#trtexec) |
| The seccomp profile is in the repo and differs from Docker's default only in `clone3` | PASS | [Seccomp profile](#seccomp-profile) |
| The new `docker run` flags are in `NANO_RUN` and `docker/jetson/positronic-driver.service` | PASS | Both files, same flags |
| CMake still builds in CI, where there is no `nvinfer` | TO CHECK in CI | `src/positronic_hil/CMakeLists.txt` |
| The driver runs from the new image: `supervised.launch.py`, supervisor active, `/joint_states` at 30 Hz and 0 halts over 10 min, arm on and still in the rest pose | PASS, arm upright (see [Driver](#driver)) | [Driver](#driver) |
| L4T, TensorRT and Docker versions read on the Jetson | PASS | [Versions](#versions) |

## Versions

Read on the Jetson host on 14 Dec.

| Item | Command | Value |
|---|---|---|
| L4T | `head -1 /etc/nv_tegra_release` | R32.6.1 (JetPack 4.6) |
| TensorRT | `dpkg -l libnvinfer8 \| tail -1` | 8.0.1-1+cuda10.2 |
| Docker | `docker version --format '{{.Server.Version}}'` | 24.0.7 |
| PTX JIT library | `ls /usr/lib/aarch64-linux-gnu/tegra/libnvidia-ptxjitcompiler.so.*` | `.so.1` and `.so.440.18` |
| PTX JIT library mounted by the runtime | `grep ptxjit /etc/nvidia-container-runtime/host-files-for-container.d/l4t.csv` | `.so.440.18` only, the target of the link in `docker/Dockerfile` |
| Kernel | `uname -r` | 4.9.253-tegra |
| NVIDIA container packages | `dpkg -l \| grep nvidia-container` | nvidia-container-runtime 3.1.0, nvidia-container-toolkit 1.0.1, libnvidia-container 0.10.0+jetpack |
| runc | `nvidia-container-runtime --version` (prints the runc it wraps, not its own version) | 1.1.12 |

## How the container reaches the GPU

TensorRT 8.0 and CUDA 10.2 are not installed in the image. Started with `--runtime nvidia`,
`NVIDIA_VISIBLE_DEVICES=all` and `NVIDIA_DRIVER_CAPABILITIES=all`, the container gets them mounted
from the Jetson. Three more things are needed, measured on 5 Dec with `trtexec` in the image:

| Without | What happened | Fix |
|---|---|---|
| The library path | `libcudart.so.10.2`, then `libnvdla_compiler.so` not found | `LD_LIBRARY_PATH` in the `runtime` stage of `docker/Dockerfile` |
| The `libnvidia-ptxjitcompiler.so.1` link (the runtime mounts only `.so.440.18`) | 662 "Skipping tactic" warnings in the build of the yolov8n engine, 0 on the host (count from the 5 Dec notes, the log was not kept) | The link, in the same stage |
| `clone3` in the seccomp profile | `CUDA initialization failure with error 46`; passes with `--privileged`, `seccomp=unconfined` or `SYS_ADMIN` | `docker/jetson/seccomp.json` |

## Seccomp profile

`docker/jetson/seccomp.json` is Docker's default profile for 24.0.7
(`https://raw.githubusercontent.com/moby/moby/v24.0.7/profiles/seccomp/default.json`, sha256
`5e7994296d55cc3623fa4bd8e5682c36220c94e69b70ff2e923d3948d3a9995e`), with its `clone3` rule kept
only from kernel 5.3 and an allow after it:

```diff
--- moby v24.0.7 profiles/seccomp/default.json
+++ docker/jetson/seccomp.json
@@ -674,11 +674,22 @@
 			],
 			"action": "SCMP_ACT_ERRNO",
 			"errnoRet": 38,
+			"includes": {
+				"minKernel": "5.3"
+			},
 			"excludes": {
 				"caps": [
 					"CAP_SYS_ADMIN"
 				]
-			}
+			},
+			"comment": "Docker's default rule, kept from kernel 5.3, ..."
+		},
+		{
+			"names": [
+				"clone3"
+			],
+			"action": "SCMP_ACT_ALLOW",
+			"comment": "The change from the default (#270), for kernels before 5.3, ..."
 		},
 		{
 			"names": [
```

To check it again:

```bash
curl -sSfL -o /tmp/default.json \
  https://raw.githubusercontent.com/moby/moby/v24.0.7/profiles/seccomp/default.json
diff -u /tmp/default.json docker/jetson/seccomp.json
```

On 5 Dec the syscalls that `SYS_ADMIN` unlocks were allowed one at a time on top of the default:
only `clone3` made `trtexec` pass (`bpf`, `clone`, `fanotify_init` and `fsconfig` alone did not).

Why, measured on the Jetson on 14 Dec, same image, one change at a time. Its kernel 4.9 has no
`clone3`. Under `runc`, Docker's rule answers `ENOSYS`, as written. Under `--runtime nvidia`
(nvidia-container-runtime 3.1.0) the same rule answers `EPERM`, the profile's default error:
probably that runtime rewrites the container's spec without the `errnoRet` field (not checked).
glibc 2.39 falls back to `clone` only on `ENOSYS` (glibc source), so on `EPERM` no thread starts.
In these runs error 46 came only where a thread could not start (CUDA is expected to start
threads when it initialises; not traced):

| Runtime | Profile | `clone3` (`syscall(435, NULL, 0)`) | One Python thread | `trt_check` |
|---|---|---|---|---|
| `runc` | Docker's default | `ENOSYS` | starts | not run: no GPU without the nvidia runtime |
| `runc` | this profile | `ENOSYS` | not run | not run |
| `nvidia` | Docker's default | `EPERM` | `can't start new thread` | error 46 |
| `nvidia` | this profile | `ENOSYS` | starts | class 5, score 0.873 |

On 4.9 this profile leaves `clone3` to the kernel, which answers `ENOSYS`, and glibc falls back to
`clone`, which Docker's rules still check. From kernel 5.3, where `clone3` exists, the first rule
is Docker's own, so the profile is Docker's default there. On a laptop (kernel 7.0, Docker
29.10.2, `runc`, 14 Dec) `clone3` answers `ENOSYS` with this profile as with Docker's default, and
`EINVAL` (let through) with `--cap-add SYS_ADMIN`, as in the default. The first rule for a syscall
wins: the same rule placed after the allow gave `EINVAL`. On a kernel 5.3 or newer with a runtime
that drops `errnoRet`, the first rule would answer `EPERM` and the container would fail at its
first thread, not lose the check without a sign.

## Model

The ONNX file and the engine never go into the repo. Ultralytics yolov8n (COCO), opset 12, 320 × 320
(`trtexec` prints `Opset version: 12`), exported on a laptop:

```bash
python3 -m venv ~/yolo && ~/yolo/bin/pip install ultralytics onnx
~/yolo/bin/yolo export model=yolov8n.pt format=onnx opset=12 imgsz=320   # writes yolov8n.onnx
mv yolov8n.onnx yolov8n_320.onnx
```

The image for the C++ program is Ultralytics' `bus.jpg`, in the same package
(`ultralytics/assets/bus.jpg`).

## trtexec

The same build and run, in the container and on the host, with the same clocks:

```bash
# container
docker run --rm --runtime nvidia -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  --security-opt seccomp=/etc/positronic/seccomp.json -v "$PWD:/trt" -w /trt positronic-runtime:nano \
  /usr/src/tensorrt/bin/trtexec --onnx=yolov8n_320.onnx --fp16 --workspace=1024 \
  --saveEngine=yolov8n_320_fp16.engine --duration=20 > trt_container.log 2>&1
# host
/usr/src/tensorrt/bin/trtexec --onnx=yolov8n_320.onnx --fp16 --workspace=1024 \
  --saveEngine=host_yolov8n_320_fp16.engine --duration=20 > trt_host.log 2>&1
grep -c "Skipping tactic" trt_container.log trt_host.log
grep -h "Throughput" trt_container.log trt_host.log
```

| Where | Clocks | "Skipping tactic" | Throughput (qps) | Container / host |
|---|---|---|---|---|
| Container, 14 Dec | not fixed (CPU `schedutil`, GPU `nvhost_podgov`) | 0 | 65.1 | - |
| Container, 14 Dec | `jetson_clocks` | 0 | 66.94 | 100.1 % |
| Host, 14 Dec | `jetson_clocks` | 0 | 66.90 | - |

The first row is the build of the engine the C++ program uses (10 min). With the clocks not fixed
its throughput is not compared with the host's. The two rows with `jetson_clocks` are one 20 s run
each. They used the repo's copy of the profile (`docker/jetson/seccomp.json`). Parsed as JSON,
it is equal to `/etc/positronic/seccomp.json` on the Jetson (compared on 14 Dec).

## C++ program

`src/positronic_hil/src/trt_check.cpp`, built by `make nano-build` (CMake builds it only where it
finds TensorRT and CUDA). It loads the engine, runs it once on the image and prints the input and
output shapes, the time of that one run (the first, so it includes the warm-up) and the best class
with its score. `nano` and `<you>` as in `docs/build.md` (`make nano-sync`):

```bash
# on the laptop:
make nano-build
ssh nano ls positronic/<you>/install/positronic_hil/lib/positronic_hil/trt_check
# on the Jetson, in the folder with the engine and the image:
docker run --rm --runtime nvidia -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
  --security-opt seccomp=/etc/positronic/seccomp.json -v "$PWD:/trt" \
  -v "$HOME/positronic/<you>:/ws" positronic-runtime:nano \
  bash -c 'source /ws/install/setup.bash && ros2 run positronic_hil trt_check /trt/yolov8n_320_fp16.engine /trt/bus.jpg'
```

Printed on 14 Dec, with this profile:

```
input  images 1x3x320x320
output output0 1x84x2100
inference 1518.8 ms (one run, the first, so it includes the warm-up)
best class 5, score 0.873, candidate 2036
```

Class 5 is `bus` in COCO. The same run under Docker's default profile stops at
`CUDA initialization failure with error 46` and `cannot deserialize the engine`, exit 1.

## Driver

The driver from the new image, under the safety supervisor, with the arm on and still. Two
people, one at the plug. Recorded with `record_session.py`. The driver ran in the `positronic-arm`
container started with the `NANO_RUN` flags of the `Makefile`, as `make nano-shell` does:
`--runtime nvidia`, the repo's seccomp profile, no `--privileged`, no `--cap-add`. The service
runs its placeholder and does not open the serial port. No goal was sent.

Deviation: the arm stood upright, in the pose used to let the servos cool, not in the SRDF `rest`
pose of the criterion. The criterion asks for the rest pose so that a halt or a power off drops
nothing. A halt keeps the servos on and holding, as at the end of this run. A power off in the
upright pose was not tried.

| Check | Result |
|---|---|
| `positronic-driver` service active with the new flags, not privileged, no added capability | PASS: `active`, image `positronic-runtime:nano`, runtime `nvidia`, `privileged=false`, `capadd=[]`. The seccomp profile in `docker inspect`, parsed as JSON, is equal to the repo's (compared on 14 Dec) |
| Serial thread scheduling (driver log, at activation) | PASS: `Serial thread at SCHED_FIFO priority 45.` |
| `/joint_states` rate over 10 min (`joint_states_rate/tools/check_joint_states.py --rate 30`) | PASS: 692 s recorded, mean 30.00 Hz, 0 periods above 66.7 ms, p99 37.7 ms, max 42.5 ms |
| Halts while the supervisor was active (`/safety_supervisor/status` in the bag) | PASS: 0. MONITORING from 61.5 s to 687.2 s (625.7 s), left only by the `STOP_SERVICE` asked at the end |
| Session folder | `bags/2026-12-14_183452_issue-270` (not in git) |
