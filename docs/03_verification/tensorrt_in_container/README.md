# Evidence: TensorRT runs in the Jetson's container (#270)

## Verdict

TO FILL after the Jetson session. Nothing below has been run on the Jetson with this branch yet:
every result marked TO RUN or TO READ is still open.

| Criterion (#270, GPU part) | Result | Evidence |
|---|---|---|
| A C++ program linked to `nvinfer` builds in the nano image and runs a yolov8n engine on a saved image | TO RUN | [C++ program](#c-program) |
| In the container, `trtexec` builds the engine with 0 "Skipping tactic" warnings and reaches at least 95 % of the host's fps | TO RUN | [trtexec](#trtexec) |
| The seccomp profile is in the repo and differs from Docker's default only in `clone3` | PASS | [Seccomp profile](#seccomp-profile) |
| The new `docker run` flags are in `NANO_RUN` and `docker/jetson/positronic-driver.service` | PASS | Both files, same flags |
| CMake still builds in CI, where there is no `nvinfer` | TO CHECK in CI | `src/positronic_hil/CMakeLists.txt` |
| The driver runs from the new image: `supervised.launch.py`, supervisor active, `/joint_states` at 30 Hz and 0 halts over 10 min, arm on and still in the rest pose | TO RUN | [Driver](#driver) |
| L4T, TensorRT and Docker versions read on the Jetson | TO READ | [Versions](#versions) |

## Versions

Read on the Jetson host. The last column is what earlier runs printed, kept as a note only.

| Item | Command | Value | Earlier reading (5 Dec) |
|---|---|---|---|
| L4T | `head -1 /etc/nv_tegra_release` | TO READ | R32.6.1 |
| TensorRT | `dpkg -l libnvinfer8 \| tail -1` | TO READ | 8.0.1 (`trtexec` printed `TensorRT v8001`) |
| Docker | `docker version --format '{{.Server.Version}}'` | TO READ | 24.0.7 |
| PTX JIT library | `ls /usr/lib/aarch64-linux-gnu/tegra/libnvidia-ptxjitcompiler.so.*` | TO READ | `.so.440.18`, the target of the link in `docker/Dockerfile` |
| PTX JIT library mounted by the runtime | `grep ptxjit /etc/nvidia-container-runtime/host-files-for-container.d/l4t.csv` | TO READ | not read |
| Kernel | `uname -r` | TO READ | not read |
| nvidia-container-runtime | `nvidia-container-runtime --version` | TO READ | not read |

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
`5e7994296d55cc3623fa4bd8e5682c36220c94e69b70ff2e923d3948d3a9995e`), with one rule changed:

```diff
--- moby v24.0.7 profiles/seccomp/default.json
+++ docker/jetson/seccomp.json
@@ -672,13 +672,8 @@
 			"names": [
 				"clone3"
 			],
-			"action": "SCMP_ACT_ERRNO",
-			"errnoRet": 38,
-			"excludes": {
-				"caps": [
-					"CAP_SYS_ADMIN"
-				]
-			}
+			"action": "SCMP_ACT_ALLOW",
+			"comment": "The only change from the default (#270): ..."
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
That profile added a second `clone3` rule after Docker's. The repo changes Docker's rule instead:
on a laptop (Docker 29.10.1) the added rule did not win, `clone3` still returned `ENOSYS`, while
the changed rule lets it through. One rule per syscall leaves nothing to the order. Why the added
rule did pass on the Jetson is not known: the nvidia-container-runtime version in
[Versions](#versions) is the first thing to check. The Jetson's kernel 4.9 has no `clone3`, so
allowing it there only turns the error into `ENOSYS` from the kernel, and glibc falls back to
`clone`, which the profile still filters.

## Model

The ONNX file and the engine never go into the repo. Ultralytics yolov8n (COCO), opset 12, 320 × 320,
exported on a laptop:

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
| Container | TO RUN | TO RUN | TO RUN | TO RUN |
| Host | TO RUN | TO RUN | TO RUN | - |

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

Printed: TO RUN.

## Driver

The driver from the new image, under the safety supervisor, with the arm on and still in the rest
pose. Two people, one at the plug. Recorded with `record_session.py`.

| Check | Result |
|---|---|
| `positronic-driver` service active with the new flags, not privileged, no added capability | TO RUN |
| `/joint_states` rate over 10 min (`joint_states_rate/tools/check_joint_states.py --rate 30`) | TO RUN |
| Halts while the supervisor was active (`/safety_supervisor/status` in the bag) | TO RUN |
| Session folder | TO RUN |
