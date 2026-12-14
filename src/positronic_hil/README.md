<a id="top"></a>
<p align="right">
  <img src="../../docs/assets/brand/logo.png" width="460" alt="Team Positronic — myCobot 280 Jetson Nano">
</p>

# Source — positronic_hil

<!-- nav:auto -->
<p align="left">
  <a href="README.md"><b>Home</b></a> &nbsp;|&nbsp;
  <a href="test/README.md"><b>&#8592; Back</b></a> &nbsp;|&nbsp;
  <a href="test/README.md"><b>Forward &#8594;</b></a>
</p>

Hardware-in-the-loop tests: the real driver on the Jetson against the real arm. They run only with `POSITRONIC_HIL=1`, started by `.github/workflows/hil.yml`; everywhere else they are skipped.

It also has `trt_check`, a check of the Jetson's GPU from the `positronic-runtime:nano` container (#270): it loads a TensorRT engine, runs it once on one image and prints the output shape and the inference time. It is built only where TensorRT and CUDA are found, which is the Jetson's container started with `--runtime nvidia` (`make nano-build`). In CI and on laptops CMake leaves it out. How to make the engine and run it: [docs/03_verification/tensorrt_in_container](../../docs/03_verification/tensorrt_in_container/README.md).

## Files

| File | What it is | What it is for |
| :--- | :--- | :--- |
| `package.xml` | Package manifest | Declares the test dependencies: `positronic_bringup`, `controller_manager_msgs`, `control_msgs`, `rclpy` and the rest, and OpenCV for `trt_check`. |
| `CMakeLists.txt` | Build file | Registers `test/test_hil.py` and `test/test_hil_trajectory.py` as the ctest tests `test_hil` and `test_hil_trajectory`, plus the ROS linters. Builds `trt_check` when it finds TensorRT and CUDA. |
| `src/trt_check.cpp` | GPU check | `trt_check <engine> <image>`: one inference of a TensorRT engine on the Jetson's GPU. |
| `test/` | The HIL tests | See [test/README.md](test/README.md). |

<!-- nav:auto -->
<p align="left">
  <a href="#top"><b>Top</b></a>
</p>
