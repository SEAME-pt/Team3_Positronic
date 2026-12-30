# Recorded network output

An output of the yolov8n engine of #270 (320 x 320, FP16), recorded on the Jetson and kept as text
(`tensor_file.hpp`): the repo takes no binaries. Only the candidates with a score of at least
0.05 are in the file; the others read back as 0.

| File | Image | Recorded with | Boxes on the Jetson |
|---|---|---|---|
| `bus_tensor.txt` | Ultralytics' `bus.jpg`, 810 x 1080 | `detect_image` | a bus and three people |

`test_recorded_tensor.cpp`, `test_detector_node.cpp` and `test_detect_image.py` feed it through
the fake inference and check that the boxes are the ones `detect_image` gave on the Jetson. Those
came from this package's own decode and NMS, so the tests show that a change keeps the result and
that a PC gives what the Jetson gave; they are not a second opinion on the boxes.
