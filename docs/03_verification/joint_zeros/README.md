# Evidence: joint zeros of J1 to J5 on the arm (#201)

## Verdict

PARTIAL. Every joint was sent to 0 on the real arm and read back: all six rest within 1.05 deg
of their command, inside the 0.5 to 1.5 deg the controller leaves (`jtc_on_the_arm`). By eye,
J2 looks a bit off at zero; the other joints look straight. An eye check gives no number, so
no URDF was changed. The measurement with a number, and the URDF correction, move to #245
(M2): the wrist camera and a QR code at a known place on the bench.

## Setup

| | |
|---|---|
| Date | 2026-12-09 |
| Arm | myCobot 280 Jetson Nano, gripper mounted |
| Link | pymycobot `MyCobot280('/dev/ttyTHS1', 1000000)` in `positronic-runtime:nano` on the Jetson; the boot service ran only its placeholder (`sleep infinity`), nothing else on the port |
| Tool | eye only, no level or square |
| Scripts | [`tools/zero_and_read.py`](tools/zero_and_read.py), [`tools/to_rest.py`](tools/to_rest.py) |

## Measurement

From the folded pose, `send_angles([0, 0, 0, 0, 0, 0], 30)`, wait until `is_moving()` is 0,
2 s to settle, then `get_angles()` five times, 0.5 s apart. Degrees.

| Reading | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Before the move | 5.00 | -123.39 | 126.56 | 66.00 | -4.30 | -5.18 |
| At zero, reads 1 to 5 (all equal) | 0.79 | -0.61 | 0.26 | -1.05 | -0.61 | 0.70 |
| At zero, a few minutes later | 0.70 | 0.17 | 0.26 | -1.05 | 0.26 | 0.70 |
| At the rest pose, after `to_rest.py` | 146.86 | 0.17 | -126.47 | -15.11 | -15.73 | 107.22 |

J2 and J5 read differently a few minutes later (-0.61 then 0.17, and -0.61 then 0.26) without
a new command: the arm held its pose, and the reading moved by about 0.8 deg. That is the
size of the backlash the issue warns about, and as large as the offsets it looks for. One
approach from one side is not enough to separate the two.

## What the eye saw

With the arm at zero, J2 seemed a bit off; J1, J3, J4 and J5 looked aligned with their links.
The reading of J2 at that moment was -0.61 deg, so the offset seen is in the zero of the
model or the servo, not in the command.

## Against the acceptance criteria of #201

| Criterion | Status |
|---|---|
| Every joint commanded to 0 and each link measured against a reference | done for the command; measured by eye only |
| J1 and J5 with a square or a second pose | not done, moved to #245 |
| Both sides, three times each, tool named | one approach, one side; tool: eye |
| Offset = measured minus `/joint_states` | readings above; no measured angle yet |
| Offsets in the eight URDFs | not done: nothing measured with a number, moved to #245 |
| No write to the servos' calibration | kept: no `0x54`, no other calibration write |
| RViz and the real arm agree | not done, moved to #245 |

## Safety

`send_angles` speed 30, bench clear and e-stop in reach (checked by the operator), nobody else
on the arm (checked with `systemctl is-active positronic-driver` and `docker ps` on the
Jetson). After the look the arm went to the rest pose of `thermal_park.py` at speed 30, the
servos stayed powered, and the serial port was closed. Nothing was written to the servos.
