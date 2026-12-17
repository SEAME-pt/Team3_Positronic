# 0010. Joint speeds and tolerances are per joint, measured with a load

2026-12-15, proposed, Rui Moura (issue #261). Replaces the "working limits stay #33's"
consequence of [ADR 0008](0008-send-speed-default-30.md).

## Context

`joint_limits.yaml` had 0.26 rad/s (15°/s) on every joint, the speed of #33, kept by #232 with an
object of 49.6 g, and the trajectory tolerances of #232: 5°, 7° on J4. The arm will carry an
object, and #261 asked whether J5 (and the other joints) still track at 15°/s with one.

Measured on the arm with an object of 23 g fixed to the closed gripper: the use
case of `goals.yaml` (P, D, B, F) through the mission node, and single-joint Pilz moves, at
10 to 30°/s (data and tables in `docs/03_verification/j5_under_load`).

## Decision

- `max_velocity` per joint: J1 and J6 0.436 rad/s (25°/s), J2 and J3 0.349 (20°/s), J4 and J5
  0.26 (15°/s).
- Trajectory tolerance per joint, by the rule of #232 (worst peak + 1°, at least 5°, at most 7°, 1°
  under the driver's 8° check): J1, J2, J3 and J6 6°, J4 7°, J5 7°. J3 and J6 need the 5° minimum
  and take 6°, so the four have one value. J4 keeps the 7° of #232: its hardest move ran only twice
  at 15°/s, both warm. J5 gets 7°, not the rule's 6°: with the gripper turned sideways it
  peaked 6.26° at 10°/s (W0), a move that passes with 7° and aborts with 6°.
- The same tolerances in `ros2_controllers.yaml` (Gazebo), whose position gain goes from 0.1 to
  0.2 so its lag is close to the arm's.

## Alternatives

- **15°/s on every joint, as before:** J1, J2, J3 and J6 tracked within the rule at 20 to
  25°/s, so the use case would be slower for no measured reason.
- **J4 at 20°/s:** one L24 run peaked 4.29°, the next 6.52° with J4 at 53 °C. Heat and speed
  were not separated, so it stays at 15°/s.

## Consequences

- Pilz PTP moves every joint at the lowest `max_velocity`, so `send_goals.py` and `check_plan`
  stay at 15°/s. Only the mission node's plans use the faster joints: OMPL, measured here, and
  straight-line goals (`computeCartesianPath`), not measured with the load.
- The values hold for a load of 23 g or less, for the poses measured (no box farther than F,
  0.26 m), and for J5 only up to 45° from the gripper down. Turned sideways, J5 breaks the rule
  even at 10°/s.
- The travel after a halt (#236) was not measured at these speeds with the load.
- `thermal_park.py` parked at 0.3 of the lowest limit, 0.078 rad/s, as before. Since #261 part 2 it
  parks at 0.17 rad/s, measured on the arm (`src/positronic_bringup/README.md`).

## Revisit when

- The real object is chosen and weighs more than 23 g.
- A task needs J5 turned sideways, or a box farther than F.
- More J4 runs at 20°/s separate heat from speed.
