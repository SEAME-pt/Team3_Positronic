# Lifecycle states

The hardware component (the driver, `positronic_hardware`) and the safety supervisor
(`positronic_safety`) are both lifecycle objects. Each arrow is a transition and what triggers it.

## Hardware component

`supervised.launch.py` starts it **inactive**: the port is open and the pose is published, but
nothing moves until the supervisor activates it. Any callback that returns ERROR goes through
`on_error`, which asks for a stop and leaves the component **Unconfigured**: only a configure and
an activate bring it back.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure<br/>open the port, start the serial thread
    Inactive --> Active: activate (the supervisor's resume)<br/>checks pass, then power on
    Active --> Inactive: deactivate (supervisor halt)<br/>stop, wait for the ack
    Inactive --> Unconfigured: cleanup,<br/>or a failed activate check
    Active --> Unconfigured: ERROR: refused command, fault 3 or 4,<br/>stale temperatures, no stop ack<br/>on_error sends a stop
```

Faults 1 (link silent) and 2 (tracking error) change no state: the driver latches the fault and
halts the arm, the component stays **Active**, and the supervisor sees the fault on
`/dynamic_joint_states` and runs its halt, which deactivates it.

## Safety supervisor

`supervised.launch.py` configures it; a person activates it. The mode on
`/safety_supervisor/status` (STOPPED, RESUMING, MONITORING, HALTING) is finer than the lifecycle
state: the halt runs while the node is still Active.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure (by the launch)
    Inactive --> Active: activate (a person)<br/>hardware active, then the controllers
    Inactive --> Inactive: activate refused<br/>(reasons below)
    Active --> Halting: heartbeat lost, driver fault,<br/>~/stop, resume failed
    state "Halting (still ACTIVE)" as Halting {
        direction LR
        [*] --> HardwareInactive
        HardwareInactive --> GoalsCancelled: cancel arm_controller goals
        GoalsCancelled --> ControllersOff: switch the command controllers off
        ControllersOff --> [*]
    }
    Halting --> Inactive: deactivates itself
    Active --> Inactive: deactivated by a person<br/>the same halt runs
    Active --> Finalized: shutdown or Ctrl+C<br/>the same halt first
    Inactive --> Unconfigured: cleanup<br/>drops an unfinished halt
```

An activate is refused, and the supervisor stays **Inactive**, when a halt is still running, after a
halt on a dead link until the driver is restarted, with no mission heartbeat or no controller
manager, or when the resume fails at once.
