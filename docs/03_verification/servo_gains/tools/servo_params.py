#!/usr/bin/env python3
"""
Read and write the position-loop registers of the arm's six servos, through the Atom (#160).

    python3 servo_params.py dump [FILE.json]
    python3 servo_params.py set JOINT REGISTER VALUE
    python3 servo_params.py restore FILE.json
    python3 servo_params.py temps [--label TEXT]

The driver must be stopped: only one process can hold the serial port. Run it on the Jetson, in
`make nano-shell`, from /ws. Everything it writes goes under log/, which `make nano-sync` leaves
alone and git ignores; `make clean` deletes it, so copy the first dump off the Jetson.

dump     reads every register of the table below from joints 1 to 6, prints them and saves them
         (log/servo_params_<date>.json by default; an existing file is never overwritten). Do
         it before the first write: that file is the way back.
set      reads the register, writes VALUE, reads it again and fails if it did not take. Every
         write is one line in log/servo_params_log.csv: time, joint, register, before, after.
restore  checks FILE.json, then writes back every writable register that differs from it, and
         names the read-only ones that differ.
temps    prints the six servo temperatures, degC: with the driver stopped it is the only way to
         read them, so read them before and after every run. Each reading is also one line in
         log/servo_temps.csv: time, --label ("before P=28"), J1 to J6.

Registers, from Feetech's memory table of the magnetic-encoder SMS/STS servos. The servo models
of this arm are not confirmed: the first dump says whether the table fits.

     3, 4  firmware version, major and minor   read only (tells the servo models apart)
    13     maximum temperature, degC           read only (the servo's own limit)
    19     unload conditions, a bit mask       read only
    21     P of the position loop              0 to 254
    22     D of the position loop              0 to 254
    23     I of the position loop              0 to 254
    24     minimum starting force, 0.1 %       0 to 254
    25     integral limit (max = value x 4,    read only. Some tables make 24 and 25 one
           0 turns the limit off)              two-byte starting force instead
    26     dead zone, clockwise, in steps      0 to 16
    27     dead zone, counter-clockwise        0 to 16
    34     torque after the protection, %      read only
    35     protection time, 10 ms              read only
    36     overload torque, %                  read only
    55     EPROM lock                          read only

Writing changes how a powered joint holds at once: arm at rest, bench clear, one person at the
plug. One joint and one register at a time, and a 10 minute run with the temperature read after
each change (#160).
"""

import argparse
import csv
import datetime
import json
import os
import sys
import time

from pymycobot import MyCobot280
import serial

JOINTS = range(1, 7)
# register: (name, highest value that may be written, or None for read only)
REGISTERS = {
    3: ('version_major', None),
    4: ('version_minor', None),
    13: ('max_temperature', None),
    19: ('unload_conditions', None),
    21: ('P', 254),
    22: ('D', 254),
    23: ('I', 254),
    24: ('start_force', 254),
    25: ('integral_limit', None),
    26: ('dead_zone_cw', 16),
    27: ('dead_zone_ccw', 16),
    34: ('protection_torque', None),
    35: ('protection_time', None),
    36: ('overload_torque', None),
    55: ('lock', None),
}
LOG = os.path.join('log', 'servo_params_log.csv')
TEMPS_LOG = os.path.join('log', 'servo_temps.csv')
TRIES = 3
# Between two requests, so one never lands while the Atom still works on the servo bus.
PAUSE_S = 0.05


class ArmError(Exception):
    """The arm did not answer, refused a write, or the request is not allowed here."""


def read(arm, joint, register):
    """Return the register's value. ArmError after TRIES unanswered requests."""
    for _ in range(TRIES):
        value = arm.get_servo_data(joint, register)
        time.sleep(PAUSE_S)
        if isinstance(value, int) and value >= 0:
            return value
    raise ArmError(f'joint {joint} register {register}: no answer after {TRIES} requests')


def check(register, value):
    """Raise ArmError unless `value` may be written to `register`."""
    name, highest = REGISTERS[register]
    if highest is None:
        raise ArmError(f'register {register} ({name}) is read only here')
    if not isinstance(value, int) or not 0 <= value <= highest:
        raise ArmError(f'register {register} ({name}) takes 0 to {highest}, not {value}')


def log(joint, register, before, after):
    """Add one write to LOG."""
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    new = not os.path.exists(LOG)
    with open(LOG, 'a', newline='') as file:
        writer = csv.writer(file)
        if new:
            writer.writerow(['date', 'joint', 'register', 'name', 'before', 'after'])
        writer.writerow([datetime.datetime.now().isoformat(timespec='seconds'), joint, register,
                         REGISTERS[register][0], before, after])


def write(arm, joint, register, value):
    """Write one register, read it back and log both. ArmError if it did not take."""
    check(register, value)
    before = read(arm, joint, register)
    arm.set_servo_data(joint, register, value)
    time.sleep(PAUSE_S)
    try:
        after = read(arm, joint, register)
    except ArmError:
        # The write went out: it is logged even when the servo does not confirm it.
        log(joint, register, before, 'no answer')
        raise
    log(joint, register, before, after)
    name = REGISTERS[register][0]
    print(f'joint {joint} register {register} ({name}): {before} -> {after}')
    if after != value:
        raise ArmError(f'joint {joint} register {register} ({name}) holds {after}, not {value}')


def dump(arm, path):
    """Read every register of every joint, print the table and save it as json."""
    values = {joint: {register: read(arm, joint, register) for register in REGISTERS}
              for joint in JOINTS}
    print(f'{"register":>22} ' + ' '.join(f'{"J" + str(joint):>5}' for joint in JOINTS))
    for register, (name, _) in REGISTERS.items():
        row = ' '.join(f'{values[joint][register]:>5}' for joint in JOINTS)
        print(f'{register:>3} {name:>18} {row}')
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    try:
        with open(path, 'x') as file:
            json.dump(values, file, indent=2)
    except FileExistsError:
        raise ArmError(f'{path} already exists: a dump is never overwritten') from None
    print(f'saved to {path}')


def restore(arm, path):
    """Write back every writable register that differs from the dump in `path`."""
    with open(path) as file:
        saved = json.load(file)
    # The whole file is checked before the first write, so a bad one changes nothing.
    try:
        wanted = {(joint, register): saved[str(joint)][str(register)]
                  for joint in JOINTS for register in REGISTERS}
    except KeyError as missing:
        raise ArmError(f'{path} has no entry {missing}: not a dump of this script') from None
    writable = {key: value for key, value in wanted.items() if REGISTERS[key[1]][1] is not None}
    for (_, register), value in writable.items():
        check(register, value)

    for (joint, register), value in wanted.items():
        now = read(arm, joint, register)
        if now == value:
            continue
        if (joint, register) in writable:
            write(arm, joint, register, value)
        else:
            print(f'joint {joint} register {register} ({REGISTERS[register][0]}) is {now}, '
                  f'{value} in the file: read only, left as it is')
    print('restored')


def temperatures(arm, label):
    """Print the six servo temperatures, degC, and add them to TEMPS_LOG with `label`."""
    for _ in range(TRIES):
        values = arm.get_servo_temps()
        time.sleep(PAUSE_S)
        if isinstance(values, list) and len(values) >= len(JOINTS):
            values = values[:len(JOINTS)]
            row = '  '.join(f'J{joint} {value}' for joint, value in zip(JOINTS, values))
            print(f'degC  {row}')
            os.makedirs(os.path.dirname(TEMPS_LOG), exist_ok=True)
            new = not os.path.exists(TEMPS_LOG)
            with open(TEMPS_LOG, 'a', newline='') as file:
                writer = csv.writer(file)
                if new:
                    writer.writerow(['date', 'label'] + [f'J{joint}' for joint in JOINTS])
                writer.writerow([datetime.datetime.now().isoformat(timespec='seconds'), label]
                                + values)
            return
    raise ArmError(f'no temperatures after {TRIES} requests')


def main():
    """Read the arguments, open the arm's port and run the command."""
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='/dev/ttyTHS1')
    parser.add_argument('--baud', type=int, default=1000000)
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('dump').add_argument(
        'file', nargs='?',
        default=datetime.datetime.now().strftime('log/servo_params_%Y%m%d_%H%M%S.json'))
    one = commands.add_parser('set')
    one.add_argument('joint', type=int, choices=JOINTS)
    one.add_argument('register', type=int, choices=list(REGISTERS))
    one.add_argument('value', type=int)
    commands.add_parser('restore').add_argument('file')
    commands.add_parser('temps').add_argument('--label', default='')
    args = parser.parse_args()

    try:
        arm = MyCobot280(args.port, args.baud)
    except serial.SerialException as error:
        sys.exit(f'cannot open {args.port}: {error}. Is the driver stopped?')
    try:
        if args.command == 'dump':
            dump(arm, args.file)
        elif args.command == 'set':
            write(arm, args.joint, args.register, args.value)
        elif args.command == 'restore':
            restore(arm, args.file)
        else:
            temperatures(arm, args.label)
    except ArmError as error:
        sys.exit(str(error))


if __name__ == '__main__':
    main()
