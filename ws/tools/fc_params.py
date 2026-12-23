#!/usr/bin/env python3
"""
Save, compare and load the flight controller's parameters (no Mission Planner needed).

    python3 /ws/tools/fc_params.py info                    # firmware and board
    python3 /ws/tools/fc_params.py save    FILE.param      # flight controller -> file
    python3 /ws/tools/fc_params.py compare FILE.param      # what is different; changes nothing
    python3 /ws/tools/fc_params.py load    FILE.param      # file -> flight controller

In the boat's container on the Thor, with boat.launch.py NOT running (one program on the port
at a time). FILE: Mission Planner's, MAVProxy's or QGroundControl's format.

load shows what will change, asks, and saves the old values first (/ws/bags). It leaves out
what belongs to the other flight controller's own sensors (compass and accelerometer
calibration, sensor numbers, counters): NOT_COPIED. Some parameters only exist after others
are set and the flight controller has restarted: load, unplug and plug in, load again, until
it says there is nothing to change. It refuses an armed vehicle and one that is not a Rover.
"""

import argparse
import math
import os
import re
import sys
import time

os.environ.setdefault('MAVLINK20', '1')

NOT_COPIED = re.compile('|'.join((
    r'COMPASS_(DEV_ID\d*|PRIO\d_ID|(OFS|DIA|ODI|MOT)\d?_[XYZ]|SCALE\d?)',
    r'INS\d?_(ACC|GYR)\d?((OFFS|SCAL)_[XYZ]|_ID|_CALTEMP)',
    r'INS_TCAL\d_.*', r'AHRS_TRIM_[XYZ]',
    r'BARO\d?_(GND_PRESS|DEVID)', r'ARSPD\d?_(OFFSET|DEVID)',
    r'GPS\d?_CAN_NODEID\d?',
    r'STAT_.*', r'(MIS|FENCE|RALLY)_TOTAL',
    r'FORMAT_VERSION', r'SYSID_SW_.*')))          # another number here erases everything
LAST = ('SYSID_THISMAV', 'MAV_SYSID')             # after it we would be talking to nobody
ROVER_TYPES = (10, 11)                            # MAV_TYPE: ground rover, surface boat
BOARDS = {140: 'Cube Orange', 1063: 'Cube Orange+'}


def read_file(path):
    """Return {name: value}; ValueError with the line for anything not understood."""
    params = {}
    with open(path, encoding='utf-8-sig', errors='replace') as f:
        for n, line in enumerate(f, 1):
            line = line.split('#')[0].strip()
            if not line:
                continue
            words = re.split(r'[,\s]+', line)
            if len(words) == 5:                   # QGroundControl: 1 1 NAME VALUE TYPE
                words = words[2:4]
            try:
                name, value = words
                value = float(value)
            except ValueError:
                raise ValueError(f'{path} line {n} not understood: {line!r}') from None
            if not re.fullmatch(r'[A-Z][A-Z0-9_]{0,15}', name) or not math.isfinite(value):
                raise ValueError(f'{path} line {n} not understood: {line!r}')
            params[name] = value
    if not params:
        raise ValueError(f'{path}: no parameters in it')
    return params


def write_file(path, params):
    with open(path, 'x', encoding='utf-8') as f:  # never over an older one
        f.writelines(f'{n},{params[n]:.9g}\n' for n in sorted(params))


def same(a, b):
    return math.isclose(a, b, rel_tol=1e-5, abs_tol=1e-7)      # float32 and printed digits


class Fc:

    def __init__(self, port):
        from pymavlink import mavutil
        if not port:
            from usv_nodes.fc_bridge import find_port
            port = find_port()
        print(f'{port}: waiting for the flight controller')
        self.link = mavutil.mavlink_connection(os.path.realpath(port), baud=57600)
        self.heartbeat = None
        end = time.monotonic() + 10
        while self.heartbeat is None and time.monotonic() < end:
            msg = self.link.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if msg is not None and msg.autopilot != 8:     # 8: the Cube's ADS-B receiver
                self.heartbeat = msg
        if self.heartbeat is None:
            raise RuntimeError(f'{port}: no MAVLink heartbeat within 10 s')
        self.to = (self.heartbeat.get_srcSystem(), self.heartbeat.get_srcComponent())
        self.types = {}

    def info(self):
        self.link.mav.command_long_send(*self.to, 512, 0, 148, 0, 0, 0, 0, 0, 0)
        msg = self.link.recv_match(type='AUTOPILOT_VERSION', blocking=True, timeout=3)
        if msg is None:
            return 'firmware version: no answer'
        v, board = msg.flight_sw_version, msg.board_version >> 16
        kind = 'Rover' if self.is_rover() else f'NOT Rover (vehicle type {self.heartbeat.type})'
        return (f'firmware {v >> 24}.{v >> 16 & 255}.{v >> 8 & 255}, {kind}, '
                f'board {BOARDS.get(board, "no " + str(board))}')

    def is_rover(self):
        return self.heartbeat.type in ROVER_TYPES

    def is_armed(self):
        return bool(self.heartbeat.base_mode & 128)

    def next_value(self, timeout):
        msg = self.link.recv_match(type='PARAM_VALUE', blocking=True, timeout=timeout)
        if msg is None:
            return None
        name = msg.param_id
        name = (name.decode('ascii', 'replace') if isinstance(name, bytes) else name).rstrip('\0')
        self.types[name] = msg.param_type
        return name, msg.param_value, msg.param_index, msg.param_count

    def read_all(self):
        """Return {name: value} of every parameter; RuntimeError if some never come."""
        params, indexes, count = {}, set(), None
        self.link.mav.param_request_list_send(*self.to)
        for _ in range(8):
            while True:
                got = self.next_value(1.5)
                if got is None:
                    break
                name, value, index, n = got
                params[name] = value
                if index != 65535:                # 65535: the answer to a set
                    indexes.add(index)
                    count = n
                if count is not None and len(indexes) >= count:
                    return params
            if count is None:
                self.link.mav.param_request_list_send(*self.to)
                continue
            for index in sorted(set(range(count)) - indexes)[:100]:
                self.link.mav.param_request_read_send(*self.to, b'', index)
        raise RuntimeError(f'only {len(indexes)} of {count} parameters came')

    def set(self, name, value):
        """Return what the flight controller says it has now, None = no answer."""
        answer = None
        for _ in range(3):
            self.link.mav.param_set_send(*self.to, name.encode(), value, self.types.get(name, 9))
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                got = self.next_value(0.2)
                if got and got[0] == name:
                    answer = got[1]
                    if same(answer, value):
                        return answer
        return answer


def compare(wanted, now):
    """Return ({name: (now, wanted)} to change, names not on the FC, names never copied)."""
    skipped = sorted(n for n in wanted if NOT_COPIED.fullmatch(n))
    rest = {n: v for n, v in wanted.items() if n not in set(skipped)}
    absent = sorted(n for n in rest if n not in now)
    change = {n: (now[n], v) for n, v in sorted(rest.items()) if n in now and not same(now[n], v)}
    return change, absent, skipped


def show(change, absent, skipped):
    for name, (old, new) in change.items():
        print(f'  {name:<17}{old:>14.7g}  ->  {new:.7g}')
    print(f'{len(change)} different (flight controller -> file)')
    if absent:
        print(f'{len(absent)} in the file but not on the flight controller: '
              f'{" ".join(absent[:12])}{" ..." if len(absent) > 12 else ""}')
    print(f"{len(skipped)} left out: the other flight controller's own calibration and counters")


def load(fc, change, now, backup_dir):
    if not change:
        print('Nothing to change.')
        return True
    if not fc.is_rover():
        raise RuntimeError('this is not Rover firmware: nothing was changed')
    if fc.is_armed():
        raise RuntimeError('the vehicle is ARMED: nothing was changed')
    if input(f'Write these {len(change)} to the flight controller? Type yes: ').strip() != 'yes':
        print('Nothing was changed.')
        return True
    backup = os.path.join(backup_dir, time.strftime('fc_before_%Y%m%d_%H%M%S.param'))
    write_file(backup, now)
    print(f'old values: {backup}')
    bad = []
    for name in sorted(change, key=lambda n: (n in LAST, n)):
        answer = fc.set(name, change[name][1])
        if answer is None or not same(answer, change[name][1]):
            bad.append(name)
            said = 'no answer' if answer is None else f'it stays {answer:.7g}'
            print(f'  NOT SET {name}: {said}')
    print(f'{len(change) - len(bad)} written, {len(bad)} not.')
    print('Now unplug the flight controller, plug it in again and run the same load again.')
    return not bad


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=('info', 'save', 'compare', 'load'))
    ap.add_argument('file', nargs='?')
    ap.add_argument('--port', default='')
    ap.add_argument('--backup-dir', default='/ws/bags')
    args = ap.parse_args()
    if args.what != 'info' and not args.file:
        ap.error(f'{args.what} needs a file')
    try:
        wanted = read_file(args.file) if args.what in ('compare', 'load') else None
        fc = Fc(args.port)
        print(fc.info())
        if args.what == 'info':
            return 0
        now = fc.read_all()
        print(f'{len(now)} parameters on the flight controller')
        if args.what == 'save':
            write_file(args.file, now)
            print(f'saved: {args.file}')
            return 0
        change, absent, skipped = compare(wanted, now)
        show(change, absent, skipped)
        if args.what == 'load':
            return 0 if load(fc, change, now, args.backup_dir) else 1
    except (OSError, ValueError, RuntimeError) as e:
        print(f'ERROR: {e}')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
