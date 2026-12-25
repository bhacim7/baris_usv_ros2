#!/usr/bin/env python3
"""
The RFD900x radios with our real messages, on one computer: what is lost, how late it comes.

Plug the GCS's radio and one or two boats' radios into this computer (both antennas on each,
a metre or more apart) and run it, on the computer itself, no container, no ROS:

    ~/gcs-venv/bin/python ws/tools/radio_test.py                 60 s
    ~/gcs-venv/bin/python ws/tools/radio_test.py --seconds 300
    ~/gcs-venv/bin/python ws/tools/radio_test.py --ask           only their settings
    ~/gcs-venv/bin/python ws/tools/radio_test.py --long          the longest telemetry there is
    ~/gcs-venv/bin/python ws/tools/radio_test.py --together      both boats at the same moment
    ~/gcs-venv/bin/python ws/tools/radio_test.py --apart 0.13    always so long after another

Two real boats keep their own time, so the moment one sends drifts past the other's: a run
goes through all of it once, from together to together again. --together stays at the worst.

It asks each radio its settings (+++, ATI5; nothing is changed) and knows by its NODEID which
one it is: 1 the GCS, 2 Azure, 3 Marine. Then this program is all of them at once: pretend
boats send telemetry as telemetry_bridge does (gcs_link.telemetry, every 0.3 s), the GCS sends
each a command every 2 s and resends it until its ack comes, as the real one does. One clock
for all, so the delay from one radio to the other is measured directly.

`altered` packets were readable but not what was sent: none, since the lines have a checksum
(2026-12-25). `unreadable` lines came, but broken; those of the other boat and of the commands
for it are the only ones that may get into each other (gcs_link.LineReader).

Every byte sent and received goes to ws/bags/radio_<date>_<time>.jsonl, one line each: [s,
"tx" or "rx", whose radio, text (latin-1)], after a first line with how the test was run.

The pretend boats are numbers 91 and 92: no real boat takes their commands. Switch the real
boats and the GCS off all the same; the test does not start if it hears one.
"""

import argparse
import glob
import json
import os
import re
import statistics
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'usv_core'))
from usv_core import gcs_link  # noqa: E402

ROLES = {1: 'GCS', 2: 'Azure', 3: 'Marine'}      # NODEID -> whose radio
NUMBERS = {'Azure': 91, 'Marine': 92}
TELEMETRY_S = 0.3                                # telemetry_bridge broadcast_s
COMMAND_S = 2.0
BAGS = os.path.join(HERE, '..', 'bags')
# The same on every radio, else they do not hear each other (the manual's table 3-3)
ALIKE = ('AIR_SPEED', 'NETID', 'MIN_FREQ', 'MAX_FREQ', 'NUM_CHANNELS', 'MAX_WINDOW',
         'ENCRYPTION_LEVEL', 'NETCOUNT', 'MAX_PACKET', 'BUFFSIZE')


class Radio:
    """One radio on this computer, as the boat or the GCS holds it."""

    def __init__(self, port, baud):
        self.port, self.role = port, ''
        self.link = gcs_link.SerialLink(port, baud)
        self.reader = gcs_link.LineReader()
        self.settings = {}
        self.tape = None                         # an open file: every byte goes there

    def write_down(self, way, data):
        if self.tape is not None and data:
            json.dump([round(time.monotonic(), 4), way, self.role, data.decode('latin-1')],
                      self.tape)
            self.tape.write('\n')

    def send(self, pkt):
        data = gcs_link.encode(pkt)
        self.write_down('tx', data)
        self.link.send(data)

    def collect(self, seconds, until=None):
        """Return the text that comes within seconds, or as soon as `until` is in it."""
        data, end = b'', time.monotonic() + seconds
        while time.monotonic() < end:
            data += self.link.read()
            if until and until in data:
                break
            time.sleep(0.02)
        return data.decode('utf-8', errors='replace')

    def ask(self, *commands):
        """Return the radio's answers to AT commands; it is back on the air afterwards."""
        time.sleep(1.2)                          # nothing may be sent for 1 s before +++
        self.link.read()
        self.link.send(b'+++')
        if 'OK' not in self.collect(2.5, b'OK'):
            self.link.send(b'\r\nAT\r\n')        # it was in command mode already
            if 'OK' not in self.collect(1.0, b'OK'):
                return None
        out = []
        for c in commands:
            self.link.send(c.encode() + b'\r\n')
            out.append(self.collect(1.0))
        self.link.send(b'ATO\r\n')
        self.collect(0.3)
        return out

    def packets(self):
        data = self.link.read()
        self.write_down('rx', data)
        return self.reader.feed(data)


def find_ports():
    return sorted(p for p in glob.glob('/dev/serial/by-id/*')
                  if not any(n in p.lower() for n in ('cube', 'ardupilot', 'hex')))


def read_settings(text):
    """Return {name: number} from ATI5's lines (S24:NODEID=2)."""
    return {name: int(value) for name, value in
            re.findall(r'\b[SR]\d+:([\w/]+)=(\d+)', text or '')}


def ask_all(radios):
    """Ask every radio who it is; returns whether they can be tested together."""
    good = True
    for r in radios:
        answer = r.ask('ATI', 'ATI5')
        if answer is None:
            print(f'{r.port}\n    no answer to +++ (another serial speed, or not a radio)')
            good = False
            continue
        r.settings = read_settings(answer[1])
        r.role = ROLES.get(r.settings.get('NODEID'), '')
        firmware = re.search(r'RFD SiK.*', answer[0])
        s = r.settings
        print(f'{r.port}\n    {r.role or "NOT ONE OF OURS"}: node {s.get("NODEID")}, '
              f'{firmware[0].strip() if firmware else "firmware ?"}, '
              f'air {s.get("AIR_SPEED")}, {s.get("MIN_FREQ")}-{s.get("MAX_FREQ")} kHz, '
              f'{s.get("TXPOWER")} dBm')
        good = good and bool(r.role)
    for name in ALIKE:
        values = {r.role: r.settings.get(name) for r in radios if r.settings}
        if len(set(values.values())) > 1:
            print(f'NOT ALIKE: {name} {values}')
            good = False
    roles = [r.role for r in radios if r.role]
    if len(set(roles)) < len(roles):
        print('two radios with one NODEID (4 and 6 are both Marine): unplug one')
        good = False
    if len(radios) > 1 and 'GCS' not in roles:
        print("the GCS's radio (NODEID 1) is not here: without it the others are silent")
        good = False
    return good


def boat_state(k, long):
    """Return a boat's state in the middle of a run (gcs_link.telemetry), other each time."""
    place = (27.3665661 + 1e-6 * (k % 500), -82.4507681 + 1e-6 * (k % 300))
    done = ['task1', 'marina', 'rally'] if long else ['task1']
    return {
        'pwm': {'rear_left': 1500 + k % 300, 'rear_right': 1800 - k % 300,
                'front_left': 1600 + k % 99, 'front_right': 1700 - k % 99,
                'steer': 1400 + k % 200},
        'speed': 1.0 + k % 9 / 10.0, 'heading': k % 360, 'lat': place[0], 'lon': place[1],
        'target_lat': place[0] + 1e-4, 'target_lon': place[1] - 1e-4, 'target_dist': k % 40,
        'advised_course': k % 360, 'angle_error': k % 60 - 30, 'control_error': k % 40 - 20,
        'task': 'marina:line_up', 'manual': False, 'fps': 29, 'relay': 1,
        'task_queue': ['task2', 'task1', 'marina'] if long else ['task2'], 'tasks_done': done,
        'found': gcs_link.found_text({t: place for t in done}),
        'sensor_fault': 'gps+heading' if long else ''}


class Heard:
    """What one radio got of another's packets."""

    def __init__(self):
        self.delays, self.altered = [], 0
        self.last, self.silence = None, 0.0

    def take(self, sent, pkt, now):
        when, was = sent.get(pkt.get('q', pkt.get('cq')), (None, None))
        if was != pkt:
            self.altered += 1
            return
        self.delays.append(1000.0 * (now - when))
        if self.last is not None:
            self.silence = max(self.silence, now - self.last)
        self.last = now


def run(radios, seconds, long, apart=None):
    """
    Send for so many seconds; returns what report() prints.

    apart: how long after the first boat the second sends (s); None = all of it, once.
    """
    gcs = next(r for r in radios if r.role == 'GCS')
    boats = [r for r in radios if r is not gcs]
    heard = {(a.role, b.role): Heard() for a in radios for b in radios if a is not b}
    telemetry = {b.role: {} for b in boats}      # q -> (time, packet)
    commands = {b.role: {} for b in boats}       # cq -> (time of the last sending, packet)
    acks = {b.role: [] for b in boats}
    asked = {}                                   # role -> (cq, first sent)
    tries = dict.fromkeys(commands, 0)

    def sender(boat):
        def send(payload):
            commands[boat.role][payload['cq']] = (time.monotonic(), payload)
            tries[boat.role] += 1
            gcs.send(payload)
        return gcs_link.ReliableSender(NUMBERS[boat.role], send)
    senders = {b.role: sender(b) for b in boats}
    filters = {b.role: gcs_link.CommandFilter() for b in boats}

    def broadcast(boat, now):
        sent = telemetry[boat.role]
        q = len(sent)
        pkt = gcs_link.telemetry(boat_state(q, long), NUMBERS[boat.role], q,
                                 filters[boat.role].last)
        sent[q] = (now, pkt)
        boat.send(pkt)

    start = time.monotonic()
    next_t = {b.role: start + (apart or 0.0) * k for k, b in enumerate(boats)}
    # The second boat's clock a little slow: one whole period behind at the end
    period = {b.role: TELEMETRY_S + (k * TELEMETRY_S ** 2 / seconds if apart is None else 0.0)
              for k, b in enumerate(boats)}
    next_c = {b.role: start + 1.0 + 0.9 * k for k, b in enumerate(boats)}
    by_number = {n: role for role, n in NUMBERS.items()}
    while True:
        now = time.monotonic()
        sending = now < start + seconds
        if now > start + seconds + 2.0:          # what is still on its way
            break
        for b in boats:
            if sending and now >= next_t[b.role]:
                next_t[b.role] += period[b.role]
                broadcast(b, now)
            s = senders[b.role]
            # None in the last second: its ack would have nothing to come with
            if now < start + seconds - 1.0 and now >= next_c[b.role] and not s.pending:
                next_c[b.role] = now + COMMAND_S
                asked[b.role] = (s.command('report_status', now), now)
            s.service(now)
        for r in radios:
            for pkt in r.packets():
                now = time.monotonic()
                if 'cmd' in pkt:                 # from the GCS
                    role = by_number.get(pkt.get('target_id'))
                    if role != r.role or role not in filters:
                        continue
                    heard['GCS', role].take(commands[role], pkt, now)
                    if filters[role].is_new(pkt.get('cq')):
                        filters[role].done(pkt['cq'])
                        if sending:
                            broadcast(r, now)    # the ack at once, as telemetry_bridge
                    continue
                role = by_number.get(pkt.get('i'))
                if (role, r.role) not in heard:
                    continue
                heard[role, r.role].take(telemetry[role], pkt, now)
                s = senders[role]
                if r is gcs and s.pending and pkt.get('aq') == asked[role][0]:
                    acks[role].append(now - asked[role][1])
                    s.on_ack(pkt['aq'], now)
        time.sleep(0.002)
    sent = {key: len(telemetry[key[0]]) if key[0] != 'GCS' else tries[key[1]] for key in heard}
    return heard, sent, acks, tries, senders


def report(heard, sent, acks, tries, senders, radios):
    print('\nfrom -> to            sent  arrived   lost   altered   delay ms: middle  95%  worst'
          '   longest silence')
    for (a, b), h in heard.items():
        n, got = sent[a, b], len(h.delays)
        if not n:
            continue
        d = sorted(h.delays)
        times = f'{statistics.median(d):14.0f}{d[int(0.95 * (got - 1))]:7.0f}{d[-1]:7.0f}' \
            if d else ' ' * 13 + '-      -      -'
        print(f'{a:>6} -> {b:<8}{n:9}{got:9}{100.0 * (n - got) / n:6.1f}%{h.altered:10}'
              f'{times}{h.silence:15.1f} s')
    print()
    for role, a in acks.items():
        failed = len(senders[role].failed)
        n = len(a) + failed
        if n:
            a = sorted(a) or [float('nan')]
            print(f'commands to {role}: {n}, given up on {failed}, sent {tries[role]} times in '
                  f'all; until the ack {statistics.median(a):.2f} s in the middle, '
                  f'{a[-1]:.2f} s at worst')
    print('unreadable lines: ' + ', '.join(f'{r.role} {r.reader.bad}' for r in radios))
    for r in radios:
        if r.link.dropped or r.link.lost:
            print(f'{r.role}: {r.link.dropped} not sent {r.link.lost}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--seconds', type=float, default=60.0)
    ap.add_argument('--ask', action='store_true', help="only the radios' settings")
    ap.add_argument('--long', action='store_true', help='telemetry as long as it can get')
    ap.add_argument('--together', action='store_true',
                    help='both boats always send at the same moment (the worst)')
    ap.add_argument('--apart', type=float, default=None, metavar='S',
                    help='the second boat always so long after the first')
    ap.add_argument('--baud', type=int, default=115200, help='S1 of the radios')
    ap.add_argument('--ports', default='', help='GCS=/dev/..,Azure=/dev/..,Marine=/dev/..: '
                    'take these and ask nothing')
    args = ap.parse_args()

    given = [p.split('=', 1) for p in args.ports.split(',') if p]
    ports = [p for _, p in given] or find_ports()
    if not ports:
        sys.exit('no radio: nothing in /dev/serial/by-id')
    radios = []
    for port in ports:
        try:
            radios.append(Radio(port, args.baud))
        except PermissionError:
            sys.exit(f'{port}: no permission. Once: sudo usermod -aG dialout $USER, then log '
                     'out and in')
        except OSError as e:
            sys.exit(f'{port}: {e}')
    if given:
        for r, (role, _) in zip(radios, given):
            r.role = role
    elif not ask_all(radios):
        return 1
    if args.ask:
        return 0
    if len(radios) < 2:
        sys.exit('one radio: plug in at least one more')

    print('listening for 3 s ...', flush=True)
    end = time.monotonic() + 3.0
    while time.monotonic() < end:
        for r in radios:
            if any('i' in p or 'cmd' in p for p in r.packets()):
                sys.exit('a real boat or GCS is on the air: switch it off first')
        time.sleep(0.02)
    size = len(gcs_link.encode(gcs_link.telemetry(boat_state(0, args.long), 91, 0, 0)))
    apart = 0.0 if args.together else args.apart
    print(f'{args.seconds:.0f} s, telemetry of {size} bytes every {TELEMETRY_S} s from each '
          'boat, ' + ('drifting past each other' if apart is None else f'{apart} s apart')
          + ' ...', flush=True)
    path = os.path.join(BAGS, time.strftime('radio_%Y%m%d_%H%M%S.jsonl'))
    with open(path, 'w', encoding='utf-8') as tape:
        json.dump({'apart': apart, 'long': args.long, 'seconds': args.seconds}, tape)
        tape.write('\n')
        for r in radios:
            r.tape, r.reader = tape, gcs_link.LineReader()
        results = run(radios, args.seconds, args.long, apart)
        for r in radios:
            r.tape = None
    report(*results, radios)
    if not given:
        gcs = next(r for r in radios if r.role == 'GCS')
        answer = gcs.ask('ATI7')
        lines = [line for line in (answer or [''])[0].splitlines() if 'noise' in line
                 or 'rxe' in line]
        print("\nthe GCS's radio (ATI7):\n    " + '\n    '.join(s.strip() for s in lines))
    print(f'every byte: {os.path.normpath(path)}')
    for r in radios:
        r.link.close()
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(1)
