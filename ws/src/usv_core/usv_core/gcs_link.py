"""
The GCS link: the 2026 radio protocol, now over two links at once (RoboBoat 2027, step 5a).

The same newline-terminated JSON lines travel over the Ubiquiti network (UDP) and the RFD900x
radio (serial); every command and every telemetry packet goes over BOTH. ROS-free and
dependency-free (no pyserial), so the boat's telemetry_bridge and the GCS (plain Python,
no ROS) share it. Unit tested (test/test_gcs_link.py).

Packets (as in 2026, usv_legacy utils/telem.py and core/nav_process.py):
  boat -> GCS  telemetry, short keys: i boat number, q packet counter (0-99999), a b c d s
               PWM, v speed, h heading, th advised course, ea angle error, ce control
               error, k task, la lo position, xa xo target, ds distance, m manual, f FPS,
               r relay (-1 unknown), tc ts Task 3 colour and its source, aq the last
               command done, kq (2027) the tasks still to come, '>'-joined, kd (2027)
               the tasks finished with, '>'-joined, sf (2027) the sensors the boat has
               stopped for (gps, heading), only while it has, cv (2027) the commit it
               runs, every 10 s; waypoint mini packets {i, q, w, wa, wo}
  GCS -> boat  {target_id, cmd, ..., cq}: set_manual, set_task, set_gps, set_target_color,
               set_relay, emergency_stop, (2027) task (see task_request); cq = the
               command's number, the boat answers with aq in its telemetry; the GCS
               resends until it sees it

On the wire a line is the JSON, '*' and four hex digits of checksum, and the top bit of its bytes
says which boat it is from or for (2026-12-25; encode, LineReader). Both ends must have this.

Two links change two things:
  * a command arrives twice, in either order and late: the boat does each cq once
    (CommandFilter: anything at or below the last one done is a copy) and acks on both
  * telemetry arrives twice: the GCS keeps the newest per boat (NewestFilter on q)
The GCS numbers each boat's commands on their own (ReliableSender per boat), since the
radio is shared and each boat acks only its own. An emergency stop does not queue: it goes
at once and takes the commands still waiting off the queue.

Boat to boat (2027 step 12): the RFD is one channel, so each boat already hears the other's
telemetry; on the Ubiquiti network the bridge also sends it to the other boat (peers). The
telemetry is the message: where the boat is (la lo h), what it does (k) and what it has
finished with (kd), so a lost packet is mended by the next one and no extra packet goes on
the air (Peers).
"""

import binascii
import glob
import json
import math
import os
import re
import socket
import time

try:                              # Linux / macOS; on Windows the GCS uses pyserial instead
    import fcntl
    import termios
except ImportError:
    fcntl = termios = None

SEQ_MOD = 100000                  # q wraps here (2026)
COPY_WINDOW = 1000                # a cq this far below the last one is a new GCS, not a copy
RESEND_S = 0.6                    # the 2026 GCS's resend period and tries
MAX_TRIES = 8
AT_ONCE = ('emergency_stop',)     # goes past the queue ...
AT_ONCE_TRIES = 100               # ... and is resent for a minute, not 5 s
QUEUE_MAX = 80                    # characters of the tasks to come in the telemetry (kq)
MAX_LINE = 8192                   # a line longer than this lost its newline: resync
TO_LOWER = bytes(c & 0x7f for c in range(256))     # the lanes (LineReader)
TO_UPPER = bytes(c | 0x80 for c in range(256))
RUNS = re.compile(rb'[\x00-\x7f]+|[\x80-\xff]+')

# 2026 TEKNOFEST task names travel as numbers; anything else (RoboBoat phases) as text
TASK_CODES = {
    'TASK1_APPROACH': 0, 'TASK1_STATE_ENTER': 1, 'TASK1_STATE_MID': 2, 'TASK1_STATE_EXIT': 3,
    'TASK2_START': 4, 'TASK2_GO_TO_MID': 5, 'TASK2_GO_TO_END': 6, 'T3_START': 7,
    'T3_MID': 8, 'TASK3_SEARCH_KAMIKAZE': 9, 'FINISHED': 10, 'TASK_UNKNOWN': 11,
}


def lane(obj):
    """Return the boat a packet is from or for, as one bit (see LineReader): 2 and even = 1."""
    try:
        return (int(obj.get('target_id', obj.get('i', 1))) + 1) % 2
    except (TypeError, ValueError):
        return 0


def checksum(text):
    """Return the four hex digits that end a line (CRC-16 of its JSON's bytes)."""
    return b'%04x' % binascii.crc_hqx(text, 0xffff)


def encode(obj):
    """Return one wire line: compact ASCII JSON, '*', its checksum, a newline, in its lane."""
    text = json.dumps(obj, separators=(',', ':')).encode('ascii')
    line = text + b'*' + checksum(text) + b'\n'
    return line.translate(TO_UPPER) if lane(obj) else line


class LineReader:
    """
    Turn a byte stream (or datagrams) into dicts, surviving the radio's cuts.

    A radio's turn ends wherever it ends, in the middle of a line too, and the next radio's
    bytes come out right behind: a receiver of two radios gets their lines in each other. (GCS,
    2026-12-25, three radios on one table: every byte sent came, and 4-8 % of the lines could
    not be read, a few more were two lines glued into one with wrong numbers.)

    Our lines are ASCII, so the top bit of every byte is free: it says which boat the line is
    from or for (lane). Each lane is a stream of whole lines again, however it was cut:
      the GCS        hears Azure in one lane and Marine in the other
      a boat         has the GCS's commands for it in its own lane, where nobody else sends;
                     the other boat's telemetry shares the other lane with that boat's
                     commands: now and then one of them is lost to it, neither matters to it
    A line whose checksum does not fit is left out; if some bytes never came, two lines are one
    and the second may be whole: looked for from every '{"' on.

    bad: lines left out; unsummed: how many of those were whole lines without a checksum, that
    is, from software older than this (2026-12-25): update both ends.
    """

    def __init__(self):
        self.lanes = [b'', b'']
        self.good = self.bad = self.unsummed = 0

    def feed(self, data):
        # In order of arrival: a line belongs where its newline is
        out = []
        for run in RUNS.findall(data):
            k = run[0] >> 7
            self.lanes[k] += run.translate(TO_LOWER)
            *lines, self.lanes[k] = self.lanes[k].split(b'\n')
            for line in lines:
                if not line.strip():
                    continue
                obj = parse_line(line)
                if obj is not None:
                    out.append(obj)
                    self.good += 1
                    continue
                self.bad += 1
                self.unsummed += whole_json(line)
            if len(self.lanes[k]) > MAX_LINE:
                self.lanes[k] = b''
                self.bad += 1
        return out


def whole_json(line):
    try:
        return isinstance(json.loads(line), dict)
    except ValueError:
        return False


def parse_line(line):
    """Return the packet whose checksum fits the end of a line, or None."""
    text, star, given = line.strip().rpartition(b'*')
    start = text.find(b'{"') if star else -1
    while start != -1:
        if checksum(text[start:]) == given and whole_json(text[start:]):
            return json.loads(text[start:])
        start = text.find(b'{"', start + 1)
    return None


class CommandFilter:
    """The boat's side of the two links: do each command number once, whatever arrives."""

    def __init__(self):
        self.last = -1                # the last cq done (sent back as aq)

    def is_new(self, cq):
        """Return True for a command not done yet; copies and old resends are False."""
        if cq is None:
            return True               # an un-numbered command (old GCS): always done
        cq = int(cq)
        if cq > self.last:
            return True
        # Far below: a restarted GCS numbering from scratch (it jumps past our aq as soon
        # as it hears it, but its first commands may come first)
        return self.last - cq > COPY_WINDOW

    def done(self, cq):
        if cq is None:
            return
        cq = int(cq)
        # Never back by a little: a command overtaken by an emergency stop may answer late
        if cq > self.last or self.last - cq > COPY_WINDOW:
            self.last = cq


class NewestFilter:
    """The GCS's side for telemetry: per boat, only packets newer than the last shown."""

    def __init__(self, restart_s=3.0):
        self.last = {}                # boat -> (q, time)
        self.restart_s = restart_s

    def is_new(self, boat, q, now):
        if q is None:
            return True
        q = int(q)
        prev = self.last.get(boat)
        newer = prev is None or 0 < (q - prev[0]) % SEQ_MOD < SEQ_MOD // 2
        # Nothing for a while: the boat may have restarted its counter
        if not newer and prev is not None and now - prev[1] >= self.restart_s:
            newer = True
        if newer:
            self.last[boat] = (q, now)
        return newer


class ReliableSender:
    """
    The GCS's commands to one boat: numbered, sent on every link, resent until acked.

    Acks are cumulative (the boat does commands in order): aq >= cq means that command and
    all before it landed. A boat that remembers a larger number (it outlived a GCS restart)
    moves our numbering past it, so new commands are not taken for copies; those waiting get
    new numbers too (the boat took theirs for copies: its ack is not for them). start: the
    first number less one; the GCS gives the time, as in 2026, so that a restarted one is
    past its earlier numbers from the start.

    An emergency stop (AT_ONCE) waits for nothing: it is sent at once and what still waited is
    taken off (`dropped`): a set_manual or a relay ON from before must not follow a stop.
    (2026-12-22: it was sent up to 5 s later, behind a command the boat did not answer.)
    """

    def __init__(self, boat, send, start=0):
        self.boat = boat
        self.send = send              # send(dict): out on every link
        self.seq = int(start)
        self.last_aq = -1
        self.pending = []
        self.tries = 0
        self.last_tx = 0.0
        self.failed = []              # commands given up on (shown to the operator)
        self.dropped = []             # taken off the queue by an emergency stop (shown too)

    def command(self, cmd, now, **fields):
        self.seq += 1
        payload = {'target_id': self.boat, 'cmd': cmd, **fields, 'cq': self.seq}
        if cmd in AT_ONCE:
            self.dropped += [p for p in self.pending if p['cmd'] not in AT_ONCE]
            self.pending, self.tries = [], 0
        self.pending.append(payload)
        if len(self.pending) == 1:
            self.service(now, force=True)
        return self.seq

    def on_ack(self, aq, now):
        aq = int(aq)
        renumber = aq > self.seq      # not an ack of ours: we never sent that many
        if renumber:
            self.seq = aq
            for k, payload in enumerate(self.pending):
                self.seq += 1
                self.pending[k] = dict(payload, cq=self.seq)
            self.tries = 0
        self.last_aq = aq
        self.service(now, force=renumber)

    def service(self, now, force=False):
        """Drop what is acked; (re)send the head every RESEND_S; give up after MAX_TRIES."""
        while self.pending and self.last_aq >= self.pending[0]['cq']:
            self.pending.pop(0)
            self.tries, self.last_tx = 0, 0.0
            force = bool(self.pending)
        if not self.pending:
            return
        if force or now - self.last_tx >= RESEND_S:
            if self.tries >= (AT_ONCE_TRIES if self.pending[0]['cmd'] in AT_ONCE
                              else MAX_TRIES):
                self.failed.append(self.pending.pop(0))
                self.tries = 0
                if not self.pending:
                    return
            self.send(self.pending[0])
            self.last_tx = now
            self.tries += 1


def report_packet(boat, q, report):
    """
    Return the wire packet of a task report (boat -> GCS).

    report: {id, task, type, lat, lon, fields: {key: value}}. Wire: {i, q, rp: id, rk: task,
    rt: type, ra, ro (position; absent if none), rf: fields}. Not the telemetry's la / lo:
    the GCS would take a report for the boat's position.
    """
    out = {'i': int(boat), 'q': int(q) % SEQ_MOD, 'rp': int(report['id']),
           'rk': str(report.get('task', '')), 'rt': str(report['type'])}
    lat, lon = report.get('lat'), report.get('lon')
    if lat is not None and lon is not None and math.isfinite(lat) and math.isfinite(lon):
        out['ra'], out['ro'] = round(float(lat), 7), round(float(lon), 7)
    if report.get('fields'):
        out['rf'] = {str(k): str(v) for k, v in report['fields'].items()}
    return out


def report_from_packet(pkt):
    """Return the report in a report packet (GCS side), as report_packet took it."""
    return {'id': int(pkt['rp']), 'task': pkt.get('rk', ''), 'type': pkt.get('rt', ''),
            'lat': pkt.get('ra'), 'lon': pkt.get('ro'), 'fields': dict(pkt.get('rf') or {})}


class ReportSender:
    """
    The boat's reports to the GCS: each resent every RESEND_S until the GCS acks it.

    The GCS acks with {target_id, cmd: report_ack, n}; it keeps the reports it has had,
    so a resend that crosses the ack is not passed on twice.
    """

    def __init__(self):
        self.pending = {}             # id -> (report, last sent)

    def add(self, report):
        self.pending[int(report['id'])] = (report, None)

    def ack(self, n):
        self.pending.pop(int(n), None)

    def due(self, now):
        """Return the oldest report due to be (re)sent now, or None; marks it sent."""
        for n in sorted(self.pending):
            report, sent = self.pending[n]
            if sent is None or now - sent >= RESEND_S * 2:
                self.pending[n] = (report, now)
                return report
        return None


def task_request(obj):
    """
    Return the fields of a `task` command for usv_interfaces/TaskRequest.

    Wire: {target_id, cmd: "task", task, urgent (0/1), src ("robocommand", default "gcs"),
    lat, lon (optional), p: {key: value, ...} (optional), cq}. Raises ValueError for a
    command without a task name. Parameters become text, sorted by key.
    """
    task = str(obj.get('task', '')).strip()
    if not task:
        raise ValueError('a task command needs a task name')
    params = obj.get('p') or {}
    if not isinstance(params, dict):
        raise ValueError('task parameters (p) must be key: value pairs')

    def number(key):
        try:
            value = float(obj[key])
        except (KeyError, TypeError, ValueError):
            return float('nan')
        return value if math.isfinite(value) else float('nan')
    keys = sorted(str(k) for k in params)
    return {'request_id': int(obj.get('cq') or 0), 'source': str(obj.get('src', 'gcs')),
            'task': task, 'urgent': bool(obj.get('urgent')),
            'latitude': number('lat'), 'longitude': number('lon'),
            'keys': keys, 'values': [str(params[k]) for k in keys]}


def _r(value, digits):
    """Round for the wire; a missing, NaN or infinite value goes as 0 (JSON has no NaN)."""
    try:
        value = float(value)
    except (TypeError, ValueError):
        return 0
    return round(value, digits) if math.isfinite(value) else 0


def telemetry(state, boat, q, aq):
    """
    Return the 2026 telemetry packet from the boat's state.

    state: dict with pwm (rear_left, rear_right, front_left, front_right, steer), speed,
    heading, lat, lon, task, manual, advised_course, angle_error, control_error,
    target_lat, target_lon, target_dist, fps, relay, target_color, target_color_source;
    missing values are sent as 0 (relay as -1, unknown). sensor_fault goes only when set.
    """
    fault = str(state.get('sensor_fault') or '')
    pwm = state.get('pwm', {})
    task = state.get('task', '')
    return {
        'i': int(boat), 'q': int(q) % SEQ_MOD,
        'a': int(pwm.get('rear_left', 0)), 'b': int(pwm.get('rear_right', 0)),
        'c': int(pwm.get('front_left', 0)), 'd': int(pwm.get('front_right', 0)),
        's': int(pwm.get('steer', 0)),
        'v': _r(state.get('speed'), 1), 'h': _r(state.get('heading'), 0),
        'th': int(_r(state.get('advised_course'), 0)),
        'ea': int(_r(state.get('angle_error'), 0)),
        'ce': int(_r(state.get('control_error'), 0)),
        'k': TASK_CODES.get(task, task),
        'la': _r(state.get('lat'), 6), 'lo': _r(state.get('lon'), 6),
        'xa': _r(state.get('target_lat'), 6), 'xo': _r(state.get('target_lon'), 6),
        'ds': int(_r(state.get('target_dist'), 0)),
        'm': 1 if state.get('manual') else 0,
        'f': int(_r(state.get('fps'), 0)),
        'r': int(state.get('relay', -1)),
        'tc': state.get('target_color', ''),
        'ts': 1 if state.get('target_color_source') == 'drone' else 0,
        'aq': int(aq),
        # 2027: the tasks still to come, short (one radio frame); '' for the readiness run
        'kq': '>'.join(str(t) for t in state.get('task_queue', ()))[:QUEUE_MAX],
        # 2027 step 12: what the boat has finished with; the other boat may wait for it
        'kd': '>'.join(str(t) for t in state.get('tasks_done', ()))[:48],
        # 2027 (decided 2026-12-14): where it found a task and began it, 'task@lat,lon'
        # each: the other boat looks there first (found_text / parse_found)
        'kf': '>'.join(str(t) for t in state.get('found', ())),
        **({'sf': fault} if fault else {}),
    }


# --------------------------------------------------------------------------- boat to boat
TASK_NAMES = {code: name for name, code in TASK_CODES.items()}


def parse_peer(text):
    """
    Return (name, number, (host, port) or None) from a peer entry 'name=number[@host:port]'.

    The address is the other boat's Ubiquiti end (its udp_listen_port); without one the
    boat is heard over the RFD only. Raises ValueError for a malformed entry.
    """
    text = str(text).strip()
    head, _, addr = text.partition('@')
    name, eq, number = head.partition('=')
    if not eq or not name.strip() or not number.strip().isdigit():
        raise ValueError(f'peer {text!r}: expected name=number[@host:port]')
    address = None
    if addr:
        host, colon, port = addr.rpartition(':')
        if not colon or not host or not port.isdigit():
            raise ValueError(f'peer {text!r}: the address must be host:port')
        address = (host, int(port))
    return name.strip(), int(number), address


def _tasks(text):
    return [t for t in str(text or '').split('>') if t]


def found_text(found):
    """Return ['task@lat,lon'] of {task: (lat, lon)}, 7 decimals (1 cm), by task."""
    return [f'{t}@{lat:.7f},{lon:.7f}' for t, (lat, lon) in sorted(found.items())]


def parse_found(items):
    """Return {task: (lat, lon)} of ['task@lat,lon'] (found_text); bad entries left out."""
    out = {}
    for item in items or ():
        task, at, place = str(item).partition('@')
        lat, comma, lon = place.partition(',')
        try:
            if task and at and comma:
                out[task] = (float(lat), float(lon))
        except ValueError:
            continue
    return out


class Peers:
    """
    The other boats, from their telemetry: where each is, what it does, what it finished.

    take(packet, now) returns the boat's state when the packet is another boat's telemetry
    newer than the last one (both links bring it: NewestFilter), else None. The state:
    number, name, lat, lon, heading, task, done (list), left (list), heard (time), found
    (['task@lat,lon'], parse_found) and new_done: the tasks it finished since its last
    packet (logged once, on both sides).
    """

    def __init__(self, own, names=None):
        self.own = int(own)
        self.names = dict(names or {})     # number -> name
        self.newest = NewestFilter()
        self.boats = {}                    # number -> state

    def take(self, pkt, now):
        if 'cmd' in pkt or 'la' not in pkt or 'i' not in pkt:
            return None                    # a command, a report, a waypoint, not telemetry
        try:
            number = int(pkt['i'])
        except (TypeError, ValueError):
            return None
        if number == self.own or not self.newest.is_new(number, pkt.get('q'), now):
            return None
        prev = self.boats.get(number, {})
        done = _tasks(pkt.get('kd'))
        task = pkt.get('k', '')
        state = {'number': number, 'name': self.names.get(number, f'boat{number}'),
                 'lat': _r(pkt.get('la'), 7), 'lon': _r(pkt.get('lo'), 7),
                 'heading': _r(pkt.get('h'), 1),
                 'task': TASK_NAMES.get(task, str(task)) if isinstance(task, int) else str(task),
                 'done': done, 'left': _tasks(pkt.get('kq')), 'heard': now,
                 'found': _tasks(pkt.get('kf')),
                 'new_done': [t for t in done if t not in prev.get('done', ())]}
        self.boats[number] = state
        return state

    def has_done(self, name, task):
        """Return whether the boat called name has said it finished task."""
        return any(b['name'] == name and task in b['done'] for b in self.boats.values())


# --------------------------------------------------------------------------- links
class UdpLink:
    """
    The Ubiquiti network: datagrams to fixed peers, one line per datagram.

    UDP rather than TCP: a lost datagram is simply lost (the commands have their own resend,
    telemetry is only worth its newest packet), so nothing waits behind it, and there is no
    connection to rebuild after the link drops or a boat restarts.
    """

    name = 'udp'

    def __init__(self, listen_port, peers, host='0.0.0.0'):
        self.peers = [(h, int(p)) for h, p in peers]
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # No SO_REUSEADDR: a second program on the same port must fail, not silently take
        # the datagrams (two bridges for one boat each got half of the commands)
        try:
            self.sock.bind((host, int(listen_port)))
        except OSError as e:
            self.sock.close()
            raise OSError(f'UDP port {listen_port} is taken ({e.strerror}): is another '
                          'telemetry_bridge or GCS already running?') from e
        self.sock.setblocking(False)
        self.rx_bytes = self.tx_bytes = 0

    def send(self, data):
        for peer in self.peers:
            try:
                self.sock.sendto(data, peer)
                self.tx_bytes += len(data)
            except OSError:
                pass                  # network down: the radio still carries it

    def read(self):
        chunks = []
        while True:
            try:
                data, _ = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            chunks.append(data if data.endswith(b'\n') else data + b'\n')
            self.rx_bytes += len(data)
        return b''.join(chunks)

    def close(self):
        self.sock.close()


# Windows has no termios: the GCS there imports this file and uses pyserial for the radio
BAUDS = {} if termios is None else {
    9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
    57600: termios.B57600, 115200: termios.B115200}
REOPEN_S = 1.0                    # a radio that has gone is looked for this often
AUTO = 'auto'                     # SerialLink's path: whichever port the radio is on (find_radio)


def find_radio(ports=None):
    """
    Return the RFD900x radio's port: the one serial adapter that is not the Orange Cube.

    '' = none plugged in; more than one is an error (say which: rfd:=/dev/serial/by-id/...).
    """
    if ports is None:
        ports = glob.glob('/dev/serial/by-id/*')
    ports = sorted(p for p in ports
                   if not any(n in p.lower() for n in ('cube', 'ardupilot', 'hex')))
    if len(ports) > 1:
        raise RuntimeError('more than one serial adapter, say which is the radio (rfd:=...): '
                           + ', '.join(ports))
    return ports[0] if ports else ''


class SerialLink:
    """
    The RFD900x radio: a serial port, raw, non-blocking (also a pseudo-terminal in sim).

    A line larger than what the port clears in budget_s is not started (2026: a write cut
    by the timeout left half a line that poisoned the next packet too). Linux/macOS only
    (termios); on Windows the GCS uses pyserial for this one class.

    A port that goes away while in use (the USB plug, a power dip) is opened again as soon as
    it is back, whoever holds the link does nothing: `lost` says why it is gone, '' = open.
    must_open=False: a port that is not there yet is waited for in the same way. path AUTO: the
    radio's port, looked for each time (the Thor's USB-C often shows its hub only once it was
    pulled out and put back, after the program had started; 2026-12-30).
    """

    name = 'rfd'

    def __init__(self, path, baud=115200, budget_s=0.5, must_open=True):
        if termios is None:
            raise OSError('SerialLink needs termios (Linux/macOS); use pyserial on Windows')
        self.path = path
        self.baud = int(baud)
        if self.baud not in BAUDS:
            raise ValueError(f'{path}: {baud} baud; one of {sorted(BAUDS)}')
        self.limit = int(self.baud / 10.0 * budget_s)
        self.rx_bytes = self.tx_bytes = 0
        self.dropped = 0
        self.fd, self.lost, self.retry_at = None, '', 0.0
        try:
            self._open()
        except OSError as e:
            if must_open:
                raise
            self._gone(e)

    def _path(self):
        if self.path != AUTO:
            return self.path
        try:
            path = find_radio()
        except RuntimeError as e:
            raise OSError(str(e)) from e
        if not path:
            raise OSError('no radio plugged in')
        return path

    def _open(self):
        fd = os.open(self._path(), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        # One reader per radio: a second program reading the port would take half the bytes
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as e:
            os.close(fd)
            raise OSError(f'{self.path} is in use by another program (telemetry_bridge or GCS '
                          'already running?)') from e
        try:
            attrs = termios.tcgetattr(fd)
            attrs[0] = 0                                    # iflag: raw
            attrs[1] = 0                                    # oflag
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0                                    # lflag: no echo, no canon
            attrs[4] = attrs[5] = BAUDS[self.baud]
            # Nothing to read is an error (EAGAIN); reading nothing is a port that has gone
            attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 1, 0
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIFLUSH)           # what piled up unread is old
        except termios.error:
            pass                      # not a tty (a test pipe): bytes still flow
        self.fd, self.lost = fd, ''

    def _gone(self, why):
        if self.fd is not None:
            os.close(self.fd)         # else the port comes back under another name
            self.fd = None
        self.lost = str(why)
        self.retry_at = time.monotonic() + REOPEN_S

    def _ready(self):
        """Return whether the port is open, trying to open one that had gone."""
        if self.fd is None and time.monotonic() >= self.retry_at:
            try:
                self._open()
            except OSError as e:
                self._gone(e)
        return self.fd is not None

    def send(self, data):
        if not self._ready() or len(data) > self.limit:
            self.dropped += 1
            return
        try:
            os.write(self.fd, data)
            self.tx_bytes += len(data)
        except BlockingIOError:
            self.dropped += 1
        except OSError as e:
            self.dropped += 1
            self._gone(e)

    def read(self):
        chunks = []
        while self._ready():
            try:
                data = os.read(self.fd, 4096)
            except (BlockingIOError, InterruptedError):
                break
            except OSError as e:
                self._gone(e)
                break
            if not data:
                self._gone('the port has gone')
                break
            chunks.append(data)
            self.rx_bytes += len(data)
        return b''.join(chunks)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
        self.retry_at = math.inf      # closed for good


class Links:
    """Every link at once: send on all, read from all; when each last heard something."""

    def __init__(self, links):
        self.links = list(links)
        self.readers = {link.name: LineReader() for link in self.links}
        self.heard = {link.name: 0.0 for link in self.links}

    def send(self, obj):
        data = encode(obj)
        for link in self.links:
            link.send(data)

    def read(self, now=None):
        """Return [(link name, dict)] of everything that arrived."""
        now = time.monotonic() if now is None else now
        out = []
        for link in self.links:
            data = link.read()
            if data:
                for obj in self.readers[link.name].feed(data):
                    self.heard[link.name] = now
                    out.append((link.name, obj))
        return out

    def counts(self):
        """Return what each link has carried so far, for the log."""
        out = []
        for link in self.links:
            reader = self.readers[link.name]
            out.append(f'{link.name} in {link.rx_bytes} bytes ({reader.good} lines, {reader.bad} '
                       f'unreadable), out {link.tx_bytes} bytes')
        return '; '.join(out)

    def older(self):
        """Return how many lines came without a checksum: from software older than this."""
        return sum(reader.unsummed for reader in self.readers.values())

    def close(self):
        for link in self.links:
            link.close()
