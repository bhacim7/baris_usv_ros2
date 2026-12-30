"""
usv_core.gcs_link: the 2026 GCS protocol over two links at once (RoboBoat 2027, step 5a).

Run: cd /ws/src/usv_core && python3 -m pytest test/test_gcs_link.py -v
"""

import math
import os
import pty
import random
import subprocess
import sys
import tty

import pytest
from usv_core import gcs_link


def test_lines_survive_cuts_and_junk():
    r = gcs_link.LineReader()
    pkt = {'i': 1, 'q': 7, 'h': 90}
    line = gcs_link.encode(pkt)
    assert r.feed(line[:5]) == []                    # half a line waits
    assert r.feed(line[5:]) == [pkt]
    assert r.feed(b'garbage\n\xff\xfe\n') == [] and r.bad == 1
    # Bytes that never came: the line they are missing from is lost, not the one behind it
    r = gcs_link.LineReader()
    assert r.feed(line[:9] + line + line[:9] + line[12:] + line) == [pkt, pkt]
    assert r.bad == 1 and r.unsummed == 0


def test_a_wrong_byte_is_never_a_packet():
    line = gcs_link.encode({'i': 1, 'q': 7, 'la': 27.366566, 'aq': 12})
    for k in range(len(line) - 1):
        for bit in range(7):
            wrong = line[:k] + bytes([line[k] ^ (1 << bit)]) + line[k + 1:]
            assert gcs_link.LineReader().feed(wrong) == [], (k, bit)


def test_older_software_is_noticed():
    r = gcs_link.LineReader()
    assert r.feed(b'{"i":1,"q":5}\n') == [] and r.unsummed == 1


def test_two_radios_lines_in_each_other_come_apart():
    """Check any cutting: two boats at the GCS, and the GCS and the other boat at a boat."""
    rng = random.Random(1)

    def mix(streams):
        """Return the streams' bytes in turns of any length."""
        out = b''
        while any(streams):
            k = rng.randrange(len(streams))
            n = rng.choice((1, 6, 13, 50, 108, 250, 380))
            out, streams[k] = out + streams[k][:n], streams[k][n:]
        return out

    def telemetry(boat, n):
        return [gcs_link.telemetry({'lat': 27.36 + q * 1e-6, 'task': 'marina:line_up'},
                                   boat, q, 5) for q in range(n)]

    def wire(packets):
        return b''.join(map(gcs_link.encode, packets))
    azure, marine = telemetry(1, 60), telemetry(2, 60)
    r = gcs_link.LineReader()
    got = r.feed(mix([wire(azure), wire(marine)]))
    assert [p for p in got if p['i'] == 1] == azure and r.bad == 0
    assert [p for p in got if p['i'] == 2] == marine
    commands = [{'target_id': 1, 'cmd': 'set_manual', 'value': True, 'cq': c} for c in range(60)]
    r = gcs_link.LineReader()                        # at Azure
    got = r.feed(mix([wire(commands), wire(marine)]))
    assert [p for p in got if 'cmd' in p] == commands and r.bad == 0


def test_encode_is_compact():
    line = gcs_link.encode({'target_id': 1, 'cmd': 'set_manual', 'value': True, 'cq': 4})
    assert line == b'{"target_id":1,"cmd":"set_manual","value":true,"cq":4}*' + line[-5:]
    assert line[-1:] == b'\n' and gcs_link.checksum(line[:-6]) == line[-5:-1]
    upper = gcs_link.encode({'target_id': 2, 'cmd': 'x', 'name': 'ş'})     # ASCII all the same
    assert min(upper) > 127
    assert gcs_link.LineReader().feed(upper) == [{'target_id': 2, 'cmd': 'x', 'name': 'ş'}]


def test_boat_does_each_command_once_whatever_the_order():
    f = gcs_link.CommandFilter()
    done = []
    # cq 5 over UDP, 6 over UDP, then the RFD's late copies of 5 and 6
    for cq in (5, 6, 5, 6, 6):
        if f.is_new(cq):
            done.append(cq)
            f.done(cq)
    assert done == [5, 6] and f.last == 6
    assert f.is_new(None)                            # old GCS without numbers
    # A restarted GCS numbering from 1 is not taken for copies
    f.done(5000)
    assert f.is_new(1)


def test_gcs_keeps_the_newest_telemetry_per_boat():
    n = gcs_link.NewestFilter()
    assert n.is_new(1, 10, 0.0)
    assert not n.is_new(1, 10, 0.1)                  # the same packet over the other link
    assert not n.is_new(1, 9, 0.2)                   # an older one, late
    assert n.is_new(1, 11, 0.3)
    assert n.is_new(2, 3, 0.3)                       # each boat on its own
    assert n.is_new(1, 2, 0.4) is False
    assert n.is_new(1, 0, 4.0)                       # silence: the boat restarted
    assert n.is_new(1, 99999, 5.0) is False and n.is_new(1, 1, 5.1)
    n.last[1] = (99998, 6.0)
    assert n.is_new(1, 3, 6.1)                       # wrapped round


def test_sender_resends_until_acked_and_numbers_per_boat():
    sent = []
    s = gcs_link.ReliableSender(2, sent.append)
    cq1 = s.command('set_manual', 0.0, value=False)
    cq2 = s.command('set_relay', 0.0, value=1)
    assert sent == [{'target_id': 2, 'cmd': 'set_manual', 'value': False, 'cq': 1}]
    s.service(0.3)
    assert len(sent) == 1                            # not yet time to resend
    s.service(0.7)
    assert len(sent) == 2 and sent[1]['cq'] == cq1   # resent
    s.on_ack(cq1, 0.8)
    assert sent[-1]['cq'] == cq2                     # the next goes at once
    s.on_ack(cq2, 0.9)
    assert s.pending == []
    # A boat that remembers a larger number moves ours past it
    s.on_ack(40, 1.0)
    assert s.command('set_task', 1.0, task_name='T') == 41


def test_sender_gives_up_after_its_tries():
    sent = []
    s = gcs_link.ReliableSender(1, sent.append)
    s.command('set_manual', 0.0, value=True)
    for k in range(1, 20):
        s.service(k * 0.7)
    assert len(sent) == gcs_link.MAX_TRIES and len(s.failed) == 1


def test_telemetry_packet_has_the_2026_keys():
    pkt = gcs_link.telemetry({'pwm': {'rear_left': 1600, 'steer': 1500}, 'heading': 271.6,
                              'lat': 27.3712345678, 'lon': -82.45, 'task': 'TASK1_STATE_ENTER',
                              'manual': True, 'relay': 1}, boat=2, q=100003, aq=7)
    assert pkt['i'] == 2 and pkt['q'] == 3 and pkt['aq'] == 7
    assert pkt['a'] == 1600 and pkt['s'] == 1500 and pkt['b'] == 0
    assert pkt['h'] == 272 and pkt['la'] == 27.371235 and pkt['k'] == 1 and pkt['m'] == 1
    assert gcs_link.telemetry({'task': 'T1_ENTRY'}, 1, 0, -1)['k'] == 'T1_ENTRY'
    assert gcs_link.telemetry({}, 1, 0, -1)['r'] == -1
    q = gcs_link.telemetry({'task_queue': ['marina', 'task5', 'task2']}, 1, 0, -1)
    assert q['kq'] == 'marina>task5>task2' and gcs_link.telemetry({}, 1, 0, -1)['kq'] == ''
    d = gcs_link.telemetry({'tasks_done': ['task1', 'rally']}, 1, 0, -1)
    assert d['kd'] == 'task1>rally' and gcs_link.telemetry({}, 1, 0, -1)['kd'] == ''
    # Before the run the navigator reports NaN (no advised course yet): sent as 0, not a crash
    nan = gcs_link.telemetry({'advised_course': float('nan'), 'heading': float('inf'),
                              'target_dist': float('nan')}, 1, 0, -1)
    assert (nan['th'], nan['h'], nan['ds']) == (0, 0, 0)
    assert b'NaN' not in gcs_link.encode(nan)
    assert len(gcs_link.encode(pkt)) < 250           # one radio frame (2026)


def test_task_command_becomes_task_request_fields():
    f = gcs_link.task_request({'target_id': 2, 'cmd': 'task', 'task': 'delivery', 'urgent': 1,
                               'src': 'robocommand', 'p': {'shape': 'triangle', 'count': 2},
                               'cq': 9})
    assert f['task'] == 'delivery' and f['urgent'] and f['source'] == 'robocommand'
    assert f['request_id'] == 9
    assert (f['keys'], f['values']) == (['count', 'shape'], ['2', 'triangle'])
    assert math.isnan(f['latitude']) and math.isnan(f['longitude'])
    g = gcs_link.task_request({'cmd': 'task', 'task': 'rally', 'lat': 27.37, 'lon': -82.45})
    assert (g['latitude'], g['longitude'], g['source'], g['urgent']) == (
        27.37, -82.45, 'gcs', False)
    with pytest.raises(ValueError):
        gcs_link.task_request({'cmd': 'task'})
    with pytest.raises(ValueError):
        gcs_link.task_request({'cmd': 'task', 'task': 'x', 'p': [1, 2]})


def test_report_packet_round_trip_and_size():
    rep = {'id': 4, 'task': 'T1_ENTRY', 'type': 'gate', 'lat': 27.3738771234,
           'lon': -82.4527689, 'fields': {'gate': 'entry'}}
    pkt = gcs_link.report_packet(1, 100001, rep)
    assert pkt['q'] == 1 and 'la' not in pkt                 # not the boat's position keys
    back = gcs_link.report_from_packet(gcs_link.LineReader().feed(gcs_link.encode(pkt))[0])
    assert back == dict(rep, lat=27.3738771, lon=-82.4527689)
    assert len(gcs_link.encode(pkt)) < 250
    nowhere = gcs_link.report_packet(1, 0, {'id': 5, 'type': 'arrived', 'lat': float('nan'),
                                            'lon': None})
    assert 'ra' not in nowhere and gcs_link.report_from_packet(nowhere)['lat'] is None


def test_report_sender_resends_until_acked():
    s = gcs_link.ReportSender()
    s.add({'id': 1, 'type': 'gate'})
    s.add({'id': 2, 'type': 'gate'})
    assert s.due(0.0)['id'] == 1 and s.due(0.0)['id'] == 2   # one per call, oldest first
    assert s.due(0.5) is None                                  # not yet time to resend
    assert s.due(1.3)['id'] == 1                               # resent
    s.ack(1)
    s.ack(1)                                                   # an ack's copy: harmless
    assert s.due(2.5)['id'] == 2 and list(s.pending) == [2]


def test_udp_link_both_ways():
    a = gcs_link.UdpLink(0, [], host='127.0.0.1')
    b = gcs_link.UdpLink(0, [('127.0.0.1', a.sock.getsockname()[1])], host='127.0.0.1')
    a.peers = [('127.0.0.1', b.sock.getsockname()[1])]
    la, lb = gcs_link.Links([a]), gcs_link.Links([b])
    lb.send({'i': 1, 'q': 1})
    got = []
    for _ in range(200):
        got += la.read()
        if got:
            break
    assert got == [('udp', {'i': 1, 'q': 1})]
    la.close()
    lb.close()


def test_serial_link_over_a_pseudo_terminal():
    master, slave = pty.openpty()
    tty.setraw(slave)
    link = gcs_link.SerialLink(os.ttyname(slave), 57600)
    os.write(master, gcs_link.encode({'target_id': 1, 'cmd': 'set_manual', 'value': False,
                                      'cq': 3}))
    links = gcs_link.Links([link])
    got = []
    for _ in range(200):
        got += links.read()
        if got:
            break
    assert got[0][1]['cmd'] == 'set_manual'
    links.send({'i': 1, 'q': 0, 'aq': 3})
    assert gcs_link.LineReader().feed(os.read(master, 4096)) == [{'i': 1, 'q': 0, 'aq': 3}]
    link.send(b'x' * (link.limit + 1))               # too long for the radio: not started
    assert link.dropped == 1
    links.close()
    os.close(master)
    os.close(slave)


def test_a_radio_that_goes_away_is_opened_again(tmp_path, monkeypatch):
    monkeypatch.setattr(gcs_link, 'REOPEN_S', 0.0)
    port = tmp_path / 'radio'                        # as /dev/serial/by-id: the same name
    link = gcs_link.SerialLink(str(port), must_open=False)      # not plugged in yet
    assert link.lost and link.read() == b''
    link.send(b'{}\n')
    assert link.dropped == 1

    def plug_in():
        master, slave = pty.openpty()
        tty.setraw(slave)
        if port.is_symlink():
            port.unlink()
        port.symlink_to(os.ttyname(slave))
        return master, slave
    for _ in range(2):                               # plugged in, pulled out, and again
        master, slave = plug_in()
        assert link.read() == b'' and link.lost == ''
        os.write(master, b'{"i":2}\n')
        assert link.read() == b'{"i":2}\n'
        os.close(slave)
        os.close(master)
        link.send(b'{}\n')
        assert link.lost and link.fd is None
    link.close()
    plug_in()
    assert link.read() == b'' and link.fd is None    # closed is closed
    with pytest.raises(OSError):
        gcs_link.SerialLink(str(tmp_path / 'nothing'))
    with pytest.raises(ValueError, match='baud'):
        gcs_link.SerialLink(str(port), 12345)


def test_a_radio_seen_only_later_is_found_by_itself(monkeypatch):
    monkeypatch.setattr(gcs_link, 'REOPEN_S', 0.0)
    cube, plugged = '/dev/serial/by-id/usb-CubePilot_CubeOrange+-if00', []
    monkeypatch.setattr(gcs_link.glob, 'glob', lambda pattern: [cube] + plugged)
    link = gcs_link.SerialLink(gcs_link.AUTO, must_open=False)
    assert link.lost == 'no radio plugged in' and link.read() == b''
    master, slave = pty.openpty()
    tty.setraw(slave)
    plugged.append(os.ttyname(slave))
    assert link.read() == b'' and link.lost == ''    # open: what was waiting unread is old
    os.write(master, b'{"i":2}\n')
    assert link.read() == b'{"i":2}\n'
    plugged.append('/dev/serial/by-id/another')
    link._gone('pulled out')
    assert link.read() == b'' and 'more than one' in link.lost
    link.close()
    os.close(slave)
    os.close(master)


def test_windows_has_no_termios():
    """Check that the GCS can import the link there (2026-12-25: it could not)."""
    code = ('import sys; sys.modules["termios"] = sys.modules["fcntl"] = None; '
            'from usv_core import gcs_link; assert gcs_link.termios is None; '
            'gcs_link.UdpLink(0, [], host="127.0.0.1").close()')
    subprocess.run([sys.executable, '-c', code], check=True,
                   env={**os.environ, 'PYTHONPATH': os.pathsep.join(sys.path)})


def test_a_second_program_cannot_take_the_same_link():
    a = gcs_link.UdpLink(0, [], host='127.0.0.1')
    with pytest.raises(OSError, match='taken'):
        gcs_link.UdpLink(a.sock.getsockname()[1], [], host='127.0.0.1')
    a.close()
    master, slave = pty.openpty()
    first = gcs_link.SerialLink(os.ttyname(slave))
    with pytest.raises(OSError, match='in use'):
        gcs_link.SerialLink(os.ttyname(slave))
    first.close()
    gcs_link.SerialLink(os.ttyname(slave)).close()      # free again once closed
    os.close(master)
    os.close(slave)


def test_two_links_one_command_done_once_end_to_end():
    """Check a GCS and a boat on a network and a radio: one command done once, acked."""
    m1, s1 = pty.openpty()
    tty.setraw(s1)
    gcs_udp = gcs_link.UdpLink(0, [], host='127.0.0.1')
    boat_udp = gcs_link.UdpLink(0, [('127.0.0.1', gcs_udp.sock.getsockname()[1])],
                                host='127.0.0.1')
    gcs_udp.peers = [('127.0.0.1', boat_udp.sock.getsockname()[1])]
    gcs_rfd = gcs_link.SerialLink(os.ttyname(s1))
    gcs = gcs_link.Links([gcs_udp, gcs_rfd])
    boat = gcs_link.Links([boat_udp])
    sender = gcs_link.ReliableSender(1, gcs.send)
    cq = sender.command('set_manual', 0.0, value=False)
    # The radio's copy reaches the boat through the pty master
    radio_copy = os.read(m1, 4096)
    f, done = gcs_link.CommandFilter(), []
    arrived = []
    for _ in range(200):
        arrived += [obj for _, obj in boat.read()]
        if arrived:
            break
    arrived += gcs_link.LineReader().feed(radio_copy)
    for obj in arrived:
        if f.is_new(obj['cq']):
            done.append(obj['cmd'])
            f.done(obj['cq'])
    assert done == ['set_manual'] and len(arrived) == 2
    boat.send(gcs_link.telemetry({}, 1, 0, f.last))
    for _ in range(200):
        for _, pkt in gcs.read():
            sender.on_ack(pkt['aq'], 0.1)
        if not sender.pending:
            break
    assert sender.pending == [] and sender.last_aq == cq
    gcs.close()
    boat.close()
    os.close(m1)
    os.close(s1)


def test_peer_entries():
    assert gcs_link.parse_peer('azure=1@127.0.0.1:15601') == ('azure', 1, ('127.0.0.1', 15601))
    assert gcs_link.parse_peer(' marine=2 ') == ('marine', 2, None)     # RFD only
    for bad in ('azure', 'azure=x', '=1', 'azure=1@host', 'azure=1@:15601'):
        with pytest.raises(ValueError):
            gcs_link.parse_peer(bad)


def test_the_other_boats_telemetry_is_the_message():
    peers = gcs_link.Peers(own=2, names={1: 'azure'})
    state = {'lat': 27.3712349, 'lon': -82.45, 'heading': 90.4, 'task': 'task1',
             'task_queue': ['marina'], 'tasks_done': []}
    pkt = gcs_link.telemetry(state, 1, 10, -1)
    got = peers.take(pkt, now=0.0)
    assert got['name'] == 'azure' and got['task'] == 'task1' and got['left'] == ['marina']
    assert got['lat'] == 27.371235 and got['done'] == [] and got['new_done'] == []
    assert peers.take(pkt, now=0.1) is None                # its copy from the other link
    assert not peers.has_done('azure', 'task1')
    # The first packet after task1 is lost: the next one says it all the same
    state.update(task='marina', task_queue=[], tasks_done=['task1'])
    got = peers.take(gcs_link.telemetry(state, 1, 12, -1), now=0.7)
    assert got['new_done'] == ['task1'] and peers.has_done('azure', 'task1')
    assert peers.take(gcs_link.telemetry(state, 1, 13, -1), now=1.0)['new_done'] == []
    # Not another boat's telemetry: our own, a command, a report, a waypoint
    assert peers.take(gcs_link.telemetry(state, 2, 14, -1), now=1.1) is None
    assert peers.take({'target_id': 2, 'cmd': 'task', 'cq': 1}, now=1.1) is None
    assert peers.take(gcs_link.report_packet(1, 15, {'id': 1, 'type': 'gate'}), 1.1) is None
    assert peers.take({'i': 1, 'q': 16, 'w': 0, 'wa': 1.0, 'wo': 2.0}, now=1.1) is None
    # A boat not in the list still shows; a 2026 task code comes back as its name
    other = peers.take(gcs_link.telemetry({'task': 'T3_START'}, 3, 0, -1), now=1.2)
    assert other['name'] == 'boat3' and other['task'] == 'T3_START'


def test_where_a_task_was_found_goes_to_the_other_boat():
    """Decided 2026-12-14: the boat that found a task tells the other where ('kf')."""
    found = {'task2': (27.3737758, -82.4530894), 'marina': (27.3741, -82.4529)}
    text = gcs_link.found_text(found)
    assert text == ['marina@27.3741000,-82.4529000', 'task2@27.3737758,-82.4530894']
    pkt = gcs_link.telemetry({'found': text}, 1, 3, -1)
    got = gcs_link.Peers(own=2).take(pkt, now=0.0)
    assert gcs_link.parse_found(got['found']) == found
    assert gcs_link.telemetry({}, 1, 0, -1)['kf'] == ''
    assert gcs_link.parse_found(['task2@x,1', 'bad', '@1,2', 'task1@1.5,2']) == \
        {'task1': (1.5, 2.0)}


def test_emergency_stop_does_not_wait_behind_an_unanswered_command():
    sent = []
    s = gcs_link.ReliableSender(1, sent.append)
    s.command('set_task', 0.0, task_name='X')
    s.command('set_relay', 0.0, value=1)
    s.command('emergency_stop', 0.1)
    assert sent[-1]['cmd'] == 'emergency_stop'               # at once
    assert [p['cmd'] for p in s.dropped] == ['set_task', 'set_relay']
    s.command('set_manual', 0.2, value=True)                 # what comes after waits for it
    for k in range(1, 40):
        s.service(0.1 + k * 0.7)
    assert not s.failed and all(p['cmd'] == 'emergency_stop' for p in sent[1:])
    s.on_ack(3, 30.0)
    assert sent[-1]['cmd'] == 'set_manual'


def test_restarted_gcs_does_not_take_the_boats_old_ack_for_its_own():
    boat, done, sent = gcs_link.CommandFilter(), [], []
    boat.done(40)                                            # from the GCS before its restart
    s = gcs_link.ReliableSender(1, sent.append)

    def deliver(now):
        for p in sent:
            if boat.is_new(p['cq']):
                done.append(p['cmd'])
                boat.done(p['cq'])
        s.on_ack(boat.last, now)

    s.command('emergency_stop', 0.0)
    deliver(0.1)                                             # cq 1: a copy to the boat
    assert done == [] and s.pending and sent[-1]['cq'] == 41
    deliver(0.2)
    assert done == ['emergency_stop'] and not s.pending
    # Numbered from the time, it is past them from the start
    assert gcs_link.ReliableSender(1, sent.append, 5000).command('set_relay', 1.0) == 5001


def test_overtaken_command_answering_late_does_not_move_the_ack_back():
    f = gcs_link.CommandFilter()
    f.done(8)                                                # the emergency stop
    f.done(7)                                                # the one it overtook
    assert f.last == 8 and not f.is_new(8)
    f.done(8 + 2 * gcs_link.COPY_WINDOW)
    f.done(3)                                                # a GCS numbering from scratch
    assert f.last == 3


def test_sensor_fault_is_sent_only_while_there_is_one():
    assert 'sf' not in gcs_link.telemetry({'sensor_fault': ''}, 1, 0, -1)
    assert gcs_link.telemetry({'sensor_fault': 'gps'}, 1, 0, -1)['sf'] == 'gps'
