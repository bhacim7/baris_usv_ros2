"""
usv_core.mission: the RoboBoat 2027 mission manager (step 6a).

Run: cd /ws/src/usv_core && python3 -m pytest test/test_mission.py -v
"""

from usv_core.mission import (ASTERN_PWM, CLAIM_S, HOME, Idle, MissionConfig, MissionManager,
                              Pending, Request, STUCK_S)
from usv_core.roboboat_run import DONE, RunContext, RUNNING


class Steps:
    """A task that runs for `n` steps, then is DONE; counts its starts."""

    def __init__(self, n, record):
        self.n, self.record, self.left = n, record, n

    def start(self, ctx):
        self.left = self.n
        self.record.append(('start', ctx.now))

    def step(self, ctx):
        self.left -= 1
        return (DONE, None) if self.left <= 0 else (RUNNING, (1600, 1500))


def factory(n, record, needs=None):
    def make(params):
        record.append(('made', dict(params)))
        return Steps(n, record)
    make.needs = needs
    return make


def run(m, t0, t1, dt=1.0, active=True):
    t, out = t0, []
    while t <= t1:
        cmd = m.step(RunContext(now=t, boat_xy=(0.0, 0.0)), active)
        out.append((t, m.phase, cmd))            # the task in charge after this step
        t += dt
    return out


def phases(trace):
    out = []
    for _, phase, _ in trace:
        if not out or out[-1] != phase:
            out.append(phase)
    return out


def test_plan_runs_in_order_then_home():
    rec = []
    tasks = {'a': factory(2, rec), 'b': factory(3, rec)}
    m = MissionManager(MissionConfig(plan=('a', 'b')), tasks)
    trace = run(m, 0, 8)
    assert phases(trace) == ['a', 'b', HOME]
    assert m.status() == {'task': HOME, 'suspended': [], 'queue': [], 'plan': []}
    kinds = [k for _, k, _ in m.events]
    assert kinds[:3] == ['run_started', 'task_started', 'task_done']
    assert 'going_home' in kinds


def test_urgent_request_puts_the_task_aside_and_it_starts_again_after():
    rec = []
    m = MissionManager(MissionConfig(plan=('long', 'next')),
                       {'long': factory(10, rec), 'next': factory(1, rec),
                        'rally': factory(2, rec)})
    run(m, 0, 2)                                           # long has started
    assert m.request(Request('rally', urgent=True, params={'lat': 1.0}, source='robocommand'),
                     now=2.5)
    trace = run(m, 3, 20)
    assert phases(trace) == ['rally', 'long', 'next', HOME]
    assert ('made', {'lat': 1.0}) in rec                  # the parameters reach the task
    starts = [t for kind, t in rec if kind == 'start']
    assert len(starts) == 4                                # long twice: begun, resumed
    kinds = [k for _, k, _ in m.events]
    assert 'task_suspended' in kinds and 'task_resumed' in kinds


def test_request_that_is_not_urgent_waits_for_the_current_task():
    rec = []
    m = MissionManager(MissionConfig(plan=('a', 'b')), {
        'a': factory(3, rec), 'b': factory(1, rec), 'x': factory(1, rec)})
    run(m, 0, 0)
    m.request(Request('x'), now=0.5)
    assert m.status()['queue'] == ['x']
    assert phases(run(m, 1, 8)) == ['a', 'x', 'b', HOME]


def test_requests_this_boat_cannot_do_are_refused():
    rec = []
    m = MissionManager(MissionConfig(plan=('a',)), {
        'a': factory(5, rec), 'deliver': factory(1, rec, needs='water')},
        capabilities=('balls',))
    run(m, 0, 0)
    assert not m.request(Request('deliver', urgent=True), now=0.5)
    assert not m.request(Request('fly'), now=0.6)
    reasons = [d['reason'] for _, k, d in m.events if k == 'request_refused']
    assert reasons == ['this boat cannot do water', 'unknown task']
    assert m.phase == 'a'
    marine = MissionManager(MissionConfig(), {'deliver': factory(1, rec, needs='water')},
                            capabilities=('water',))
    assert marine.request(Request('deliver'))


def test_timeouts():
    rec = []
    m = MissionManager(MissionConfig(plan=('slow', 'b'), task_timeout_s=3.0,
                                     timeouts={'b': 100.0}, run_timeout_s=10.0),
                       {'slow': factory(99, rec), 'b': factory(99, rec)})
    trace = run(m, 0, 12)
    # slow skipped after 3 s, b would go on but the run is up at 10 s
    assert phases(trace) == ['slow', 'b', HOME]
    kinds = [k for _, k, _ in m.events]
    assert 'task_timeout' in kinds and 'run_timeout' in kinds


def test_home_then_a_request_still_runs():
    rec = []
    m = MissionManager(MissionConfig(), {'rally': factory(2, rec)})
    run(m, 0, 1)
    assert m.phase == HOME
    m.request(Request('rally'), now=1.5)
    assert phases(run(m, 2, 6)) == ['rally', HOME]


def test_request_before_the_start_is_the_first_thing_done():
    rec = []
    m = MissionManager(MissionConfig(plan=('a',)), {'a': factory(2, rec),
                                                    'rally': factory(2, rec)})
    m.request(Request('rally', urgent=True), now=0.0)
    assert phases(run(m, 1, 4)) == ['rally', 'a', HOME]


def test_manual_pauses_and_pending_tasks_are_skipped():
    m = MissionManager(MissionConfig(plan=('task1', 'marina')),
                       {'task1': Pending, 'marina': Pending}, home=Idle)
    assert run(m, 0, 2, active=False)[-1][2] is None and m.phase == 'WAIT_START'
    run(m, 3, 5)
    assert m.phase == HOME
    skipped = [d['task'] for _, k, d in m.events if k == 'task_skipped']
    assert skipped == ['task1', 'marina']


def test_jump_and_unknown_plan_tasks():
    rec = []
    tasks = {'a': factory(9, rec), 'b': factory(1, rec)}
    m = MissionManager(MissionConfig(plan=('a', 'b')), tasks)
    run(m, 0, 1)
    assert m.jump('b', now=1.5) and not m.jump('nope')
    assert m.phase == 'b'
    run(m, 2, 2)
    assert m.phase == 'b' or m.phase == HOME   # b (1 step) done: the plan had only b left
    assert [d['task'] for _, k, d in m.events if k == 'jump'] == ['b']
    try:
        MissionManager(MissionConfig(plan=('ghost',)), {})
        assert False, 'a plan task without a factory must be refused'
    except ValueError:
        pass


class Bay:
    """A task that must get out of somewhere before it can be dropped."""

    def __init__(self, params=None):
        self.inside, self.leaving = True, False

    def start(self, ctx):
        pass

    def step(self, ctx):
        if self.leaving:
            self.inside = False
        return RUNNING, (1500, 0)

    def safe_to_leave(self):
        return not self.inside

    def leave(self):
        self.leaving = True


def test_an_urgent_request_waits_until_the_task_is_clear_to_leave():
    m = MissionManager(MissionConfig(plan=('bay',)), {'bay': Bay, 'rally': factory(5, [])})
    ctx = RunContext(now=0.0)
    m.step(ctx, True)
    assert m.request(Request('rally', urgent=True), now=1.0)
    assert m.phase == 'bay' and m.current[1].leaving       # told to get out, still in
    ctx.now = 2.0
    m.step(ctx, True)                                       # gets out this step
    ctx.now = 3.0
    m.step(ctx, True)
    assert m.phase == 'rally' and [r.task for r, _ in m.stack] == ['bay']
    assert [k for _, k, _ in m.events].count('request_deferred') == 1


def test_finished_tasks_in_order_once_skipped_too():
    rec = []
    m = MissionManager(MissionConfig(plan=('long', 'gone', 'next')),
                       {'long': factory(6, rec), 'gone': Pending, 'next': factory(1, rec),
                        'rally': factory(2, rec)})
    run(m, 0, 2)
    assert m.finished() == []
    m.request(Request('rally', urgent=True), now=2.5)     # long put aside, then resumed
    run(m, 3, 20)
    # The other boat starts on these (step 12): a skipped task counts, a resumed one once
    assert m.finished() == ['rally', 'long', 'gone', 'next']
    m.jump('WAIT_START')
    assert m.finished() == []


def test_start_after_waits_for_the_other_boat():
    rec = []
    m = MissionManager(MissionConfig(plan=('a',), start_after='azure:task1'),
                       {'a': factory(2, rec)})
    run(m, 0, 5)
    assert m.phase == 'WAIT_START' and m.shown() == 'WAIT_PEER' and rec == []
    assert m.run_started is None                          # the run time has not begun
    m.release(now=5.5)                                    # azure said task1 finished
    trace = run(m, 6, 10)
    assert phases(trace) == ['a', HOME] and m.run_started == 6
    assert ('released' in [k for _, k, _ in m.events]) and m.shown() == HOME
    m.jump('WAIT_START')                                  # GCS: start over, wait again
    assert m.shown() == 'WAIT_PEER'
    m.jump('a', now=11)                                   # GCS: start it by hand
    assert run(m, 11, 11)[0][1] == 'a'


# --------------------------------------------------------------------------- exclusive tasks
def run_peers(m, t0, t1, peers, number=2, dt=0.1):
    """run() with the other boats as heard: peers(t) -> [{name, number, task, age_s}]."""
    t, out = t0, []
    while t <= t1 + 1e-9:
        ctx = RunContext(now=t, boat_xy=(0.0, 0.0), peers=peers(t), boat_number=number)
        out.append((t, m.shown(), m.step(ctx, True)))
        t = round(t + dt, 6)
    return out


def test_an_exclusive_task_waits_while_the_other_boat_is_on_it():
    """fleet_s2 (2026-12-03): both boats went into the marina at once and got stuck."""
    rec = []
    m = MissionManager(MissionConfig(plan=('a',), exclusive=('a',), task_timeout_s=5.0),
                       {'a': factory(3, rec)})

    def on_it(t):
        return [{'name': 'azure', 'number': 1, 'task': 'a' if t < 20 else 'b', 'age_s': 0.3}]
    trace = run_peers(m, 0, 30, on_it)
    starts = [t for kind, t in rec if kind == 'start']
    assert len(starts) == 1 and 20.0 <= starts[0] < 20.0 + 0.3   # once it has left a
    assert {s for t, s, _ in trace if 1 < t < 20} == {'WAIT:a'}
    assert 'task_timeout' not in [k for _, k, _ in m.events]     # waiting 20 s > 5 s
    kinds = [k for _, k, _ in m.events]
    assert kinds.count('task_waiting') == 1 and 'task_clear' in kinds and m.phase == HOME


def test_an_exclusive_task_does_not_wait_for_nobody():
    """A boat alone, or the other boat not heard lately: at once, no claim."""
    for peers in ([], [{'name': 'azure', 'number': 1, 'task': 'a', 'age_s': 9.0}]):
        rec = []
        m = MissionManager(MissionConfig(plan=('a',), exclusive=('a',)), {'a': factory(3, rec)})
        run_peers(m, 0, 1, lambda t: peers)
        assert [t for kind, t in rec if kind == 'start'] == [0.0]


def test_two_boats_claiming_one_task_the_lower_number_goes_first():
    """Both reach task a together: they hear each other's WAIT:a; 1 goes, 2 after it."""
    recs = {1: [], 2: []}
    boats = {n: MissionManager(MissionConfig(plan=('a',), exclusive=('a',)),
                               {'a': factory(40, recs[n])}) for n in (1, 2)}
    names = {1: 'azure', 2: 'marine'}
    t = 0.0
    shown = {1: 'WAIT_START', 2: 'WAIT_START'}
    while t < 10.0:
        for n, m in boats.items():
            other = 3 - n                                 # what it heard: the last status
            peers = [{'name': names[other], 'number': other, 'task': shown[other],
                      'age_s': 0.3}]
            m.step(RunContext(now=t, boat_xy=(0.0, 0.0), peers=peers, boat_number=n), True)
        shown = {n: m.shown() for n, m in boats.items()}
        t = round(t + 0.1, 6)
    start1 = [t for kind, t in recs[1] if kind == 'start']
    assert start1 and CLAIM_S <= start1[0] < CLAIM_S + 0.3
    start2 = [t for kind, t in recs[2] if kind == 'start']
    assert len(start2) == 1 and start2[0] >= start1[0] + 4.0  # once boat 1 has done a
    assert shown == {1: HOME, 2: HOME}


def test_set_task_does_not_wait_and_a_rally_still_cuts_in():
    rec = []
    m = MissionManager(MissionConfig(plan=('a',), exclusive=('a',)),
                       {'a': factory(3, rec), 'rally': factory(2, rec)})
    on_it = [{'name': 'azure', 'number': 1, 'task': 'a', 'age_s': 0.3}]
    run_peers(m, 0, 3, lambda t: on_it)
    assert m.shown() == 'WAIT:a' and not [k for k, _ in rec if k == 'start']
    m.request(Request('rally', urgent=True), now=3.05)    # a rally while waiting: at once
    trace = run_peers(m, 3.1, 6, lambda t: on_it)
    assert trace[0][1] == 'rally' and trace[-1][1] == 'WAIT:a'   # then waits again
    m.jump('a', now=6.05)                                 # the operator: go now
    run_peers(m, 6.1, 6.1, lambda t: on_it)
    assert m.shown() == 'a' and ('start', 6.1) in rec


def test_another_boat_close_ahead_no_thrust_forward():
    """fleet_s3: leaving a rally both at once, Marine drove into Azure and pushed it 40 s."""
    m = MissionManager(MissionConfig(plan=('a',)), {'a': factory(1000, [])})

    def cmd(peer_xy, heading=0.0, t=0.0, number=2, age=0.3):
        peers = [{'name': 'azure', 'number': 1, 'xy': peer_xy, 'age_s': age}]
        return m.step(RunContext(now=t, boat_xy=(0.0, 0.0), heading=heading, peers=peers,
                                 boat_number=number), True)
    assert cmd((0.0, 10.0)) == (1600, 1500)               # far: as the task says
    assert cmd((0.5, 3.5), t=1.0) == (1500, 1500)         # close ahead: no thrust forward
    assert cmd((0.0, 2.0), t=2.0) == (ASTERN_PWM, 1500)   # nearer still: astern
    assert cmd((0.0, -3.0), t=3.0) == (1600, 1500)        # behind: go on
    assert cmd((3.0, 0.5), t=4.0) == (1600, 1500)         # abeam: go on
    assert cmd((0.0, 3.0), heading=90.0, t=5.0) == (1600, 1500)
    assert cmd((0.0, 3.0), t=6.0, age=9.0) == (1600, 1500)   # not heard lately
    assert cmd((0.0, 3.5), t=10.0) == (1500, 1500)
    assert cmd((0.0, 3.5), t=10.0 + STUCK_S + 1) == (ASTERN_PWM, 1500)   # 2 gives way
    m.blocked = None
    assert cmd((0.0, 3.5), t=30.0, number=1) == (1500, 1500)
    assert cmd((0.0, 3.5), t=30.0 + STUCK_S + 1, number=1) == (1500, 1500)
    assert [k for _, k, _ in m.events].count('peer_ahead') == 3     # once per meeting


def test_a_task_asked_again_is_not_put_aside_twice():
    """fleet_s3: marina, task1, marina asked while waiting; the stack held both twice."""
    rec = []
    m = MissionManager(MissionConfig(plan=('a',)),
                       {'a': factory(50, rec), 'b': factory(50, rec)})
    run(m, 0, 2)
    m.request(Request('b', urgent=True), now=2.5)
    run(m, 3, 4)
    m.request(Request('a', urgent=True), now=4.5)          # a again: a is put aside already
    run(m, 5, 6)
    m.request(Request('b', urgent=True), now=6.5)
    run(m, 7, 7)
    assert m.phase == 'b' and m.upcoming() == ['a']
    assert 'request_merged' in [k for _, k, _ in m.events]


# --------------------------------------------------------------------------- Mission Badges
def test_a_badge_task_from_the_judges_comes_first_and_is_not_done_twice():
    """2026-12-15: after the task now, before the rest of the plan, and out of the plan."""
    rec = []
    tasks = {n: factory(5, rec) for n in ('task1', 'marina', 'task2')}
    m = MissionManager(MissionConfig(plan=('task1', 'marina', 'task2')), tasks)
    run(m, 0, 1)                                           # task1 under way
    assert m.request(Request('task2', source='robocommand'), now=1.5)
    assert m.upcoming() == ['task2', 'marina']
    assert phases(run(m, 2, 20)) == ['task1', 'task2', 'marina', HOME]


def test_a_badge_task_the_boat_is_on_counts_and_is_not_done_again():
    rec = []
    tasks = {n: factory(5, rec) for n in ('task1', 'marina')}
    m = MissionManager(MissionConfig(plan=('task1', 'marina')), tasks)
    run(m, 0, 1)
    assert m.request(Request('task1', source='robocommand'), now=1.5)
    assert 'request_merged' in [k for _, k, _ in m.events]
    assert phases(run(m, 2, 20)) == ['task1', 'marina', HOME]


def test_the_judges_asking_the_waiting_boat_start_it_at_once():
    """Advanced: a badge at the start, Marine to the marina, not waiting for Azure's task1."""
    rec = []
    tasks = {n: factory(2, rec) for n in ('task1', 'marina')}
    m = MissionManager(MissionConfig(plan=('task1', 'marina'), start_after='azure:task1'),
                       tasks)
    run(m, 0, 3)
    assert m.shown() == 'WAIT_PEER'
    assert m.request(Request('marina', source='robocommand'), now=3.5)
    assert phases(run(m, 4, 12)) == ['marina', 'task1', HOME]


def test_crossing_the_boat_with_the_other_on_its_starboard_gives_way():
    """badge_s3: Azure sprinting out of Task 2 across Marine's way to the marina, 1.4 m."""
    m = MissionManager(MissionConfig(plan=('a',)), {'a': factory(1000, [])})

    def cmd(peer_xy, vel, t, speed=1.0):
        peers = [{'name': 'azure', 'number': 1, 'xy': peer_xy, 'age_s': 0.2, 'vel': vel}]
        return m.step(RunContext(now=t, boat_xy=(0.0, 0.0), heading=0.0, speed=speed,
                                 peers=peers, boat_number=2), True)
    # North at 1 m/s; Azure 7 m off, from starboard going west at 1.5 m/s: they would meet
    assert cmd((6.0, 4.0), (-1.5, 0.0), 0.0) == (1500, 1500)
    assert [k for _, k, _ in m.events].count('give_way') == 1
    # The same from port: the other gives way, this one goes on
    assert cmd((-6.0, 4.0), (1.5, 0.0), 1.0) == (1600, 1500)
    # From starboard but passing well ahead, or going away, or far: go on
    assert cmd((6.0, 12.0), (-1.5, 0.0), 2.0) == (1600, 1500)
    assert cmd((6.0, 4.0), (1.5, 0.0), 3.0) == (1600, 1500)
    assert cmd((16.0, 4.0), (-1.5, 0.0), 4.0) == (1600, 1500)
    # A boat standing (its fixes' noise; badge_s5 at home, stop-and-go): not crossing
    assert cmd((6.0, 4.0), (-0.4, 0.2), 5.0) == (1600, 1500)


def test_a_badge_task_this_run_did_is_done_again_from_scratch():
    """badge_s4: Azure's Task 1 for the badge was the EXIT's lap alone (its memory said done)."""
    rec, forgot = [], []

    def make(params):
        task = Steps(3, rec)
        task.forget = lambda memory: forgot.append(dict(memory))
        return task
    tasks = {'task1': make, 'task2': factory(8, rec)}
    m = MissionManager(MissionConfig(plan=('task1', 'task2')), tasks)
    m.memory['task1'] = {'entry_circled': True}
    run(m, 0, 4)                                   # task1 done, task2 on
    assert m.phase == 'task2' and forgot == []     # the first time: nothing to forget
    assert m.request(Request('task1', source='robocommand'), now=4.5)
    trace = run(m, 5, 20)
    assert phases(trace) == ['task2', 'task1', HOME]
    assert len(forgot) == 1
    assert 'task_from_scratch' in [k for _, k, _ in m.events]
    # The same task asked by the GCS operator (not the judges) is not done from scratch
    m2 = MissionManager(MissionConfig(plan=('task1', 'task2')), tasks)
    run(m2, 0, 4)
    m2.request(Request('task1', source='gcs'), now=4.5)
    run(m2, 5, 20)
    assert len(forgot) == 1


def _badge(task, badge='assessment'):
    return Request(task, urgent=True, params={'badge': badge}, source='robocommand')


def test_disruptive_a_badge_puts_the_task_on_aside_at_once():
    """Task 5: an unexpected request answered at once (badge_s4 waited for Task 2 to end)."""
    rec = []
    tasks = {n: factory(6, rec) for n in ('task1', 'task2', 'marina')}
    m = MissionManager(MissionConfig(plan=('task2', 'marina')), tasks)
    run(m, 0, 2)
    assert m.phase == 'task2'
    assert m.request(_badge('task1'), now=2.5)
    assert m.request(_badge('marina'), now=2.6)        # the badge's second task: after it
    trace = run(m, 3, 40)
    assert phases(trace) == ['task1', 'marina', 'task2', HOME]
    assert 'task_suspended' in [k for _, k, _ in m.events]


def test_disruptive_a_badge_task_the_boat_is_on_goes_on_and_the_next_follows():
    rec = []
    tasks = {n: factory(6, rec) for n in ('task1', 'task2', 'marina')}
    m = MissionManager(MissionConfig(plan=('marina', 'task2')), tasks)
    run(m, 0, 2)
    assert m.phase == 'marina'
    assert m.request(_badge('marina'), now=2.5)        # on it: counts, not again
    assert m.request(_badge('task1'), now=2.6)         # not put before the marina
    trace = run(m, 3, 40)
    assert phases(trace) == ['marina', 'task1', 'task2', HOME]
    assert 'task_suspended' not in [k for _, k, _ in m.events]


def test_staggered_the_task_starts_that_long_after_the_other_boat_began_it():
    """Decided 2026-12-17 (Baris): 60 s after the other boat began, not once it has finished."""
    rec = []
    m = MissionManager(MissionConfig(plan=('a',), exclusive=('a',), stagger_s=8.0),
                       {'a': factory(3, rec)})

    def on_it(t):                                  # began a 3 s before this boat came to it
        return [{'name': 'azure', 'number': 1, 'task': 'a', 'task_s': t + 3.0, 'age_s': 0.3}]
    run_peers(m, 0, 30, on_it)
    starts = [t for kind, t in rec if kind == 'start']
    assert len(starts) == 1 and 5.0 <= starts[0] < 5.0 + 1.0   # 8 s after it began a


def test_staggered_start_after_released_once_the_other_boat_has_been_on_it_that_long():
    m = MissionManager(MissionConfig(plan=('a',), start_after='azure:task1', stagger_s=60.0),
                       {'a': factory(3, [])})
    m.heard('marine', 'task1', 90.0, [], now=1.0)        # another boat: nothing
    m.heard('azure', 'task1', 59.0, [], now=1.0)
    assert m.waiting
    m.heard('azure', 'task1', 60.0, [], now=2.0)
    assert not m.waiting
    old = MissionManager(MissionConfig(plan=('a',), start_after='azure:task1'),
                         {'a': factory(3, [])})
    old.heard('azure', 'task1', 600.0, [], now=1.0)      # stagger 0: only once it is done
    assert old.waiting
    old.heard('azure', 'marina', 1.0, ['task1'], now=2.0)
    assert not old.waiting


def test_start_stagger_releases_the_wait_and_opens_the_first_task_alike():
    """2026-12-20 (Baris): Marine 40 s after Azure began Task 1, not held 20 s more at its gate."""
    rec = []
    cfg = MissionConfig(plan=('task1',), start_after='azure:task1', exclusive=('task1',),
                        stagger_s=60.0, start_stagger_s=40.0)
    m = MissionManager(cfg, {'task1': factory(3, rec)})
    m.heard('azure', 'task1', 39.0, [], now=0.0)
    assert m.waiting
    m.heard('azure', 'task1', 40.0, [], now=1.0)
    assert not m.waiting

    def on_it(t):
        return [{'name': 'azure', 'number': 1, 'task': 'task1', 'task_s': 40.0 + t,
                 'age_s': 0.3}]
    run_peers(m, 1, 10, on_it)
    starts = [t for kind, t in rec if kind == 'start']
    assert starts and starts[0] < 4.0                  # the claim only, not 20 s more
