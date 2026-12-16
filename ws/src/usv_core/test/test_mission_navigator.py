"""
The RoboBoat navigator with the 2027 mission manager (step 6b), and the readiness run kept.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_mission_navigator.py -v
"""

from usv_core.mission import competition_factories, HOME, MissionConfig, MissionManager, Request
from usv_core.roboboat_navigator import Perception, RoboBoatNavigator
from usv_core.roboboat_run import DONE, RoboBoatRun, RUNNING

FIX = (27.37, -82.45)


def navigator(plan=('task1', 'marina'), capabilities=()):
    logs = []
    mm = MissionManager(MissionConfig(plan=plan), competition_factories(), capabilities)
    nav = RoboBoatNavigator(mission=mm, log=logs.append, mission_started=True, manual=False)
    return nav, logs


def test_competition_plan_skips_tasks_not_written_and_goes_home():
    nav, logs = navigator()
    assert nav.upcoming() == ['task1', 'marina']
    for k in range(3):
        nav.step(float(k), FIX, 0.0, 270.0, Perception())
    assert nav.task == HOME and nav.upcoming() == []
    assert 'task1: skipped (not written yet)' in logs
    assert nav.status['current_task'] == HOME


def test_requests_reach_the_mission_manager_and_capabilities_count():
    nav, logs = navigator(plan=('task1', 'marina', 'task5'))
    assert not nav.request(Request('task4', urgent=True, source='robocommand'))
    assert any('cannot do water' in line for line in logs)
    marine, _ = navigator(capabilities=('water', 'balls'))
    assert marine.request(Request('task4'))
    assert marine.upcoming()[0] == 'task4'


class Done:
    """A phase that is done at once."""

    def start(self, ctx):
        pass

    def step(self, ctx):
        return DONE, None


def test_readiness_gates_and_mission_tasks_make_reports():
    # Readiness: the entry gates done -> a gate report at the boat's position
    nav = RoboBoatNavigator(log=lambda m: None, mission_started=True, manual=False,
                            phases={'T1_ENTRY': Done()})
    nav.step(0.0, FIX, 0.0, 270.0, Perception())
    nav.step(0.1, FIX, 0.0, 270.0, Perception())
    reports = nav.take_reports()
    assert reports[0] == {'type': 'gate', 'lat': FIX[0], 'lon': FIX[1],
                          'fields': {'gate': 'entry'}, 'id': 1, 'task': 'T1_ENTRY'}
    assert nav.take_reports() == []
    # 2027: what a task reports reaches the navigator, numbered on
    mm = MissionManager(MissionConfig(plan=('x',)),
                        dict(competition_factories(), x=lambda p: Reporting()))
    nav = RoboBoatNavigator(mission=mm, log=lambda m: None, mission_started=True,
                            manual=False)
    nav.step(0.0, FIX, 0.0, 270.0, Perception())
    assert [(r['id'], r['task'], r['type']) for r in nav.take_reports()] == [(1, 'x', 'found')]


class Reporting:
    """A task that reports once and runs on."""

    def __init__(self):
        self.sent = False

    def start(self, ctx):
        pass

    def step(self, ctx):
        return RUNNING, None

    def take_reports(self):
        if self.sent:
            return []
        self.sent = True
        return [{'type': 'found'}]


def test_readiness_run_is_the_frozen_one_and_takes_no_requests():
    nav = RoboBoatNavigator(log=lambda m: None)
    assert isinstance(nav.run, RoboBoatRun)
    assert not nav.request(Request('rally')) and nav.upcoming() == []


def test_the_other_boats_velocity_from_its_fixes():
    """badge_s3: planned round where the other boat was, not where it was going."""
    from usv_core.world_map import latlon
    nav = RoboBoatNavigator(log=lambda m: None, mission_started=True, manual=False)
    lat0, lon0 = 27.37, -82.45
    for k in range(40):                                  # 12 Hz, east at 1.2 m/s
        t = k / 12.0
        lat, lon = latlon(1.2 * t, 0.0, lat0, lon0)
        nav.hear_peer({'name': 'azure', 'number': 1, 'lat': lat, 'lon': lon, 'task': 'task2',
                       'heard': t, 'found': {}})
    ve, vn = nav.peers[1]['vel']
    assert abs(ve - 1.2) < 0.1 and abs(vn) < 0.05
    assert nav.peers[1]['lat'] == lat                    # where it is: the last fix
    lat, lon = latlon(30.0, 0.0, lat0, lon0)             # heard again after a gap
    nav.hear_peer({'name': 'azure', 'number': 1, 'lat': lat, 'lon': lon, 'task': 'task2',
                   'heard': 20.0, 'found': {}})
    assert nav.peers[1]['vel'] == (0.0, 0.0)
