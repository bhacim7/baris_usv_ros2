"""
The operator's task list (usv_core.task_list): its text, and what the boat makes of it.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_task_list.py -v
"""

import math

import pytest
from usv_core import task_list
from usv_core.mission import (competition_factories, HOME, MissionConfig, MissionManager, Request,
                              WAIT_START)
from usv_core.mission_tasks import APPROACH_M, factories
from usv_core.nav_config import NavConfig
from usv_core.roboboat_navigator import Perception, RoboBoatNavigator
from usv_core.roboboat_run import DONE, RunContext, RUNNING
from usv_core.task_list import Item

FIX = (27.3751264, -82.4526767)
ORIGIN = (27.3751, -82.4527)


class Task:
    """Runs until told to finish."""

    finish = True

    def __init__(self, params=None):
        self.params = params

    def start(self, ctx):
        pass

    def step(self, ctx):
        return (DONE if Task.finish else RUNNING), None


def navigator(manual=True, **cfg):
    logs = []
    written, home = factories(NavConfig())
    written.update(task1=Task, task2=Task, marina=Task)
    mission = MissionManager(MissionConfig(plan=('task1', 'marina', 'task2'), **cfg),
                             competition_factories(written), home=home)
    return RoboBoatNavigator(mission=mission, log=logs.append, manual=manual), logs


def test_the_text_there_and_back():
    items = [Item('task2', approach=(10.0, -15.5)), Item('marina', do=False, approach=(30.0, 0.0)),
             Item('task1'), Item('task4', do=False)]
    text = task_list.encode(items)
    assert text == 'plan:task2@10,-15.5>go:marina@30,0>task1'
    assert task_list.parse(text) == items[:3]
    assert task_list.steps(items[:3]) == [
        ('to_task2', {'ahead': 10.0, 'right': -15.5}), ('task2', {}),
        ('to_marina', {'ahead': 30.0, 'right': 0.0}), ('task1', {})]


@pytest.mark.parametrize('text, why', [
    ('task1', 'not a task list'), ('plan:', 'empty'), ('plan:task4', 'no task'),
    ('plan:task1>task1@1,2', 'twice'), ('plan:task1@5', 'ahead,right'),
    ('plan:task1@a,b', 'ahead,right'), ('plan:task1@nan,1', 'ahead,right'),
    ('plan:task1@4000,1', 'away'), ('plan:go:task1', 'neither')])
def test_what_makes_no_sense_is_refused(text, why):
    with pytest.raises(ValueError, match=why):
        task_list.parse(text)


@pytest.mark.parametrize('heading, place', [(0.0, (5.0, 10.0)), (90.0, (10.0, -5.0)),
                                            (180.0, (-5.0, -10.0))])
def test_ahead_and_right_are_the_boats(heading, place):
    assert task_list.point((0.0, 0.0), heading, 10.0, 5.0) == pytest.approx(place)


def test_a_list_takes_the_plans_place_and_stays_for_the_next_run():
    nav, logs = navigator()
    nav.submit({'cmd': 'set_task', 'task_name': 'plan:go:task2@20,5>marina'})
    nav.step(0.0, FIX, 0.0, 0.0, Perception(origin=ORIGIN))
    assert nav.upcoming() == ['to_task2', 'marina'] and nav.task == WAIT_START
    assert 'Task list: to_task2, marina; it starts at AUTO' in logs
    nav.run.jump(WAIT_START)
    assert nav.upcoming() == ['to_task2', 'marina']


def test_not_in_auto_and_not_in_the_readiness_run():
    nav, logs = navigator(manual=False)
    nav.set_task('plan:task2')
    assert nav.upcoming() == ['task1', 'marina', 'task2'] and 'MANUAL first' in logs[-1]
    ready = RoboBoatNavigator(log=logs.append, manual=True)
    ready.set_task('plan:task2')
    assert 'readiness' in logs[-1]
    nav, logs = navigator()
    nav.set_task('plan:task7')
    assert nav.upcoming() == ['task1', 'marina', 'task2'] and 'REFUSED' in logs[-1]


def test_a_list_lets_go_of_an_emergency_stop_as_a_task_does():
    nav, _ = navigator()
    nav.emergency.trip('test')
    nav.relay_on = 0
    nav.set_task('plan:task2')
    assert nav.emergency.active
    nav.relay_on = 1
    nav.set_task('plan:task2')
    assert not nav.emergency.active


def ctx(run, t, xy, heading=0.0):
    return RunContext(now=t, boat_xy=xy, heading=heading, map_origin=ORIGIN)


def test_the_boat_goes_to_the_point_then_does_the_task_then_home():
    nav, _ = navigator()
    nav.run.set_list([Item('task2', approach=(20.0, 5.0)), Item('task1', do=False,
                                                                approach=(0.0, 30.0))])
    run, xy, t, seen = nav.run, [100.0, 50.0], 0.0, []
    for _ in range(4000):
        cmd = run.step(ctx(run, t, tuple(xy)), True)
        if not seen or seen[-1][0] != run.phase:
            seen.append((run.phase, tuple(xy)))
        goal = getattr(run.current[1], 'goal', None)
        if cmd is not None and goal is not None:         # a boat that goes where it is sent
            d = math.dist(xy, goal)
            xy = [xy[k] + 0.1 * (goal[k] - xy[k]) / max(d, 0.1) for k in (0, 1)]
        t += 0.1
        if run.phase == HOME:
            break
    assert [p for p, _ in seen] == ['to_task2', 'task2', 'to_task1', HOME]
    near = APPROACH_M + 0.5                      # the hull's centre, not the antenna, gets there
    assert math.dist(seen[1][1], (105.0, 70.0)) <= near              # from the start ...
    assert math.dist(seen[3][1], (130.0, 50.0)) <= near              # ... not from task2
    assert run.finished() == ['task2']                               # a point is no task


def test_a_task_asked_by_the_judges_takes_its_point_out_too():
    nav, _ = navigator()
    run = nav.run
    run.set_list([Item('task1', approach=(20.0, 0.0)), Item('marina', approach=(50.0, 0.0))])
    run.step(ctx(run, 0.0, (0.0, 0.0)), True)
    run.step(ctx(run, 0.1, (0.0, 0.0)), True)
    assert run.phase == 'to_task1'
    run.request(Request('marina', urgent=True, source='robocommand'), 0.2)
    assert run.phase == 'marina' and run.upcoming() == ['to_task1', 'task1']
    run.request(Request('task1', urgent=True, source='robocommand'), 0.3)
    assert 'to_task1' not in run.upcoming()


def test_waiting_for_the_other_boat_only_for_a_task_in_the_list():
    nav, _ = navigator(start_after='azure:task1')
    nav.run.set_list([Item('task2')])
    assert nav.run.waiting == ''
    nav, _ = navigator(start_after='azure:task1')
    nav.run.set_list([Item('task1'), Item('task2')])
    assert nav.run.waiting == 'azure:task1'
