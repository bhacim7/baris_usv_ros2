"""
The operator's task list for a RoboBoat 2027 run (2026-12-31, Baris).

Picked and put in order on the GCS (its TASK button), sent while the boat is in MANUAL, run when
it is put in AUTO.

Every task has two parts, each of them wanted or not:

  approach  first go to a point near the task: metres ahead and to the right of the boat as it
            stands when the run starts (AUTO), seen from the shore, as the hints are. A task
            looks for its buoys round the place where it begins
  do        the task itself

On the wire it is a set_task (the boat's link and services stay as they are):

  plan:task1@10,-15>go:task2@30,5>marina
       task1 after its point (10 m ahead, 15 m to the left), only the point near task2, the
       marina from wherever the boat is then

The boat's steps are the mission manager's tasks: 'to_task1' (usv_core.mission_tasks.Approach)
and 'task1'; the GCS sees them as the tasks still to come (telemetry kq) and so knows that the
list has arrived. ROS-free, shared by the boat and the GCS, unit tested (test/test_task_list.py).
"""

from dataclasses import dataclass
import math

PREFIX = 'plan:'              # a set_task that is a list
TO = 'to_'                    # the step that goes to a task's point
FAR_M = 300.0                 # a point further off is a slip of the finger
# In the Primer's numbers; the last: why it cannot be picked, '' = it can
TASKS = (('task1', 'Task 1: Safe Passage', ''), ('task2', 'Task 2: Sprint', ''),
         ('marina', 'Task 3: Marina', ''),
         ('task4', 'Task 4: Delivery Run', 'not written yet'),
         ('task5', 'Task 5: Dynamic Response', 'comes from the judges during the run'))
WRITTEN = tuple(name for name, _, why_not in TASKS if not why_not)


@dataclass(frozen=True)
class Item:
    task: str
    do: bool = True
    approach: tuple = None    # (ahead m, right m) or None


def _metres(value):
    return f'{float(value):.1f}'.rstrip('0').rstrip('.')


def encode(items):
    """Return the set_task name of a list; items with neither part are left out."""
    parts = []
    for item in items:
        if not item.do and item.approach is None:
            continue
        text = item.task if item.do else 'go:' + item.task
        if item.approach is not None:
            text += '@' + ','.join(_metres(v) for v in item.approach)
        parts.append(text)
    return PREFIX + '>'.join(parts)


def parse(text):
    """Return the Items of a set_task name made by encode(); ValueError says what is wrong."""
    if not text.startswith(PREFIX):
        raise ValueError('not a task list')
    out = []
    for part in text[len(PREFIX):].split('>'):
        name, at, place = part.strip().partition('@')
        do = not name.startswith('go:')
        name = name if do else name[len('go:'):]
        if name not in WRITTEN:
            raise ValueError(f'no task {name!r}' if name else 'the list is empty')
        if any(item.task == name for item in out):
            raise ValueError(f'{name} is in the list twice')
        approach = None
        if at:
            try:
                approach = tuple(float(v) for v in place.split(','))
            except ValueError:
                approach = ()
            if len(approach) != 2 or not all(math.isfinite(v) for v in approach):
                raise ValueError(f'{name}: the point is ahead,right in metres, not {place!r}')
            if math.hypot(*approach) > FAR_M:
                raise ValueError(f'{name}: a point {math.hypot(*approach):.0f} m away')
        elif not do:
            raise ValueError(f'{name}: neither the task nor a point')
        out.append(Item(name, do, approach))
    return out


def steps(items):
    """Return [(the mission manager's task, its parameters)] of a list."""
    out = []
    for item in items:
        if item.approach is not None:
            out.append((TO + item.task, {'ahead': item.approach[0], 'right': item.approach[1]}))
        if item.do:
            out.append((item.task, {}))
    return out


def point(start_xy, start_heading, ahead, right):
    """Return the map place (east, north) that far ahead and to the right of the start."""
    h = math.radians(start_heading)
    return (start_xy[0] + ahead * math.sin(h) + right * math.cos(h),
            start_xy[1] + ahead * math.cos(h) - right * math.sin(h))
