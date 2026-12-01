"""
usv_core.safe_passage: the Task 1 (2027) field from the world map.

Run: cd /ws/src/usv_core && python3 -m pytest test/test_safe_passage.py -v
"""

from usv_core import safe_passage


def beacon(lid, east, north, color, sightings=50, last_seen=100.0, confirmed=True):
    return {'id': lid, 'kind': 'beacon', 'color': color, 'east': east, 'north': north,
            'sightings': sightings, 'last_seen': last_seen, 'confirmed': confirmed}


def test_lights_become_roles():
    lms = [beacon(1, 0, 0, 'blue_flashing'), beacon(2, 30, 0, 'blue_steady'),
           beacon(3, 10, 2, 'green'), beacon(4, 10, -2, 'red'), beacon(5, 15, 8, 'off'),
           beacon(6, 20, 3, ''), beacon(7, 25, 3, 'blue'),
           beacon(8, 12, 0, 'red', confirmed=False),
           dict(beacon(9, 5, 5, 'red'), kind='indicator')]
    v = safe_passage.view(lms)
    assert v.entry.landmark_id == 1 and v.way_out.landmark_id == 2
    assert [b.landmark_id for b in v.of('red')] == [4]
    assert [b.landmark_id for b in v.of('green')] == [3]
    assert [b.landmark_id for b in v.of('off')] == [5]
    assert [b.landmark_id for b in v.of('unknown')] == [6]
    assert [b.landmark_id for b in v.of('blue')] == [7]
    assert len(v.buoys) == 7


def test_nothing_mapped_yet():
    v = safe_passage.view([])
    assert v.entry is None and v.way_out is None and v.buoys == []


def test_two_entries_the_hint_decides():
    lms = [beacon(1, 0, 0, 'blue_flashing', sightings=10),
           beacon(2, 20, 0, 'blue_flashing', sightings=90)]
    assert safe_passage.view(lms).entry.landmark_id == 2
    v = safe_passage.view(lms, hint=(2.0, 1.0))
    assert v.entry.landmark_id == 1
    assert [b.landmark_id for b in v.of('unknown')] == [2]


def test_the_exit_that_moved_is_the_one_seen_last():
    lms = [beacon(1, 30, 0, 'blue_steady', sightings=200, last_seen=50.0),
           beacon(2, 28, 9, 'blue_steady', sightings=60, last_seen=90.0)]
    v = safe_passage.view(lms)
    assert v.way_out.landmark_id == 2 and v.of('unknown')[0].landmark_id == 1
    lms[0]['last_seen'] = 89.5                  # both in view: the one seen most
    assert safe_passage.view(lms).way_out.landmark_id == 1
