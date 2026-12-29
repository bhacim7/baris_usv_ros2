"""
The generated world (scripts/make_course_world.py): one boat model per boat (step 6e).

Run: cd /ws/src/usv_sim && python3 -m pytest test/test_world.py -v
"""

import importlib.util
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location(
    'make_course_world', os.path.join(HERE, '..', 'scripts', 'make_course_world.py'))
mcw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mcw)


def topics(model):
    return sorted({e.text for e in model.iter()
                   if e.tag in ('topic', 'odom_topic') and e.text and 'usv' in e.text})


def test_each_boat_has_its_own_name_and_topics():
    a = mcw.boat_model('azure', 1.0, 2.0, 0.5)
    m = mcw.boat_model('marine', 1.0, 8.0, 0.5)
    assert (a.get('name'), m.get('name')) == ('usv_azure', 'usv_marine')
    assert all(t.startswith('/usv_azure/') for t in topics(a)) and topics(a)
    assert all(t.startswith('/usv_marine/') for t in topics(m))
    assert {e.text for e in m.iter('namespace')} == {'usv_marine'}
    # One hull mesh for all
    assert {e.text for e in m.iter('uri')} == {'file://usv_boat/meshes/hull.obj'}
    assert a.find('pose').text == '1.000 2.000 0 0 0 0.5000'
    # Marine is black, Azure keeps the model's grey (to tell them apart in Gazebo)
    hull = {v.get('name'): v.find('material/diffuse').text for v in m.iter('visual')}
    assert hull['left_hull_visual'].startswith('0.05')
    assert {v.find('material/diffuse').text for v in a.iter('visual')
            if v.get('name') == 'left_hull_visual'} == {'0.62 0.64 0.67 1'}


def test_world_for_two_boats(tmp_path):
    out = tmp_path / 'w.sdf'
    course = os.path.join(HERE, '..', 'courses', 'roboboat_2027.yaml')
    argv = sys.argv
    sys.argv = ['make_course_world.py', course, str(out), 'azure,marine']
    try:
        mcw.main()
    finally:
        sys.argv = argv
    world = ET.parse(out).getroot().find('world')
    boats = [m for m in world.findall('model') if m.get('name', '').startswith('usv_')]
    assert [b.get('name') for b in boats] == ['usv_azure', 'usv_marine']
    xa, ya = map(float, boats[0].find('pose').text.split()[:2])
    xm, ym = map(float, boats[1].find('pose').text.split()[:2])
    # Heading 312 deg at the competition start: Marine 6 m to the right, i.e. at 42 deg
    right = math.radians(312.0 + 90.0)
    assert abs(xm - xa - mcw.SPACING_M * math.sin(right)) < 0.01
    assert abs(ym - ya - mcw.SPACING_M * math.cos(right)) < 0.01
    assert all(i.findtext('name') != 'usv_boat' for i in world.findall('include'))


def test_the_lidar_only_when_asked_for(tmp_path):
    out = tmp_path / 'w.sdf'
    course = os.path.join(HERE, '..', 'courses', 'roboboat_2027.yaml')
    argv = sys.argv
    sys.argv = ['make_course_world.py', course, str(out), 'azure,marine', '--lidar', 'azure']
    try:
        mcw.main()
    finally:
        sys.argv = argv
    world = ET.parse(out).getroot().find('world')
    lidars = {m.get('name'): [s for s in m.iter('sensor') if s.get('type') == 'gpu_lidar']
              for m in world.findall('model') if m.get('name', '').startswith('usv_')}
    assert len(lidars['usv_azure']) == 1 and not lidars['usv_marine']
    sensor = lidars['usv_azure'][0]
    assert sensor.findtext('topic') == '/usv_azure/lidar'
    assert sensor.findtext('lidar/scan/vertical/samples') == '48'
    x, _, z, _, pitch, _ = (float(v) for v in sensor.findtext('pose').split())
    assert (x, z) == (-0.1, 0.8) and pitch == pytest.approx(math.radians(5.0), abs=1e-4)
