"""Tests for the boat's node list shared by the launch files (needs ROS's launch_ros)."""

import os

import pytest

pytest.importorskip('launch_ros')

from usv_nodes import boat_nodes  # noqa: E402
import yaml  # noqa: E402

COURSES = os.path.join(os.path.dirname(__file__), '..', '..', 'usv_sim', 'courses')


def course(name='roboboat_2027'):
    with open(os.path.join(COURSES, name + '.yaml')) as f:
        return yaml.safe_load(f)


def test_the_default_mission_and_a_chosen_one():
    out = boat_nodes.navigator_overrides(boat_nodes.choose_mission(course()))
    assert out['roboboat.mission'] == 'roboboat_2027' and out['competition'] == 'roboboat'
    assert out['roboboat.plan'] == ['task1', 'marina', 'task2']
    ready = boat_nodes.choose_mission(course(), 'readiness')
    assert boat_nodes.navigator_overrides(ready)['roboboat.gates_back'] is False
    assert boat_nodes.mapper_overrides(ready) == {'drift_tau_s': 0.0}
    assert boat_nodes.mapper_overrides(ready, 'true') == {'drift_tau_s': 1.0}
    with pytest.raises(ValueError, match='mission final'):
        boat_nodes.choose_mission(course(), 'final')


def test_a_course_with_one_mission_has_its_waypoints():
    golcuk = course('golcuk_2026_10_14')
    out = boat_nodes.navigator_overrides(boat_nodes.choose_mission(golcuk))
    assert out['competition'] == 'teknofest'
    assert [k for k in out if k.startswith('waypoints.')] and 'waypoints' not in out


def test_an_unknown_boat_says_which_there_are():
    assert boat_nodes.load_profile('azure').number == 1
    with pytest.raises(RuntimeError, match='azure, marine'):
        boat_nodes.load_profile('blue')


def test_the_model_classes_are_ours_and_as_many_as_the_model_has():
    perception = pytest.importorskip('usv_nodes.perception')
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'perception.yaml')
    with open(path) as f:
        names = yaml.safe_load(f)['/**']['ros__parameters']['class_names']
    perception.check_classes(names, (1, 28, 19320))
    with pytest.raises(RuntimeError, match='27 classes'):
        perception.check_classes(names, (1, 31, 19320))
    with pytest.raises(RuntimeError, match='bouy_red'):
        perception.check_classes(['bouy_red'], (1, 5, 19320))


def test_the_simulations_hints_do_not_go_to_the_water():
    out = boat_nodes.navigator_overrides(boat_nodes.choose_mission(course()))
    assert out['roboboat.marina.hint'] == '34,-75'
    boat_nodes.set_hints(out, {'task1': ' 12, -3.5', 'marina': '', 'task2': ''})
    assert out['roboboat.safe_passage.entry_hint'] == '12,-3.5'
    assert out['roboboat.marina.hint'] == out['roboboat.sprint.hint'] == ''
    with pytest.raises(ValueError, match='hint_marina:=5'):
        boat_nodes.set_hints(out, {'marina': '5'})


def test_the_radio_is_the_adapter_that_is_not_the_cube():
    cube = '/dev/serial/by-id/usb-Hex_ProfiCNC_CubeOrange_1-if00'
    ftdi = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A1-if00-port0'
    assert boat_nodes.find_rfd([cube, ftdi]) == ftdi
    assert boat_nodes.find_rfd([cube]) == ''
    with pytest.raises(RuntimeError, match='rfd:='):
        boat_nodes.find_rfd([ftdi, ftdi + 'b', cube])


def test_the_fleet_is_every_profile():
    assert [p.name for p in boat_nodes.fleet()] == ['azure', 'marine']
