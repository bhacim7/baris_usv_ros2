"""
The simulated ZED video and its light (video:=true, sun:=): timing, world, water shader.

Run: cd /ws/src/usv_sim && python3 -m pytest test/test_video.py -v
"""

import importlib.util
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from usv_sim import sky, sun
from usv_sim.video import FrameClock, free_path

HERE = os.path.dirname(os.path.abspath(__file__))
COURSE = os.path.join(HERE, '..', 'courses', 'roboboat_2027.yaml')
spec = importlib.util.spec_from_file_location(
    'make_course_world', os.path.join(HERE, '..', 'scripts', 'make_course_world.py'))
mcw = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mcw)
# The lines of VRX's shader that change
LINES = (sun.BLOCK_LINE, sun.NORMAL_LINE, sun.REFLECT_LINE, sun.ENV_LINE, sun.RATIO_LINE,
         sun.WATER_LINE, sun.OUT_LINE)
SHADER = 'void main()\n{\n  ' + '\n  '.join(LINES) + '\n}\n'
VERTEX = f'{sun.BLOCK_LINE}\n{sun.COORD_LINE}\n'


def generate(monkeypatch, tmp_path, *options):
    """Generate the world for both boats with a stand-in for VRX's water model."""
    programs = tmp_path / 'vrx' / 'coast_waves' / 'materials' / 'programs'
    programs.mkdir(parents=True)
    (programs / 'GerstnerWaves_fs_330.glsl').write_text(SHADER)
    (programs / 'GerstnerWaves_vs_330.glsl').write_text(VERTEX)
    (programs.parent / 'textures').mkdir()
    # Small pictures: the tests look at what is written, not at how it looks
    monkeypatch.setattr(sky.picture, '__defaults__', (64, 16))
    monkeypatch.setattr(sky.cube_dds, '__defaults__', (8,))
    monkeypatch.setenv('GZ_SIM_RESOURCE_PATH', f'/nowhere:{tmp_path / "vrx"}')
    monkeypatch.setattr(mcw, 'WATER_DIR', str(tmp_path / 'water'))
    out = tmp_path / 'w.sdf'
    monkeypatch.setattr(sys, 'argv', ['make_course_world.py', COURSE, str(out),
                                      'azure,marine', *options])
    mcw.main()
    return ET.parse(out).getroot().find('world')


def test_every_frame_once_at_the_camera_rate():
    clock = FrameClock(30)
    assert [clock.copies(5.0 + k / 30.0) for k in range(100)] == [1] * 100


def test_a_gap_is_filled_and_extra_frames_are_left_out():
    clock = FrameClock(10)
    assert clock.copies(0.0) == 1
    assert clock.copies(0.5) == 5         # four frames never came
    assert clock.copies(0.52) == 0        # too early
    assert clock.copies(60.0) and clock.written == 601      # as long as the run: 60 s


def test_camera_rate_off_the_physics_step_keeps_the_length():
    # 30 Hz on a 4 ms step: the frames come 32 or 36 ms apart
    clock = FrameClock(30)
    for k in range(3001):
        clock.copies(math.ceil(k / 30.0 / 0.004) * 0.004)
    assert abs(clock.written - 3001) <= 1


def test_a_video_is_never_overwritten(tmp_path):
    assert free_path(str(tmp_path), 'run') == str(tmp_path / 'run.mp4')
    (tmp_path / 'run.mp4').touch()
    (tmp_path / 'run_2.mp4').touch()
    assert free_path(str(tmp_path), 'run') == str(tmp_path / 'run_3.mp4')


def test_the_world_has_no_camera_and_vrx_light_by_default(monkeypatch, tmp_path):
    world = generate(monkeypatch, tmp_path)
    assert not [s for s in world.iter('sensor') if s.get('type') == 'camera']
    assert 'coast_waves' in {i.findtext('uri') for i in world.findall('include')}
    assert not (tmp_path / 'water').exists()


def test_camera_is_the_one_fake_perception_works_with(monkeypatch, tmp_path):
    world = generate(monkeypatch, tmp_path, '--video-fps', '15')
    cameras = [s for s in world.iter('sensor') if s.get('type') == 'camera']
    assert [c.findtext('topic') for c in cameras] == ['/usv_azure/zed/image',
                                                      '/usv_marine/zed/image']
    c = cameras[0]
    assert c.findtext('pose') == '0.29 0.06 0.25 0 0 0'
    assert c.findtext('update_rate') == '15'
    assert (c.findtext('camera/image/width'), c.findtext('camera/image/height')) == \
        ('1280', '720')
    assert abs(float(c.findtext('camera/horizontal_fov')) - math.radians(110.0)) < 1e-4


def test_a_boat_is_hidden_from_its_own_camera_only(monkeypatch, tmp_path):
    world = generate(monkeypatch, tmp_path, '--video-fps', '30')
    boats = [m for m in world.findall('model') if m.get('name', '').startswith('usv_')]
    flags = [{int(v.findtext('visibility_flags')) for v in b.iter('visual')} for b in boats]
    masks = [int(b.find('.//camera/visibility_mask').text) for b in boats]
    for mine, other in ((0, 1), (1, 0)):
        assert all(f & masks[mine] == 0 for f in flags[mine])
        assert all(f & masks[mine] for f in flags[other])
        assert 8 & masks[mine]                # VRX's water


def test_task1_buoys_are_numbered_and_every_mesh_is_there(monkeypatch, tmp_path):
    world = generate(monkeypatch, tmp_path)
    uris = [u.text for m in world.findall('model') for u in m.iter('uri')
            if u.text.startswith('file://robobuoy/')]
    numbers = sorted(u for u in uris if '/number_' in u)
    assert numbers == [f'file://robobuoy/meshes/number_{k}.obj' for k in range(10)]
    models = os.path.join(HERE, '..', 'models')
    assert all(os.path.isfile(os.path.join(models, u[len('file://'):])) for u in uris)


def test_mixed_buoy_bases(monkeypatch, tmp_path):
    def slabs(*options):
        world = generate(monkeypatch, tmp_path / (options or ('none',))[-1], *options)
        return {v.findtext('material/diffuse') for v in world.iter('visual')
                if v.get('name') == 'slab'}
    assert len(slabs()) == 1
    assert len(slabs('--buoy-base', 'mixed')) == len(mcw.BASES)


def test_where_the_sun_stands():
    e, n, u = sun.direction(27.37, 12.0)
    assert abs(e) < 1e-9 and n < 0        # noon: south, 90 - 27.4 - 11.2 deg up
    assert abs(math.degrees(math.asin(u)) - 51.4) < 0.1
    e, n, u = sun.direction(27.37, sun.LOOKS['morning'].hour)
    assert e > 0 and 15 < math.degrees(math.asin(u)) < 25
    e, n, u = sun.direction(27.37, sun.LOOKS['evening'].hour)
    assert e < 0 and 10 < math.degrees(math.asin(u)) < 20
    assert abs(math.hypot(e, n, u) - 1.0) < 1e-9


@pytest.mark.parametrize('weather', sorted(sky.SKIES))
@pytest.mark.parametrize('name', sorted(sun.LOOKS))
def test_lit_world(monkeypatch, tmp_path, name, weather):
    world = generate(monkeypatch, tmp_path, '--sun', name, '--sky', weather)
    sunny = weather in ('clear', 'cloudy')
    light = next(li for li in world.findall('light') if li.get('name') == 'sun')
    assert float(light.findtext('direction').split()[2]) < 0        # shines down
    assert light.findtext('cast_shadows') == str(sunny).lower()
    assert world.find('scene/sky') is None
    dome = next(m for m in world.findall('model') if m.get('name') == 'sky_dome')
    assert os.path.isfile(dome.find('.//emissive_map').text)
    assert (tmp_path / 'water' / 'sky_dome' / 'dome.obj').is_file()
    uris = {i.findtext('uri') for i in world.findall('include')}
    assert mcw.WATER_NAME in uris and 'coast_waves' not in uris
    water = tmp_path / 'water' / mcw.WATER_NAME / 'materials'
    text = (water / 'programs' / 'GerstnerWaves_fs_330.glsl').read_text()
    assert ('toSun' in text) == (weather != 'storm')
    assert text.count('vec4(color.xyz, 1.0)') == text.count(sun.NORMAL_LINE) == 1
    assert text.count('texture(bumpMap') == len(sun.RIPPLES)
    assert (water / 'textures' / 'skybox_lowres.dds').stat().st_size == 128 + 6 * 8 * 8 * 4


def test_weather_alone_goes_with_noon(monkeypatch, tmp_path):
    world = generate(monkeypatch, tmp_path, '--sky', 'storm')
    assert 'noon_storm.png' in world.find('.//emissive_map').text


def test_the_sky_is_bright_at_the_sun_and_dark_in_a_storm():
    towards, light = sun.direction(27.4, 8.0), sun.LOOKS['morning'].light
    d = np.array([towards, (-towards[0], -towards[1], towards[2])])
    at_sun, opposite = sky.colour(d, sky.SKIES['clear'], towards, light).sum(axis=1)
    assert at_sun > 2.9 > opposite
    mean = {k: sky.picture(v, towards, light, 64, 16).mean() for k, v in sky.SKIES.items()}
    assert mean['storm'] < 0.7 * mean['overcast'] and mean['storm'] < mean['clear']


def test_the_picture_is_where_the_dome_shows_it():
    # The dome's texture runs with the azimuth from east, its top row at the zenith
    towards, light = (0.0, 0.94, 0.342), (1.0, 1.0, 1.0)        # north, 20 deg up
    image = sky.picture(sky.SKIES['clear'], towards, light, 360, 93).astype(int).sum(axis=2)
    row, column = np.unravel_index(image.argmax(), image.shape)
    assert abs(column - 90) <= 2 and abs(row - 70) <= 2


def test_a_changed_vrx_shader_is_an_error():
    with pytest.raises(ValueError, match='water shader has changed'):
        sun.water_shader('void main() {}', (1.0, 1.0, 1.0), (0.0, 0.0, 1.0))
