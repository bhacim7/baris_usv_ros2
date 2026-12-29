#!/usr/bin/env python3
"""
Generate a Gazebo world for a course file (courses/*.yaml).

The course file is the single source of truth: this script builds the world from it, and
fake_perception reads the same file for the buoy positions. Base: worlds/nbpark.sdf (VRX
physics, sensors, water, waves and our boat), with these changes:

  * the Nathan Benderson Park land model is kept only for courses at that venue
    (`venue: nbpark`); elsewhere (e.g. Golcuk) open water only
  * the VRX wind plugin is left out (it only acts on the WAM-V)
  * spherical_coordinates: the course origin, so /usv/fix reads the course's lat/lon
  * NO magnetic field: with spherical coordinates gz-sim ignores <magnetic_field> and
    uses a coarse built-in table; fake_perception computes the ZED 2i magnetometer from
    the course's magnetic_field instead (see usv_sim/zed.py)
  * the boat starts at the course's start pose
  * one static model per buoy, shaped from the course's buoy_types (sphere, pear,
    cylinder, pole, indicator, robobuoy); one per vessel and dock (RoboBoat), geometry
    from usv_sim/course.py, which fake_perception also uses
  * a RoboBuoy (RoboBoat 2027) is drawn with its light as it starts: Gazebo does not show
    later changes or the flashing (what the camera sees does: fake_perception); Task 1's
    are numbered, as at RobotX 2026

Gazebo's world frame is ENU here: x east, y north, z up.

One model per boat (RoboBoat 2027: Azure and Marine), named usv_<boat> (usv_azure, ...),
copied from models/usv_boat/model.sdf with its Gazebo topics under /usv_<boat>/ instead of
/usv_boat/ (sim.launch.py's bridge follows); the first boat on the course's start, the
others SPACING_M to its right, one after the other.

Usage (inside the container):
    python3 /ws/src/usv_sim/scripts/make_course_world.py COURSE.yaml OUTPUT.sdf [BOATS]
        [--video-fps 30] [--sun morning] [--sky cloudy]
        [--buoy-base mixed] [--lidar azure] [--lidar-mount 0.8,5]
BOATS: comma separated names, default azure.
--video-fps: a real camera at the ZED's left lens on every boat (topic /usv_<boat>/zed/image),
    for sim.launch.py video:=true. Mount and size from config/fake_perception.yaml.
--lidar: these boats carry a RoboSense Fairy 48 (a trial: usv_sim/lidar_objects.py);
    --lidar-mount: its height above the water (m) and how far its nose is down (deg).
--buoy-base: the colour of the foam under the RoboBuoys; mixed = one after the other.
--sun, --sky: the light (usv_sim/sun.py) and the weather (usv_sim/sky.py); one alone goes
    with noon / clear. The water and sky models are written to WATER_DIR, which must be on
    GZ_SIM_RESOURCE_PATH. Without both: VRX's own.
"""

import argparse
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

# usv_sim.geo from the source tree, so the script also runs before a build
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from usv_sim import course as course_mod  # noqa: E402
from usv_sim import lidar_objects  # noqa: E402
from usv_sim import robobuoy as rb  # noqa: E402
from usv_sim import sky as sky_mod  # noqa: E402
from usv_sim import sun as sun_mod  # noqa: E402
from usv_sim.geo import enu as geo_enu  # noqa: E402
import yaml  # noqa: E402

BASE_WORLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds',
                          'nbpark.sdf')
COLOURS = {   # ambient/diffuse RGB
    'orange_flag': (1.0, 0.42, 0.0),
    'yellow_flag': (1.0, 0.82, 0.0),
    'red_target': (0.75, 0.02, 0.02),
    'green_target': (0.0, 0.55, 0.12),
    'black_target': (0.04, 0.04, 0.04),
}
FLAG_RGB = (0.85, 0.1, 0.05)
BOAT_MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models',
                          'usv_boat', 'model.sdf')
PERCEPTION_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config',
                                 'fake_perception.yaml')
IMAGE_NOISE = 0.006         # ASSUMED: sensor noise, share of full scale
WATER_DIR = '/tmp/usv_sim_models'
WATER_NAME = 'coast_waves_sun'
SPACING_M = 6.0             # boats side by side at the start (beam 0.78 m)
# Hull and hatch colour per boat, to tell them apart in Gazebo (Baris, 2026-11-12: Marine
# black); a boat not listed keeps the model's grey. Looks only: the camera does not see boats.
HULL_RGB = {'marine': (0.05, 0.05, 0.06)}
HULL_VISUALS = ('left_hull_visual', 'right_hull_visual', 'left_front_lid', 'right_front_lid',
                'left_rear_lid', 'right_rear_lid')
LIGHT_RGB = {'red': (1.0, 0.02, 0.05), 'green': (0.03, 0.9, 0.08), 'blue': (0.10, 0.18, 1.0),
             'off': (0.75, 0.76, 0.78)}         # unlit strip: pale, as in the RobotX photos
BASES = {'turquoise': (0.30, 0.62, 0.62),   # under the buoys built for RobotX 2026
         'purple': (0.45, 0.20, 0.62),      # the build guide's drawing
         'blue': (0.05, 0.20, 0.70), 'pink': (0.85, 0.20, 0.45), 'yellow': (0.90, 0.70, 0.05)}
SUBMERGED_M = 0.25          # body extends this far below the water line


def enu(lat, lon, origin):
    """Metres east and north of the origin (WGS84, as Gazebo's NavSat)."""
    return geo_enu(lat, lon, origin['lat'], origin['lon'])


def sub(parent, tag, text=None, **attrib):
    e = ET.SubElement(parent, tag, attrib)
    if text is not None:
        e.text = text
    return e


def material(parent, rgb):
    m = sub(parent, 'material')
    sub(m, 'ambient', f'{rgb[0]} {rgb[1]} {rgb[2]} 1')
    sub(m, 'diffuse', f'{rgb[0]} {rgb[1]} {rgb[2]} 1')


def visual(link, name, pose, shape, size, rgb, emissive=None, uri=None):
    v = sub(link, 'visual', name=name)
    sub(v, 'pose', pose)
    g = sub(v, 'geometry')
    if shape == 'box':
        sub(sub(g, 'box'), 'size', ' '.join(f'{s:.4f}' for s in size))
    elif shape == 'cylinder':
        c = sub(g, 'cylinder')
        sub(c, 'radius', f'{size[0]:.4f}')
        sub(c, 'length', f'{size[1]:.4f}')
    else:
        sub(sub(g, 'mesh'), 'uri', uri)
    material(v, rgb)
    if emissive:
        sub(v.find('material'), 'emissive', f'{emissive[0]} {emissive[1]} {emissive[2]} 1')
    return v


def robobuoy_model(name, spec, x, y, base='turquoise'):
    """Build a RoboBuoy (usv_sim/robobuoy.py): slab, panels, marks, beacon, hat."""
    model = ET.Element('model', name=name)
    sub(model, 'static', 'true')
    sub(model, 'pose', f'{x:.3f} {y:.3f} 0 0 0 0')
    link = sub(model, 'link', name='link')
    white, black = course_mod.RGB['white'], course_mod.RGB['black']
    # Half in the water; its top is where the panels stand
    visual(link, 'slab', f'0 0 {rb.PANEL_BOTTOM - rb.SLAB_THICKNESS / 2.0:.4f} 0 0 0', 'box',
           (rb.SLAB_SIDE, rb.SLAB_SIDE, rb.SLAB_THICKNESS), BASES[base])

    def mesh(what, rgb):
        visual(link, what, '0 0 0 0 0 0', 'mesh', None, rgb,
               uri=f'file://robobuoy/meshes/{what}.obj')
    mesh('panels', white)
    symbol, top = spec.get('symbol', 'diamond'), spec.get('top', 'beacon')
    if symbol == 'diamond':
        mesh('diamonds', black)
        if spec.get('number') is not None:
            mesh(f"number_{int(spec['number'])}", white)
    elif symbol == 'digit':
        mesh(f"mark_{int(spec.get('number', 1))}", black)
    elif spec.get('letter'):
        mesh(f"mark_{spec['letter']}", black)
    visual(link, 'flange', f'0 0 {rb.BEACON_BOTTOM - rb.FLANGE / 2.0:.4f} 0 0 0', 'box',
           (0.13, 0.13, rb.FLANGE), white)
    if top == 'beacon':
        color = spec.get('light', 'off')
        lit = color != 'off'
        visual(link, 'pipe', f'0 0 {rb.BEACON_BOTTOM + rb.BEACON_LENGTH / 2.0:.4f} 0 0 0',
               'cylinder', (rb.BEACON_RADIUS, rb.BEACON_LENGTH), white)
        for k in range(rb.LED_TURNS):
            z = rb.BEACON_BOTTOM + rb.BEACON_LENGTH - (k + 0.6) * rb.LED_PITCH
            visual(link, f'led{k}', f'0 0 {z:.4f} 0 0 0', 'cylinder',
                   (rb.BEACON_RADIUS + 0.004, rb.LED_WIDTH), LIGHT_RGB[color],
                   emissive=LIGHT_RGB[color] if lit else None)
        visual(link, 'hat', f'0 0 {rb.TOP - rb.HAT_THICKNESS / 2.0:.4f} 0 0 0', 'cylinder',
               (rb.HAT_RADIUS, rb.HAT_THICKNESS), black)
    elif top == 'indicator':
        h = course_mod.INDICATOR_HEIGHT
        visual(link, 'indicator', f'0 0 {rb.BEACON_BOTTOM + h / 2.0:.4f} 0 0 0', 'cylinder',
               (course_mod.INDICATOR_RADIUS, h), course_mod.RGB[spec['indicator']])
    col = sub(link, 'collision', name='collision')
    sub(col, 'pose', f'0 0 {(rb.TOP - SUBMERGED_M) / 2.0:.3f} 0 0 0')
    sub(sub(sub(col, 'geometry'), 'box'), 'size',
        f'{rb.FLOAT_SIDE:.3f} {rb.FLOAT_SIDE:.3f} {rb.TOP + SUBMERGED_M:.3f}')
    return model


def buoy_model(name, kind, spec, x, y, base='turquoise'):
    """Build a static buoy: body (sphere or cylinder) spec['height'] above the water."""
    if spec['shape'] == 'robobuoy':
        return robobuoy_model(name, spec, x, y, base)
    model = ET.Element('model', name=name)
    sub(model, 'static', 'true')
    sub(model, 'pose', f'{x:.3f} {y:.3f} 0 0 0 0')
    link = sub(model, 'link', name='link')
    r = spec['diameter'] / 2.0
    h = spec['height']
    rgb = COLOURS.get(kind) or course_mod.RGB.get(spec.get('color'), (0.5, 0.5, 0.5))

    body = sub(link, 'visual', name='body')
    if spec['shape'] == 'indicator':
        # RoboBoat color indicator: white float frame, coloured cylinder on top
        base_h = h - course_mod.INDICATOR_HEIGHT
        sub(body, 'pose', f'0 0 {(base_h - 0.10) / 2:.3f} 0 0 0')
        sub(sub(sub(body, 'geometry'), 'box'), 'size',
            f'{2 * r:.3f} {2 * r:.3f} {base_h + 0.10:.3f}')
        material(body, course_mod.RGB['white'])
        body = sub(link, 'visual', name='indicator')
        sub(body, 'pose', f'0 0 {h - course_mod.INDICATOR_HEIGHT / 2:.3f} 0 0 0')
        cyl = sub(sub(body, 'geometry'), 'cylinder')
        sub(cyl, 'radius', f'{course_mod.INDICATOR_RADIUS:.4f}')
        sub(cyl, 'length', f'{course_mod.INDICATOR_HEIGHT:.3f}')
    elif spec['shape'] == 'pole':
        # RoboBoat Task 1 marker (Taylor Made Sur-Mark): tall can, narrower top third
        low = 2.0 * h / 3.0
        sub(body, 'pose', f'0 0 {(low - SUBMERGED_M) / 2:.3f} 0 0 0')
        cyl = sub(sub(body, 'geometry'), 'cylinder')
        sub(cyl, 'radius', f'{r:.3f}')
        sub(cyl, 'length', f'{low + SUBMERGED_M:.3f}')
        material(body, rgb)
        body = sub(link, 'visual', name='top')
        sub(body, 'pose', f'0 0 {(low + h) / 2:.3f} 0 0 0')
        cyl = sub(sub(body, 'geometry'), 'cylinder')
        sub(cyl, 'radius', f'{0.6 * r:.3f}')
        sub(cyl, 'length', f'{h - low:.3f}')
    elif spec['shape'] == 'sphere':
        # Top of the ball at h; the rest under water
        sub(body, 'pose', f'0 0 {h - r:.3f} 0 0 0')
        sub(sub(sub(body, 'geometry'), 'sphere'), 'radius', f'{r:.3f}')
    elif spec['shape'] == 'pear':
        # Ball at the top, narrowing to the water (and below): the TEKNOFEST pear buoy
        sub(body, 'pose', f'0 0 {h - r:.3f} 0 0 0')
        sub(sub(sub(body, 'geometry'), 'sphere'), 'radius', f'{r:.3f}')
        material(body, rgb)
        body = sub(link, 'visual', name='neck')
        neck = h - r + SUBMERGED_M
        sub(body, 'pose', f'0 0 {h - r - neck / 2:.3f} 0 0 0')
        cyl = sub(sub(body, 'geometry'), 'cylinder')
        sub(cyl, 'radius', f'{0.6 * r:.3f}')
        sub(cyl, 'length', f'{neck:.3f}')
    else:
        length = h + SUBMERGED_M
        sub(body, 'pose', f'0 0 {h - length / 2:.3f} 0 0 0')
        cyl = sub(sub(body, 'geometry'), 'cylinder')
        sub(cyl, 'radius', f'{r:.3f}')
        sub(cyl, 'length', f'{length:.3f}')
    material(body, rgb)

    if spec.get('flag'):
        pole_len = 0.8
        pole = sub(link, 'visual', name='pole')
        sub(pole, 'pose', f'0 0 {h + pole_len / 2:.3f} 0 0 0')
        cyl = sub(sub(pole, 'geometry'), 'cylinder')
        sub(cyl, 'radius', '0.012')
        sub(cyl, 'length', f'{pole_len:.3f}')
        material(pole, (0.1, 0.1, 0.1))
        flag = sub(link, 'visual', name='flag')
        sub(flag, 'pose', f'0.16 0 {h + pole_len - 0.12:.3f} 0 0 0')
        sub(sub(sub(flag, 'geometry'), 'box'), 'size', '0.30 0.005 0.20')
        material(flag, FLAG_RGB)

    col = sub(link, 'collision', name='collision')
    length = h + SUBMERGED_M
    sub(col, 'pose', f'0 0 {h - length / 2:.3f} 0 0 0')
    cyl = sub(sub(col, 'geometry'), 'cylinder')
    sub(cyl, 'radius', f'{r:.3f}')
    sub(cyl, 'length', f'{length:.3f}')
    return model


def geometry(parent, part):
    g = sub(parent, 'geometry')
    if part.shape == 'box':
        sub(sub(g, 'box'), 'size', ' '.join(f'{v:.3f}' for v in part.size))
    elif part.shape == 'cylinder':
        cyl = sub(g, 'cylinder')
        sub(cyl, 'radius', f'{part.size[0]:.4f}')
        sub(cyl, 'length', f'{part.size[1]:.3f}')
    else:
        sub(sub(g, 'sphere'), 'radius', f'{part.size[0]:.3f}')


def course_model(m):
    """Build a vessel or dock from usv_sim.course: static, one link, a visual per part."""
    model = ET.Element('model', name=m.name)
    sub(model, 'static', 'true')
    sub(model, 'pose', f'{m.x:.3f} {m.y:.3f} 0 0 0 {m.yaw:.4f}')
    link = sub(model, 'link', name='link')
    for k, part in enumerate(m.parts):
        rpy = part.pose[3:] if len(part.pose) == 6 else (0.0, 0.0, part.pose[3])
        pose = (f'{part.pose[0]:.3f} {part.pose[1]:.3f} {part.pose[2]:.3f} '
                f'{rpy[0]:.4f} {rpy[1]:.4f} {rpy[2]:.4f}')
        vis = sub(link, 'visual', name=f'v{k}')
        sub(vis, 'pose', pose)
        geometry(vis, part)
        material(vis, part.rgb)
        if part.collide:
            col = sub(link, 'collision', name=f'c{k}')
            sub(col, 'pose', pose)
            geometry(col, part)
    return model


def gz_name(boat):
    """Return a boat's Gazebo model name (its topics live under /<name>/)."""
    return f'usv_{boat}'


def boat_model(boat, x, y, yaw):
    """Return a boat's model: usv_boat with its own name and topics, at (x, y, yaw)."""
    with open(BOAT_MODEL) as f:
        text = f.read()
    name = gz_name(boat)
    # Topics only (the hull mesh uri file://usv_boat/... stays: one mesh for all)
    text = re.sub(r'(<(?:topic|odom_topic)>)/usv_boat/', rf'\1/{name}/', text)
    text = text.replace('<namespace>usv_boat</namespace>', f'<namespace>{name}</namespace>')
    model = ET.fromstring(text).find('model')
    model.set('name', name)
    pose = model.find('pose')
    if pose is None:
        pose = ET.Element('pose')
        model.insert(0, pose)
    pose.text = f'{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}'
    rgb = HULL_RGB.get(boat)
    if rgb:
        for vis in model.iter('visual'):
            if vis.get('name') in HULL_VISUALS:
                mat = vis.find('material')
                for tag in ('ambient', 'diffuse'):
                    if mat.find(tag) is not None:
                        mat.find(tag).text = f'{rgb[0]} {rgb[1]} {rgb[2]} 1'
    return model


def add_camera(model, fps, k=0):
    """
    Put a camera at the ZED's left lens: what fake_perception's boxes are worked out for.

    The k-th boat is hidden from its own camera: the real pictures show nothing of the boat
    (run video 2026-10-14, the lake photos), while the bow drawn here would stand in both
    sides of the picture. The other boat and Gazebo's window still see it.
    """
    own = 0x10 << k
    selectable = 0x2        # Gazebo's bit for clicking on it in the window
    for vis in model.iter('visual'):
        sub(vis, 'visibility_flags', str(own | selectable))
    with open(PERCEPTION_CONFIG) as f:
        cfg = yaml.safe_load(f)['/**']['ros__parameters']
    link = next(li for li in model.findall('link') if li.get('name') == 'base_link')
    sensor = sub(link, 'sensor', name='zed_left', type='camera')
    sub(sensor, 'pose', ' '.join(f'{v}' for v in cfg['camera_mount_m']) + ' 0 0 0')
    sub(sensor, 'always_on', '1')
    sub(sensor, 'update_rate', f'{fps:g}')
    sub(sensor, 'topic', f"/{model.get('name')}/zed/image")
    camera = sub(sensor, 'camera')
    sub(camera, 'horizontal_fov', f"{math.radians(cfg['camera_hfov_deg']):.5f}")
    image = sub(camera, 'image')
    sub(image, 'width', str(cfg['image_width']))
    sub(image, 'height', str(cfg['image_height']))
    sub(image, 'format', 'R8G8B8')
    clip = sub(camera, 'clip')
    sub(clip, 'near', '0.1')
    sub(clip, 'far', '5000')
    noise = sub(camera, 'noise')
    sub(noise, 'type', 'gaussian')
    sub(noise, 'mean', '0')
    sub(noise, 'stddev', str(IMAGE_NOISE))
    sub(camera, 'visibility_mask', str(0xFFFFFFFF & ~(own | selectable)))


def add_lidar(model, height, tilt_deg):
    """Put the Fairy 48 on the boat (usv_sim.lidar_objects), topic /usv_<boat>/lidar/points."""
    lo = lidar_objects
    link = next(li for li in model.findall('link') if li.get('name') == 'base_link')
    sensor = sub(link, 'sensor', name='lidar', type='gpu_lidar')
    x, y, _ = lo.MOUNT_M
    sub(sensor, 'pose', f'{x} {y} {height} 0 {math.radians(tilt_deg):.6f} 0')
    sub(sensor, 'always_on', '1')
    sub(sensor, 'update_rate', f'{lo.RATE_HZ}')
    sub(sensor, 'topic', f"/{model.get('name')}/lidar")
    lidar = sub(sensor, 'lidar')
    scan = sub(lidar, 'scan')
    step = 2.0 * math.pi / lo.COLUMNS
    up = math.radians(lo.FOV_UP_DEG)
    for way, samples, low, high in (('horizontal', lo.COLUMNS, -math.pi, math.pi - step),
                                    ('vertical', lo.BEAMS, -up, up)):
        part = sub(scan, way)
        sub(part, 'samples', str(samples))
        sub(part, 'resolution', '1')
        sub(part, 'min_angle', f'{low:.6f}')
        sub(part, 'max_angle', f'{high:.6f}')
    span = sub(lidar, 'range')
    sub(span, 'min', f'{lo.RANGE_M[0]}')
    sub(span, 'max', f'{lo.RANGE_M[1]}')
    sub(span, 'resolution', '0.003')
    noise = sub(lidar, 'noise')
    sub(noise, 'type', 'gaussian')
    sub(noise, 'mean', '0')
    sub(noise, 'stddev', f'{lo.NOISE_M}')


def find_model(name):
    """Return a model's folder on Gazebo's resource path (VRX's models)."""
    for folder in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(':'):
        path = os.path.join(folder, name)
        if folder and os.path.isdir(path):
            return path
    raise RuntimeError(f'model {name} is not on GZ_SIM_RESOURCE_PATH (VRX not sourced?)')


def light_world(world, sun_name, sky_name, lat, bx, by):
    """Light the world by usv_sim.sun and usv_sim.sky: sun, shadows, sky dome and water."""
    look, sky = sun_mod.LOOKS[sun_name], sky_mod.SKIES[sky_name]
    towards = sun_mod.direction(lat, look.hour)
    through = [sky.sun * c for c in look.light]
    sun = next(li for li in world.findall('light') if li.get('name') == 'sun')
    sun.find('cast_shadows').text = str(sky.sun > 0.3).lower()
    sun.find('diffuse').text = '{:.3f} {:.3f} {:.3f} 1'.format(*through)
    sun.find('specular').text = '{0:.2f} {0:.2f} {0:.2f} 1'.format(0.5 * sky.sun)
    sun.find('direction').text = ' '.join(f'{-v:.4f}' for v in towards)
    scene = world.find('scene')
    scene.find('ambient').text = '{} {} {}'.format(*sky.ambient)
    scene.remove(scene.find('sky'))         # Gazebo's own picture; the dome is in front

    # VRX's water with its shaders changed and our sky to mirror; the plugin finds its files
    # in the model's folder
    target = os.path.join(WATER_DIR, WATER_NAME)
    shutil.rmtree(target, ignore_errors=True)
    shutil.copytree(find_model('coast_waves'), target)
    programs = os.path.join(target, 'materials', 'programs')
    for name, change in (
            ('GerstnerWaves_vs_330.glsl', sun_mod.water_vertex_shader),
            ('GerstnerWaves_fs_330.glsl',
             lambda t: sun_mod.water_shader(t, look.light, towards, sky.sun))):
        path = os.path.join(programs, name)
        with open(path) as f:
            text = change(f.read())
        with open(path, 'w') as f:
            f.write(text)
    with open(os.path.join(target, 'materials', 'textures', 'skybox_lowres.dds'), 'wb') as f:
        f.write(sky_mod.cube_dds(sky, towards, look.light))
    for inc in world.findall('include'):
        if inc.findtext('uri') == 'coast_waves':
            inc.find('uri').text = WATER_NAME

    # The sky: a dome round the course that shines by its picture alone. A new picture name
    # for each sky, or Gazebo's window could show an old one
    folder = os.path.join(WATER_DIR, 'sky_dome')
    os.makedirs(folder, exist_ok=True)
    picture = os.path.join(folder, f'{sun_name}_{sky_name}.png')
    with open(picture, 'wb') as f:
        f.write(sky_mod.png(sky_mod.picture(sky, towards, look.light)))
    with open(os.path.join(folder, 'dome.obj'), 'w') as f:
        f.write(sky_mod.dome_obj())
    dome = ET.SubElement(world, 'model', name='sky_dome')
    sub(dome, 'static', 'true')
    sub(dome, 'pose', f'{bx:.1f} {by:.1f} 0 0 0 0')
    vis = sub(sub(dome, 'link', name='link'), 'visual', name='sky')
    sub(vis, 'cast_shadows', 'false')
    sub(vis, 'visibility_flags', '8')       # seen by all, not to be clicked on, as the water
    sub(sub(sub(vis, 'geometry'), 'mesh'), 'uri', 'file://sky_dome/dome.obj')
    m = sub(vis, 'material')
    for tag in ('ambient', 'diffuse', 'specular'):
        sub(m, tag, '0 0 0 1')
    sub(m, 'emissive', '1 1 1 1')
    metal = sub(sub(m, 'pbr'), 'metal')
    sub(metal, 'emissive_map', picture)
    sub(metal, 'metalness', '0')
    sub(metal, 'roughness', '1')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('course')
    ap.add_argument('output')
    ap.add_argument('boats', nargs='?', default='azure')
    ap.add_argument('--video-fps', type=float, default=0.0)
    ap.add_argument('--lidar', default='', help='boats with a 3D lidar, e.g. azure')
    ap.add_argument('--lidar-mount', default=f'{lidar_objects.MOUNT_M[2]},'
                    f'{lidar_objects.TILT_DEG}', help='height (m), nose down (deg)')
    ap.add_argument('--buoy-base', choices=[*BASES, 'mixed'], default='turquoise')
    ap.add_argument('--sun', choices=sorted(sun_mod.LOOKS), default=None)
    ap.add_argument('--sky', choices=sorted(sky_mod.SKIES), default=None)
    args = ap.parse_args()
    boats = args.boats.split(',')
    with open(args.course) as f:
        course = course_mod.load(yaml.safe_load(f))
    origin = course.origin

    tree = ET.parse(BASE_WORLD)
    world = tree.getroot().find('world')

    bx, by = course.boat['east'], course.boat['north']
    yaw = math.radians(90.0 - course.boat['heading_deg'])       # compass -> ENU yaw
    for inc in list(world.findall('include')):
        uri = inc.findtext('uri', '')
        if 'nathan_benderson_park' in uri:
            if course.venue != 'nbpark':
                world.remove(inc)
        elif inc.findtext('name') == 'usv_boat':
            world.remove(inc)             # one model per boat below
    # Side by side: the k-th boat k * SPACING_M to the right of the start
    right = (math.sin(yaw), -math.cos(yaw))
    for k, boat in enumerate(boats):
        model = boat_model(boat, bx + k * SPACING_M * right[0],
                           by + k * SPACING_M * right[1], yaw)
        if args.video_fps:
            add_camera(model, args.video_fps, k)
        if boat in args.lidar.split(','):
            add_lidar(model, *(float(v) for v in args.lidar_mount.split(',')))
        world.append(model)

    # GUI camera 12 m behind the boat, 6 m up, looking down the course
    cam = world.find('gui').find('.//camera_pose')
    if cam is not None:
        cam.text = (f'{bx - 12 * math.cos(yaw):.1f} {by - 12 * math.sin(yaw):.1f} 6 '
                    f'0 0.35 {yaw:.3f}')
    for plugin in list(world.findall('plugin')):
        if plugin.get('name') == 'vrx::USVWind':
            world.remove(plugin)

    sc = world.find('spherical_coordinates')
    sc.find('latitude_deg').text = f"{origin['lat']:.7f}"
    sc.find('longitude_deg').text = f"{origin['lon']:.7f}"

    if args.sun or args.sky:
        light_world(world, args.sun or 'noon', args.sky or 'clear', origin['lat'], bx, by)

    task1 = robobuoys = 0
    for name, kind, spec, x, y in course.buoys:
        base = args.buoy_base
        if spec['shape'] == 'robobuoy':
            if base == 'mixed':
                base = list(BASES)[robobuoys % len(BASES)]
            robobuoys += 1
        if spec['shape'] == 'robobuoy' and spec.get('symbol') == 'diamond':
            # As at RobotX 2026: Task 1's ten buoys numbered, in the course file's order
            task1 += 1
            spec = dict(spec, number=task1 % 10)
        world.append(buoy_model(name, kind, spec, x, y, base))
    for m in course.models:
        world.append(course_model(m))

    ET.indent(tree, space='  ')
    header = ('<?xml version="1.0"?>\n<!-- GENERATED by scripts/make_course_world.py from '
              f'{os.path.basename(args.course)}. Edit the course file, not this one. -->\n')
    with open(args.output, 'w') as f:
        f.write(header + ET.tostring(tree.getroot(), encoding='unicode') + '\n')
    print(f'{args.output}: {len(course.buoys)} buoys, {len(course.models)} vessels/docks, '
          f"{len(course.targets)} camera targets, origin {origin['lat']}, {origin['lon']}; "
          f"boat start x {bx:.2f} y {by:.2f} heading {course.boat['heading_deg']:.1f} deg; "
          f"boats {', '.join(gz_name(b) for b in boats)}")


if __name__ == '__main__':
    main()
