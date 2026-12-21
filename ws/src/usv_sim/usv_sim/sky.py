"""
The sky of the generated world: a painted dome and the same sky for the water to mirror.

Gazebo has one built-in sky picture, always the same light blue with its own sun in it, and
no setting for another. So with sun:= or sky:= the world generator paints one: a picture by
direction (picture), drawn on the inside of a large dome (dome_obj) and, as a cube map
(cube_dds), given to VRX's water shader, so the water mirrors the sky one sees and the only
sun is where usv_sim.sun puts it. numpy only, ROS-free, unit tested (test/test_video.py).

Colours here are as shown on the screen (sRGB, 0-1), by eye after ZED 2i frames (2026).
"""

from dataclasses import dataclass
import math
import struct
import zlib

import numpy as np

WIDTH, HEIGHT = 4096, 1024        # the picture: azimuth 360 deg by elevation LOW..90
LOW_DEG = -3.0                    # the dome reaches a little below the horizon
DOME_RADIUS_M = 4000.0
CUBE = 256


@dataclass(frozen=True)
class Sky:
    """One kind of weather."""

    cover: float            # share of the sky under cloud
    sun: float              # what comes through of the sun: light, shadows, glitter
    ambient: tuple          # light from everywhere else
    cloud: tuple            # lit and shaded colour of the clouds
    shade: tuple
    haze: float = 1.0       # brightness of the clear part


SKIES = {
    'clear': Sky(0.12, 1.0, (0.45, 0.47, 0.52), (0.97, 0.97, 0.97), (0.80, 0.83, 0.88)),
    'cloudy': Sky(0.55, 0.8, (0.52, 0.54, 0.58), (0.93, 0.93, 0.93), (0.55, 0.58, 0.63), 0.92),
    'overcast': Sky(1.0, 0.12, (0.62, 0.64, 0.67), (0.74, 0.76, 0.78), (0.58, 0.61, 0.65)),
    'storm': Sky(1.0, 0.0, (0.36, 0.38, 0.41), (0.50, 0.53, 0.56), (0.24, 0.27, 0.31)),
}
ZENITH, MIDDLE, HORIZON = (0.17, 0.36, 0.68), (0.36, 0.59, 0.84), (0.70, 0.80, 0.88)


def noise(x, y, seed):
    """Return smooth value noise 0-1 at (x, y), one feature per unit."""
    table = np.random.default_rng(seed).random((256, 256))
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - x0, y - y0
    fx, fy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)

    def at(i, j):
        return table[(x0 + i) % 256, (y0 + j) % 256]
    return ((at(0, 0) * (1 - fx) + at(1, 0) * fx) * (1 - fy)
            + (at(0, 1) * (1 - fx) + at(1, 1) * fx) * fy)


def fractal(x, y, seed, octaves=7):
    total, weight = 0.0, 0.0
    for k in range(octaves):
        w = 0.55 ** k
        total = total + w * noise(x * 2.0 ** k + 17.3 * k, y * 2.0 ** k - 9.1 * k, seed + k)
        weight += w
    return total / weight


def _smooth(a, b, v):
    t = np.clip((v - a) / (b - a), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def colour(d, sky, towards, light, seed=3):
    """
    Return what the sky looks like in the directions d (n x 3 unit vectors, z up): n x 3.

    towards: the sun's direction; light: its colour. The clouds lie on a flat layer, so they
    get smaller and closer together towards the horizon.
    """
    up = np.clip(d[:, 2], 0.0, 1.0)[:, None]
    zenith, middle, horizon = (np.array(c) for c in (ZENITH, MIDDLE, HORIZON))
    light = np.array(light)
    t = _smooth(0.0, 0.35, up)
    out = horizon * (1 - t) + middle * t
    t = _smooth(0.25, 1.0, up)
    out = (out * (1 - t) + zenith * t) * sky.haze

    # Round the sun: a glow, warm and wide near the horizon when the sun is low
    angle = np.degrees(np.arccos(np.clip(d @ np.array(towards), -1.0, 1.0)))[:, None]
    low = 1.0 - _smooth(0.15, 0.5, towards[2])
    glow = (0.55 * np.exp(-angle / 7.0) + 0.30 * np.exp(-angle / 28.0)) * max(sky.sun, 0.05)
    warm = light ** (1.0 + low)
    out = out + (warm - out) * np.clip(glow, 0.0, 1.0)
    band = low * np.exp(-up * 7.0) * np.exp(-angle / 55.0) * 0.6 * sky.sun
    out = out + (warm - out) * band

    x, y = (d[:, k] / (up[:, 0] + 0.10) * 1.6 for k in (0, 1))
    body = fractal(x, y, seed)
    # Lighter towards the sun: compare with the cloud a step that way
    side = fractal(x + 0.12 * towards[0], y + 0.12 * towards[1], seed)
    # The noise runs 0.2-0.8 about 0.5: the cover decides where the clouds begin
    edge = 0.78 - 0.56 * sky.cover
    amount = _smooth(edge, edge + 0.16, body) if sky.cover < 1.0 else np.ones_like(body)
    lit = np.clip(0.62 + 5.0 * (body - side) - 1.1 * (body - 0.5), 0.0, 1.0)[:, None]
    if sky.cover >= 1.0:
        # A closed layer: soft lumps, evening out towards the horizon
        lit = 0.5 + (_smooth(0.15, 0.85, body) - 0.5)[:, None] * (0.25 + 0.75 * _smooth(
            0.0, 0.3, up)) * 1.2
    cloud = np.array(sky.shade) * (1 - lit) + np.array(sky.cloud) * lit
    cloud = cloud * (1 - 0.5 * low * sky.sun) + cloud * warm * 0.5 * low * sky.sun
    # Haze swallows the clouds near the horizon
    fade = 0.25 + 0.75 * _smooth(0.02, 0.18, up[:, 0])
    out = out + (cloud - out) * (amount * (fade if sky.cover < 1.0 else 1.0))[:, None]
    if sky.sun > 0.3:
        # The disc, three times the real one: a camera shows it with its glare
        hidden = 1.0 - 0.8 * amount[:, None] * (sky.cover > 0.3)
        out = out + (1.0 - out) * (1.0 - _smooth(0.7, 1.3, angle)) * hidden
    return np.clip(out, 0.0, 1.0)


def picture(sky, towards, light, width=WIDTH, height=HEIGHT):
    """Return the sky as an image (height x width x 3, 8 bit), top row the zenith."""
    az = (np.arange(width) + 0.5) / width * 2.0 * math.pi
    el = np.radians(90.0 - (np.arange(height) + 0.5) / height * (90.0 - LOW_DEG))
    rows = []
    for block in np.array_split(el, max(1, height // 64)):
        a, e = np.meshgrid(az, block)
        d = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], axis=-1)
        rows.append(colour(d.reshape(-1, 3), sky, towards, light).reshape(d.shape))
    return (np.concatenate(rows) * 255.0 + 0.5).astype(np.uint8)


def png(image):
    """Return an 8-bit RGB image as a PNG file's bytes."""
    height, width, _ = image.shape
    raw = b''.join(b'\0' + row.tobytes() for row in image)

    def chunk(kind, data):
        return (struct.pack('>I', len(data)) + kind + data
                + struct.pack('>I', zlib.crc32(kind + data)))
    return (b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def cube_dds(sky, towards, light, size=CUBE):
    """
    Return the sky as a cube map (DDS, 32 bit) for VRX's water shader.

    The shader looks up (x, y, -z); below the horizon it finds the sky mirrored. The values
    are linear, as the shader adds them up that way (usv_sim.sun).
    """
    c = (np.arange(size) + 0.5) / size * 2.0 - 1.0
    s, t = np.meshgrid(c, c)
    one = np.ones_like(s)
    faces = ((one, -t, -s), (-one, -t, s), (s, one, t), (s, -one, -t), (s, -t, one),
             (-s, -t, -one))
    header = struct.pack('<4s7I44x8I5I', b'DDS ', 124, 0x100F, size, size, 4 * size, 0, 0,
                         32, 0x41, 0, 32, 0xFF0000, 0xFF00, 0xFF, 0xFF000000,
                         0x1008, 0xFE00, 0, 0, 0)
    data = [header]
    for x, y, z in faces:
        d = np.stack([x, y, np.abs(z)], axis=-1).reshape(-1, 3)
        d = d / np.linalg.norm(d, axis=1, keepdims=True)
        rgb = colour(d, sky, towards, light) ** 2.2
        pixels = np.full((size * size, 4), 255, np.uint8)
        pixels[:, :3] = (rgb[:, ::-1] * 255.0 + 0.5).astype(np.uint8)       # B, G, R, A
        data.append(pixels.tobytes())
    return b''.join(data)


def dome_obj(segments=96, rings=24):
    """Return the dome's mesh, seen from the inside, as an OBJ file's text."""
    lines = ['# Sky dome, GENERATED by usv_sim/sky.py']
    normals, uvs = [], []
    for r in range(rings + 1):
        e = math.radians(LOW_DEG + (90.0 - LOW_DEG) * r / rings)
        for k in range(segments + 1):
            a = 2.0 * math.pi * k / segments
            n = (math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e))
            lines.append('v ' + ' '.join(f'{DOME_RADIUS_M * c:.2f}' for c in n))
            normals.append('vn ' + ' '.join(f'{-c:.4f}' for c in n))
            uvs.append(f'vt {k / segments:.5f} {r / rings:.5f}')
    lines += uvs + normals
    for r in range(rings):
        for k in range(segments):
            a = r * (segments + 1) + k + 1
            b, c, d = a + 1, a + segments + 2, a + segments + 1
            for tri in ((a, c, b), (a, d, c)):          # counter-clockwise from inside
                lines.append('f ' + ' '.join(f'{i}/{i}/{i}' for i in tri))
    return '\n'.join(lines) + '\n'
