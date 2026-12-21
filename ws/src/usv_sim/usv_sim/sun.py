"""
Sunlight and water of the generated world (sun:=morning, noon, evening). ROS-free, unit tested.

Looks only: the camera image and Gazebo's window. fake_perception does not see light, so the
boat drives the same whatever the sun.

The sun stands where it does over the course at that solar time in the competition week.
VRX draws the water with a shader of its own that ignores the world's light and mirrors one
fixed sky picture; its ripples repeat every 80 m, so near the boat it is a pale mirror.
water_shader makes a copy of that shader with short waves, dark lake water and the sun's
glitter, matched to four ZED 2i frames from the park's lake, sun behind and ahead (2026).
It mirrors the sky usv_sim.sky paints. What stays out: the reflections of buoys and boats.
"""

from dataclasses import dataclass
import math

DECLINATION_DEG = -11.2     # 20 February (RoboBoat 2027: 18-23 February)


@dataclass(frozen=True)
class Look:
    """One kind of light; colours are RGB 0-1."""

    hour: float             # solar time: 12 = the sun at its highest
    light: tuple


LOOKS = {   # colours ASSUMED, by eye
    'morning': Look(8.0, (1.0, 0.86, 0.68)),
    'noon': Look(12.0, (1.0, 0.98, 0.93)),
    # The 2027 course runs north-west: in the evening the sun is ahead, low over the water
    'evening': Look(16.5, (1.0, 0.74, 0.48)),
}


def direction(lat_deg, hour):
    """Return the unit vector (east, north, up) towards the sun at a solar hour."""
    lat, dec = math.radians(lat_deg), math.radians(DECLINATION_DEG)
    h = math.radians(15.0 * (hour - 12.0))
    return (-math.cos(dec) * math.sin(h),
            math.cos(lat) * math.sin(dec) - math.sin(lat) * math.cos(dec) * math.cos(h),
            math.sin(lat) * math.sin(dec) + math.cos(lat) * math.cos(dec) * math.cos(h))


# The lines of VRX's GerstnerWaves_fs_330.glsl that change
BLOCK_LINE = 'vec2 bumpCoord;'                     # in both shaders: what one hands the other
NORMAL_LINE = 'vec3 N = normalize(inPs.rotMatrix * bump.xyz);'
REFLECT_LINE = 'vec3 R = reflect(E, N);'
ENV_LINE = 'envColor.rgb *= (envColor.r+envColor.g+envColor.b)*hdrMultiplier;'
RATIO_LINE = 'float waterEnvRatio = clamp(pow(facing, fresnelPower), 0.05, 1.0);'
WATER_LINE = 'vec4 waterColor = mix(shallowColor, deepColor, facing);'
OUT_LINE = 'fragColor = vec4(color.xyz, 0.9);'
# ... and of GerstnerWaves_vs_330.glsl
COORD_LINE = 'outVs.bumpCoord = uv0.xy*bumpScale + t*bumpSpeed;'

TILE_M = 80.0               # bumpCoord 1.0 = 80 m of water (6 km mesh, bumpScale 75)
# Colours here are linear: Gazebo brightens the picture for the screen afterwards (sRGB), so
# 0.02 shows as 0.15. Matched to the ZED frames: dark slate blue far off, near black close by.
WATER_RGB = (0.0170, 0.0155, 0.0150)    # what the water itself looks like
SKY_TINT = (0.275, 0.27, 0.30)          # how much of the sky the ripples give back
MAX_MIRROR = 0.66                       # rough water is never a full mirror
# Short wind waves: (length m, direction deg, slope). Each travels at 0.6 of its real speed
# its own way, so the surface moves without sliding past as one sheet
WAVES = ((1.6, 20, 0.05), (1.0, -35, 0.07), (0.68, 55, 0.10), (0.45, -10, 0.14),
         (0.31, -60, 0.15), (0.21, 35, 0.15), (0.145, -25, 0.13))
WAVE_SPEED = 0.6
# The ripple texture on top, standing still: (repeats per 80 m, shift, slope)
RIPPLES = ((37.0, 0.71, 0.4), (150.0, 0.50, 0.7))


def _vec3(v):
    return 'vec3(' + ', '.join(f'{x:.4f}' for x in v) + ')'


def _replace(text, changes):
    for line, new in changes.items():
        if text.count(line) != 1:
            raise ValueError(f'the VRX water shader has changed: no single line "{line}"')
        text = text.replace(line, new)
    return text


def water_vertex_shader(text):
    """
    Return VRX's water vertex shader, which also hands the time on.

    Its own ripples drifted 0.8 m/s east as one sheet; now they stand still and
    water_shader's waves move.
    """
    return _replace(text, {
        BLOCK_LINE: f'{BLOCK_LINE}\n  float seconds;',
        COORD_LINE: 'outVs.bumpCoord = uv0.xy*bumpScale + 0.0001*t*bumpSpeed;\n'
                    '  outVs.seconds = t;'})


def _waves():
    """Return the GLSL that puts the slope of WAVES and RIPPLES into bump.xy."""
    lines = [f'vec2 water = inPs.bumpCoord*{TILE_M};',
             'float pixel = max(length(dFdx(water)), length(dFdy(water)));',
             'bump.xy *= 0.0001;', 'float phase;']
    for length, heading, slope in WAVES:
        k = 2.0 * math.pi / length
        dx, dy = math.cos(math.radians(heading)), math.sin(math.radians(heading))
        speed = WAVE_SPEED * math.sqrt(9.81 * k)
        # sin(...) bends the crests; exp(sin - 1) makes them sharper than the troughs; a
        # wave smaller than a pixel fades out instead of flickering
        lines += [
            f'phase = {k:.4f}*dot(water, vec2({dx:.4f}, {dy:.4f})) - {speed:.4f}*inPs.seconds',
            f'  + 1.3*sin({0.37 * k:.4f}*dot(water, vec2({-dy:.4f}, {dx:.4f})) '
            f'+ {9.0 * length:.2f});',
            f'bump.xy -= {2.0 * slope:.3f}*cos(phase)*exp(sin(phase) - 1.0)',
            f'  *exp(-{0.15 * k * k:.3f}*pixel*pixel)*vec2({dx:.4f}, {dy:.4f});']
    lines += [f'bump.xy += {slope}*(texture(bumpMap, inPs.bumpCoord*{n} + {shift}).xy*2.0 '
              '- 1.0);' for n, shift, slope in RIPPLES]
    # rotMatrix scales the slope by the plugin's rescale (0.125)
    lines.append('bump.xyz = vec3(bump.xy*8.0, 1.0);')
    return '\n  '.join(lines)


def water_shader(text, light, towards, glitter=1.0):
    """
    Return VRX's water fragment shader lit by a sun of this colour; towards = direction().

    glitter: how much of the sun comes through the clouds (0 = none).

    The plugin sets every input of the shader, so every input stays in use: a trace (0.001)
    of the original colours is kept where they are replaced.
    """
    sparkle = ''
    if glitter > 0.0:
        # R mirrors the ray up from the water (its z was turned for the sky picture). A
        # narrow lobe for the sparkles, a wide faint one for the shine around them
        sparkle = (f'float toSun = max(dot(vec3(R.x, R.y, -R.z), {_vec3(towards)}), 0.0);\n'
                   f'  color.rgb += {_vec3([glitter * c for c in light])}\n'
                   '    * (6.0 * pow(toSun, 1500.0) + 0.05 * pow(toSun, 12.0));\n  ')
    return _replace(text, {
        BLOCK_LINE: f'{BLOCK_LINE}\n  float seconds;',
        NORMAL_LINE: f'{_waves()}\n  {NORMAL_LINE}',
        # A ripple facing away would mirror what is under the water: turn it up
        REFLECT_LINE: f'{REFLECT_LINE}\n  R.z = abs(R.z);',
        ENV_LINE: f'envColor.rgb *= {_vec3(SKY_TINT)} + 0.001 * hdrMultiplier;',
        RATIO_LINE: 'float waterEnvRatio = min(0.02 + 0.98 * pow(clamp(facing, 0.0, 1.0), '
                    f'fresnelPower), {MAX_MIRROR});',
        WATER_LINE: f'{WATER_LINE}\n  waterColor.rgb = {_vec3(WATER_RGB)} '
                    '+ 0.001 * waterColor.rgb;',
        # Solid: at 0.9 the pale ground under it shone through (and the park's land model)
        OUT_LINE: sparkle + OUT_LINE.replace('0.9', '1.0'),
    })
