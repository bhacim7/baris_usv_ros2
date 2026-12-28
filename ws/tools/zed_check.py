"""
The ZED on its own (phase 7 step 4): does it open, how fast, does its depth work.

    python3 /ws/tools/zed_check.py            # in the boat's container, the ZED plugged in
    python3 /ws/tools/zed_check.py --depth NEURAL --seconds 20
    python3 /ws/tools/zed_check.py --serial 38590495        # with two ZEDs plugged in
    python3 /ws/tools/zed_check.py --depth NONE             # pictures only

HD720 at 30 fps and NEURAL_LIGHT depth, as the 2026 boat. The first run of a depth mode
prepares its model for this GPU: minutes, once (kept in the volume zed_resources). Then for
some seconds: frames per second, frames the camera dropped, the depth straight ahead, the
compass (magnetometer, magnetic north) and the tilt. The last picture and its depth go to
/ws/bags/zed_check.png (left: the camera, right: the depth, red near, blue far, black none).
"""

import argparse
import math
import os
import time

import cv2
import numpy as np
import pyzed.sl as sl
from usv_core.zed_axes import which_zed

PICTURE = '/ws/bags/zed_check.png'
FAR_M = 20.0                              # the depth picture's blue end


def ahead(depth):
    """Return the median distance in the middle of the picture (m) and how much has one."""
    h, w = depth.shape
    mid = depth[h // 2 - 20:h // 2 + 20, w // 2 - 20:w // 2 + 20]
    good = mid[np.isfinite(mid)]
    return (float(np.median(good)) if good.size else math.nan), good.size / mid.size


def picture(image, depth):
    near = np.where(np.isfinite(depth), 1.0 - np.clip(depth / FAR_M, 0.0, 1.0), 0.0)
    colour = cv2.applyColorMap((near * 255).astype(np.uint8), cv2.COLORMAP_JET)
    colour[~np.isfinite(depth)] = 0
    return np.hstack([image, colour])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--depth', default='NEURAL_LIGHT', help='NEURAL_LIGHT, NEURAL, NONE ...')
    ap.add_argument('--serial', type=int, default=0, help='which ZED, with two plugged in')
    ap.add_argument('--seconds', type=float, default=10.0)
    args = ap.parse_args()

    found = [c.serial_number for c in sl.Camera.get_device_list()]
    print(f'ZEDs plugged in: {", ".join(map(str, found)) or "none"}')
    try:
        serial = which_zed(found, args.serial)
    except ValueError as e:
        raise SystemExit(f'{e}: --serial')
    init = sl.InitParameters()
    if serial:
        init.set_from_serial_number(serial)
    init.camera_resolution = sl.RESOLUTION.HD720
    init.camera_fps = 30
    init.depth_mode = getattr(sl.DEPTH_MODE, args.depth)
    init.coordinate_units = sl.UNIT.METER
    zed = sl.Camera()
    print(f'Opening the ZED, depth {args.depth} (its first time: minutes) ...', flush=True)
    t0 = time.monotonic()
    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        raise SystemExit(f'The ZED did not open: {err}')
    try:
        info = zed.get_camera_information()
        conf = info.camera_configuration
        left = conf.calibration_parameters.left_cam
        print(f'Open in {time.monotonic() - t0:.0f} s: {info.camera_model} no '
              f'{info.serial_number}, {conf.resolution.width}x{conf.resolution.height} at '
              f'{conf.fps:.0f} fps, fx {left.fx:.1f} cx {left.cx:.1f} cy {left.cy:.1f}')

        image, depth, sensors = sl.Mat(), sl.Mat(), sl.SensorsData()
        compass, frames, failed = [], 0, 0
        rgb = metres = None
        zed.grab()                  # what piled up while the depth model was made
        before = zed.get_frame_dropped_count()
        start = time.monotonic()
        while time.monotonic() - start < args.seconds:
            if zed.grab() != sl.ERROR_CODE.SUCCESS:
                failed += 1
                time.sleep(0.005)
                continue
            frames += 1
            zed.retrieve_image(image, sl.VIEW.LEFT)
            rgb = image.get_data()[:, :, :3].copy()
            if args.depth != 'NONE':
                zed.retrieve_measure(depth, sl.MEASURE.DEPTH)
                metres = depth.get_data().copy()
            if zed.get_sensors_data(sensors, sl.TIME_REFERENCE.CURRENT) \
                    == sl.ERROR_CODE.SUCCESS:
                compass.append(sensors.get_magnetometer_data().magnetic_heading)
        took = time.monotonic() - start
        print(f'{frames} frames in {took:.1f} s: {frames / took:.1f} fps, '
              f'{zed.get_frame_dropped_count() - before} dropped, {failed} failed')
        if rgb is None:
            raise SystemExit('No picture came')
        if metres is None:
            metres = np.full(rgb.shape[:2], np.nan)
        distance, share = ahead(metres)
        print(f'Straight ahead: {distance:.2f} m ({100 * share:.0f} % of the middle has a '
              f'depth; {100 * np.isfinite(metres).mean():.0f} % of the picture)')
        if compass:
            x = sum(math.cos(math.radians(c)) for c in compass)
            y = sum(math.sin(math.radians(c)) for c in compass)
            print(f'Compass: {math.degrees(math.atan2(y, x)) % 360:.0f} deg (magnetic), '
                  f'{len(compass)} readings')
            a = sensors.get_imu_data().get_linear_acceleration()
            print(f'Acceleration: {a[0]:.1f} {a[1]:.1f} {a[2]:.1f} m/s2 (9.8 in all, at rest)')
        else:
            print('Compass: NO readings')
        os.makedirs(os.path.dirname(PICTURE), exist_ok=True)
        cv2.imwrite(PICTURE, picture(rgb, metres))
        print(f'Picture: {PICTURE}')
    finally:
        zed.close()


if __name__ == '__main__':
    main()
