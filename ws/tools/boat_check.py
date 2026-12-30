#!/usr/bin/env python3
"""
Say whether the boat's computer has what the boat's nodes need; changes nothing.

    python3 /ws/tools/boat_check.py          # in the boat's container, on the Thor

One line each: ROS 2, our packages, OpenCV, the GPU, TensorRT, the ZED SDK and its cameras,
pymavlink, the serial ports, which commit it is. MISSING is a fault of the image or the build;
NOT CONNECTED is only hardware that is not plugged in (the lidar's driver: only Azure's image).
"""

import ctypes
import glob
import importlib


def module(name):
    def check():
        m = importlib.import_module(name)
        return getattr(m, '__version__', 'found')
    return check


def gpu():
    cuda = ctypes.CDLL('libcuda.so.1')
    n, name, version = ctypes.c_int(), ctypes.create_string_buffer(100), ctypes.c_int()
    code = cuda.cuInit(0)
    if code:
        raise RuntimeError(f'cuInit gave {code}')
    cuda.cuDeviceGetCount(ctypes.byref(n))
    if n.value < 1:
        raise RuntimeError('no GPU')
    cuda.cuDeviceGetName(name, 100, 0)
    cuda.cuDriverGetVersion(ctypes.byref(version))
    return f'{name.value.decode()}, CUDA {version.value // 1000}.{version.value % 1000 // 10}'


def zed():
    import pyzed.sl as sl
    return f'SDK {sl.Camera.get_sdk_version()}'


def cameras():
    import pyzed.sl as sl
    found = sl.Camera.get_device_list()
    return ', '.join(f'{c.camera_model} no {c.serial_number}' for c in found)


def ports():
    return ', '.join(sorted(glob.glob('/dev/serial/by-id/*') or glob.glob('/dev/ttyACM*')
                            + glob.glob('/dev/ttyUSB*')))


def code():
    from usv_core import version
    return version.describe() + (', PULLED AFTER THE LAST colcon build' if version.stale_build()
                                 else '')


def lidar_driver():
    from ament_index_python.packages import get_package_prefix
    return get_package_prefix('rslidar_sdk')


SOFTWARE = (('ROS 2 (rclpy)', module('rclpy')),
            ('usv_core', module('usv_core')),
            ('code', code),
            ('usv_interfaces', module('usv_interfaces.msg')),
            ('NumPy', module('numpy')),
            ('OpenCV', module('cv2')),
            ('GPU', gpu),
            ('TensorRT', module('tensorrt')),
            ('ZED', zed),
            ('pymavlink', module('pymavlink.mavutil')))
HARDWARE = (('ZED camera', cameras), ('serial ports', ports), ('lidar driver', lidar_driver))


def main():
    missing = 0
    for name, check in SOFTWARE:
        try:
            print(f'OK             {name}: {check()}')
        except Exception as e:                          # any fault is what we came to see
            missing += 1
            print(f'MISSING        {name}: {type(e).__name__}: {e}')
    for name, check in HARDWARE:
        try:
            found = check()
        except Exception as e:
            found = ''
            name += f' ({type(e).__name__})'
        print(f'OK             {name}: {found}' if found else f'NOT CONNECTED  {name}')
    print('All the software is there' if not missing else f'{missing} missing')


if __name__ == '__main__':
    main()
