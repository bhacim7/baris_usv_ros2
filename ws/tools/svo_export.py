#!/usr/bin/env python3
"""
Make an mp4, or pictures for the data set, of the ZED's film of a run (boat.launch.py).

In the boat's container (it needs the ZED SDK and the camera's calibration file):

    python3 /ws/tools/svo_export.py /ws/videos/pier_1.svo2                    pier_1.mp4
    python3 /ws/tools/svo_export.py /ws/videos/pier_1.svo2 --every 1.0        one picture a
                                                        second in the folder pier_1_pictures
    --start 60 --end 90        only these seconds of the film

The picture is the left lens, straightened, 1280x720: what YOLO was given. Nothing is drawn on
it. A file that is there already is not written over. The film itself is only read.
"""

import argparse
import os
import sys

import cv2


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('film')
    ap.add_argument('--every', type=float, default=0.0,
                    help='pictures, this many seconds apart (else an mp4)')
    ap.add_argument('--start', type=float, default=0.0)
    ap.add_argument('--end', type=float, default=float('inf'))
    args = ap.parse_args()
    if not os.path.isfile(args.film):
        sys.exit(f'{args.film}: no such file')
    base = os.path.splitext(args.film)[0]
    out = base + ('_pictures' if args.every > 0 else '.mp4')
    if os.path.exists(out):
        sys.exit(f'{out} is there already')

    import pyzed.sl as sl
    init = sl.InitParameters()
    init.set_from_svo_file(args.film)
    init.svo_real_time_mode = False            # every frame, however long it takes
    init.depth_mode = sl.DEPTH_MODE.NONE
    zed = sl.Camera()
    err = zed.open(init)
    if err != sl.ERROR_CODE.SUCCESS:
        sys.exit(f'{args.film} did not open: {err}')
    conf = zed.get_camera_information().camera_configuration
    size, fps = (conf.resolution.width, conf.resolution.height), conf.fps
    print(f'{zed.get_svo_number_of_frames()} frames, {size[0]}x{size[1]}, {fps:g} fps')

    video = None
    if args.every > 0:
        os.makedirs(out)
    else:
        video = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, size)
        if not video.isOpened():
            sys.exit(f'cannot write {out}')
    image, first, last, written = sl.Mat(), None, None, 0
    try:
        while True:
            err = zed.grab()
            if err == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
                break
            if err != sl.ERROR_CODE.SUCCESS:
                print(f'stopped at a frame that cannot be read: {err}')
                break
            t = zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds() * 1e-9
            first = t if first is None else first
            t -= first
            if t < args.start:
                continue
            if t > args.end:
                break
            if args.every > 0 and last is not None and t - last < args.every - 0.5 / fps:
                continue
            last = t
            zed.retrieve_image(image, sl.VIEW.LEFT)
            picture = cv2.cvtColor(image.get_data(), cv2.COLOR_BGRA2BGR)
            if video is not None:
                video.write(picture)
            else:
                name = f'{os.path.basename(base)}_{t:07.1f}s.jpg'
                cv2.imwrite(os.path.join(out, name), picture, [cv2.IMWRITE_JPEG_QUALITY, 95])
            written += 1
    except KeyboardInterrupt:
        print('stopped')
    finally:
        if video is not None:
            video.release()
        zed.close()
    print(f'{out}: {written} {"frames" if video is not None else "pictures"}')


if __name__ == '__main__':
    main()
