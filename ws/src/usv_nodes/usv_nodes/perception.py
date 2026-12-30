"""
perception: the ZED 2i and YOLO on the boat (phase 7). Replaces legacy camera_process.

What fake_perception publishes in simulation, from the real camera; everything after the boxes
and the depth is the same code (usv_core.detection.measure_boxes, usv_core.heading):

  /usv/detections      usv_interfaces/DetectionArray, every camera frame, stamped with the
                       time the picture was taken; measured with the heading and the fix heard
                       when it came out of the camera (before YOLO)
  /usv/heading/zed     std_msgs/Float32 (deg), every frame: the SDK's magnetic heading -> the
                       legacy filter -> + declination (a setting of the venue)
  /usv/imu             sensor_msgs/Imu, every frame: the gyro in the boat's axes, no
                       orientation (covariance[0] = -1)
  /usv/attitude        geometry_msgs/Vector3Stamped, 5 Hz: x = roll, y = pitch (deg)
  /usv/perception/fps  std_msgs/Float32, 1 Hz

In: /usv/heading (heading_source) and /usv/fix (fc_bridge). Without them the boxes come with a
distance but no position (position_ok false), so the camera can be tried on its own.

The camera and the model run in a thread of their own: grab, picture, depth and sensors,
YOLO (usv_nodes.trt_model), boxes (usv_core.yolo). Every 5 s the log says the frame rate and
where the time went. A camera silent for GRAB_TIMEOUT_S ends the node; the launch starts it
again. snapshot_s: that often the picture with its boxes goes to snapshot_file (to look at it
over SSH in VS Code; 0 = never).

svo_file: the ZED's own film (both lenses and its sensors, H.265 by the Jetson's encoder) of
every frame grabbed; a name that is taken gets _2. If it cannot be written, or the disk is
nearly full, the log says so and the camera goes on without it.

Not here: /usv/buoys (TEKNOFEST), the second camera.

Topic names are relative to the boat's namespace: /usv/... above is /azure/... on Azure.
"""

import math
import os
import signal
import threading
import time

from builtin_interfaces.msg import Time
import cv2
from geometry_msgs.msg import Vector3Stamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float32
from usv_core import recording, zed_axes
from usv_core.classes import ROBOBOAT
from usv_core.detection import measure_boxes
from usv_core.heading import HeadingFilter, LEGACY_DECLINATION_DEG, zed_heading
from usv_core.safety import usable_fix
from usv_core.yolo import decode, Letterbox
from usv_interfaces.msg import Detection, DetectionArray

from usv_nodes.node_time import NodeTime

GRAB_TIMEOUT_S = 5.0
REPORT_S = 5.0
ATTITUDE_S = 0.2


def check_classes(names, output_shape):
    """Refuse a class list that is not this model's: every box would get a wrong name."""
    unknown = [n for n in names if n not in ROBOBOAT]
    if unknown:
        raise RuntimeError(f'class_names: {", ".join(unknown)} not in usv_core.classes')
    if output_shape[1] != 4 + len(names):
        raise RuntimeError(f'the model has {output_shape[1] - 4} classes, class_names '
                           f'(perception.yaml) {len(names)}')


class Perception(Node):

    def __init__(self):
        super().__init__('perception')
        p = self.declare_parameter
        self.names = list(p('class_names', ['']).value)
        self.confidence = p('confidence', 0.43).value
        self.iou = p('nms_iou', 0.7).value
        self.declination = p('magnetic_declination_deg', LEGACY_DECLINATION_DEG).value
        self.camera_offset = tuple(p('camera_from_antenna_m', [0.75, 0.06]).value)
        self.true_distance = p('detection_true_distance', True).value
        self.add_radius = p('detection_add_radius', True).value
        self.fps = p('camera_fps', 30).value
        self.camera_serial = p('camera_serial', 0).value
        self.turret_serial = p('turret_serial', 0).value
        self.depth_mode = p('depth_mode', 'NEURAL_LIGHT').value
        self.snapshot_s = p('snapshot_s', 0.0).value
        self.snapshot_file = p('snapshot_file', '/ws/bags/perception.jpg').value
        self.svo_file = p('svo_file', '').value
        model_file = p('model_file', '').value

        self.heading = None           # /usv/heading
        self.fix = None               # /usv/fix (lat, lon)
        self.filter = HeadingFilter()
        self.compass_at = None        # when the filter had its last sample
        self.create_subscription(Float32, 'heading', self.on_heading, 10)
        self.create_subscription(NavSatFix, 'fix', self.on_fix, 10)
        self.heading_pub = self.create_publisher(Float32, 'heading/zed', 10)
        self.attitude_pub = self.create_publisher(Vector3Stamped, 'attitude', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu', 50)
        self.fps_pub = self.create_publisher(Float32, 'perception/fps', 10)
        self.detections_pub = self.create_publisher(DetectionArray, 'detections', 10)

        from usv_nodes.trt_model import TrtModel
        self.model = TrtModel(model_file)
        check_classes(self.names, self.model.output_shape)
        self.open_camera()
        _, _, height, width = self.model.input_shape
        self.letterbox = Letterbox(self.width, self.height, width, height)
        self.get_logger().info(
            f'perception ready: {os.path.basename(model_file)} ({width}x{height}, '
            f'{len(self.names)} classes, from {self.confidence}), ZED '
            f'{self.width}x{self.height} fx {self.fx:.1f} cx {self.cx:.1f}, depth '
            f'{self.depth_mode}, declination {self.declination:+.1f} deg')

        self.frame_times = []
        self.spent = {}               # stage -> seconds since the last report
        self.count = self.boxes = 0
        self.last_attitude = self.last_snapshot = 0.0
        self.last_report = time.monotonic()
        self.compass_good = None
        self.compass = 'compass nothing'
        self.create_timer(1.0, self.publish_fps, clock=NodeTime(self).clock)
        self.stopping = threading.Event()
        self.failure = None
        self.thread = threading.Thread(target=self.run, name='camera')
        self.thread.start()

    # ------------------------------------------------------------------ the camera
    def open_camera(self):
        import pyzed.sl as sl
        self.sl = sl
        serial = zed_axes.which_zed([c.serial_number for c in sl.Camera.get_device_list()],
                                    self.camera_serial, self.turret_serial)
        init = sl.InitParameters()
        if serial:
            init.set_from_serial_number(serial)
        init.camera_resolution = sl.RESOLUTION.HD720
        init.camera_fps = self.fps
        init.depth_mode = getattr(sl.DEPTH_MODE, self.depth_mode)
        init.coordinate_units = sl.UNIT.METER
        self.zed = sl.Camera()
        err = self.zed.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f'the ZED did not open: {err}')
        conf = self.zed.get_camera_information().camera_configuration
        self.width, self.height = conf.resolution.width, conf.resolution.height
        left = conf.calibration_parameters.left_cam       # the factory's, as legacy
        self.fx, self.cx = float(left.fx), float(left.cx)
        self.image, self.depth, self.sensors = sl.Mat(), sl.Mat(), sl.SensorsData()
        self.filming = ''             # the .svo2 being written
        if self.svo_file:
            self.start_film()

    def start_film(self):
        sl = self.sl
        try:
            os.makedirs(os.path.dirname(self.svo_file), exist_ok=True)
            path = recording.free_path(self.svo_file)
            err = self.zed.enable_recording(
                sl.RecordingParameters(path, sl.SVO_COMPRESSION_MODE.H265))
        except Exception as e:                # no film is no reason to have no camera
            err = repr(e)
        if err == sl.ERROR_CODE.SUCCESS:
            self.filming = path
            self.get_logger().info(f'filming to {path}')
        else:
            self.get_logger().error(f'NO FILM ({self.svo_file}): {err}')

    def check_film(self):
        """Return how the film is doing, for the log; end it before the disk is full."""
        if not self.filming:
            return '; NO FILM' if self.svo_file else ''
        free = recording.free_gb(os.path.dirname(self.filming))
        if free < recording.STOP_FREE_GB:
            self.zed.disable_recording()
            self.filming = ''
            self.get_logger().error(f'the disk is nearly full ({free:.1f} GB): film stopped')
            return '; NO FILM'
        try:
            return f'; film {os.path.getsize(self.filming) / 1e6:.0f} MB'
        except OSError:
            return '; film: no file'

    def run(self):
        try:
            heard = time.monotonic()
            while not self.stopping.is_set():
                t = time.monotonic()
                err = self.zed.grab()
                if err == self.sl.ERROR_CODE.SUCCESS:
                    heard = time.monotonic()
                    self.add('wait+depth', heard - t)
                    self.on_frame()
                elif time.monotonic() - heard > GRAB_TIMEOUT_S:
                    raise RuntimeError(f'no picture from the ZED for {GRAB_TIMEOUT_S:.0f} s: '
                                       f'{err}')
                else:
                    time.sleep(0.005)
        except Exception as e:
            if not self.stopping.is_set():                # not our own shutdown
                self.failure = e
        finally:
            if self.filming:
                self.zed.disable_recording()              # closes the file
            self.zed.close()

    def add(self, stage, seconds):
        self.spent[stage] = self.spent.get(stage, 0.0) + seconds

    # ------------------------------------------------------------------ one frame
    def on_frame(self):
        sl, t0 = self.sl, time.monotonic()
        heading, fix = self.heading, self.fix             # as the picture came
        stamp = self.zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()
        stamp = Time(sec=int(stamp // 10**9), nanosec=int(stamp % 10**9))
        if self.zed.get_sensors_data(self.sensors, sl.TIME_REFERENCE.CURRENT) \
                == sl.ERROR_CODE.SUCCESS:
            self.publish_sensors(stamp)
        self.zed.retrieve_image(self.image, sl.VIEW.LEFT)
        self.zed.retrieve_measure(self.depth, sl.MEASURE.DEPTH)
        picture = cv2.cvtColor(self.image.get_data(), cv2.COLOR_BGRA2BGR)
        metres = self.depth.get_data()
        t1 = time.monotonic()
        blob = self.letterbox.blob(picture)
        t2 = time.monotonic()
        output = self.model(blob)
        t3 = time.monotonic()
        boxes = decode(output, self.letterbox, self.confidence, self.iou)
        lat, lon = fix if fix is not None else (0.0, 0.0)
        measured = measure_boxes(
            boxes, lambda x, y: float(metres[y, x]), self.width, self.height, self.cx,
            self.fx, heading, lat, lon, self.names, true_distance=self.true_distance,
            camera_offset=self.camera_offset, add_radius=self.add_radius)
        self.publish_detections(stamp, heading, lat, lon, boxes, measured)
        t4 = time.monotonic()
        for stage, spent in (('read', t1 - t0), ('prepare', t2 - t1), ('YOLO', t3 - t2),
                             ('boxes', t4 - t3)):
            self.add(stage, spent)
        self.count += 1
        self.boxes += len(boxes)
        self.frame_times.append(t4)
        if self.snapshot_s > 0 and t4 - self.last_snapshot >= self.snapshot_s:
            self.last_snapshot = t4
            self.snapshot(picture, boxes, measured)
        if t4 - self.last_report >= REPORT_S:
            self.report(t4)

    def publish_sensors(self, stamp):
        sl = self.sl
        compass = self.sensors.get_magnetometer_data()
        state = compass.magnetic_heading_state
        good = state in (sl.HEADING_STATE.GOOD, sl.HEADING_STATE.OK)      # they alternate
        if good != self.compass_good:
            self.compass_good = good
            say = self.get_logger().info if good else self.get_logger().warn
            say(f'ZED compass: {state}')
        if math.isfinite(compass.magnetic_heading):
            now, last = time.monotonic(), self.compass_at
            self.compass_at = now
            heading = float(zed_heading(self.filter, compass.magnetic_heading, self.declination,
                                        None if last is None else now - last))
            self.heading_pub.publish(Float32(data=heading))
            self.compass = f'compass {heading:.0f} deg {str(state).split(".")[-1]}'

        imu = self.sensors.get_imu_data()
        turn = zed_axes.to_boat(imu.get_angular_velocity())     # deg/s
        out = Imu()
        out.header.stamp = stamp
        out.header.frame_id = 'zed_imu'
        out.orientation_covariance[0] = -1.0
        v = out.angular_velocity
        v.x, v.y, v.z = (math.radians(float(w)) for w in turn)
        self.imu_pub.publish(out)

        now = time.monotonic()
        if now - self.last_attitude < ATTITUDE_S:
            return
        q = imu.get_pose(sl.Transform()).get_orientation().get()
        roll, pitch = zed_axes.roll_pitch_deg(zed_axes.up_from_orientation(q))
        if self.last_attitude == 0.0:
            # At rest the accelerometer must say the same: the two together check the axes
            r, p = zed_axes.roll_pitch_deg(imu.get_linear_acceleration())
            self.get_logger().info(f'roll {roll:+.1f} pitch {pitch:+.1f} deg (by gravity '
                                   f'{r:+.1f} {p:+.1f})')
        self.last_attitude = now
        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        msg.vector.x, msg.vector.y = roll, pitch
        self.attitude_pub.publish(msg)

    def publish_detections(self, stamp, heading, lat, lon, boxes, measured):
        out = DetectionArray()
        out.header.stamp = stamp
        out.header.frame_id = 'zed_left'
        out.image_width = self.width
        out.boat_latitude, out.boat_longitude = float(lat), float(lon)
        out.heading_deg = math.nan if heading is None else float(heading)
        out.origin_forward_m, out.origin_left_m = map(float, self.camera_offset)
        for box, m in zip(boxes, measured):
            d = Detection()
            d.class_name, d.class_id = m['class_name'], m['class_id']
            d.confidence = box[5]
            d.x1, d.y1, d.x2, d.y2 = m['box']
            d.depth_m, d.distance_m = float(m['depth_m']), float(m['distance_m'])
            d.bearing_deg = float(m['bearing_deg'])
            d.position_ok = bool(m['position_ok'])
            d.latitude, d.longitude = float(m['lat']), float(m['lon'])
            out.detections.append(d)
        self.detections_pub.publish(out)

    # ------------------------------------------------------------------ to look at
    def snapshot(self, picture, boxes, measured):
        for box, m in zip(boxes, measured):
            x1, y1, x2, y2 = m['box']
            text = f'{m["class_name"]} {box[5]:.2f}'
            if math.isfinite(m['distance_m']):
                text += f' {m["distance_m"]:.1f} m'
            cv2.rectangle(picture, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(picture, text, (x1, max(y1 - 6, 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0), 1, cv2.LINE_AA)
        part = self.snapshot_file + '.part.jpg'
        if cv2.imwrite(part, picture):
            os.replace(part, self.snapshot_file)          # never half a picture

    def report(self, now):
        took = now - self.last_report
        stages = ', '.join(f'{k} {1000 * v / self.count:.1f}' for k, v in self.spent.items())
        self.get_logger().info(f'{self.count / took:.1f} fps, {self.boxes / self.count:.1f} '
                               f'boxes a frame; {self.compass}; ms a frame: {stages}'
                               + self.check_film())
        self.last_report, self.count, self.boxes, self.spent = now, 0, 0, {}

    # ------------------------------------------------------------------ ROS side
    def on_heading(self, msg):
        self.heading = msg.data

    def on_fix(self, msg):
        if usable_fix(msg.latitude, msg.longitude, msg.status.status):
            self.fix = (msg.latitude, msg.longitude)

    def publish_fps(self):
        if self.failure is not None:
            raise self.failure                            # ends the node; launch respawns it
        now = time.monotonic()
        self.frame_times = [t for t in self.frame_times if now - t <= 1.0]
        self.fps_pub.publish(Float32(data=float(len(self.frame_times))))

    def stop(self):
        self.stopping.set()
        self.thread.join(timeout=GRAB_TIMEOUT_S)


def main(args=None):
    rclpy.init(args=args)
    node = Perception()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl+C comes twice (terminal and launch): the second must not cut the film short
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
