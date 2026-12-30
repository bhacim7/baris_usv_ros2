"""
fc_bridge: the Orange Cube (ArduPilot, MAVLink over USB). Replaces legacy USVController.

What sim_bridge publishes in simulation, from the real flight controller:

  /usv/fix         sensor_msgs/NavSatFix   one for every NEW GPS_RAW_INT, never the last one
                   again (else a dead GPS would go unnoticed), its fix type in `status`
  /usv/speed       std_msgs/Float32 (m/s)  VFR_HUD ground speed
  /usv/heading/fc  std_msgs/Float32 (deg)  GLOBAL_POSITION_INT.hdg: the EKF's, NOT a compass on
                   Azure (EK3_SRC1_YAW 2 wants two GPS, it has one): turns, but not from north
  /usv/thrusters/actual  usv_interfaces/ThrusterPwm   SERVO_OUTPUT_RAW: what the FC puts out
  /usv/relay_state std_msgs/Int8, 2 Hz     motor power relay from RELAY_STATUS: 0 off, 1 on,
                   -1 not known. The transmitter switches it too (RC7_OPTION 28), so this is
                   always the vehicle's word, not what was last sent

  /usv/thrusters/pwm   usv_interfaces/ThrusterPwm -> DO_SET_SERVO on the channels of
                       fc_bridge.yaml, with the legacy write thinning (usv_core.fc). Nothing
                       heard for command_timeout_s: all to 1500. The motors also stay at
                       1500 with the relay off and for relay_settle_s after it came on
  /usv/nav_status      usv_interfaces/NavStatus: with transmitter_in_manual, MANUAL (and a
                       silent navigator) means 1500 for release_s and then no more writes:
                       the transmitter drives (usv_core.fc.Outputs). AUTO takes it back
  /usv/set_relay       std_srvs/SetBool; sent again until RELAY_STATUS agrees (usv_core.relay)
  /usv/emergency_stop  std_srvs/Trigger: 1500 at once and relay off; the FC is not disarmed

outputs (parameter, default FALSE): only with it are thrusters written, the relay switched on
and the FC put into MANUAL (as legacy did). Without it the node listens, and still takes an
emergency stop and relay off. It never arms.

Every 5 s the log says mode, armed, GPS, compass, battery and what the FC has on our output
channels (SERVO_OUTPUT_RAW: the FC's word, not what was sent). The FC's own messages
(STATUSTEXT) and refused commands (COMMAND_ACK) are logged too. No heartbeat for LINK_LOST_S
ends the node; the launch starts it again.

The FC HOLDS the last value it got: if this computer or the cable dies while driving, only the
relay (transmitter) stops the boat.

Topic and service names are relative to the boat's namespace: /usv/... is /azure/... on Azure.
"""

import glob
import os
import threading
import time

os.environ.setdefault('MAVLINK20', '1')        # RELAY_STATUS (376) is not in MAVLink 1

from pymavlink import mavutil  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import NavSatFix, NavSatStatus  # noqa: E402
from std_msgs.msg import Float32, Int8  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from usv_core import fc  # noqa: E402
from usv_core.relay import RelayRetry  # noqa: E402
from usv_interfaces.msg import NavStatus, ThrusterPwm  # noqa: E402

from usv_nodes.node_time import NodeTime  # noqa: E402

FIELDS = ('rear_left', 'rear_right', 'front_left', 'front_right', 'steer')
RELAY_STATUS_ID = 376
RC_RECEIVER = 65536                    # MAV_SYS_STATUS_SENSOR_RC_RECEIVER
LINK_LOST_S = 5.0
RELAY_MAX_AGE_S = 3.0
REPORT_S = 5.0
FIX_NAMES = {0: 'no GPS', 1: 'no fix', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK float',
             6: 'RTK fixed'}


def find_port():
    """
    Return the flight controller's MAVLink port.

    A Cube shows two ports (if00 = MAVLink, if02 = the second one); by-id names keep their
    meaning whatever is plugged in, ttyACM0 (legacy) does not.
    """
    ports = sorted(p for p in glob.glob('/dev/serial/by-id/*')
                   if any(n in p.lower() for n in ('cube', 'ardupilot', 'hex')))
    ports = [p for p in ports if p.endswith('if00')] or ports
    ports = ports or sorted(glob.glob('/dev/ttyACM*'))
    if not ports:
        raise RuntimeError('no flight controller: nothing in /dev/serial/by-id, no ttyACM')
    return ports[0]


class FcBridge(Node):

    def __init__(self):
        super().__init__('fc_bridge')
        p = self.declare_parameter
        port = p('port', '').value or find_port()
        baud = p('baud', 57600).value
        stream_hz = p('stream_hz', 5).value
        self.outputs_on = p('outputs', False).value
        self.relay_instance = p('relay_instance', 0).value
        hand_over = p('transmitter_in_manual', False).value
        release_s = p('release_s', 1.0).value
        self.outputs = fc.Outputs(
            {n: p(f'channel_{n}', 0).value for n in FIELDS},
            timeout_s=p('command_timeout_s', 0.5).value,
            min_delta_us=p('min_pwm_delta_us', 3).value,
            refresh_s=p('servo_refresh_s', 0.5).value,
            settle_s=p('relay_settle_s', 10.0).value,
            wait_for_relay=p('motors_wait_for_relay', True).value,
            release_s=release_s if hand_over else None)
        if min(self.outputs.channels.values()) < 1:
            raise RuntimeError(f'output channels not set: {self.outputs.channels}')
        self.relay = RelayRetry(log=lambda m: self.get_logger().info(m), insist_off=True)
        self.lock = threading.Lock()          # one writer on the port at a time

        self.get_logger().info(f'{port}: waiting for the flight controller')
        # The real name: pymavlink takes a ':' in it for a network address
        self.fc = mavutil.mavlink_connection(os.path.realpath(port), baud=baud)
        try:                                  # legacy: a stuck write must not hang the node
            self.fc.port.write_timeout = 0.2
        except AttributeError:
            pass
        # The autopilot's own: the Cube's ADS-B receiver sends heartbeats too, and after one of
        # those pymavlink knows neither whom to talk to (system 0) nor the vehicle's modes
        end = time.monotonic() + 10
        while True:
            msg = self.fc.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if msg is not None and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                break
            if time.monotonic() > end:
                raise RuntimeError(f'{port}: no MAVLink heartbeat within 10 s')

        self.last = {}                        # message type -> the last one
        self.heard = {'HEARTBEAT': time.monotonic()}
        self.last_gps_time = None
        self.fixes = 0
        self.last_report = time.monotonic()
        self.state = None                     # (mode, armed) last logged
        self.transmitter_drives = False       # as last logged
        self.failure = None

        self.fix_pub = self.create_publisher(NavSatFix, 'fix', 10)
        self.speed_pub = self.create_publisher(Float32, 'speed', 10)
        self.heading_pub = self.create_publisher(Float32, 'heading/fc', 10)
        self.relay_pub = self.create_publisher(Int8, 'relay_state', 10)
        self.actual_pub = self.create_publisher(ThrusterPwm, 'thrusters/actual', 10)
        self.create_subscription(ThrusterPwm, 'thrusters/pwm', self.on_pwm, 10)
        self.create_subscription(NavStatus, 'nav_status', self.on_nav_status, 10)
        self.create_service(SetBool, 'set_relay', self.on_set_relay)
        self.create_service(Trigger, 'emergency_stop', self.on_emergency_stop)

        mav = mavutil.mavlink
        with self.lock:
            self.fc.mav.request_data_stream_send(
                self.fc.target_system, self.fc.target_component, mav.MAV_DATA_STREAM_ALL,
                stream_hz, 1)
        self.command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, RELAY_STATUS_ID, 500000)
        if self.outputs_on:
            self.write(self.outputs.neutral(time.monotonic()))
            self.set_manual()

        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.listen, name='mavlink', daemon=True)
        self.thread.start()
        steady = NodeTime(self).clock         # the watch goes on when the clock is set
        self.create_timer(0.02, self.tick, clock=steady)
        self.create_timer(0.5, self.publish_relay, clock=steady)
        self.get_logger().info(
            f'fc_bridge ready: system {self.fc.target_system}, channels '
            f'{self.outputs.channels}, outputs '
            f'{"ON" if self.outputs_on else "OFF: listening only"}')

    # ------------------------------------------------------------------ to the FC
    def command(self, number, *params):
        params = (list(params) + [0] * 7)[:7]
        try:
            with self.lock:
                self.fc.mav.command_long_send(self.fc.target_system,
                                              self.fc.target_component, number, 0, *params)
        except Exception as e:                # legacy: one failed write must not stop the rest
            self.get_logger().warn(f'write failed: {e}', throttle_duration_sec=1.0)

    def write(self, writes):
        for channel, pwm in writes:
            self.command(mavutil.mavlink.MAV_CMD_DO_SET_SERVO, channel, pwm)

    def set_manual(self):
        modes = self.fc.mode_mapping() or {}
        if 'MANUAL' not in modes:
            self.get_logger().warn(f'the FC has no MANUAL mode: {sorted(modes)}')
            return
        with self.lock:
            self.fc.mav.set_mode_send(
                self.fc.target_system, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                modes['MANUAL'])

    def on_pwm(self, msg):
        if not self.outputs_on:
            return
        try:
            self.write(self.outputs.command({n: getattr(msg, n) for n in FIELDS},
                                            time.monotonic(), force=msg.force))
        except ValueError as e:
            self.get_logger().error(f'ThrusterPwm left out, {e}', throttle_duration_sec=1.0)

    def on_nav_status(self, msg):
        self.outputs.manual(msg.manual)

    def tick(self):
        if self.failure is not None:
            raise self.failure                # ends the node; launch starts it again
        now = time.monotonic()
        silence = now - self.heard['HEARTBEAT']
        if silence > LINK_LOST_S:
            raise RuntimeError(f'no heartbeat from the flight controller for {silence:.0f} s')
        if self.outputs_on:
            was = self.outputs.silent
            if self.outputs.relay(self.relay_state(), now):
                self.get_logger().info(f'relay ON: the motors stay at {fc.NEUTRAL} for '
                                       f'{self.outputs.settle_s:.0f} s')
            self.write(self.outputs.tick(now))
            if self.outputs.silent and not was:
                self.get_logger().warn(f'no ThrusterPwm for {self.outputs.timeout_s} s: '
                                       f'outputs to {fc.NEUTRAL}')
            if self.outputs.released != self.transmitter_drives:
                self.transmitter_drives = self.outputs.released
                self.get_logger().info(
                    'the transmitter drives: nothing is written to the motors'
                    if self.transmitter_drives else 'the navigator drives')
        want = self.relay.update(self.relay_state(), now)
        if want is not None:
            self.command(mavutil.mavlink.MAV_CMD_DO_SET_RELAY, self.relay_instance, want)
        if now - self.last_report >= REPORT_S:
            self.report(now)

    # ------------------------------------------------------------------ services
    def on_set_relay(self, request, response):
        if request.data and not self.outputs_on:
            response.success = False
            response.message = 'listening only (outputs is false): the relay stays off'
            self.get_logger().warn(response.message)
            return response
        self.relay.request(request.data)
        response.success = True
        response.message = f'relay {"on" if request.data else "off"} asked for'
        return response

    def on_emergency_stop(self, request, response):
        self.write(self.outputs.neutral(time.monotonic()))
        self.relay.request(False)
        response.success = True
        response.message = 'emergency stop: outputs 1500, relay off asked for'
        self.get_logger().warn(response.message)
        return response

    # ------------------------------------------------------------------ from the FC
    def listen(self):
        while not self.stopping.is_set():
            try:
                msg = self.fc.recv_match(blocking=True, timeout=0.2)
                if msg is not None and msg.get_srcSystem() == self.fc.target_system:
                    self.on_message(msg)
            except Exception as e:
                if not self.stopping.is_set():
                    self.failure = RuntimeError(f'the link to the flight controller: {e!r}')
                return

    def on_message(self, msg):
        kind = msg.get_type()
        self.last[kind] = msg
        if kind != 'HEARTBEAT':
            self.heard[kind] = time.monotonic()
        handler = getattr(self, 'got_' + kind.lower(), None)
        if handler is not None:
            handler(msg)

    def got_heartbeat(self, msg):
        if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            return                            # a transmitter's or camera's, not the FC's
        self.heard['HEARTBEAT'] = time.monotonic()
        armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        state = (mavutil.mode_string_v10(msg), armed)
        if state != self.state:
            self.state = state
            self.get_logger().info(f'FC: mode {state[0]}, '
                                   f'{"ARMED" if armed else "disarmed"}')

    def got_gps_raw_int(self, msg):
        if msg.time_usec == self.last_gps_time:
            return                            # the same fix again
        self.last_gps_time = msg.time_usec
        self.fixes += 1
        out = NavSatFix()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'gps'
        out.status.status = fc.gps_status(msg.fix_type)
        out.status.service = NavSatStatus.SERVICE_GPS
        out.latitude, out.longitude, out.altitude = fc.position(msg.lat, msg.lon, msg.alt)
        accuracy = getattr(msg, 'h_acc', 0) / 1000.0        # mm; 0 = not told
        if accuracy > 0:
            var = accuracy ** 2
            out.position_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, 4.0 * var]
            out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.fix_pub.publish(out)

    def got_vfr_hud(self, msg):
        speed = fc.ground_speed(msg.groundspeed)
        if speed is not None:
            self.speed_pub.publish(Float32(data=speed))

    def got_global_position_int(self, msg):
        heading = fc.heading_deg(msg.hdg)
        if heading is not None:
            self.heading_pub.publish(Float32(data=heading))

    def got_servo_output_raw(self, msg):
        if getattr(msg, 'port', 0) != 0:
            return                            # outputs 17 to 32
        out = ThrusterPwm()
        out.header.stamp = self.get_clock().now().to_msg()
        for name, channel in self.outputs.channels.items():
            setattr(out, name, getattr(msg, f'servo{channel}_raw', 0))
        self.actual_pub.publish(out)

    def got_statustext(self, msg):
        text = msg.text if isinstance(msg.text, str) else msg.text.decode(errors='replace')
        self.get_logger().info(f'FC says: {text.rstrip(chr(0))}')

    def got_command_ack(self, msg):
        if msg.result not in (mavutil.mavlink.MAV_RESULT_ACCEPTED,
                              mavutil.mavlink.MAV_RESULT_IN_PROGRESS):
            self.get_logger().warn(f'the FC refused command {msg.command} (result '
                                   f'{msg.result})', throttle_duration_sec=2.0)

    # ------------------------------------------------------------------ to the boat
    def relay_state(self):
        msg = self.last.get('RELAY_STATUS')
        if msg is None or time.monotonic() - self.heard['RELAY_STATUS'] > RELAY_MAX_AGE_S:
            return None
        return fc.relay_state(msg.present, msg.on, self.relay_instance)

    def publish_relay(self):
        state = self.relay_state()
        self.relay_pub.publish(Int8(data=-1 if state is None else state))

    def report(self, now):
        took, self.last_report = now - self.last_report, now
        rate, self.fixes = self.fixes / took, 0
        parts = [f'{self.state[0]} {"ARMED" if self.state[1] else "disarmed"}'
                 if self.state else 'no heartbeat yet']
        gps = self.last.get('GPS_RAW_INT')
        if gps is None:
            parts.append('GPS: nothing')
        else:
            acc = getattr(gps, 'h_acc', 0) / 1000.0
            parts.append(f'GPS {FIX_NAMES.get(gps.fix_type, gps.fix_type)}, '
                         f'{gps.satellites_visible} satellites, {rate:.1f} Hz'
                         + (f', +-{acc:.1f} m' if acc else ''))
        where = self.last.get('GLOBAL_POSITION_INT')
        heading = fc.heading_deg(where.hdg) if where is not None else None
        parts.append('EKF heading ' + ('nothing' if heading is None else f'{heading:.0f} deg'))
        power = self.last.get('SYS_STATUS')
        if power is not None and power.voltage_battery not in (0, fc.UNKNOWN_16):
            parts.append(f'{power.voltage_battery / 1000.0:.1f} V')
        parts.append('relay ' + {None: '?', 0: 'off', 1: 'on'}[self.relay_state()])
        # Of the RECEIVER: it goes on sending its stored values when the transmitter is off (seen
        # on Azure, 2026-12-23 and 30). That the transmitter is on shows only in values that move
        if power is not None:
            parts.append('receiver ' + (
                'not heard yet' if not power.onboard_control_sensors_present & RC_RECEIVER else
                'OK' if power.onboard_control_sensors_health & RC_RECEIVER else 'LOST'))
        rc = self.last.get('RC_CHANNELS')
        if rc is not None:
            parts.append('RC 1 2 3 7: ' + (' '.join(
                str(getattr(rc, f'chan{ch}_raw')) for ch in (1, 2, 3, 7))
                if rc.chancount else 'none'))
        servo = self.last.get('SERVO_OUTPUT_RAW')
        if servo is not None:
            parts.append('outputs ' + ' '.join(
                str(getattr(servo, f'servo{ch}_raw', '?'))
                for ch in self.outputs.channels.values()))
        self.get_logger().info('; '.join(parts))

    def stop(self):
        if self.outputs_on:
            self.write(self.outputs.neutral(time.monotonic()))
        self.stopping.set()
        self.thread.join(timeout=1.0)
        self.fc.close()


def main(args=None):
    rclpy.init(args=args)
    node = FcBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
