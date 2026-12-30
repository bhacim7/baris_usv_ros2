"""
telemetry_bridge: the boat's end of the GCS link, over the Ubiquiti network and the RFD900x.

Replaces the legacy telem_process (and the command part of nav_process). The protocol is
the 2026 one (usv_core.gcs_link); what is new is that it runs over two links at once and
every packet goes over both (RoboBoat 2027, step 5a):

  telemetry  every broadcast_s (and at once when a command was done, so the GCS sees its
             ack quickly): the 2026 short-key packet; waypoint mini packets replace a tick
             when the waypoints change and every waypoint_refresh_s
  commands   a command addressed to this boat (target_id = the boat profile's number) is
             done once, whichever link brings it first (gcs_link.CommandFilter), and acked
             (aq in the telemetry) once its service has answered

  GCS command       service called (relative to the boat's namespace)
  set_manual        set_manual (std_srvs/SetBool)
  set_task          set_task (usv_interfaces/SetTask)
  set_gps           set_waypoint (usv_interfaces/SetWaypoint)
  set_target_color  set_target_color (usv_interfaces/SetTargetColor)
  set_relay         set_relay (std_srvs/SetBool; fc_bridge, sim: sim_bridge)
  emergency_stop    emergency_stop (fc_bridge / sim_bridge) and navigator/emergency_stop
  task              no service: published on task_request (usv_interfaces/TaskRequest)
                    for the mission manager (2027: judges' and operator's tasks)
  report_ack        the GCS has a report (n): it is not resent (no service)
  others            acked and ignored (report_status: telemetry runs on its own clock;
                    manual_control: the 2026 boat ignored it too)

Reports: the run's (task_report, usv_interfaces/TaskReport) go out as report packets
(gcs_link.report_packet) beside the telemetry, resent until the GCS acks them.

Boat to boat (2027 step 12): the telemetry also goes to the other boats' Ubiquiti ends
(peers; over the RFD they hear it anyway, one channel), and theirs comes in: each new
packet from another boat is published on `peers` (usv_interfaces/Peer): where it is, what
it does, what it has finished with (kd: the navigator waits on it, start_after). No extra
packet on the air: the telemetry is the message.

A packet that came broken does not fit its checksum and is not seen here (gcs_link.LineReader);
one that makes no sense is left out with a warning and not acked, so the GCS resends it: it must
not take the node down.

Subscribes: nav_status, thrusters/pwm, fix, heading, speed, relay_state, perception/fps,
sensor_fault, mission/waypoints. Publishes: task_request, peers. Links: udp_listen_port /
gcs_host:gcs_port and the peers' addresses (Ubiquiti; off when there is neither) and
serial_port at serial_baud (RFD; empty = off; unplugged, it is opened again when it is back).
peers: 'name=number[@host:port],...', every boat of the fleet (this one is left out by its
number), e.g. azure=1@192.168.1.11:15601,marine=2@192.168.1.12:15602.
"""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float32, Int8, String
from std_srvs.srv import SetBool, Trigger
from usv_core import gcs_link, version
from usv_interfaces.msg import (NavStatus, Peer, TaskReport, TaskRequest, ThrusterPwm,
                                WaypointArray)
from usv_interfaces.srv import SetTargetColor, SetTask, SetWaypoint

from usv_nodes.node_time import NodeTime

IN_FLIGHT_S = 3.0                 # a service that has not answered for this long: try again
CODE_S = 10.0                     # which code runs goes with the telemetry this often
COUNTS_S = 30.0                   # what the links carried goes to the log this often


class TelemetryBridge(Node):

    def __init__(self):
        super().__init__('telemetry_bridge')
        p = self.declare_parameter
        self.boat = int(p('boat_number', 1).value)
        self.period = float(p('broadcast_s', 0.3).value)
        self.wp_refresh = float(p('waypoint_refresh_s', 10.0).value)
        links = []
        fleet, addresses = {}, []
        for entry in str(p('peers', '').value).split(','):
            if not entry.strip():
                continue
            try:
                name, number, address = gcs_link.parse_peer(entry)
            except ValueError as e:
                self.get_logger().error(f'peers: {e}; left out')
                continue
            if number != self.boat:
                fleet[number] = name
                if address is not None:
                    addresses.append(address)
        gcs_host = p('gcs_host', '').value
        udp_to = ([(gcs_host, p('gcs_port', 15600).value)] if gcs_host else []) + addresses
        if udp_to:
            try:
                links.append(gcs_link.UdpLink(p('udp_listen_port', 15601).value, udp_to))
            except OSError as e:
                self.get_logger().error(f'Ubiquiti link: {e}; going on without it')
        serial_port = p('serial_port', '').value
        if serial_port:
            # Not there, or gone while the boat runs: the link itself opens it when it is back
            try:
                links.append(gcs_link.SerialLink(
                    serial_port, p('serial_baud', 115200).value, must_open=False))
            except ValueError as e:   # a speed there is not
                self.get_logger().error(f'RFD {e}; going on without it')
        self.links = gcs_link.Links(links)
        self.older = 0                # lines from older software so far
        self.lost = {}                # link name -> why it is gone, as last logged
        self.filter = gcs_link.CommandFilter()
        self.in_flight = None         # cq whose service call has not answered yet ...
        self.in_flight_t = 0.0        # ... and since when
        self.state = {}
        self.q = 0
        self.waypoints, self.wp_sent, self.wp_sent_t, self.wp_cycle = {}, {}, 0.0, 0
        self.acked = -1
        self.peers = gcs_link.Peers(self.boat, fleet)
        self.told = []                # our finished tasks, as last logged

        self.create_subscription(NavStatus, 'nav_status', self.on_status, 10)
        self.create_subscription(ThrusterPwm, 'thrusters/pwm', self.on_pwm, 10)
        self.create_subscription(NavSatFix, 'fix', self.on_fix, 10)
        self.create_subscription(Float32, 'heading', self.on_value('heading'), 10)
        self.create_subscription(Float32, 'speed', self.on_value('speed'), 10)
        self.create_subscription(Float32, 'perception/fps', self.on_value('fps'), 10)
        self.create_subscription(Int8, 'relay_state', self.on_value('relay'), 10)
        self.create_subscription(String, 'sensor_fault', self.on_value('sensor_fault'), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(WaypointArray, 'mission/waypoints', self.on_waypoints,
                                 latched)
        self.task_pub = self.create_publisher(TaskRequest, 'task_request', 10)
        self.peer_pub = self.create_publisher(Peer, 'peers', 10)
        # The run's reports: sent to the GCS with the telemetry, resent until it acks them
        self.reports = gcs_link.ReportSender()
        self.create_subscription(TaskReport, 'task_report', self.on_report, 10)
        self.srv_clients = {
            'set_manual': self.create_client(SetBool, 'set_manual'),
            'set_task': self.create_client(SetTask, 'set_task'),
            'set_gps': self.create_client(SetWaypoint, 'set_waypoint'),
            'set_target_color': self.create_client(SetTargetColor, 'set_target_color'),
            'set_relay': self.create_client(SetBool, 'set_relay'),
            'emergency_stop': self.create_client(Trigger, 'emergency_stop'),
            'nav_emergency_stop': self.create_client(Trigger, 'navigator/emergency_stop'),
        }
        self.code, self.code_sent = version.code_version()[0], -math.inf
        steady = NodeTime(self).clock
        self.create_timer(0.02, self.poll, clock=steady)
        self.create_timer(self.period, self.broadcast, clock=steady)
        # Commands that did not come (2026-12-30): nothing arrived, or nothing readable?
        self.create_timer(COUNTS_S, lambda: self.get_logger().info(self.links.counts()),
                          clock=steady)
        self.get_logger().info(f'code: {version.describe()}')
        names = ', '.join(link.name for link in self.links.links) or 'NONE'
        self.get_logger().info(f'telemetry_bridge: boat {self.boat}, links {names}, '
                               f'telemetry every {self.period:.1f} s on each')
        if self.peers.names:
            heard = ', '.join(f'{n} ({k})' for k, n in sorted(self.peers.names.items()))
            self.get_logger().info(f'IVC: listening to {heard}')

    # ------------------------------------------------------------------ boat state
    def on_status(self, m):
        self.state.update(task=m.task_state, manual=m.manual, target_lat=m.target_latitude,
                          target_lon=m.target_longitude, target_dist=m.target_distance_m,
                          advised_course=m.advised_course_deg, angle_error=m.angle_error_deg,
                          control_error=m.control_error_deg, target_color=m.target_color,
                          target_color_source=m.target_color_source,
                          task_queue=list(m.task_queue), tasks_done=list(m.tasks_done),
                          found=list(m.found))
        new = [t for t in m.tasks_done if t not in self.told]
        if new and self.peers.names:
            self.get_logger().info(f'IVC: telling the other boats {", ".join(new)} finished')
        self.told = list(m.tasks_done)

    def on_pwm(self, m):
        self.state['pwm'] = {'rear_left': m.rear_left, 'rear_right': m.rear_right,
                             'front_left': m.front_left, 'front_right': m.front_right,
                             'steer': m.steer}

    def on_fix(self, m):
        self.state.update(lat=m.latitude, lon=m.longitude)

    def on_value(self, key):
        def store(m):
            self.state[key] = m.data
        return store

    def on_report(self, m):
        lat = m.latitude if math.isfinite(m.latitude) else None
        lon = m.longitude if math.isfinite(m.longitude) else None
        self.reports.add({'id': m.report_id, 'task': m.task, 'type': m.type, 'lat': lat,
                          'lon': lon, 'fields': dict(zip(m.keys, m.values))})

    def on_waypoints(self, m):
        self.waypoints = {w.index: (w.latitude, w.longitude) for w in m.waypoints}

    def on_peer(self, link, obj):
        peer = self.peers.take(obj, time.monotonic())
        if peer is None:
            return
        for task in peer['new_done']:
            self.get_logger().info(f'IVC: {peer["name"]} says {task} finished ({link})')
        msg = Peer(number=peer['number'], name=peer['name'], link=link,
                   latitude=float(peer['lat']), longitude=float(peer['lon']),
                   heading_deg=float(peer['heading']), task=peer['task'],
                   tasks_done=peer['done'], task_queue=peer['left'], found=peer['found'])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.peer_pub.publish(msg)

    # ------------------------------------------------------------------ commands
    def say_lost(self):
        for link in self.links.links:
            lost = getattr(link, 'lost', '')
            if bool(lost) != bool(self.lost.get(link.name, '')):
                if lost:
                    self.get_logger().error(f'{link.name} LOST: {lost}; it is opened again '
                                            'when it is back')
                else:
                    self.get_logger().info(f'{link.name} is back')
            self.lost[link.name] = lost

    def poll(self):
        got = self.links.read()
        self.say_lost()
        if self.links.older() > self.older:
            self.older = self.links.older()
            self.get_logger().error('packets without a checksum: the GCS or the other boat runs '
                                    'older software and is NOT heard (git pull there)',
                                    throttle_duration_sec=5.0)
        for link, obj in got:
            try:
                self.take(link, obj)
            except Exception as e:     # noqa: B902 (whatever the radio made of it)
                self.get_logger().warn(f'unreadable packet ({link}), left out: {e!r}',
                                       throttle_duration_sec=2.0)

    def take(self, link, obj):
        if 'cmd' not in obj:
            self.on_peer(link, obj)   # another boat's telemetry; else an echo
            return
        target = obj.get('target_id')
        if target is not None and int(target) != self.boat:
            self.get_logger().info(f'GCS ({link}): {obj["cmd"]} is for boat {target}, not us',
                                   throttle_duration_sec=5.0)
            return                    # the radio is shared: not for us
        cq = obj.get('cq')
        if cq is not None and cq == self.in_flight and \
                time.monotonic() - self.in_flight_t < IN_FLIGHT_S:
            return                    # its copy from the other link, still being done
        if not self.filter.is_new(cq):
            return                    # done already (the ack is on its way)
        self.do(obj, cq, link)

    def do(self, obj, cq, link):
        cmd = obj['cmd']
        calls = []
        if cmd == 'set_manual':
            calls.append(('set_manual', SetBool.Request(data=bool(obj.get('value')))))
        elif cmd == 'set_task':
            calls.append(('set_task', SetTask.Request(task=str(obj.get('task_name', '')))))
        elif cmd == 'set_gps':
            calls.append(('set_gps', SetWaypoint.Request(
                index=int(obj.get('index', 0)), latitude=float(obj.get('lat', 0.0)),
                longitude=float(obj.get('lon', 0.0)))))
        elif cmd == 'set_target_color':
            calls.append(('set_target_color',
                          SetTargetColor.Request(color=str(obj.get('color', '')))))
        elif cmd == 'set_relay':
            calls.append(('set_relay', SetBool.Request(data=bool(obj.get('value')))))
        elif cmd == 'emergency_stop':
            calls += [('emergency_stop', Trigger.Request()),
                      ('nav_emergency_stop', Trigger.Request())]
        elif cmd == 'report_ack':
            self.reports.ack(obj.get('n', -1))     # the GCS has the report: stop resending
            self.finish(cq)
            return
        elif cmd == 'task':
            try:
                fields = gcs_link.task_request(obj)
            except ValueError as e:
                self.get_logger().warn(f'GCS ({link}): task refused: {e}')
                self.finish(cq)       # acked: resending the same bad command helps nobody
                return
            msg = TaskRequest(**fields)
            msg.header.stamp = self.get_clock().now().to_msg()
            self.task_pub.publish(msg)
            self.get_logger().info(
                f'GCS ({link}): task {msg.task}{" URGENT" if msg.urgent else ""} from '
                f'{msg.source} {dict(zip(msg.keys, msg.values))} cq {cq}')
            self.finish(cq)
            return
        self.get_logger().info(f'GCS ({link}): {cmd} {obj.get("value", "")} cq {cq}')
        if not calls:
            self.finish(cq)           # nothing to call: done
            return
        ready = [(name, req) for name, req in calls if self.srv_clients[name].service_is_ready()]
        if not ready:
            self.get_logger().warn(f'{cmd}: no service yet; the GCS will resend',
                                   throttle_duration_sec=2.0)
            return
        self.in_flight, self.in_flight_t = cq, time.monotonic()
        left = {'n': len(ready)}
        # An emergency stop is two services. With one of the nodes just starting again the other
        # is told at once, but no ack: the GCS sends it again until both have done it
        missing = [name for name, _ in calls if name not in dict(ready)]
        if missing:
            self.get_logger().error(f'{cmd}: {", ".join(missing)} not there yet; the GCS will '
                                    'resend', throttle_duration_sec=1.0)

        def answered(future, name):
            left['n'] -= 1
            try:
                res = future.result()
                if not getattr(res, 'success', True):
                    self.get_logger().warn(f'{name}: {getattr(res, "message", "")}')
            except Exception as e:     # noqa: B902 (a failed call must not stop the bridge)
                self.get_logger().error(f'{name}: {e}')
            if left['n'] > 0:
                return
            if missing:
                self.in_flight = None     # its next copy is taken at once
            else:
                self.finish(cq)

        for name, req in ready:
            self.srv_clients[name].call_async(req).add_done_callback(
                lambda f, n=name: answered(f, n))

    def finish(self, cq):
        self.filter.done(cq)
        if cq == self.in_flight:      # not one that an emergency stop has overtaken
            self.in_flight = None
        if self.filter.last != self.acked:
            self.broadcast()          # fast ack

    # ------------------------------------------------------------------ telemetry
    def broadcast(self):
        now = time.monotonic()
        packet = None
        if self.waypoints and (self.waypoints != self.wp_sent
                               or now - self.wp_sent_t >= self.wp_refresh):
            index = sorted(self.waypoints)[self.wp_cycle % len(self.waypoints)]
            lat, lon = self.waypoints[index]
            packet = {'i': self.boat, 'q': self.q, 'w': index, 'wa': round(lat, 6),
                      'wo': round(lon, 6)}
            self.wp_cycle += 1
            if self.wp_cycle % len(self.waypoints) == 0:
                self.wp_sent, self.wp_sent_t = dict(self.waypoints), now
        if packet is None or self.filter.last != self.acked:
            try:
                packet = gcs_link.telemetry(self.state, self.boat, self.q, self.filter.last)
                if self.code and now - self.code_sent >= CODE_S:
                    packet['cv'], self.code_sent = self.code, now
            except (TypeError, ValueError) as e:
                # A bad value must not take the link down (the boat would go deaf to the
                # GCS, emergency stop included): skip this packet, say so
                self.get_logger().error(f'telemetry packet: {e}', throttle_duration_sec=5.0)
                return
            self.acked = self.filter.last
        self.links.send(packet)
        self.q = (self.q + 1) % gcs_link.SEQ_MOD
        report = self.reports.due(now)
        if report is not None:
            self.links.send(gcs_link.report_packet(self.boat, self.q, report))
            self.q = (self.q + 1) % gcs_link.SEQ_MOD

    def destroy_node(self):
        self.links.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
