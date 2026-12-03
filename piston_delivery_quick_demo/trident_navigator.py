#!/usr/bin/env python3
"""
trident_navigator.py - Your team's TridentNavigator, updated for the delivery handshake.

Course geometry, distances, turn angles, speeds and the three branch routes are
UNCHANGED. What changed is when the robot is allowed to move and how it reports.

Launch (delivery mode, default):
    python3 trident_navigator.py
Launch (original test routes, never used for unloading):
    python3 trident_navigator.py --ros-args -p mode:=test

Message contract: see delivery_protocol.py (shared with delivery_controller.py).
"""

import math
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from irobot_create_msgs.action import DriveDistance, RotateAngle
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

import delivery_protocol as P

STATUS_NAMES = {GoalStatus.STATUS_SUCCEEDED: "succeeded", GoalStatus.STATUS_ABORTED: "aborted",
                GoalStatus.STATUS_CANCELED: "canceled", GoalStatus.STATUS_UNKNOWN: "unknown"}


class TridentNavigator(Node):

    def __init__(self):
        super().__init__('trident_navigator')

        # --- Parameters (new) ---
        self.declare_parameter('mode', 'delivery')               # 'delivery' or 'test'
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('controller_timeout_s', 2.0)
        self.declare_parameter('request_topic', P.TOPIC_REQUEST)
        self.declare_parameter('status_topic', P.TOPIC_NAV_STATUS)
        self.declare_parameter('unload_topic', P.TOPIC_UNLOAD_STATUS)
        # GREEN station route (new). The green station REPLACES the original blue station, so by
        # default green uses the existing blue branch moves exactly (same distances, turn angles,
        # speeds and return path). Other options, only if the course changes:
        #   green_route:=none         -> green requests are refused with a reason
        #   green_route:=blue_branch  -> DEFAULT: green station is where the BLUE station was
        #   green_route:=custom       -> use green_steps: comma-separated L90 / R90 / D<metres>
        #                                (the existing LEFT_90 / RIGHT_90 turns and straight drives),
        #                                measured by the team from the intersection (facing North) to
        #                                the green station. The 180-degree turnaround is added automatically.
        self.declare_parameter('green_route', 'blue_branch')
        self.declare_parameter('green_steps', '')
        self.mode = self.get_parameter('mode').value
        self.green_route = str(self.get_parameter('green_route').value or '').strip().lower()
        self.green_steps_text = str(self.get_parameter('green_steps').value or '').strip()
        self.ctrl_timeout = float(self.get_parameter('controller_timeout_s').value)

        # --- COURSE DIMENSIONS (in meters) --- (unchanged)
        self.stem_dist = 1.0          # Start to 4-way intersection
        self.straight_branch = 1.0    # Intersection straight to Red
        self.side_out_dist = 1.0      # Intersection left/right out to side lane
        self.side_up_dist = 1.0       # Side lane forward up to Blue/Yellow

        # --- EXPLICIT ROS 2 TURN ANGLES (Right-Hand Rule) --- (unchanged)
        self.LEFT_90 = math.pi / 2.0    # +1.5708 rad = Counter-Clockwise (LEFT)
        self.RIGHT_90 = -math.pi / 2.0  # -1.5708 rad = Clockwise (RIGHT)
        self.TURN_180 = math.pi         # +3.1416 rad = 180-degree turnaround

        # Speeds & Timers (speeds unchanged; the two waits are now used in TEST mode only)
        self.drive_speed = 0.20       # meters/sec
        self.turn_speed = 0.45        # radians/sec
        self.unload_wait_sec = 3.0    # TEST MODE ONLY - delivery mode waits for the controller instead
        self.read_wait_sec = 2.0      # TEST MODE ONLY

        self.green_steps, green_error = self.parse_green_route()
        if green_error:
            self.get_logger().error('GREEN ROUTE NOT USABLE: %s' % green_error)
        self.stations = ['red', 'yellow', 'blue'] + (['green'] if self.green_steps is not None else [])

        # --- Navigation state (new) ---
        self.lock = threading.Lock()
        self.phase = P.NAV_IDLE if self.mode == 'delivery' else P.NAV_TEST_MODE
        self.location = 'start'
        self.current_req = None
        self.station = None
        self.detail = ''
        self.is_busy = False
        self.abort_event = threading.Event()
        self.gate = P.RequestGate(heartbeat_timeout_s=self.ctrl_timeout)
        self.ctrl_status = None
        self.ctrl_time = None
        self.odom_twist = None
        self.odom_time = None
        self.jobs = queue.Queue()

        # Action clients (unchanged names)
        self.drive_client = ActionClient(self, DriveDistance, '/drive_distance')
        self.rotate_client = ActionClient(self, RotateAngle, '/rotate_angle')

        # Topics
        self.color_sub = self.create_subscription(
            String, self.get_parameter('request_topic').value, self.color_callback, 10)
        self.status_pub = self.create_publisher(String, self.get_parameter('status_topic').value, 10)
        self.unload_sub = self.create_subscription(
            String, self.get_parameter('unload_topic').value, self.unload_callback, 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.odom_callback, qos_profile_sensor_data)

        self.get_logger().info('Waiting for Create 3 movement action servers...')
        while not self.drive_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('/drive_distance not available yet - is the Create 3 running?')
        while not self.rotate_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn('/rotate_angle not available yet - is the Create 3 running?')

        self.heartbeat_timer = self.create_timer(P.HEARTBEAT_PERIOD_S, self.publish_heartbeat)
        self.worker = threading.Thread(target=self.worker_loop, daemon=True)
        self.worker.start()
        if self.mode == 'test':
            self.get_logger().info('TEST MODE. Publish "all" or "red"/"blue"/"yellow" to /target_color. '
                                   'Delivery requests are refused in this mode.')
        else:
            self.get_logger().info('DELIVERY MODE. Waiting for requests from delivery_controller.py.')

    # ------------------------------------------------------------------
    # Subscriptions
    # ------------------------------------------------------------------
    def unload_callback(self, msg: String):
        d = P.decode(msg.data)
        if d is not None and d.get('src') == 'delivery':
            with self.lock:
                self.ctrl_status = d
                self.ctrl_time = time.monotonic()

    def odom_callback(self, msg: Odometry):
        self.odom_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.odom_time = time.monotonic()

    def color_callback(self, msg: String):
        request = P.decode(msg.data)
        if request is None:
            self.legacy_command(msg.data.strip().lower())
            return
        if self.mode != 'delivery':
            self.publish_event(P.NAV_REJECTED, req=request.get('req'), detail='navigator is in TEST mode')
            return
        cmd, req = request.get('cmd'), request.get('req')
        if cmd == P.CMD_CANCEL:
            if req == self.current_req and self.phase == P.NAV_TRAVELING:
                self.abort_event.set()
            return
        with self.lock:
            status, status_time = self.ctrl_status, self.ctrl_time
        decision, detail = self.gate.evaluate(
            request, status, status_time, nav_busy=(self.phase == P.NAV_TRAVELING),
            nav_failed=(self.phase in (P.NAV_FAILED, P.NAV_CANCELLED)), current_time=time.monotonic(),
            available_stations=self.stations)
        if decision == 'accept':
            with self.lock:
                self.current_req = req
                self.phase = P.NAV_TRAVELING   # set immediately so a 2nd request is refused
                self.detail = ''
            self.publish_event(P.NAV_ACK, req=req)
            self.jobs.put((cmd, req, request.get('color')))
        elif decision == 'reack':
            self.publish_event(P.NAV_ACK, req=req, detail='duplicate')
        else:
            self.get_logger().warn('Request %s refused: %s' % (req, detail))
            self.publish_event(P.NAV_REJECTED, req=req, detail=detail)

    def legacy_command(self, cmd):
        """Original plain-text commands, TEST MODE only."""
        if self.mode != 'test':
            self.get_logger().warn('Plain command "%s" ignored: only accepted with -p mode:=test.' % cmd)
            self.publish_text('rejected_not_test_mode')
            return
        if self.phase in (P.NAV_FAILED, P.NAV_CANCELLED):
            self.get_logger().warn('A previous route failed. Restart this node after inspecting the robot.')
            self.publish_text('rejected_failed')
            return
        if self.is_busy:
            self.get_logger().warn('Currently running a path. Refusing "%s".' % cmd)
            self.publish_text('rejected_busy')
            return
        if cmd in ['all', 'run all', 'test']:
            self.is_busy = True
            self.jobs.put(('test_all', None, None))
            return
        if cmd in self.stations:
            self.is_busy = True
            self.jobs.put(('test_single', None, cmd))
            return
        self.get_logger().warn(f'Unknown command "{cmd}". Expected: all or one of {self.stations}.')

    # ------------------------------------------------------------------
    # Publishing
    # ------------------------------------------------------------------
    def publish_text(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def publish_event(self, state, req=None, detail=''):
        self.publish_text(P.nav_status_msg(state, req=req, station=self.station, location=self.location,
                                           stationary=(self.phase != P.NAV_TRAVELING), detail=detail,
                                           stations=self.stations))

    def publish_heartbeat(self):
        self.publish_event(self.phase, req=self.current_req, detail=self.detail)

    # kept for the test-mode routes (original behaviour)
    def publish_status(self, text: str):
        self.publish_text(text)

    # ------------------------------------------------------------------
    # Safety interlock with the delivery controller
    # ------------------------------------------------------------------
    def controller_allows_motion(self):
        with self.lock:
            status, t = self.ctrl_status, self.ctrl_time
        if self.mode == 'test':
            # Test routes run without the controller, but never while it reports the motor active.
            if status is not None and t is not None and time.monotonic() - t <= self.ctrl_timeout:
                if status.get('state') in P.UNL_MOTOR_ACTIVE_STATES or not status.get('motor_stopped', True):
                    return False, 'delivery controller reports the piston motor active'
            return True, ''
        return P.RequestGate.controller_allows_motion(status, t, self.ctrl_timeout, time.monotonic())

    # ------------------------------------------------------------------
    # Movement primitives - now report success/failure
    # ------------------------------------------------------------------
    def _run_action(self, client, goal, timeout_s, label):
        ok, reason = self.controller_allows_motion()
        if not ok:
            self.fail('%s refused: %s' % (label, reason))
            return False
        if self.abort_event.is_set():
            self.fail('%s skipped: request cancelled' % label, cancelled=True)
            return False
        done = threading.Event()
        holder = {}

        def on_result(rfut):
            try:
                holder['status'] = rfut.result().status
            except Exception as exc:
                holder['error'] = 'result error: %s' % exc
            done.set()

        def on_goal_response(fut):
            try:
                goal_handle = fut.result()
            except Exception as exc:
                holder['error'] = 'goal error: %s' % exc
                done.set()
                return
            if not goal_handle.accepted:
                holder['error'] = 'goal rejected'
                done.set()
                return
            holder['handle'] = goal_handle
            goal_handle.get_result_async().add_done_callback(on_result)

        client.send_goal_async(goal).add_done_callback(on_goal_response)
        deadline = time.monotonic() + timeout_s
        while not done.wait(0.1):
            problem = None
            if time.monotonic() > deadline:
                problem = 'timed out after %.0f s' % timeout_s
            elif self.abort_event.is_set():
                problem = 'cancelled'
            else:
                ok, reason = self.controller_allows_motion()
                if not ok:
                    problem = 'interlock: %s' % reason
            if problem:
                handle = holder.get('handle')
                if handle is not None:
                    handle.cancel_goal_async()
                self.fail('%s %s' % (label, problem), cancelled=(problem == 'cancelled'))
                return False
        if 'error' in holder:
            self.fail('%s %s' % (label, holder['error']))
            return False
        status = holder.get('status')
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.fail('%s finished with status %s' % (label, STATUS_NAMES.get(status, status)))
            return False
        time.sleep(0.3)
        return True

    def drive(self, distance_m: float):
        """Drive straight forward (+) or backward (-) in meters. Returns True on success."""
        goal = DriveDistance.Goal()
        goal.distance = float(distance_m)
        goal.max_translation_speed = self.drive_speed
        timeout = abs(distance_m) / self.drive_speed * 2.0 + 10.0
        return self._run_action(self.drive_client, goal, timeout, 'drive %.2f m' % distance_m)

    def rotate(self, angle_rad: float):
        """Rotate in place: (+) = LEFT (CCW), (-) = RIGHT (CW). Returns True on success."""
        goal = RotateAngle.Goal()
        goal.angle = float(angle_rad)
        goal.max_rotation_speed = self.turn_speed
        timeout = abs(angle_rad) / self.turn_speed * 2.0 + 10.0
        return self._run_action(self.rotate_client, goal, timeout, 'rotate %.2f rad' % angle_rad)

    def steps(self, *actions):
        for action in actions:
            if not action():
                return False
        return True

    def wait_stationary(self, timeout=5.0):
        """Use /odom if it is arriving; otherwise completed actions + settle time count as stationary."""
        if self.odom_time is None or time.monotonic() - self.odom_time > 1.0:
            return True
        deadline = time.monotonic() + timeout
        still_since = None
        while time.monotonic() < deadline:
            vx, wz = self.odom_twist
            if abs(vx) < 0.01 and abs(wz) < 0.02:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= 0.5:
                    return True
            else:
                still_since = None
            time.sleep(0.05)
        self.fail('robot not stationary according to odometry')
        return False

    def fail(self, detail, cancelled=False):
        with self.lock:
            if self.phase in (P.NAV_FAILED, P.NAV_CANCELLED):
                return
            self.phase = P.NAV_CANCELLED if cancelled else P.NAV_FAILED
            self.detail = detail
            self.location = 'unknown'
        self.get_logger().error('NAVIGATION %s: %s - robot stopped. Restart this node after inspecting.'
                                % (self.phase.upper(), detail))
        self.publish_event(self.phase, req=self.current_req, detail=detail)

    # ------------------------------------------------------------------
    # Route pieces (exactly the original moves, split at the station)
    # ------------------------------------------------------------------
    def start_to_intersection(self):
        return self.steps(lambda: self.drive(self.stem_dist))

    def intersection_to_station(self, color):
        """Ends AT the station after the 180-degree turnaround (facing South)."""
        if color == 'red':
            return self.steps(lambda: self.drive(self.straight_branch),
                              lambda: self.rotate(self.TURN_180))
        if color == 'blue':
            return self.steps(lambda: self.rotate(self.LEFT_90), lambda: self.drive(self.side_out_dist),
                              lambda: self.rotate(self.RIGHT_90), lambda: self.drive(self.side_up_dist),
                              lambda: self.rotate(self.TURN_180))
        if color == 'yellow':
            return self.steps(lambda: self.rotate(self.RIGHT_90), lambda: self.drive(self.side_out_dist),
                              lambda: self.rotate(self.LEFT_90), lambda: self.drive(self.side_up_dist),
                              lambda: self.rotate(self.TURN_180))
        if color == 'green' and self.green_steps is not None:
            if self.green_steps == 'blue_branch':
                return self.intersection_to_station('blue')
            return self.steps(*([self.step_action(t) for t in self.green_steps] +
                                [lambda: self.rotate(self.TURN_180)]))
        return False

    def station_to_intersection(self, color):
        """Ends at the centre intersection facing North (original direction)."""
        if color == 'red':
            return self.steps(lambda: self.drive(self.straight_branch), lambda: self.rotate(self.TURN_180))
        if color == 'blue':
            return self.steps(lambda: self.drive(self.side_up_dist), lambda: self.rotate(self.LEFT_90),
                              lambda: self.drive(self.side_out_dist), lambda: self.rotate(self.LEFT_90))
        if color == 'yellow':
            return self.steps(lambda: self.drive(self.side_up_dist), lambda: self.rotate(self.RIGHT_90),
                              lambda: self.drive(self.side_out_dist), lambda: self.rotate(self.RIGHT_90))
        if color == 'green' and self.green_steps is not None:
            if self.green_steps == 'blue_branch':
                return self.station_to_intersection('blue')
            # Retrace: already turned 180 at the station, so play the outbound steps backwards
            # with left/right swapped, then turn 180 to face North again.
            back = [('L' if k == 'R' else 'R' if k == 'L' else k, v) for k, v in reversed(self.green_steps)]
            return self.steps(*([self.step_action(t) for t in back] + [lambda: self.rotate(self.TURN_180)]))
        return False

    # --- Green route configuration (new) ---
    def parse_green_route(self):
        """Returns (steps, error). steps None = green not available."""
        if self.green_route in ('', 'none'):
            return None, 'green_route set to none - green requests will be refused'
        if self.green_route == 'blue_branch':
            return 'blue_branch', None
        if self.green_route != 'custom':
            return None, 'green_route must be blue_branch or custom, got %r' % self.green_route
        steps = []
        for token in [t.strip().upper() for t in self.green_steps_text.split(',') if t.strip()]:
            if token in ('L90', 'R90'):
                steps.append((token[0], None))
            elif token.startswith('D'):
                try:
                    dist = float(token[1:])
                except ValueError:
                    return None, 'bad drive step %r' % token
                if not 0.0 < dist <= 5.0:
                    return None, 'drive step %r outside 0..5 m' % token
                steps.append(('D', dist))
            else:
                return None, 'unknown step %r (use L90, R90, D<metres>)' % token
        if not steps:
            return None, 'green_route=custom but green_steps is empty'
        return steps, None

    def step_action(self, step):
        kind, value = step
        if kind == 'L':
            return lambda: self.rotate(self.LEFT_90)
        if kind == 'R':
            return lambda: self.rotate(self.RIGHT_90)
        return lambda: self.drive(value)

    def intersection_to_start(self):
        return self.steps(lambda: self.rotate(self.TURN_180), lambda: self.drive(self.stem_dist),
                          lambda: self.rotate(self.TURN_180))

    def to_intersection(self):
        if self.location == 'intersection':
            return True
        if self.location == 'start':
            ok = self.start_to_intersection()
        elif self.location.startswith('station:'):
            ok = self.station_to_intersection(self.location.split(':', 1)[1])
        else:
            self.fail('robot location unknown')
            return False
        if ok:
            self.location = 'intersection'
            self.station = None
        return ok

    # ------------------------------------------------------------------
    # Delivery-mode jobs
    # ------------------------------------------------------------------
    def job_goto(self, req, color):
        self.get_logger().info('=== Request %d: go to %s ===' % (req, color.upper()))
        if self.location == 'station:' + color:
            ok = True   # already parked there
        else:
            self.station = None
            ok = self.to_intersection()
            if ok:
                ok = self.intersection_to_station(color)
                if ok:
                    self.location = 'station:' + color
        if ok and self.wait_stationary():
            with self.lock:
                self.station = color
                self.phase = P.NAV_HOLDING
            self.publish_event(P.NAV_ARRIVED, req=req)
            self.get_logger().info('At %s, stationary. Holding until the delivery controller releases '
                                   'the robot with a new request.' % color.upper())

    def job_return_start(self, req):
        self.get_logger().info('=== Request %d: return to START ===' % req)
        if self.to_intersection() and self.intersection_to_start():
            self.location = 'start'
            with self.lock:
                self.phase = P.NAV_IDLE
            self.publish_event(P.NAV_AT_START, req=req)
            self.publish_status('at_start')
            self.get_logger().info('=== Back at START facing forward. ===')

    # ------------------------------------------------------------------
    # Test-mode jobs (original routes and waits)
    # ------------------------------------------------------------------
    def test_branch(self, color):
        self.get_logger().info('--- %s branch ---' % color.upper())
        if not self.intersection_to_station(color):
            return False
        self.publish_status('arrived_%s' % color)
        time.sleep(self.unload_wait_sec)
        if not self.station_to_intersection(color):
            return False
        self.publish_status('at_intersection')
        return True

    def run_full_course_thread(self):
        self.get_logger().info('=== STARTING FULL COURSE: RED -> BLUE -> YELLOW -> START ===')
        ok = self.start_to_intersection()
        for color in ('red', 'blue', 'yellow'):
            if not ok:
                break
            time.sleep(self.read_wait_sec)
            ok = self.test_branch(color)
        if ok and self.intersection_to_start():
            self.publish_status('at_start')
            self.get_logger().info('=== FULL COURSE COMPLETE! Back at START facing forward. ===')

    def run_single_from_start_thread(self, color: str):
        self.get_logger().info(f'=== SINGLE TEST ({color.upper()}) ===')
        if self.start_to_intersection():
            time.sleep(self.read_wait_sec)
            if self.test_branch(color) and self.intersection_to_start():
                self.publish_status('at_start')
                self.get_logger().info(f'=== {color.upper()} TEST COMPLETE! Back at START. ===')

    # ------------------------------------------------------------------
    def worker_loop(self):
        while rclpy.ok():
            try:
                cmd, req, color = self.jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self.abort_event.clear()
                if cmd == P.CMD_GOTO:
                    self.job_goto(req, color)
                elif cmd == P.CMD_RETURN_START:
                    self.job_return_start(req)
                elif cmd == 'test_all':
                    self.run_full_course_thread()
                elif cmd == 'test_single':
                    self.run_single_from_start_thread(color)
            except Exception as exc:
                self.fail('exception: %s' % exc)
            finally:
                self.is_busy = False
                if self.mode == 'test':
                    with self.lock:
                        if self.phase not in (P.NAV_FAILED, P.NAV_CANCELLED):
                            self.phase = P.NAV_TEST_MODE
                            self.location = 'start'


def main(args=None):
    rclpy.init(args=args)
    node = TridentNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
