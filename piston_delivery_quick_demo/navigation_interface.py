"""
navigation_interface.py - How the delivery controller talks to navigation.

Two interchangeable implementations with the same methods:

  StandaloneNavigation   you play the navigator at the terminal (no ROS needed)
  Ros2Navigation         talks to trident_navigator.py over the topics defined in
                         delivery_protocol.py (/target_color, /nav_status, /unload_status)

Methods used by the delivery sequencer
  announce(state, **info)          publish/print the controller status (motor stopped? etc.)
  stationary_ok()                  may the motor move now while the robot is at START?
  request_destination(color)       -> req id, only returns once the navigator ACKNOWLEDGED it
  wait_for_arrival(req, color)     returns when the robot is at THAT station and stationary
  holding_ok(req, color)           (ok, reason) - checked every camera frame while unloading
  request_return_start()           send the robot back to START after everything is done
  close()
"""

import collections
import threading
import time

import delivery_protocol as P


class NavigationError(Exception):
    """Navigation failed, was cancelled, timed out, went to the wrong station, or went silent."""


# ==========================================================================
# Standalone (terminal) navigation
# ==========================================================================
class StandaloneNavigation:
    def __init__(self, input_fn=input, out=print):
        self.input = input_fn
        self.out = out
        self.req = 0
        self.at_station = None

    def announce(self, state, **info):
        if state in (P.UNL_FAULT, P.UNL_UNLOADING_COMPLETE, P.UNL_ALL_COMPLETE):
            self.out("[status] %s %s" % (state, info.get("detail", "")))

    def stationary_ok(self):
        return True, ""

    def request_destination(self, color):
        self.req += 1
        self.out("\n>>> DESTINATION REQUEST #%d: the next block is %s -> take the robot to the %s "
                 "station. The piston motor is STOPPED." % (self.req, color.upper(), color.upper()))
        return self.req

    def wait_for_arrival(self, req, color, abort_check=None):
        while True:
            ans = self.input("    Which station is the robot at now and stationary? "
                             "(%s, or 'fail'): " % " / ".join(P.STATION_COLORS)).strip().lower()
            if ans == "fail":
                raise NavigationError("operator reported a navigation failure")
            if ans in P.STATION_COLORS:
                if ans != color:
                    raise NavigationError("robot is at the %s station but %s was requested" % (ans, color))
                if self.input("    Is the robot completely stationary? (y/n): ").strip().lower() == "y":
                    self.at_station = color
                    return
                self.out("    Wait until it is stationary.")

    def holding_ok(self, req, color):
        return True, ""

    def request_return_start(self):
        self.out("\n>>> All deliveries finished and the motor is stopped. The robot may return to START.")
        return None

    def wait_for_start(self, req, timeout=None):
        return True

    def close(self):
        pass


# ==========================================================================
# ROS 2 navigation adapter
# ==========================================================================
class Ros2Navigation:
    """Runs its own rclpy node ('delivery_controller') in a background thread."""

    def __init__(self, nav_cfg, log=print):
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from std_msgs.msg import String
        except ImportError as exc:
            raise NavigationError("rclpy not importable (%s). Run: source /opt/ros/jazzy/setup.bash "
                                  "before activating motor_env." % exc)
        self.cfg = nav_cfg
        self.log = log
        self._rclpy = rclpy
        self._String = String
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("delivery_controller")
        self.pub_req = self.node.create_publisher(String, nav_cfg["request_topic"], 10)
        self.pub_unl = self.node.create_publisher(String, nav_cfg["unload_status_topic"], 10)
        self.node.create_subscription(String, nav_cfg["nav_status_topic"], self._on_nav, 10)
        self.lock = threading.Lock()
        self.status = {"state": P.UNL_IDLE, "next_req": None, "active_req": None, "destination": None,
                       "color": None, "motor_stopped": True, "delivered": 0, "total": 0, "detail": ""}
        self.nav = None
        self.nav_time = None
        self.events = collections.deque(maxlen=200)
        self._req = int(time.time())   # increases across restarts, so the navigator never sees an old id
        self.node.create_timer(P.HEARTBEAT_PERIOD_S, self._publish_status)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:
            pass

    # ---- receiving -------------------------------------------------------
    def _on_nav(self, msg):
        d = P.decode(msg.data)
        if d is None:
            d = {"state": "legacy:" + msg.data.strip()}
        with self.lock:
            self.nav = d
            self.nav_time = time.monotonic()
            if d.get("state") in (P.NAV_ACK, P.NAV_REJECTED, P.NAV_ARRIVED, P.NAV_FAILED,
                                  P.NAV_CANCELLED, P.NAV_AT_START):
                self.events.append(d)

    def _nav_snapshot(self):
        with self.lock:
            return self.nav, self.nav_time

    def _nav_fresh(self):
        nav, t = self._nav_snapshot()
        if nav is None or t is None:
            return None, "no /nav_status received - is trident_navigator running in delivery mode?"
        if time.monotonic() - t > self.cfg["heartbeat_timeout_s"]:
            return None, "navigation heartbeat lost (%.1f s)" % (time.monotonic() - t)
        return nav, ""

    def _take_event(self, req, states):
        with self.lock:
            for i, e in enumerate(self.events):
                if e.get("req") == req and e.get("state") in states:
                    del self.events[i]
                    return e
        return None

    # ---- sending ---------------------------------------------------------
    def _publish_status(self):
        with self.lock:
            st = dict(self.status)
        m = self._String()
        m.data = P.unload_status_msg(**st)
        self.pub_unl.publish(m)

    def announce(self, state, **info):
        with self.lock:
            self.status["state"] = state
            self.status["motor_stopped"] = state not in P.UNL_MOTOR_ACTIVE_STATES
            for k, v in info.items():
                if k in self.status:
                    self.status[k] = v
        self._publish_status()

    def _send(self, text):
        m = self._String()
        m.data = text
        self.pub_req.publish(m)

    def _next_req(self):
        self._req += 1
        return self._req

    def _send_with_ack(self, req, text):
        deadline = time.monotonic() + self.cfg["ack_timeout_s"]
        last_reason, next_send = "", 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_send:
                self._send(text)
                next_send = time.monotonic() + 1.0
            if self._take_event(req, (P.NAV_ACK,)):
                return
            rej = self._take_event(req, (P.NAV_REJECTED,))
            if rej:
                last_reason = rej.get("detail", "")
            time.sleep(0.02)
        raise NavigationError("navigator did not acknowledge request %d within %.0f s (%s)" % (
            req, self.cfg["ack_timeout_s"], last_reason or "no reply"))

    # ---- sequencer API -----------------------------------------------------
    def stationary_ok(self):
        nav, reason = self._nav_fresh()
        if nav is None:
            return False, reason
        if nav.get("state") not in P.NAV_STATIONARY_STATES:
            return False, "navigator state is %r" % nav.get("state")
        if not nav.get("stationary"):
            return False, "navigator does not report the robot stationary"
        return True, ""

    def request_destination(self, color):
        nav, _ = self._nav_fresh()
        stations = nav.get("stations") if nav else None
        if stations is not None and color not in stations:
            raise NavigationError("the navigator has no route configured for the %s station "
                                  "(it reports routes for %s). See README section 'Green station "
                                  "route'." % (color, ", ".join(stations)))
        req = self._next_req()
        # Motor is already stopped. Authorise exactly this request id, then send it.
        self.announce(P.UNL_READY_TO_TRAVEL, next_req=req, destination=color, detail="")
        time.sleep(0.1)   # let the heartbeat reach the navigator before the request
        self._send_with_ack(req, P.goto_msg(req, color))
        self.announce(P.UNL_WAITING_FOR_NAV, active_req=req)
        return req

    def wait_for_arrival(self, req, color, abort_check=None):
        deadline = time.monotonic() + self.cfg["travel_timeout_s"]
        while time.monotonic() < deadline:
            bad = self._take_event(req, (P.NAV_FAILED, P.NAV_CANCELLED))
            if bad:
                raise NavigationError("navigation %s: %s" % (bad.get("state"), bad.get("detail", "")))
            nav, reason = self._nav_fresh()
            if nav is None:
                raise NavigationError(reason)
            if nav.get("req") == req and nav.get("state") in (P.NAV_ARRIVED, P.NAV_HOLDING):
                if nav.get("station") != color:
                    raise NavigationError("navigator reports station %r but %r was requested" % (
                        nav.get("station"), color))
                if not nav.get("stationary"):
                    raise NavigationError("navigator reports arrival but not stationary")
                return
            if nav.get("req") == req and nav.get("state") in (P.NAV_FAILED, P.NAV_CANCELLED):
                raise NavigationError("navigation %s: %s" % (nav.get("state"), nav.get("detail", "")))
            if abort_check:
                why = abort_check()
                if why:
                    raise NavigationError(why)
            time.sleep(0.05)
        raise NavigationError("robot did not arrive within %.0f s" % self.cfg["travel_timeout_s"])

    def holding_ok(self, req, color):
        nav, reason = self._nav_fresh()
        if nav is None:
            return False, reason
        if nav.get("req") != req or nav.get("state") not in (P.NAV_ARRIVED, P.NAV_HOLDING):
            return False, "navigator is no longer holding at the station (state %r, req %r)" % (
                nav.get("state"), nav.get("req"))
        if nav.get("station") != color or not nav.get("stationary"):
            return False, "navigator station/stationary status changed"
        return True, ""

    def request_return_start(self):
        req = self._next_req()
        self.announce(P.UNL_ALL_COMPLETE, next_req=req, destination=None)
        time.sleep(0.1)
        self._send_with_ack(req, P.return_start_msg(req))
        return req

    def wait_for_start(self, req, timeout=None):
        deadline = time.monotonic() + (timeout or self.cfg["travel_timeout_s"])
        while time.monotonic() < deadline:
            if self._take_event(req, (P.NAV_AT_START,)):
                return True
            if self._take_event(req, (P.NAV_FAILED, P.NAV_CANCELLED)):
                return False
            time.sleep(0.1)
        return False

    def monitor(self, seconds, out=print):
        end = time.monotonic() + seconds
        last = None
        while time.monotonic() < end:
            nav, t = self._nav_snapshot()
            if nav is not None and nav != last:
                out("  /nav_status: %s" % nav)
                last = nav
            time.sleep(0.1)
        if last is None:
            out("  Nothing received on %s." % self.cfg["nav_status_topic"])

    def close(self):
        try:
            self.announce(P.UNL_IDLE, detail="delivery controller shutting down")
            time.sleep(0.2)
            self.executor.shutdown()
            self.node.destroy_node()
        except Exception:
            pass
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass
