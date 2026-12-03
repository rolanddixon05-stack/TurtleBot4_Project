"""
delivery_protocol.py - The message contract shared by BOTH programs.

    delivery_controller.py  (piston motor + Pixy2)   <-->   trident_navigator.py (TurtleBot 4 driving)

Both programs import this file, so topic names, field names and state names
can never drift apart. It is pure Python (no ROS imports) so it can be unit
tested without a robot.

All three topics carry std_msgs/String. In delivery mode the String's data is
a small JSON object. The original plain-text commands ("red", "all", ...) are
still accepted, but ONLY when the navigator is launched in test mode.

Topic                 Direction                     Purpose
--------------------  ----------------------------  ----------------------------------------
/target_color         controller -> navigator       requests: goto / return_start / cancel
/nav_status           navigator  -> controller      heartbeat + events (ack, arrived, failed)
/unload_status        controller -> navigator       heartbeat (motor stopped? ready to travel?)
"""

import json
import time

# --------------------------------------------------------------------------
# Topic names (defaults; both programs can override them by ROS parameter /
# interactive configuration, but the defaults match each other).
# --------------------------------------------------------------------------
TOPIC_REQUEST = "/target_color"
TOPIC_NAV_STATUS = "/nav_status"
TOPIC_UNLOAD_STATUS = "/unload_status"

PROTOCOL_VERSION = 1

STATION_COLORS = ("red", "yellow", "green", "blue")   # blue route kept for future use
BLOCK_COLORS = ("red", "yellow", "green")             # block colours the controller can deliver

# --------------------------------------------------------------------------
# Requests published by the delivery controller on /target_color
# --------------------------------------------------------------------------
CMD_GOTO = "goto"                  # {"cmd":"goto","req":7,"color":"red"}
CMD_RETURN_START = "return_start"  # {"cmd":"return_start","req":9}
CMD_CANCEL = "cancel"              # {"cmd":"cancel","req":7}

# --------------------------------------------------------------------------
# Navigator states / events published on /nav_status
# --------------------------------------------------------------------------
NAV_IDLE = "idle"              # stationary at START (or intersection), ready for a request
NAV_ACK = "ack"                # event: request <req> accepted
NAV_REJECTED = "rejected"      # event: request <req> refused (detail says why) - never silent
NAV_TRAVELING = "traveling"    # robot is (or may be) moving
NAV_ARRIVED = "arrived"        # event: reached station for <req>, stationary verified
NAV_HOLDING = "holding"        # heartbeat while parked at a station after arrival
NAV_AT_START = "at_start"      # event: back at START after return_start
NAV_FAILED = "failed"          # a drive/rotate action failed; robot stopped; needs a human
NAV_CANCELLED = "cancelled"    # request cancelled; robot stopped; needs a human
NAV_TEST_MODE = "test_mode"    # navigator running the original test routes (no deliveries)

NAV_STATIONARY_STATES = (NAV_IDLE, NAV_HOLDING, NAV_ARRIVED, NAV_AT_START,
                         NAV_FAILED, NAV_CANCELLED)

# --------------------------------------------------------------------------
# Delivery-controller states published on /unload_status
# --------------------------------------------------------------------------
UNL_IDLE = "idle"                       # program running, motor stopped, no sequence active
UNL_DETECTING = "detecting"             # motor MAY move (searching for first block) - robot must stay still
UNL_READY_TO_TRAVEL = "ready_to_travel"  # motor stopped; next_req/destination say where to go
UNL_WAITING_FOR_NAV = "waiting_for_navigation"  # request sent; motor stopped
UNL_UNLOADING = "unloading"             # motor MAY move - robot must stay still
UNL_UNLOADING_COMPLETE = "unloading_complete"   # all blocks pushed; motor stopped
UNL_RETRACTING = "retracting"           # motor MAY move (reverse) - robot must stay still
UNL_ALL_COMPLETE = "all_complete"       # motor stopped; next_req = return_start request
UNL_FAULT = "fault"                     # motor commanded stopped; human needed

UNL_MOTOR_ACTIVE_STATES = (UNL_DETECTING, UNL_UNLOADING, UNL_RETRACTING)
UNL_TRAVEL_OK_STATES = (UNL_READY_TO_TRAVEL, UNL_WAITING_FOR_NAV, UNL_ALL_COMPLETE)

HEARTBEAT_PERIOD_S = 0.5


def now():
    return time.time()


def encode(payload):
    """dict -> compact JSON string for std_msgs/String.data"""
    out = dict(payload)
    out.setdefault("v", PROTOCOL_VERSION)
    out.setdefault("t", round(now(), 3))
    return json.dumps(out, separators=(",", ":"), sort_keys=True)


def decode(text):
    """String.data -> dict, or None if it is not a JSON object (e.g. legacy 'red')."""
    if not isinstance(text, str):
        return None
    text = text.strip()
    if not text.startswith("{"):
        return None
    try:
        obj = json.loads(text)
    except ValueError:
        return None
    return obj if isinstance(obj, dict) else None


def goto_msg(req, color):
    return encode({"cmd": CMD_GOTO, "req": int(req), "color": color})


def return_start_msg(req):
    return encode({"cmd": CMD_RETURN_START, "req": int(req)})


def cancel_msg(req):
    return encode({"cmd": CMD_CANCEL, "req": int(req)})


def nav_status_msg(state, req=None, station=None, location=None, stationary=False, detail="",
                   stations=None):
    """`stations` = the station colours this navigator has a route for (added for green)."""
    return encode({"src": "nav", "state": state, "req": req, "station": station,
                   "location": location, "stationary": bool(stationary), "detail": detail,
                   "stations": list(stations) if stations is not None else None})


def unload_status_msg(state, next_req=None, active_req=None, destination=None, color=None,
                      motor_stopped=True, delivered=0, total=0, detail=""):
    return encode({"src": "delivery", "state": state, "next_req": next_req,
                   "active_req": active_req, "destination": destination, "color": color,
                   "motor_stopped": bool(motor_stopped), "delivered": int(delivered),
                   "total": int(total), "detail": detail})


class RequestGate:
    """
    Pure decision logic the NAVIGATOR uses to decide whether it may start
    moving for a request. Kept here so it is unit-tested with the rest.

    A request is accepted only if ALL of these hold:
      * the navigator is not already traveling and is not in a failed state;
      * the request id is newer than every request already accepted
        (an identical repeat of the current request is re-acknowledged, never re-run);
      * the latest /unload_status heartbeat is fresh;
      * that heartbeat says the motor is stopped;
      * that heartbeat is in a travel-permitted state AND names this exact
        request id in next_req (so an old or duplicated request cannot move the robot).
    """

    def __init__(self, heartbeat_timeout_s=2.0):
        self.heartbeat_timeout_s = heartbeat_timeout_s
        self.last_accepted_req = None

    def evaluate(self, request, controller_status, controller_status_time, nav_busy,
                 nav_failed, current_time=None, available_stations=None):
        """Return (decision, detail). decision in {'accept','reack','reject','stale'}.
        available_stations: colours the navigator has a configured route for (None = all)."""
        current_time = now() if current_time is None else current_time
        req = request.get("req")
        cmd = request.get("cmd")
        if not isinstance(req, int):
            return "reject", "request has no integer req id"
        if cmd not in (CMD_GOTO, CMD_RETURN_START):
            return "reject", "unknown cmd %r" % (cmd,)
        if cmd == CMD_GOTO and request.get("color") not in STATION_COLORS:
            return "reject", "unknown station color %r" % (request.get("color"),)
        if cmd == CMD_GOTO and available_stations is not None \
                and request.get("color") not in available_stations:
            return "reject", ("no route configured for the %s station (see README: green route)"
                              % request.get("color"))
        if self.last_accepted_req is not None:
            if req == self.last_accepted_req:
                return "reack", "duplicate of request already accepted"
            if req < self.last_accepted_req:
                return "stale", "request id older than accepted id %d" % self.last_accepted_req
        if nav_failed:
            return "reject", "navigator is in a failed state; restart navigator after inspection"
        if nav_busy:
            return "reject", "navigator is busy traveling"
        if controller_status is None or controller_status_time is None:
            return "reject", "no /unload_status heartbeat received from delivery controller"
        if current_time - controller_status_time > self.heartbeat_timeout_s:
            return "reject", "delivery controller heartbeat is stale"
        if not controller_status.get("motor_stopped", False):
            return "reject", "delivery controller reports motor not stopped"
        if controller_status.get("state") not in UNL_TRAVEL_OK_STATES:
            return "reject", "delivery controller state %r does not permit travel" % (
                controller_status.get("state"),)
        if controller_status.get("next_req") != req:
            return "reject", "delivery controller has not authorised request %d" % req
        if cmd == CMD_GOTO and controller_status.get("destination") != request.get("color"):
            return "reject", "destination mismatch between request and controller status"
        self.last_accepted_req = req
        return "accept", ""

    @staticmethod
    def controller_allows_motion(controller_status, controller_status_time, timeout_s,
                                 current_time=None):
        """Checked by the navigator before EVERY drive/rotate action."""
        current_time = now() if current_time is None else current_time
        if controller_status is None or controller_status_time is None:
            return False, "no delivery controller heartbeat"
        if current_time - controller_status_time > timeout_s:
            return False, "delivery controller heartbeat lost"
        if not controller_status.get("motor_stopped", False):
            return False, "piston motor not stopped"
        if controller_status.get("state") not in UNL_TRAVEL_OK_STATES:
            return False, "delivery controller state %r" % (controller_status.get("state"),)
        return True, ""
