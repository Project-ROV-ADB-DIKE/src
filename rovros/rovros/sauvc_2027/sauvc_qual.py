"""sauvc_qual: SAUVC qualification mission (detection -> yaw command).

Trigger (same rule as rov_videosubmission):
    one Empty while idle -> start, one Empty while running -> abort
In simulation publish it manually:
    ros2 topic pub --once /rov/mission/trigger std_msgs/msg/Empty

Mission:
    IDLE -> ARM -> DIVE -> SETTLE_1 -> FORWARD_1 -> TRACK_1 -> PASS_1
         -> SETTLE_2 -> UTURN -> SETTLE_3 -> FORWARD_2 -> TRACK_2 -> PASS_2
         -> SETTLE_4 -> SURFACE -> DONE

Rules:
    - dive until depth > target_depth, then hold depth with ALT_HOLD
    - horizontal correction is yaw only, from error_x of the gate
    - every movement is followed by a still pause (SETTLE)
    - U-turn is open loop (yaw for a fixed time)
    - if the gate is never passed, the mission surfaces instead of ramming
"""

import time
from dataclasses import dataclass
from enum import Enum
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from rov_msgs.msg import ROVCamera, ROVControl, ROVDepth

#Parameter defaults; names must match config/sauvc.yaml
DEFAULTS = {
    'camera_topic': '/sauvc/detection',
    'depth_topic': '/rov/sensor/depth',
    'trigger_topic': '/rov/mission/trigger',
    'command_topic': '/rov/control/command',
    'gate_class': 'gate',
    'auto_start': False,
    'command_rate_hz': 20.0,

    'target_depth': 0.7,        #positive downwards
    'surface_depth': 0.1,

    'arm_time_s': 1.0,
    'settle_s': 1.5,
    'pass_time_s': 3.0,
    'uturn_time_s': 3.0,
    'detection_timeout_s': 0.5,
    'search_timeout_s': 30.0,

    'dive_heave': -0.4,
    'surface_heave': 0.4,
    'surge': 0.4,
    'yaw_kp': 0.8,
    'yaw_limit': 0.5,
    'uturn_yaw': 0.5,

    #Gate is close when bbox height reaches this (pixels, 1280x720)
    'pass_bbox_h': 400.0,
}


class State(Enum):
    IDLE = 'IDLE'
    ARM = 'ARM'
    DIVE = 'DIVE'
    SETTLE_1 = 'SETTLE_1'
    FORWARD_1 = 'FORWARD_1'
    TRACK_1 = 'TRACK_1'
    PASS_1 = 'PASS_1'
    SETTLE_2 = 'SETTLE_2'
    UTURN = 'UTURN'
    SETTLE_3 = 'SETTLE_3'
    FORWARD_2 = 'FORWARD_2'
    TRACK_2 = 'TRACK_2'
    PASS_2 = 'PASS_2'
    SETTLE_4 = 'SETTLE_4'
    SURFACE = 'SURFACE'
    DONE = 'DONE'
    ABORT = 'ABORT'


@dataclass
class Gate:
    """Latest gate measurement (already filtered for staleness)."""

    error_x_norm: float
    bbox_h: float


@dataclass
class Command:
    """One ROVControl command; active=False means neutral + disarm."""

    active: bool = False
    surge: float = 0.0
    heave: float = 0.0
    yaw: float = 0.0


#Mission is over, only a new trigger can restart it
IDLE_STATES = (State.IDLE, State.DONE, State.ABORT)

#Moving forward while steering at the gate
TRACK_STATES = (State.FORWARD_1, State.TRACK_1,
                State.FORWARD_2, State.TRACK_2)
FORWARD_STATES = (State.FORWARD_1, State.FORWARD_2)

SETTLE_NEXT = {
    State.SETTLE_1: State.FORWARD_1,
    State.SETTLE_2: State.UTURN,
    State.SETTLE_3: State.FORWARD_2,
    State.SETTLE_4: State.SURFACE,
}

TRACK_AFTER = {
    State.FORWARD_1: State.TRACK_1,
    State.FORWARD_2: State.TRACK_2,
}

PASS_AFTER = {
    State.FORWARD_1: State.PASS_1,
    State.TRACK_1: State.PASS_1,
    State.FORWARD_2: State.PASS_2,
    State.TRACK_2: State.PASS_2,
}

PASS_NEXT = {
    State.PASS_1: State.SETTLE_2,
    State.PASS_2: State.SETTLE_4,
}


class Mission:
    """Qualification state machine, independent of ROS."""

    def __init__(self, cfg, logger):
        self.cfg = cfg
        self.log = logger

        self.state = State.IDLE
        self.state_time = 0.0

        self._search_start = None
        self._last_warn = 0.0

    def trigger(self, now):
        """Start from an idle state, otherwise abort the running mission."""
        if self.state in IDLE_STATES:
            self._search_start = None
            self._enter(State.ARM, now)
            self.log.warn('MISSION START')
        else:
            self._enter(State.ABORT, now)
            self.log.warn('MISSION ABORT -> neutral + disarm + MANUAL')

    def update(self, now, depth, gate):
        """Advance the state machine and return the command to publish."""
        if self.state in IDLE_STATES:
            return Command()

        cmd = Command(active=True)

        if self.state == State.ARM:
            if self._elapsed(now) >= self.cfg.arm_time_s:
                self._enter(State.DIVE, now)

        elif self.state == State.DIVE:
            cmd.heave = self.cfg.dive_heave
            if depth is None:
                self._warn(now, 'Waiting for depth')
            elif depth > self.cfg.target_depth:
                self.log.info(
                    f'Depth {depth:.2f} m > {self.cfg.target_depth:.2f} m'
                )
                self._enter(State.SETTLE_1, now)

        elif self.state in SETTLE_NEXT:
            if self._elapsed(now) >= self.cfg.settle_s:
                self._enter(SETTLE_NEXT[self.state], now)

        elif self.state in TRACK_STATES:
            cmd.surge = self.cfg.surge
            self._steer(now, gate, cmd)

        elif self.state in PASS_NEXT:
            cmd.surge = self.cfg.surge
            if self._elapsed(now) >= self.cfg.pass_time_s:
                self._enter(PASS_NEXT[self.state], now)

        elif self.state == State.UTURN:
            cmd.yaw = self.cfg.uturn_yaw
            if self._elapsed(now) >= self.cfg.uturn_time_s:
                self._enter(State.SETTLE_3, now)

        elif self.state == State.SURFACE:
            cmd.heave = self.cfg.surface_heave
            if depth is None:
                self._warn(now, 'Waiting for depth')
            elif depth <= self.cfg.surface_depth:
                self.log.warn(f'Surfaced (depth {depth:.2f} m), mission done')
                self._enter(State.DONE, now)
                return Command()

        return cmd

    def _steer(self, now, gate, cmd):
        """Forward leg: steer at the gate, go to PASS when it is close."""
        if gate is not None:
            cmd.yaw = self._yaw(gate.error_x_norm)
            if gate.bbox_h >= self.cfg.pass_bbox_h:
                self._enter(PASS_AFTER[self.state], now)
            elif self.state in FORWARD_STATES:
                self._enter(TRACK_AFTER[self.state], now)
        else:
            self._warn(now, 'No gate detected, going straight')

        if self._search_expired(now):
            self.log.error(
                f'Gate not passed within {self.cfg.search_timeout_s:.0f} s '
                '(lost or never reached) -> surfacing'
            )
            self._enter(State.SURFACE, now)

    def _yaw(self, error_x_norm):
        yaw = self.cfg.yaw_kp * float(error_x_norm)
        return max(-self.cfg.yaw_limit, min(self.cfg.yaw_limit, yaw))

    def _enter(self, state, now):
        if state == self.state:
            return
        self.state = state
        self.state_time = now

        if state in FORWARD_STATES:
            self._search_start = now

        note = ''
        if state == State.DIVE:
            note = f' target={self.cfg.target_depth:.2f} m'
        elif state == State.SURFACE:
            note = f' target={self.cfg.surface_depth:.2f} m'
        self.log.info(f'STATE {state.value}{note}')

    def _elapsed(self, now):
        return now - self.state_time

    def _search_expired(self, now):
        return (self._search_start is not None
                and now - self._search_start > self.cfg.search_timeout_s)

    def _warn(self, now, msg):
        """Throttled warning so a silent sensor does not flood the console."""
        if now - self._last_warn >= 5.0:
            self._last_warn = now
            self.log.warn(msg)


class SauvcQual(Node):

    def __init__(self):
        super().__init__('sauvc_qual')
        self.cfg = self._params()
        self.mission = Mission(self.cfg, self.get_logger())

        self.depth = None
        self.gate = None
        self.gate_time = None

        self.control_pub = self.create_publisher(
            ROVControl, self.cfg.command_topic, 10
        )
        self.create_subscription(
            ROVCamera, self.cfg.camera_topic, self.on_camera, 10
        )
        self.create_subscription(
            ROVDepth, self.cfg.depth_topic, self.on_depth, 10
        )
        self.create_subscription(
            Empty, self.cfg.trigger_topic, self.on_trigger, 10
        )

        period = 1.0 / max(self.cfg.command_rate_hz, 1.0)
        self.create_timer(period, self.tick)

        self.get_logger().info(
            f'sauvc_qual ready: state={self.mission.state.value} '
            f'(trigger {self.cfg.trigger_topic} to start)'
        )

        if self.cfg.auto_start:
            self.get_logger().warn('auto_start=true: starting without trigger')
            self.mission.trigger(time.monotonic())

    def _params(self):
        """Declare every default once, then return a plain attribute object."""
        self.declare_parameters('', list(DEFAULTS.items()))
        return SimpleNamespace(**{
            name: self.get_parameter(name).value for name in DEFAULTS
        })

    #------------------------------------------------------------ callbacks
    def on_camera(self, msg):
        best = None
        for det in msg.detections:
            if det.class_id != self.cfg.gate_class:
                continue
            if best is None or det.score > best.score:
                best = det
        self.gate = best
        self.gate_time = time.monotonic()

    def on_depth(self, msg):
        self.depth = float(msg.depth)

    def on_trigger(self, _msg):
        self.mission.trigger(time.monotonic())

    #----------------------------------------------------------------- loop
    def tick(self):
        now = time.monotonic()
        gate = None
        if self._gate_fresh(now):
            gate = Gate(self.gate.error_x_norm, self.gate.bbox_h)
        cmd = self.mission.update(now, self.depth, gate)
        self.control_pub.publish(self._to_msg(cmd))

    def _gate_fresh(self, now):
        return (
            self.gate is not None
            and self.gate_time is not None
            and now - self.gate_time <= self.cfg.detection_timeout_s
        )

    #----------------------------------------------------------- publishing
    @staticmethod
    def _to_msg(cmd):
        msg = ROVControl()
        msg.arm = bool(cmd.active)
        msg.alt_hold = bool(cmd.active)
        msg.surge = float(cmd.surge)
        msg.heave = float(cmd.heave)
        msg.yaw = float(cmd.yaw)
        return msg

    def stop(self):
        """Neutral + disarm, sent on shutdown."""
        self.control_pub.publish(ROVControl())


def main(args=None):
    rclpy.init(args=args)
    node = SauvcQual()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
