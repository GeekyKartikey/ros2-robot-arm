"""Translate joystick input into bounded Fortress trajectory waypoints."""

from dataclasses import dataclass
import math
import signal
from time import monotonic

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import JointState, Joy
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


COMMAND_PERIOD = 0.05
COMMAND_HORIZON = 0.05  # one publish interval, even if the input process stops
FEEDBACK_TIMEOUT = 0.25
DEADZONE = 0.10
# Fortress can report a sub-microradian numerical overshoot at a physical stop.
STOP_FEEDBACK_EPSILON = 1e-6


def bounded_target(position, offset, lower, upper):
    target = position + offset
    # A measurement in the clearance band may move inward only if the bounded
    # step can enter the command range. Clamping an outward step would reverse it.
    if (position < lower and target < lower) or (position > upper and target > upper):
        return position
    return min(upper, max(lower, target))


JOINT_PAIRS = (('joint_1', 'joint_2'), ('joint_3', 'joint_4'), ('joint_5', 'joint_6'))
JOINTS = tuple(name for pair in JOINT_PAIRS for name in pair)
MANUAL_RATE = 0.25
MANUAL_STEP = math.radians(5)


@dataclass(frozen=True)
class JointLimit:
    lower: float
    upper: float
    physical_lower: float
    physical_upper: float
    velocity: float

    def valid(self, rate):
        return (all(map(math.isfinite, vars(self).values()))
                and self.physical_lower <= self.lower < self.upper <= self.physical_upper
                and 0.0 < rate <= self.velocity)

    def contains_feedback(self, position):
        return (self.physical_lower - STOP_FEEDBACK_EPSILON <= position
                <= self.physical_upper + STOP_FEEDBACK_EPSILON)


@dataclass
class ManualMotion:
    kind: str
    response: object
    deadline: float
    handle: object = None
    result: object = None
    cancel_requested: bool = False
    cancel_sent: bool = False


class SimJoystick(Node):
    def __init__(self):
        super().__init__('sim_joystick')

        def startup_parameter(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        self.paired = startup_parameter('paired', False)
        self.fixed_pair = startup_parameter('fixed_pair', False)
        self.button = startup_parameter('deadman_button', 0)
        self.rate = startup_parameter('scale_rad_s', 0.4)
        self.timeout = startup_parameter('input_timeout_s', 0.25)
        if self.paired:
            self.limits = {
                name: JointLimit(*startup_parameter(f'limits.{name}', [0.0] * 5))
                for name in (JOINT_PAIRS[0] if self.fixed_pair else JOINTS)
            }
            self.axes = (0, 1)
            if not self.fixed_pair:
                self.declare_parameter('mode', 1)
                self.declare_parameter('individual_joint', 0)
                self.add_on_set_parameters_callback(self.validate_selection)
        else:
            joint = startup_parameter('joint', '')
            lower = startup_parameter('lower_rad', 0.0)
            upper = startup_parameter('upper_rad', 0.0)
            self.limits = {joint: JointLimit(
                lower, upper,
                startup_parameter('physical_lower_rad', lower),
                startup_parameter('physical_upper_rad', upper),
                startup_parameter('max_rate_rad_s', 0.0),
            )}
            self.axes = (startup_parameter('axis', 0),)
        if ('' in self.limits or min(*self.axes, self.button) < 0
                or not all(limit.valid(self.rate) for limit in self.limits.values())
                or not COMMAND_PERIOD < self.timeout <= 1.0):
            raise ValueError('Invalid joystick mapping, simulation limits, rate or input timeout')
        if self.paired and (self.mode not in (1, 2, 3) or not 0 <= self.individual_joint <= 6):
            raise ValueError('Initial mode or individual joint is invalid')

        self.joy_at = self.position_at = self.clock_at = -math.inf
        self.clock_stamp = None
        self.mode_ready_at = None
        self.last_command_at = None
        self.jog_joints = ()
        self.motion = None
        self.motion_status = 'idle'
        self.neutral = False
        self.positions = {}
        self.disarm()
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Joy, 'joy', self.on_joy, latest)
        self.create_subscription(JointState, 'joint_states', self.on_state, latest)
        self.create_subscription(ClockMessage, 'clock', self.on_clock, latest)
        self.publisher = self.create_publisher(JointTrajectory, '~/joint_trajectory', 1)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(COMMAND_PERIOD, self.publish_command, clock=steady)
        if self.paired:
            self.status = self.create_publisher(DiagnosticArray, '~/status', 1)
            self.create_timer(0.25, self.publish_status, clock=steady)
        if self.paired and not self.fixed_pair:
            self.action = ActionClient(self, FollowJointTrajectory,
                                       '/arm_trajectory_controller/follow_joint_trajectory')
            self.create_service(Trigger, '~/home', lambda _, response: self.request_motion('home', response))
            self.create_service(Trigger, '~/step_positive',
                                lambda _, response: self.request_motion('positive', response))
            self.create_service(Trigger, '~/step_negative',
                                lambda _, response: self.request_motion('negative', response))
            self.create_service(Trigger, '~/stop_motion', self.stop_motion)

    @property
    def mode(self):
        if self.fixed_pair:
            return 1
        return self.get_parameter('mode').value if self.paired else 0

    @property
    def individual_joint(self):
        return self.get_parameter('individual_joint').value if self.paired and not self.fixed_pair else 0

    @property
    def selection(self):
        if self.individual_joint:
            return (JOINTS[self.individual_joint - 1],)
        return JOINT_PAIRS[self.mode - 1] if self.paired else tuple(self.limits)

    def validate_selection(self, parameters):
        selection = {parameter.name: parameter for parameter in parameters
                     if parameter.name in ('mode', 'individual_joint')}
        if not selection:
            return SetParametersResult(successful=True)
        ranges = {'mode': range(1, 4), 'individual_joint': range(7)}
        if (len(selection) != len(parameters)
                or any(p.type_ != Parameter.Type.INTEGER or p.value not in ranges[name]
                       for name, p in selection.items())):
            return SetParametersResult(successful=False, reason='Use mode 1–3 and individual_joint 0–6')
        changed = any(p.value != self.get_parameter(name).value for name, p in selection.items())
        if changed and self.motion is not None:
            return SetParametersResult(successful=False, reason='Finish or stop the current operator motion')
        if changed:
            self.disarm()
            # Let the last bounded waypoint expire in simulation time before
            # accepting the neutral release for another pair.
            if self.clock_stamp is not None:
                self.mode_ready_at = self.clock_stamp + round((COMMAND_HORIZON + COMMAND_PERIOD) * 1e9)
        return SetParametersResult(successful=True)

    def end_jog(self):
        # Preempt only an outstanding jog from this node. Never interrupt another
        # action, extrapolate stale feedback or drive away from a hard stop.
        names, self.jog_joints = self.jog_joints, ()
        if (not names or self.motion is not None or not self.feedback_ready(monotonic())
                or self.last_command_at is None or self.clock_stamp is None
                or not 0 <= self.clock_stamp - self.last_command_at <= round(COMMAND_HORIZON * 1e9)
                or not rclpy.ok()):
            return
        positions = [self.positions[name] for name in names]
        if any(not self.limits[j].lower <= p <= self.limits[j].upper
               for j, p in zip(names, positions)):
            return
        point = JointTrajectoryPoint(positions=positions, time_from_start=Duration(nanosec=20_000_000))
        self.publisher.publish(JointTrajectory(joint_names=list(names), points=[point]))
        self.last_command_at = self.clock_stamp

    def disarm(self):
        self.end_jog()
        self.released = self.armed = False
        self.directions = (0.0,) * len(self.axes)

    def feedback_ready(self, now):
        return now - self.clock_at <= FEEDBACK_TIMEOUT and now - self.position_at <= FEEDBACK_TIMEOUT

    def on_clock(self, message):
        stamp = message.clock.sec * 10**9 + message.clock.nanosec
        if self.clock_stamp is not None:
            if stamp > self.clock_stamp:
                self.clock_at = monotonic()
            elif stamp < self.clock_stamp:
                self.clock_at = self.position_at = -math.inf
                self.mode_ready_at = None
                self.last_command_at = None
                self.disarm()
        self.clock_stamp = stamp

    def on_state(self, message):
        if len(message.name) == len(message.position) and len(set(message.name)) == len(message.name):
            positions = dict(zip(message.name, message.position))
            if all(name in positions and limit.contains_feedback(positions[name])
                   for name, limit in self.limits.items()):
                self.positions = positions
                self.position_at = monotonic()
                return
        self.position_at = -math.inf
        self.disarm()

    def on_joy(self, message):
        now = monotonic()
        if now - self.joy_at > self.timeout:
            self.disarm()
        if (not self.feedback_ready(now) or max(self.axes) >= len(message.axes)
                or self.button >= len(message.buttons)
                or not all(-1.0 <= message.axes[axis] <= 1.0 for axis in self.axes)
                or message.buttons[self.button] not in (0, 1)):
            self.joy_at = -math.inf
            self.disarm()
            return
        self.joy_at = now
        directions = tuple(message.axes[axis] if abs(message.axes[axis]) > DEADZONE else 0.0
                           for axis in self.axes)
        neutral = not any(directions)
        self.neutral = neutral
        if self.mode_ready_at is not None:
            if self.clock_stamp < self.mode_ready_at:
                self.disarm()
                return
            self.mode_ready_at = None
        if message.buttons[self.button] == 0:
            self.disarm()
            self.released = neutral or not self.paired
        elif self.released and (self.armed or neutral or not self.paired):
            if neutral:
                self.end_jog()
            self.armed = True
            self.directions = directions
        else:
            self.disarm()

    def publish_command(self):
        now = monotonic()
        if now - self.joy_at > self.timeout or not self.feedback_ready(now):
            self.disarm()
        if self.motion is not None:
            self.update_motion(now)
            return
        if not self.armed:
            return
        joints = []
        targets = []
        for joint, direction in zip(self.selection, self.directions):
            if direction == 0.0:
                continue
            position = self.positions[joint]
            limit = self.limits[joint]
            target = bounded_target(position, direction * self.rate * COMMAND_HORIZON,
                                    limit.lower, limit.upper)
            if target != position:
                joints.append(joint)
                targets.append(target)
        if joints:
            point = JointTrajectoryPoint(positions=targets)
            point.time_from_start.nanosec = round(COMMAND_HORIZON * 1e9)
            self.publisher.publish(JointTrajectory(joint_names=joints, points=[point]))
            self.last_command_at = self.clock_stamp
            self.jog_joints = tuple(joints)

    def request_motion(self, kind, response):
        now = monotonic()
        if self.motion is not None:
            response.message = 'Another operator motion is in progress'
            return response
        if (not self.armed or not self.neutral or now - self.joy_at > self.timeout
                or not self.feedback_ready(now)):
            response.message = 'Need fresh feedback and an armed deadman with both axes centered'
            return response
        if (self.last_command_at is not None
                and self.clock_stamp - self.last_command_at
                < round((COMMAND_HORIZON + COMMAND_PERIOD) * 1e9)):
            response.message = 'Wait for the last joystick waypoint to finish'
            return response
        if kind == 'home':
            joints = list(JOINTS)
            targets = [0.0] * len(JOINTS)
        elif self.individual_joint:
            joints = list(self.selection)
            position = self.positions[joints[0]]
            limit = self.limits[joints[0]]
            offset = MANUAL_STEP if kind == 'positive' else -MANUAL_STEP
            targets = [bounded_target(position, offset, limit.lower, limit.upper)]
            if targets[0] == position:
                response.message = 'Step would exceed the allowed command range'
                return response
        else:
            response.message = 'Select one individual joint for a manual step'
            return response
        if not self.action.server_is_ready():
            response.message = 'Trajectory controller action unavailable'
            return response
        seconds = max(1.0, max(abs(target - self.positions[name]) / min(MANUAL_RATE, self.limits[name].velocity)
                               for name, target in zip(joints, targets)))
        nanoseconds = math.ceil(seconds * 1e9)
        duration = Duration(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)
        trajectory = JointTrajectory(joint_names=joints, points=[
            JointTrajectoryPoint(positions=targets, time_from_start=duration),
        ])
        goal = FollowJointTrajectory.Goal(trajectory=trajectory)
        self.motion = ManualMotion(kind, self.action.send_goal_async(goal), now + 2 * seconds + 3)
        self.motion_status = kind
        response.success = True
        response.message = 'Keep the deadman pressed and joystick centered until motion stops'
        return response

    def stop_motion(self, _request, response):
        self.disarm()
        if self.motion is not None:
            self.motion.cancel_requested = True
        response.success = True
        response.message = 'Motion stop requested'
        return response

    def update_motion(self, now):
        motion = self.motion
        if (not self.armed or not self.neutral or now > motion.deadline):
            motion.cancel_requested = True
        if motion.cancel_requested:
            self.motion_status = 'stopping'
        if motion.handle is None:
            if not motion.response.done():
                return
            motion.handle = motion.response.result()
            if not motion.handle.accepted:
                self.finish_motion('rejected')
                return
            motion.result = motion.handle.get_result_async()
        if motion.result.done():
            status = motion.result.result().status
            self.finish_motion({
                GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                GoalStatus.STATUS_CANCELED: 'canceled',
            }.get(status, 'failed'))
        elif motion.cancel_requested and not motion.cancel_sent:
            motion.handle.cancel_goal_async()
            motion.cancel_sent = True

    def finish_motion(self, status):
        self.motion = None
        self.motion_status = status
        self.disarm()

    def publish_status(self):
        now = monotonic()
        if not self.feedback_ready(now):
            state = 'feedback_stale'
        elif now - self.joy_at > self.timeout:
            state = 'input_stale'
        elif self.mode_ready_at is not None:
            state = 'finishing_waypoint'
        elif self.armed:
            state = 'armed'
        elif self.released:
            state = 'awaiting_press'
        else:
            state = 'awaiting_neutral_release'
        status = DiagnosticStatus(name='joystick_safety', message=state,
                                  level=DiagnosticStatus.OK if state == 'armed' else DiagnosticStatus.WARN)
        status.values = [KeyValue(key='mode', value=str(self.mode)),
                         KeyValue(key='individual_joint', value=str(self.individual_joint)),
                         KeyValue(key='motion', value=self.motion_status),
                         KeyValue(key='selection', value=' '.join(self.selection))]
        self.status.publish(DiagnosticArray(status=[status]))


def main(args=None):
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous_handlers = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = SimJoystick()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in previous_handlers.items():
            signal.signal(sig, handler)
