import math
import time
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)

CONTROL_RATE_HZ = 20
PRESTREAM_SECONDS = 1.5
ENGAGE_TIMEOUT_SECONDS = 5.0
LOOP_STALL_WARNING_SECONDS = 0.25
CLOCK_STEP_WARNING_SECONDS = 0.1

# Strict limits, used to decide whether telemetry is "bad" at a given moment
STATUS_TIMEOUT_SECONDS = 2.0
POSITION_TIMEOUT_SECONDS = 0.5

# How long telemetry must stay bad while flying before giving up control
TELEMETRY_LOSS_SECONDS = 3.0

MINIMUM_GOAL_ALTITUDE = 0.5
ALTITUDE_TOLERANCE = 0.2

# Values PX4 expects for "switch to offboard mode"
PX4_CUSTOM_MODE_ENABLED = 1.0
PX4_OFFBOARD_MAIN_MODE = 6.0
PX4_TARGET_ID = 1

STATUS_TOPICS = ["/fmu/out/vehicle_status", "/fmu/out/vehicle_status_v1"]
POSITION_TOPICS = ["/fmu/out/vehicle_local_position", "/fmu/out/vehicle_local_position_v1"]

UNUSED_AXES = (math.nan, math.nan, math.nan)


class FlightState(Enum):
    IDLE = auto()
    PRESTREAM = auto()
    ENGAGING = auto()
    TAKEOFF = auto()
    ACTIVE = auto()
    LANDING = auto()
    LOST_CONTROL = auto()


HOLDABLE_STATES = (FlightState.TAKEOFF, FlightState.ACTIVE)
LANDABLE_STATES = (FlightState.ENGAGING, FlightState.TAKEOFF, FlightState.ACTIVE)
TELEMETRY_REQUIRED_STATES = (
    FlightState.PRESTREAM,
    FlightState.ENGAGING,
    FlightState.TAKEOFF,
    FlightState.ACTIVE,
)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def enu_orientation_to_ned_yaw(quaternion):
    sine_term = 2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosine_term = 1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2)
    yaw_enu = math.atan2(sine_term, cosine_term)

    return wrap_angle(math.pi / 2 - yaw_enu)


class OffboardBridge(Node):

    def __init__(self):
        super().__init__("offboard_bridge")

        self.takeoff_altitude = self.declare_parameter("takeoff_altitude", 2.0).value
        self.maximum_altitude = self.declare_parameter("maximum_altitude", 10.0).value
        self.maximum_radius = self.declare_parameter("maximum_radius", 20.0).value

        self.state = FlightState.IDLE
        self.ticks_in_state = 0

        self.vehicle_status = None
        self.local_position = None
        self.last_status_time = 0.0
        self.last_position_time = 0.0

        self.telemetry_bad_since = None
        self.last_loop_time = self.monotonic_seconds()
        self.last_wall_time = self.wall_time_seconds()

        self.target_position_ned = [0.0, 0.0, 0.0]
        self.target_yaw_ned = 0.0

        self.state_handlers = {
            FlightState.PRESTREAM: self.run_prestream,
            FlightState.ENGAGING: self.run_engaging,
            FlightState.TAKEOFF: self.run_flying,
            FlightState.ACTIVE: self.run_flying,
            FlightState.LANDING: self.run_landing,
            FlightState.LOST_CONTROL: self.run_lost_control,
        }

        self.create_px4_interface()
        self.create_user_interface()
        self.create_timer(1.0 / CONTROL_RATE_HZ, self.control_loop)

    def create_px4_interface(self):
        px4_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.offboard_mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos)
        self.setpoint_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos)
        self.command_publisher = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", px4_qos)

        for topic in STATUS_TOPICS:
            self.create_subscription(VehicleStatus, topic, self.on_vehicle_status, px4_qos)

        for topic in POSITION_TOPICS:
            self.create_subscription(VehicleLocalPosition, topic, self.on_local_position, px4_qos)

    def create_user_interface(self):
        self.state_publisher = self.create_publisher(String, "~/state", 10)
        self.create_subscription(PoseStamped, "~/goal_pose", self.on_goal_pose, 10)

        self.create_service(Trigger, "~/takeoff", self.on_takeoff_request)
        self.create_service(Trigger, "~/hold", self.on_hold_request)
        self.create_service(Trigger, "~/land", self.on_land_request)
        self.create_service(Trigger, "~/px4_command", self.on_px4_command_request)

    # Time

    @staticmethod
    def monotonic_seconds():
        return time.monotonic()

    def wall_time_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def current_time_microseconds(self):
        return self.get_clock().now().nanoseconds // 1000

    # Telemetry

    def on_vehicle_status(self, message):
        self.vehicle_status = message
        self.last_status_time = self.monotonic_seconds()

    def on_local_position(self, message):
        self.local_position = message
        self.last_position_time = self.monotonic_seconds()

    def telemetry_problem(self):
        """Returns a description of what is wrong with telemetry, or None if it is healthy."""
        now = self.monotonic_seconds()

        streams = (
            ("vehicle_status", self.vehicle_status, self.last_status_time, STATUS_TIMEOUT_SECONDS),
            ("vehicle_local_position", self.local_position, self.last_position_time, POSITION_TIMEOUT_SECONDS),
        )

        for name, message, last_time, timeout in streams:
            if message is None:
                return f"no {name} received"

            age = now - last_time
            if age >= timeout:
                return f"{name} stale ({age:.1f}s)"

        if not (self.local_position.xy_valid and self.local_position.z_valid):
            return "local position not valid"

        return None

    def is_armed(self):
        return self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def is_offboard(self):
        return self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    # Goals

    def on_goal_pose(self, message):
        if self.state != FlightState.ACTIVE:
            self.get_logger().warning("Goal ignored: not active")
            return

        east = message.pose.position.x
        north = message.pose.position.y
        up = message.pose.position.z

        if not self.is_goal_within_limits(east, north, up):
            self.get_logger().warning("Goal ignored: outside limits")
            return

        self.target_position_ned = [north, east, -up]
        self.target_yaw_ned = enu_orientation_to_ned_yaw(message.pose.orientation)

    def is_goal_within_limits(self, east, north, up):
        if not all(math.isfinite(value) for value in (east, north, up)):
            return False

        return (
            math.hypot(east, north) <= self.maximum_radius
            and MINIMUM_GOAL_ALTITUDE <= up <= self.maximum_altitude
        )

    def hold_current_position(self):
        self.target_position_ned = [
            self.local_position.x,
            self.local_position.y,
            self.local_position.z,
        ]
        self.target_yaw_ned = self.local_position.heading

    # Services

    @staticmethod
    def reply(response, success, text):
        response.success = success
        response.message = text
        return response

    def takeoff_rejection_reason(self):
        if self.state != FlightState.IDLE:
            return f"state is {self.state.name}"

        problem = self.telemetry_problem()
        if problem is not None:
            return problem

        if self.is_armed():
            return "vehicle is armed"

        return None

    def on_takeoff_request(self, request, response):
        reason = self.takeoff_rejection_reason()
        if reason is not None:
            return self.reply(response, False, reason)

        self.hold_current_position()
        self.target_position_ned[2] -= self.takeoff_altitude
        self.change_state(FlightState.PRESTREAM)
        return self.reply(response, True, "Takeoff started")

    def on_hold_request(self, request, response):
        if self.state not in HOLDABLE_STATES:
            return self.reply(response, False, "Not flying under offboard")

        self.hold_current_position()
        self.change_state(FlightState.ACTIVE)
        return self.reply(response, True, "Holding")

    def on_land_request(self, request, response):
        if self.state not in LANDABLE_STATES:
            return self.reply(response, False, "Nothing to land")

        self.change_state(FlightState.LANDING)
        return self.reply(response, True, "Landing")

    def on_px4_command_request(self, request, response):
        self.send_command(request.command, request.param1, request.param2)
        return self.reply(response, True, "Command sent")

    # State machine

    def change_state(self, new_state, reason=None):
        suffix = f" ({reason})" if reason else ""
        self.get_logger().info(f"{self.state.name} -> {new_state.name}{suffix}")
        self.state = new_state
        self.ticks_in_state = 0

    def seconds_in_state(self):
        return self.ticks_in_state / CONTROL_RATE_HZ

    def is_once_per_second(self):
        return self.ticks_in_state % CONTROL_RATE_HZ == 1

    def check_loop_timing(self, now):
        wall_now = self.wall_time_seconds()

        loop_gap = now - self.last_loop_time
        wall_gap = wall_now - self.last_wall_time

        self.last_loop_time = now
        self.last_wall_time = wall_now

        if abs(wall_gap - loop_gap) > CLOCK_STEP_WARNING_SECONDS:
            self.get_logger().warning(
                f"Clock stepped: ros clock advanced {wall_gap:.2f}s, monotonic advanced {loop_gap:.2f}s"
            )
        elif loop_gap > LOOP_STALL_WARNING_SECONDS:
            self.get_logger().warning(f"Control loop stalled for {loop_gap:.2f}s")

    def control_loop(self):
        now = self.monotonic_seconds()
        self.check_loop_timing(now)

        self.ticks_in_state += 1
        self.state_publisher.publish(String(data=self.state.name))

        problem = self.telemetry_problem()
        if problem is None:
            self.telemetry_bad_since = None
        else:
            self.get_logger().warning(f"Telemetry: {problem}", throttle_duration_sec=2.0)

            if self.telemetry_bad_since is None:
                self.telemetry_bad_since = now

        if self.state == FlightState.IDLE:
            return

        if self.state in TELEMETRY_REQUIRED_STATES and self.telemetry_bad_since is not None:
            if now - self.telemetry_bad_since > TELEMETRY_LOSS_SECONDS:
                self.change_state(FlightState.LOST_CONTROL, problem)
                return

        self.state_handlers[self.state]()

    def run_prestream(self):
        self.publish_setpoint()

        if self.seconds_in_state() > PRESTREAM_SECONDS:
            self.change_state(FlightState.ENGAGING)

    def run_engaging(self):
        self.publish_setpoint()

        if self.is_offboard() and self.is_armed():
            self.change_state(FlightState.TAKEOFF)
        elif self.seconds_in_state() > ENGAGE_TIMEOUT_SECONDS:
            self.change_state(FlightState.LANDING if self.is_armed() else FlightState.IDLE)
        elif self.is_once_per_second():
            if self.is_offboard():
                self.request_arm()
            else:
                self.request_offboard_mode()

    def run_flying(self):
        """Handles both TAKEOFF and ACTIVE."""
        if not (self.is_offboard() and self.is_armed()):
            # The pilot or a PX4 failsafe took over, so stop commanding
            reason = (
                f"nav_state={self.vehicle_status.nav_state} "
                f"arming_state={self.vehicle_status.arming_state}"
            )
            self.change_state(FlightState.LOST_CONTROL, reason)
            return

        self.publish_setpoint()

        if self.state == FlightState.TAKEOFF:
            altitude_error = abs(self.local_position.z - self.target_position_ned[2])
            if altitude_error < ALTITUDE_TOLERANCE:
                self.change_state(FlightState.ACTIVE)

    def run_landing(self):
        if not self.is_armed():
            self.change_state(FlightState.IDLE)
        elif self.is_offboard():
            self.publish_setpoint()

            if self.is_once_per_second():
                self.request_land()

    def run_lost_control(self):
        if not self.is_armed():
            self.change_state(FlightState.IDLE)

    # PX4 outputs

    def publish_setpoint(self):
        mode = OffboardControlMode()
        mode.position = True
        mode.timestamp = self.current_time_microseconds()
        self.offboard_mode_publisher.publish(mode)

        setpoint = TrajectorySetpoint()
        setpoint.position = self.target_position_ned
        setpoint.velocity = UNUSED_AXES
        setpoint.acceleration = UNUSED_AXES
        setpoint.yaw = self.target_yaw_ned
        setpoint.yawspeed = math.nan
        setpoint.timestamp = self.current_time_microseconds()
        self.setpoint_publisher.publish(setpoint)

    def request_offboard_mode(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, PX4_CUSTOM_MODE_ENABLED, PX4_OFFBOARD_MAIN_MODE)

    def request_arm(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def request_land(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def send_command(self, command_id, param1=0.0, param2=0.0):
        command = VehicleCommand()
        command.command = command_id
        command.param1 = param1
        command.param2 = param2

        command.target_system = PX4_TARGET_ID
        command.target_component = PX4_TARGET_ID
        command.source_system = PX4_TARGET_ID
        command.source_component = PX4_TARGET_ID

        command.from_external = True
        command.timestamp = self.current_time_microseconds()
        self.command_publisher.publish(command)


def main():
    rclpy.init()
    rclpy.spin(OffboardBridge())


if __name__ == "__main__":
    main()