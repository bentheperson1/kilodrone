#!/usr/bin/env python3
"""
PX4 offboard bridge.

Accepts simple ROS commands in ENU (east, north, up) and
converts them to PX4 messages in NED (north, east, down).
"""
import math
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
STATUS_TIMEOUT_SECONDS = 2.0
POSITION_TIMEOUT_SECONDS = 0.5
MINIMUM_GOAL_ALTITUDE = 0.5
ALTITUDE_TOLERANCE = 0.2

# Values PX4 expects for "switch to offboard mode"
PX4_CUSTOM_MODE_ENABLED = 1.0
PX4_OFFBOARD_MAIN_MODE = 6.0


class FlightState(Enum):
    IDLE = auto()
    PRESTREAM = auto()
    ENGAGING = auto()
    TAKEOFF = auto()
    ACTIVE = auto()
    LANDING = auto()
    LOST_CONTROL = auto()


class OffboardBridge(Node):

    def __init__(self):
        super().__init__("offboard_bridge")

        self.declare_parameters_and_limits()

        self.state = FlightState.IDLE
        self.ticks_in_state = 0

        self.vehicle_status = None
        self.local_position = None
        self.last_status_time = 0.0
        self.last_position_time = 0.0

        self.target_position_ned = [0.0, 0.0, 0.0]
        self.target_yaw_ned = 0.0

        self.create_px4_interface()
        self.create_user_interface()
        self.create_timer(1.0 / CONTROL_RATE_HZ, self.control_loop)

    # ------------------------------------------------------------
    # Setup
    # ------------------------------------------------------------
    def declare_parameters_and_limits(self):
        self.declare_parameter("takeoff_altitude", 2.0)
        self.declare_parameter("maximum_altitude", 10.0)
        self.declare_parameter("maximum_radius", 20.0)
        self.declare_parameter("status_topic", "/fmu/out/vehicle_status")
        self.declare_parameter("position_topic", "/fmu/out/vehicle_local_position")

        self.takeoff_altitude = self.get_parameter("takeoff_altitude").value
        self.maximum_altitude = self.get_parameter("maximum_altitude").value
        self.maximum_radius = self.get_parameter("maximum_radius").value

    def create_px4_interface(self):
        px4_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.offboard_mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", px4_qos)
        self.setpoint_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", px4_qos)
        self.command_publisher = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", px4_qos)

        self.create_subscription(
            VehicleStatus,
            self.get_parameter("status_topic").value,
            self.on_vehicle_status,
            px4_qos,
        )
        self.create_subscription(
            VehicleLocalPosition,
            self.get_parameter("position_topic").value,
            self.on_local_position,
            px4_qos,
        )

    def create_user_interface(self):
        self.state_publisher = self.create_publisher(String, "~/state", 10)
        self.create_subscription(PoseStamped, "~/goal_pose", self.on_goal_pose, 10)
        self.create_service(Trigger, "~/takeoff", self.on_takeoff_request)
        self.create_service(Trigger, "~/hold", self.on_hold_request)
        self.create_service(Trigger, "~/land", self.on_land_request)

    # ------------------------------------------------------------
    # Telemetry and goals
    # ------------------------------------------------------------
    def on_vehicle_status(self, message):
        self.vehicle_status = message
        self.last_status_time = self.current_time_seconds()

    def on_local_position(self, message):
        self.local_position = message
        self.last_position_time = self.current_time_seconds()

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
        self.target_yaw_ned = self.enu_orientation_to_ned_yaw(message.pose.orientation)

    def is_goal_within_limits(self, east, north, up):
        if not all(math.isfinite(value) for value in (east, north, up)):
            return False

        within_radius = math.hypot(east, north) <= self.maximum_radius
        within_altitude = MINIMUM_GOAL_ALTITUDE <= up <= self.maximum_altitude
        return within_radius and within_altitude

    def enu_orientation_to_ned_yaw(self, quaternion):
        sine_term = 2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
        cosine_term = 1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2)
        yaw_enu = math.atan2(sine_term, cosine_term)

        yaw_ned = math.pi / 2 - yaw_enu
        return math.atan2(math.sin(yaw_ned), math.cos(yaw_ned))

    # ------------------------------------------------------------
    # Services
    # ------------------------------------------------------------
    def on_takeoff_request(self, request, response):
        ready = (
            self.state == FlightState.IDLE
            and self.has_healthy_telemetry()
            and not self.is_armed()
        )
        if not ready:
            return self.fill_response(
                response, False, "Need IDLE, disarmed and valid telemetry")

        self.hold_current_position()
        self.target_position_ned[2] -= self.takeoff_altitude
        self.change_state(FlightState.PRESTREAM)
        return self.fill_response(response, True, "Takeoff started")

    def on_hold_request(self, request, response):
        if self.state not in (FlightState.TAKEOFF, FlightState.ACTIVE):
            return self.fill_response(response, False, "Not flying under offboard")

        self.hold_current_position()
        self.change_state(FlightState.ACTIVE)
        return self.fill_response(response, True, "Holding")

    def on_land_request(self, request, response):
        landable_states = (
            FlightState.ENGAGING,
            FlightState.TAKEOFF,
            FlightState.ACTIVE,
        )
        if self.state not in landable_states:
            return self.fill_response(response, False, "Nothing to land")

        self.change_state(FlightState.LANDING)
        return self.fill_response(response, True, "Landing")

    def fill_response(self, response, success, text):
        response.success = success
        response.message = text
        return response

    def hold_current_position(self):
        self.target_position_ned = [
            self.local_position.x,
            self.local_position.y,
            self.local_position.z,
        ]
        self.target_yaw_ned = self.local_position.heading

    # ------------------------------------------------------------
    # Vehicle checks
    # ------------------------------------------------------------
    def current_time_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def current_time_microseconds(self):
        return self.get_clock().now().nanoseconds // 1000

    def has_healthy_telemetry(self):
        if self.vehicle_status is None or self.local_position is None:
            return False

        now = self.current_time_seconds()
        status_is_fresh = now - self.last_status_time < STATUS_TIMEOUT_SECONDS
        position_is_fresh = now - self.last_position_time < POSITION_TIMEOUT_SECONDS
        position_is_valid = self.local_position.xy_valid and self.local_position.z_valid

        return status_is_fresh and position_is_fresh and position_is_valid

    def is_armed(self):
        return self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def is_offboard(self):
        return self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    # ------------------------------------------------------------
    # State machine
    # ------------------------------------------------------------
    def change_state(self, new_state):
        self.get_logger().info(f"{self.state.name} -> {new_state.name}")
        self.state = new_state
        self.ticks_in_state = 0

    def seconds_in_state(self):
        return self.ticks_in_state / CONTROL_RATE_HZ

    def control_loop(self):
        self.ticks_in_state += 1
        self.state_publisher.publish(String(data=self.state.name))

        if self.state == FlightState.IDLE:
            return

        if self.state == FlightState.LOST_CONTROL:
            self.run_lost_control()
        elif self.state == FlightState.LANDING:
            self.run_landing()
        elif not self.has_healthy_telemetry():
            self.change_state(FlightState.LOST_CONTROL)
        elif self.state == FlightState.PRESTREAM:
            self.run_prestream()
        elif self.state == FlightState.ENGAGING:
            self.run_engaging()
        else:
            self.run_flying()

    def run_prestream(self):
        self.publish_setpoint()

        if self.seconds_in_state() > PRESTREAM_SECONDS:
            self.change_state(FlightState.ENGAGING)

    def run_engaging(self):
        self.publish_setpoint()

        if self.is_offboard() and self.is_armed():
            self.change_state(FlightState.TAKEOFF)
        elif self.seconds_in_state() > ENGAGE_TIMEOUT_SECONDS:
            next_state = FlightState.LANDING if self.is_armed() else FlightState.IDLE
            self.change_state(next_state)
        elif self.is_once_per_second():
            if not self.is_offboard():
                self.request_offboard_mode()
            else:
                self.request_arm()

    def run_flying(self):
        """Handles both TAKEOFF and ACTIVE."""
        if not (self.is_offboard() and self.is_armed()):
            # The pilot or a PX4 failsafe took over, so stop commanding
            self.change_state(FlightState.LOST_CONTROL)
            return

        self.publish_setpoint()

        altitude_error = abs(self.local_position.z - self.target_position_ned[2])
        if self.state == FlightState.TAKEOFF and altitude_error < ALTITUDE_TOLERANCE:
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

    def is_once_per_second(self):
        return self.ticks_in_state % CONTROL_RATE_HZ == 1

    # ------------------------------------------------------------
    # PX4 outputs
    # ------------------------------------------------------------
    def publish_setpoint(self):
        mode = OffboardControlMode()
        mode.position = True
        mode.timestamp = self.current_time_microseconds()
        self.offboard_mode_publisher.publish(mode)

        unused_axes = [math.nan, math.nan, math.nan]

        setpoint = TrajectorySetpoint()
        setpoint.position = self.target_position_ned
        setpoint.velocity = unused_axes
        setpoint.acceleration = unused_axes
        setpoint.yaw = self.target_yaw_ned
        setpoint.yawspeed = math.nan
        setpoint.timestamp = self.current_time_microseconds()
        self.setpoint_publisher.publish(setpoint)

    def request_offboard_mode(self):
        self.send_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            PX4_CUSTOM_MODE_ENABLED,
            PX4_OFFBOARD_MAIN_MODE,
        )

    def request_arm(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def request_land(self):
        self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def send_command(self, command_id, first_parameter=0.0, second_parameter=0.0):
        command = VehicleCommand()
        command.command = command_id
        command.param1 = first_parameter
        command.param2 = second_parameter
        command.target_system = 1
        command.target_component = 1
        command.source_system = 1
        command.source_component = 1
        command.from_external = True
        command.timestamp = self.current_time_microseconds()
        self.command_publisher.publish(command)


def main():
    rclpy.init()
    rclpy.spin(OffboardBridge())


if __name__ == "__main__":
    main()