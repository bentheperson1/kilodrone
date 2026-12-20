from enum import Enum
import math
import rclpy

from rclpy.node import Node
from std_msgs.msg import Empty
from std_srvs.srv import Empty as EmptySrv
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck, VehicleLocalPosition, VehicleStatus

CONTROL_RATE_HZ = 50
COMMAND_INTERVAL_TICKS = 10
FORCE_ARM_MAGIC = 21196.0
OFFBOARD_MAIN_MODE = 6.0

STATUS_TOPICS = ["/fmu/out/vehicle_status", "/fmu/out/vehicle_status_v1"]
POSITION_TOPICS = ["/fmu/out/vehicle_local_position", "/fmu/out/vehicle_local_position_v1"]

# we do not use strings for mission phases in this household
class AirDropMissionPhase(Enum):
	IDLE = 0
	SPOOL = 1
	FALL = 2
	RECOVER = 3
	MISSION = 4

class AirDropMission(Node):
	def __init__(self):
		super().__init__("air_drop_mission")

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.BEST_EFFORT,
			durability=DurabilityPolicy.TRANSIENT_LOCAL,
			history=HistoryPolicy.KEEP_LAST,
			depth=1
		)

		self.declare_parameter("spool_time", 4.0)
		self.declare_parameter("drop_distance", 5.0)
		self.declare_parameter("recovery_climb_speed", 2.0)

		self.spool_time = self.get_parameter("spool_time").value
		self.drop_distance = self.get_parameter("drop_distance").value
		self.recovery_climb_speed = self.get_parameter("recovery_climb_speed").value

		self.local_position = None
		self.vehicle_status = None

		self.hold_position = [0.0, 0.0, 0.0]
		self.hold_yaw = 0.0

		self.phase = AirDropMissionPhase.IDLE
		self.engaged_since = None
		self.release_z = None
		self.control_ticks = 0

		self.offboard_mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", qos_profile)
		self.setpoint_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos_profile)
		self.command_publisher = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", qos_profile)
		self.detach_publisher = self.create_publisher(Empty, "/drone/detach", 10)

		self.create_subscription(VehicleCommandAck, "/fmu/out/vehicle_command_ack", self.on_command_ack, qos_profile)
		self.create_service(EmptySrv, "/kilo/spool_for_drop", self.on_spool_trigger)

		for topic in STATUS_TOPICS:
			self.create_subscription(VehicleStatus, topic, self.on_vehicle_status, qos_profile)

		for topic in POSITION_TOPICS:
			self.create_subscription(VehicleLocalPosition, topic, self.on_local_position, qos_profile)

		self.create_timer(1.0 / CONTROL_RATE_HZ, self.control_loop)

		self.get_logger().info("AirDropMission ready, call /kilo/spool_for_drop to begin")

	def on_spool_trigger(self, request, response):
		if self.phase != AirDropMissionPhase.IDLE:
			self.get_logger().warn("Already running, ignoring spool request")
			return response

		self.phase = AirDropMissionPhase.SPOOL
		self.control_ticks = COMMAND_INTERVAL_TICKS - 1

		self.get_logger().info("Spooling for drop")

		return response

	def on_vehicle_status(self, msg):
		self.vehicle_status = msg

	def on_command_ack(self, msg):
		self.get_logger().info(f"Ack command {msg.command}, result {msg.result}")

	def on_local_position(self, msg):
		self.local_position = msg

	def control_loop(self):
		if self.local_position is None:
			return

		self.control_ticks += 1
		engaged = self.is_engaged()

		if self.phase in [AirDropMissionPhase.IDLE, AirDropMissionPhase.SPOOL]:
			self.hold_yaw = self.local_position.heading

		if self.phase != AirDropMissionPhase.IDLE and not engaged and self.control_ticks % COMMAND_INTERVAL_TICKS == 0:
			self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, OFFBOARD_MAIN_MODE)
			self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, FORCE_ARM_MAGIC)
		
		match self.phase:
			case AirDropMissionPhase.SPOOL:
				self.update_spool(engaged)

			case AirDropMissionPhase.FALL:
				self.update_fall()

			case AirDropMissionPhase.RECOVER:
				self.update_recover()

			case AirDropMissionPhase.MISSION:
				self.update_on_mission()

		self.publish_setpoint()

	def update_spool(self, engaged):
		if not engaged:
			self.engaged_since = None
			return

		now = self.get_clock().now()

		if self.engaged_since is None:
			self.engaged_since = now
			self.get_logger().info("Armed in offboard, spooling")

		if (now - self.engaged_since).nanoseconds / 1e9 >= self.spool_time:
			self.release_z = self.local_position.z
			self.detach_publisher.publish(Empty())
			self.phase = AirDropMissionPhase.FALL

			self.get_logger().info(f"Spool complete, detach published at z {self.release_z:.2f} m (NED)")

	def update_fall(self):
		if not self.local_position.z_valid:
			return

		dropped_distance = self.local_position.z - self.release_z

		if dropped_distance >= self.drop_distance:
			self.phase = AirDropMissionPhase.RECOVER

			self.get_logger().info(f"Dropped {dropped_distance:.2f} m, recovering")

	def update_recover(self):
		if self.local_position.v_z_valid and self.local_position.vz < 0.0:
			self.hold_position = [self.local_position.x, self.local_position.y, self.local_position.z]
			self.phase = AirDropMissionPhase.MISSION

			self.get_logger().info(f"Fall arrested, holding at {self.hold_position}")

	def update_on_mission(self):
		self.hold_position[0] += 0.05

	def is_engaged(self):
		if self.vehicle_status is None:
			return False

		armed = self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED
		offboard = self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

		return armed and offboard

	def publish_setpoint(self):
		holding = self.phase == AirDropMissionPhase.MISSION
		climb_speed = self.recovery_climb_speed if self.phase == AirDropMissionPhase.RECOVER else 0.0
		timestamp = self.get_clock().now().nanoseconds // 1000

		mode = OffboardControlMode()
		mode.position = holding
		mode.velocity = not holding
		mode.timestamp = timestamp
		self.offboard_mode_publisher.publish(mode)

		setpoint = TrajectorySetpoint()
		setpoint.position = self.hold_position if holding else [math.nan] * 3
		setpoint.velocity = [math.nan] * 3 if holding else [0.0, 0.0, -climb_speed]
		setpoint.acceleration = [math.nan] * 3
		setpoint.yaw = self.hold_yaw
		setpoint.yawspeed = math.nan
		setpoint.timestamp = timestamp
		self.setpoint_publisher.publish(setpoint)

	def send_command(self, command_id, param1, param2=0.0):
		msg = VehicleCommand()
		msg.command = command_id
		msg.param1 = param1
		msg.param2 = param2
		msg.target_system = 1
		msg.target_component = 1
		msg.source_system = 1
		msg.source_component = 1
		msg.from_external = True
		msg.timestamp = self.get_clock().now().nanoseconds // 1000
		self.command_publisher.publish(msg)


def main():
	rclpy.init()
	node = AirDropMission()

	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, SystemExit):
		node.get_logger().info("Shutdown requested, commanding NAV_LAND")
		
		if node.is_engaged():
			# Send land command a few times over UDP/DDS to ensure delivery
			for _ in range(5):
				node.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0)
				rclpy.spin_once(node, timeout_sec=0.05)
	finally:
		node.destroy_node()
		if rclpy.ok():
			rclpy.shutdown()


if __name__ == "__main__":
	main()

