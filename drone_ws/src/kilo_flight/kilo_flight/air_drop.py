import rclpy

from collections import deque

from rclpy.node import Node
from std_msgs.msg import Empty
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import VehicleLocalPosition, VehicleCommand


class AirDropMission(Node):
	def __init__(self):
		super().__init__("air_drop_mission")

		qos_profile = QoSProfile(
			reliability=ReliabilityPolicy.BEST_EFFORT,
			durability=DurabilityPolicy.TRANSIENT_LOCAL,
			history=HistoryPolicy.KEEP_LAST,
			depth=1
		)

		self.declare_parameter("arm_drop_distance", 5.0)
		self.declare_parameter("baseline_sample_count", 25)

		self.arm_drop_distance = self.get_parameter("arm_drop_distance").value
		self.baseline_sample_count = self.get_parameter("baseline_sample_count").value

		self.z_history = deque(maxlen=self.baseline_sample_count)
		self.baseline_z = None

		self.triggered_drop = False
		self.arm_sent = False

		self.detach_subscriber = self.create_subscription(Empty, "/drone/detach", self.on_detach, 10)
		self.local_position_subscriber = self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.on_local_position, qos_profile)
		self.vehicle_command_publisher = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", qos_profile)

		self.get_logger().info(f"AirDropMission initialized, arming {self.arm_drop_distance} m below the drop point")

	def on_local_position(self, msg):
		if not msg.z_valid:
			return

		if not self.triggered_drop:
			self.z_history.append(msg.z)
			return

		if self.arm_sent:
			return

		dropped_distance = msg.z - self.baseline_z

		if dropped_distance >= self.arm_drop_distance:
			self.arm_sent = True

			self.get_logger().info(f"Dropped {dropped_distance:.2f} m, force arming")
			self.send_arm_command(force_in_sim=True)

	def on_detach(self, msg):
		if self.triggered_drop:
			return

		if len(self.z_history) == 0:
			self.get_logger().warn("Detach received before any valid local position, ignoring")
			return

		self.baseline_z = sum(self.z_history) / len(self.z_history)
		self.triggered_drop = True

		self.get_logger().info(f"Detached, baseline z {self.baseline_z:.2f} m (NED), arming after {self.arm_drop_distance} m of drop")

	def send_arm_command(self, force_in_sim: bool = False):
		msg = VehicleCommand()
		msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
		msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
		msg.param1 = 1.0
		msg.param2 = 21196.0 if force_in_sim else 0.0
		msg.target_system = 1
		msg.target_component = 1
		msg.source_system = 1
		msg.source_component = 1
		msg.from_external = not force_in_sim

		self.vehicle_command_publisher.publish(msg)


def main():
	rclpy.init()
	node = AirDropMission()

	try:
		rclpy.spin(node)
	except SystemExit:
		pass

	node.destroy_node()
	rclpy.shutdown()


if __name__ == "__main__":
	main()