import rclpy
from std_msgs.msg import String
from rclpy.qos import *
from rclpy.node import Node

from mavsdk import Mavsdk, Configuration, ComponentType
from mavsdk.plugins.telemetry import *
from mavsdk.plugins.offboard import Offboard, PositionNedYaw

from kilo_interfaces.msg import KiloTelemetry

class FlightControllerNode(Node):
    def __init__(self):
        super().__init__("flight_controller_node")

        self.mavlink_address = "serial:///dev/ttyUSB0:57600"
        self.system_timeout_sec = 1.0

        configuration = Configuration.create_with_component_type(ComponentType.COMPANION_COMPUTER)
        self.mavsdk = Mavsdk(configuration)

        self.telemetry_qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.telemetry_rate_sec = 0.25 # Seconds
        self.telemetry_publisher = self.create_publisher(KiloTelemetry, "drone_telemetry", self.telemetry_qos_profile)

        self.mav_system = None
        self.mav_telemetry = None
        self.position_handle = None

        self.telemetry_to_publish = {
            "position": None,
            "attitude": None,
            "health": None
        }

        self.publish_telemetry_timer = self.create_timer(self.telemetry_rate_sec, self.publish_telemetry)

        connection_result = self.mavsdk.add_any_connection(self.mavlink_address)
        self.get_logger().info(f"add_any_connection result: {connection_result}")

        self.connect_timer = self.create_timer(1.0, self.try_connect)

    def try_connect(self):
        system = self.mavsdk.first_autopilot(self.system_timeout_sec)

        if system is None:
            self.get_logger().warn("no autopilot discovered yet")
            return

        self.connect_timer.cancel()
        self.get_logger().info("autopilot discovered")

        self.mav_system = system
        self.mav_telemetry = Telemetry(self.mav_system)

        self.mav_telemetry.set_rate_position(1.0 / self.telemetry_rate_sec)
        self.mav_telemetry.set_rate_attitude_euler(1.0 / self.telemetry_rate_sec)
        self.mav_telemetry.set_rate_health(1.0 / self.telemetry_rate_sec)

        self.position_handle = self.mav_telemetry.subscribe_position(self.on_drone_position)
        self.attitude_handle = self.mav_telemetry.subscribe_attitude_euler(self.on_drone_attitude)
        self.health_handle = self.mav_telemetry.subscribe_health(self.on_drone_health)
        self.get_logger().info("Telemetry subscriptions initialized")

    def on_drone_position(self, position: Position, user_data=None):
        self.telemetry_to_publish["position"] = position

        self.get_logger().debug(f"Drone position: {position}")

    def on_drone_attitude(self, attitude: EulerAngle, user_data=None):
        self.telemetry_to_publish["attitude"] = attitude

        self.get_logger().debug(f"Drone attitude: {attitude}")

    def on_drone_health(self, health: Health, user_data=None):
        self.telemetry_to_publish["health"] = health

        self.get_logger().debug(f"Drone health: {health}")

    def publish_telemetry(self):
        telemetry_msg = KiloTelemetry()

        pos_data = self.telemetry_to_publish["position"]
        attitude_data = self.telemetry_to_publish["attitude"]
        health_data = self.telemetry_to_publish["health"]

        telemetry_msg.header.frame_id = "telemetry"
        telemetry_msg.header.stamp.sec = self.get_clock().now().seconds_nanoseconds()[0]
        telemetry_msg.header.stamp.nanosec = self.get_clock().now().seconds_nanoseconds()[1]

        telemetry_msg.latitude_deg = pos_data.latitude_deg if pos_data else 0.0
        telemetry_msg.longitude_deg = pos_data.longitude_deg if pos_data else 0.0
        telemetry_msg.absolute_altitude_m = pos_data.absolute_altitude_m if pos_data else 0.0
        telemetry_msg.relative_altitude_m = pos_data.relative_altitude_m if pos_data else 0.0

        telemetry_msg.roll_deg = attitude_data.roll_deg if attitude_data else 0.0
        telemetry_msg.pitch_deg = attitude_data.pitch_deg if attitude_data else 0.0
        telemetry_msg.yaw_deg = attitude_data.yaw_deg if attitude_data else 0.0

        telemetry_msg.is_gyrometer_calibration_ok = health_data.is_gyrometer_calibration_ok if health_data else False
        telemetry_msg.is_accelerometer_calibration_ok = health_data.is_accelerometer_calibration_ok if health_data else False
        telemetry_msg.is_magnetometer_calibration_ok = health_data.is_magnetometer_calibration_ok if health_data else False
        telemetry_msg.is_local_position_ok = health_data.is_local_position_ok if health_data else False
        telemetry_msg.is_global_position_ok = health_data.is_global_position_ok if health_data else False
        telemetry_msg.is_home_position_ok = health_data.is_home_position_ok if health_data else False
        telemetry_msg.is_armable = health_data.is_armable if health_data else False

        self.telemetry_publisher.publish(telemetry_msg)

    def destroy_node(self):
        if self.mav_telemetry is not None and self.position_handle is not None:
            self.mav_telemetry.unsubscribe_position(self.position_handle)

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FlightControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()