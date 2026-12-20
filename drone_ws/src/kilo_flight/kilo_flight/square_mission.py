import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

BRIDGE = "/kilo/offboard_bridge"
DWELL_SECONDS = 8.0

SQUARE = [(5.0, 0.0, 2.0), (5.0, 5.0, 2.0), (0.0, 5.0, 2.0), (0.0, 0.0, 2.0)]

class SquareMission(Node):
    def __init__(self):
        super().__init__("square_mission")

        self.bridge_state = None
        self.waypoint_index = 0
        self.next_goal_time = 0.0
        self.takeoff_future = None
        self.land_future = None
        self.took_off = False
        self.mission_complete = False

        self.goal_publisher = self.create_publisher(PoseStamped, f"{BRIDGE}/goal_pose", 10)
        self.create_subscription(String, f"{BRIDGE}/state", self.on_state, 10)
        self.takeoff_client = self.create_client(Trigger, f"{BRIDGE}/takeoff")
        self.land_client = self.create_client(Trigger, f"{BRIDGE}/land")

        self.timer = self.create_timer(0.15, self.update)

    def on_state(self, message):
        self.bridge_state = message.data

    def update(self):
        now = self.get_clock().now().nanoseconds / 1e9

        if not self.took_off:
            self.try_takeoff()
            return

        if self.waypoint_index >= len(SQUARE) and now >= self.next_goal_time:
            self.try_land()
            return

        if self.bridge_state != "ACTIVE" or now < self.next_goal_time:
            return

        self.send_goal(*SQUARE[self.waypoint_index])
        self.waypoint_index += 1
        self.next_goal_time = now + DWELL_SECONDS

    def try_takeoff(self):
        if self.takeoff_future is None:
            if self.bridge_state == "IDLE" and self.takeoff_client.service_is_ready():
                self.takeoff_future = self.takeoff_client.call_async(Trigger.Request())
            return

        if not self.takeoff_future.done():
            return

        if self.takeoff_future.result().success:
            self.took_off = True
        else:
            self.get_logger().info(f"Takeoff rejected: {self.takeoff_future.result().message}")
            self.takeoff_future = None

    def try_land(self):
        if self.land_future is None:
            if self.land_client.service_is_ready():
                self.get_logger().info("Waypoints complete. Requesting land...")
                self.land_future = self.land_client.call_async(Trigger.Request())
            return

        if not self.land_future.done():
            return

        if self.land_future.result().success:
            self.get_logger().info("Landing confirmed. Exiting mission node.")
            self.timer.cancel()
            self.mission_complete = True
        else:
            self.get_logger().warn(f"Land rejected: {self.land_future.result().message}")
            self.land_future = None

    def send_goal(self, east, north, up):
        goal = PoseStamped()
        goal.pose.position.x = east
        goal.pose.position.y = north
        goal.pose.position.z = up
        goal.pose.orientation.w = 1.0
        self.goal_publisher.publish(goal)


def main():
    rclpy.init()
    node = SquareMission()

    try:
        while rclpy.ok() and not node.mission_complete:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
