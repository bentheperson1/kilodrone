import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

# on activation, send trigger to air drop to spool up payload and then wait for drone to be ready for drop
# once drone is ready, air drop will send a /drone/detach message to trigger the detach mechanism 

class DetachTriggerNode(Node):
    def __init__(self):
        super().__init__('detach_trigger_node')
        self.detach_pub = self.create_publisher(Empty, '/drone/detach', 10)

    def trigger_detach(self):
        self.get_logger().info('Triggering /drone/detach...')
        self.detach_pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = DetachTriggerNode()

    # Wait briefly for DDS discovery so the bridge doesn't miss the first message
    rclpy.spin_once(node, timeout_sec=0.5)
    node.trigger_detach()
    rclpy.spin_once(node, timeout_sec=0.5)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
