import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

class KaijuLidarSensing(Node):
    def __init__(self):
        super().__init__('kaiju_lidar_sensing')
        
        # Subscribe to the 'scan' topic
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.listener_callback,
            10) # QoS profile depth
        
        self.get_logger().info('Kilted Kaiju LiDAR Node Started!')

    def listener_callback(self, msg):
        # The 'ranges' array contains distance values in meters
        # Index 0 is usually directly in front of the LiDAR
        front_distance = msg.ranges[0]
        
        if front_distance < 0.5:
            self.get_logger().warn(f"Obstacle detected! Distance: {front_distance:.2f}m")
        else:
            self.get_logger().info(f"Clear ahead: {front_distance:.2f}m")

def main(args=None):
    rclpy.init(args=args)
    node = KaijuLidarSensing()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()