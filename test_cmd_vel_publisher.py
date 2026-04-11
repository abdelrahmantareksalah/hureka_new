#!/usr/bin/env python3
"""
Simple ROS2 test node that publishes a short burst of /cmd_vel messages
to verify the `arduino_bridge.py` processes Twist messages into MOT commands.
"""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class CmdVelTest(Node):
    def __init__(self):
        super().__init__('cmd_vel_test')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info('CmdVelTest ready')

    def run(self, duration=5.0, freq=10.0, speed=0.3):
        interval = 1.0 / freq
        end = time.time() + duration
        while time.time() < end:
            msg = Twist()
            msg.linear.x = speed
            self.pub.publish(msg)
            self.get_logger().info(f'Published cmd_vel linear.x={msg.linear.x}')
            time.sleep(interval)
        # stop
        self.pub.publish(Twist())
        self.get_logger().info('Published stop')


def main():
    rclpy.init()
    node = CmdVelTest()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
