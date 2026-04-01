#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from gpiozero import DigitalOutputDevice, PWMOutputDevice

class BuggyMaster(Node):
    def __init__(self):
        super().__init__('main_control')
        
        # --- HARDWARE SETUP ---
        self.motor_speed = PWMOutputDevice(17) # PWM for variable speed
        self.stepper_dir = DigitalOutputDevice(18)
        self.stepper_step = DigitalOutputDevice(27)
        
        # --- ROS 2 SETUP ---
        self.create_subscription(Odometry, '/odometry/filtered', self.location_callback, 10)
        self.create_subscription(NavSatFix, '/goal_gps', self.goal_callback, 10)
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.target_lat = None
        self.target_lon = None
        
        self.get_logger().info("Buggy Brain Online! Waiting for GPS Target...")

    def location_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def goal_callback(self, msg):
        self.target_lat = msg.latitude
        self.target_lon = msg.longitude
        self.get_logger().info(f"Target Acquired: Lat {self.target_lat}, Lon {self.target_lon}")
        self.drive_to_target()

    def drive_to_target(self):
        self.get_logger().info("Calculating route and turning on motors...")
        # Motor logic will go here

def main(args=None):
    rclpy.init(args=args)
    node = BuggyMaster()
    
    try:
        rclpy.spin(node) # Keeps the brain alive and listening
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down motors...")
    finally:
        node.motor_speed.off() 
        node.stepper_step.off()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


    .
    .
    .
    .
    .