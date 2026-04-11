#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gpiozero import DigitalInputDevice
import time
import math

class EncoderDriver(Node):
    def __init__(self):
        super().__init__('encoder_driver')
        
        # 1. Create the Publisher that the EKF is listening to
        self.publisher_ = self.create_publisher(Odometry, '/wheel/odometry', 10)
        
        # 2. Hardware Setup & Math
        self.ENCODER_PIN = 22
        
        # You had 60 physical slots. We multiply by 2 because we count the ON and the OFF!
        self.PHYSICAL_SLOTS = 20

        self.PULSES_PER_REV = self.PHYSICAL_SLOTS * 2.0 
        
        self.WHEEL_DIAMETER = 0.055 # TODO: ENTER YOUR WHEEL DIAMETER IN METERS (e.g. 0.065 for 65mm)
        if self.WHEEL_DIAMETER <= 0:
            self.get_logger().error("WHEEL DIAMETER IS 0.0! Velocity calculation will be 0. Update encoder_driver.py")
        self.METERS_PER_CLICK = (math.pi * self.WHEEL_DIAMETER) / self.PULSES_PER_REV
        
        # 3. Setup gpiozero (Replaces RPi.GPIO)
        self.encoder = DigitalInputDevice(self.ENCODER_PIN, pull_up=True)
        
        # Attach the interrupt to BOTH edges!
        self.encoder.when_activated = self.encoder_callback
        self.encoder.when_deactivated = self.encoder_callback
        
        # 4. Tracking Variables
        self.tick_count = 0
        self.last_time = time.time()
        
        # 5. Publish at 20Hz (20 times a second)
        self.timer = self.create_timer(0.05, self.publish_odometry)
        self.get_logger().info(f"Encoder Driver Started. Listening on GPIO {self.ENCODER_PIN} (Both Edges)...")

    def encoder_callback(self):
        """Hardware interrupt: Instantly counts a tick when the wheel spins (on AND off)."""
        self.tick_count += 1

    def publish_odometry(self):
        current_time = time.time()
        dt = current_time - self.last_time
        
        # Calculate speed for this fraction of a second
        clicks = self.tick_count
        self.tick_count = 0 # Reset for the next loop
        
        distance = clicks * self.METERS_PER_CLICK
        speed_x = distance / dt if dt > 0 else 0.0
        
        # Create the standard ROS 2 Odometry message
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        
        # We only care about linear speed in the X direction (forward)
        msg.twist.twist.linear.x = float(speed_x)
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.linear.z = 0.0
        
        # Covariance is a 36-element array (6x6 matrix). 
        # Index 0 is X-velocity. We give it a small number (0.01) so the EKF trusts it.
        covariance = [0.0] * 36
        covariance[0] = 0.01 
        msg.twist.covariance = covariance
        
        # Send it to the EKF!
        self.publisher_.publish(msg)
        
        self.last_time = current_time

def main(args=None):
    rclpy.init(args=args)
    node = EncoderDriver()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down Encoder Driver...")
    finally:
        # Note: gpiozero automatically cleans up pins on exit, so GPIO.cleanup() is removed!
        node.destroy_node()
        rclpy.shutdown()
if __name__ == "__main__":
    main()