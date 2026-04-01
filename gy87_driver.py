#!/usr/bin/env python3
import smbus
import time
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

# 1. We renamed the class to match your intent and inherited from 'Node'
class GY87Driver(Node):
    def __init__(self):
        # Initialize the. ROS 2 Node
        super().__init__('gy87_driver')
        
        # I2C Setup
        self.bus = smbus.SMBus(1)
        self.MPU_ADDR = 0x68 
        self.bus.write_byte_data(self.MPU_ADDR, 0x6B, 0x00) # Wake up
        
        # Variables
        self.gyro_offset_z = 0.0
        self.last_time = self.get_clock().now()
        
        # Publisher for ROS 2 EKF
        self.publisher_ = self.create_publisher(Imu, '/imu/data_raw', 10)
        
        # Auto-Calibrate and Timer
        self._auto_calibrate_gyro()
        self.timer = self.create_timer(0.05, self.publish_imu) # 20Hz

    def read_word_2c(self, addr, reg):
        high = self.bus.read_byte_data(addr, reg)
        low = self.bus.read_byte_data(addr, reg + 1)
        val = (high << 8) + low
        if val >= 0x8000:
            return -((65535 - val) + 1)
        return val

    def _auto_calibrate_gyro(self):
        self.get_logger().info("Calibrating Gyro... Keep Buggy STILL!")
        samples = 100
        sum_z = 0
        for _ in range(samples):
            sum_z += self.read_word_2c(self.MPU_ADDR, 0x47) / 131.0
            time.sleep(0.01)
        self.gyro_offset_z = sum_z / samples
        self.get_logger().info("Calibration Complete!")

    def publish_imu(self):
        # Read raw data
        raw_gz = self.read_word_2c(self.MPU_ADDR, 0x47) / 131.0
        gyro_z = (raw_gz - self.gyro_offset_z) * (math.pi / 180.0) # Convert to Radians/sec

        acc_x = self.read_word_2c(self.MPU_ADDR, 0x3B) / 16384.0 * 9.81
        acc_y = self.read_word_2c(self.MPU_ADDR, 0x3D) / 16384.0 * 9.81
        acc_z = self.read_word_2c(self.MPU_ADDR, 0x3F) / 16384.0 * 9.81

        # Create ROS 2 Message
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        
        # Velocity (Yaw rate)
        msg.angular_velocity.z = gyro_z
        
        # Acceleration
        msg.linear_acceleration.x = acc_x
        msg.linear_acceleration.y = acc_y
        msg.linear_acceleration.z = acc_z

        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    # 2. Call the class we actually defined above!
    node = GY87Driver() 
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()