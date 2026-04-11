#!/usr/bin/env python3
import smbus
import time
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class GY87Driver(Node):
    def __init__(self):
        super().__init__('gy87_driver')
        
        # 1. I2C Setup
        try:
            self.bus = smbus.SMBus(1)
        except Exception as e:
            self.get_logger().error(f"Failed to open I2C bus: {e}")
            raise SystemExit
        
        self.MPU_ADDR = 0x68 
        self.MAG_ADDR = 0x1E
        
        # Wake up MPU
        try:
            self.bus.write_byte_data(self.MPU_ADDR, 0x6B, 0x00)
        except OSError as e:
            self.get_logger().error(f"Failed to initialize MPU6050: {e}. Check I2C connection & addresses.")
            raise SystemExit

        # --- ENABLE MPU6050 DIGITAL LOW PASS FILTER (DLPF) ---
        self.bus.write_byte_data(self.MPU_ADDR, 0x1A, 0x05) 
        
        # --- ENABLE MAGNETOMETER (HMC5883L) ---
        self.bus.write_byte_data(self.MPU_ADDR, 0x37, 0x02)
        time.sleep(0.1)
        try:
            self.bus.write_byte_data(self.MAG_ADDR, 0x02, 0x00)
        except OSError as e:
            self.get_logger().warn(f"Magnetometer initialization failed: {e}. Continuing without mag calibration.")
        
        # 2. Variables for Software Filter (EMA)
        self.alpha = 0.3  # EMA Smoothing Factor (0.0 to 1.0, lower = smoother but more lag)
        self.smoothed_gyro_z = 0.0
        self.smoothed_acc_x = 0.0
        self.smoothed_acc_y = 0.0
        self.smoothed_acc_z = 0.0
        
        self.gyro_offset_z = 0.0
        self.mag_offset_x = 0.0 # Placeholder for mag calibration
        self.mag_offset_y = 0.0
        
        # Publisher for ROS 2 EKF
        self.publisher_ = self.create_publisher(Imu, '/imu/data_raw', 10)
        
        # 3. Auto-Calibrate Gyro
        self._auto_calibrate_gyro()
        
        # 4. Timer (20Hz)
        self.timer = self.create_timer(0.05, self.publish_imu)

    def read_word_2c(self, addr, reg):
        high = self.bus.read_byte_data(addr, reg)
        low = self.bus.read_byte_data(addr, reg + 1)
        val = (high << 8) + low
        if val >= 0x8000:
            return -((65535 - val) + 1)
        return val

    def read_mag_raw(self):
        try:
            data = self.bus.read_i2c_block_data(self.MAG_ADDR, 0x03, 6)
            def convert(msb, lsb):
                val = (msb << 8) | lsb
                return -((65535 - val) + 1) if val >= 0x8000 else val
            x = convert(data[0], data[1])
            z = convert(data[2], data[3])
            y = convert(data[4], data[5])
            return x, y, z
        except Exception as e:
            self.get_logger().error(f"Mag read failed: {e}")
            return 0, 0, 0

    def _auto_calibrate_gyro(self):
        self.get_logger().info("Calibrating Gyro... Keep Buggy STILL!")
        samples = 100
        sum_z = 0
        for _ in range(samples):
            sum_z += self.read_word_2c(self.MPU_ADDR, 0x47) / 131.0
            time.sleep(0.01)
        self.gyro_offset_z = sum_z / samples
        self.get_logger().info("Calibration Complete!")
        
        # Seed initial filter values
        self.smoothed_acc_x = self.read_word_2c(self.MPU_ADDR, 0x3B) / 16384.0 * 9.81
        self.smoothed_acc_y = self.read_word_2c(self.MPU_ADDR, 0x3D) / 16384.0 * 9.81
        self.smoothed_acc_z = self.read_word_2c(self.MPU_ADDR, 0x3F) / 16384.0 * 9.81

    def publish_imu(self):
        # Read Raw Gyro & Accel
        raw_gz = self.read_word_2c(self.MPU_ADDR, 0x47) / 131.0
        gyro_z = (raw_gz - self.gyro_offset_z) * (math.pi / 180.0)
        
        acc_x = self.read_word_2c(self.MPU_ADDR, 0x3B) / 16384.0 * 9.81
        acc_y = self.read_word_2c(self.MPU_ADDR, 0x3D) / 16384.0 * 9.81
        acc_z = self.read_word_2c(self.MPU_ADDR, 0x3F) / 16384.0 * 9.81
        
        # Read Magnetometer for absolute Heading (Yaw)
        mag_x, mag_y, _ = self.read_mag_raw()
        mag_x = mag_x - self.mag_offset_x
        mag_y = mag_y - self.mag_offset_y
        yaw = math.atan2(mag_y, mag_x)
        if yaw < 0: yaw += 2 * math.pi
        
        # Apply Software Filter (EMA)
        self.smoothed_gyro_z = (self.alpha * gyro_z) + ((1 - self.alpha) * self.smoothed_gyro_z)
        self.smoothed_acc_x = (self.alpha * acc_x) + ((1 - self.alpha) * self.smoothed_acc_x)
        self.smoothed_acc_y = (self.alpha * acc_y) + ((1 - self.alpha) * self.smoothed_acc_y)
        self.smoothed_acc_z = (self.alpha * acc_z) + ((1 - self.alpha) * self.smoothed_acc_z)
        
        # Create ROS 2 Message
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        
        # 1. Provide Orientation (Quaternion from Yaw)
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = math.sin(yaw/2.0)
        msg.orientation.w = math.cos(yaw/2.0)
        msg.orientation_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.05 # We assume slight magnetic noise
        ]
        
        # 2. Provide Angular Velocity
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = float(self.smoothed_gyro_z)
        msg.angular_velocity_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01
        ]
        
        # 3. Provide Linear Acceleration
        msg.linear_acceleration.x = float(self.smoothed_acc_x)
        msg.linear_acceleration.y = float(self.smoothed_acc_y)
        msg.linear_acceleration.z = float(self.smoothed_acc_z)
        msg.linear_acceleration_covariance = [
            0.05, 0.0, 0.0,
            0.0, 0.05, 0.0,
            0.0, 0.0, 0.05
        ]

        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = GY87Driver() 
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()