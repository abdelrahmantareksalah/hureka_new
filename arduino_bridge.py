#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from nav_msgs.msg import Odometry

import serial
import threading
import math
import time
import os
import subprocess
import socket

def get_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('8.8.8.8', 1))
        IP = s.getsockname()[0]
    except Exception:
        IP = '127.0.0.1'
    finally:
        s.close()
    return IP

def get_windows_ip():
    try:
        output = subprocess.check_output("ipconfig.exe | grep IPv4 -m 1", shell=True).decode('utf-8').strip()
        return output.split(':')[-1].strip()
    except Exception:
        return "<YOUR_WINDOWS_WIFI_IP>"

class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge_node')
        
        # --- 1. NETWORK & ROSBRIDGE SETUP (Same as before) ---
        self.get_logger().info("Cleaning up zombie rosbridge processes...")
        os.system("fuser -k 9090/tcp >/dev/null 2>&1")
        real_ip = get_ip()
        win_ip = get_windows_ip()
        
        # Auto-run the WSL port forwarding script by calling powershell.exe to prompt UAC Admin
        self.get_logger().info(f"Opening Windows Admin prompt to port-forward to WSL IP {real_ip}...")
        ps_cmd = f"powershell.exe -Command \"Start-Process powershell -WindowStyle Hidden -Verb RunAs -ArgumentList '-Command', 'netsh interface portproxy add v4tov4 listenport=9090 listenaddress=0.0.0.0 connectport=9090 connectaddress={real_ip}'\""
        os.system(ps_cmd)
        
        print("\n" + "="*60, flush=True)
        print("🌍 WSL PORT FORWARD TRIGGERED!", flush=True)
        print("Please click 'Yes' on the Windows Admin prompt to allow network routing.")
        print(f"\n📱 PHONE CONNECTION URL: ws://{win_ip}:9090", flush=True)
        print("="*60 + "\n", flush=True)
        
        self.get_logger().info("Launching ROSBridge WebSocket...")
        cmd = ["ros2", "launch", "rosbridge_server", "rosbridge_websocket_launch.xml"]
        self.bridge_process = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        
        # --- 2. START ARDUINO SERIAL LINK ---
        self.serial_port = None
        for port in ['/dev/ttyUSB0', '/dev/ttyACM0']:
            try:
                self.serial_port = serial.Serial(port, 115200, timeout=1)
                self.get_logger().info(f"YAY! Arduino connected on {port}")
                break
            except Exception:
                pass
                
        if not self.serial_port:
            self.get_logger().error("Arduino NOT found! Make sure you used usbipd to pass it into WSL.")
            return

        # --- 3. HARDWARE VARIABLES & SETTINGS ---
        self.WHEEL_DIAMETER = 0.0 # TODO: ENTER YOUR WHEEL DIAMETER IN METERS (e.g. 0.065 for 65mm)
        self.PHYSICAL_SLOTS = 30
        self.PULSES_PER_REV = self.PHYSICAL_SLOTS * 2.0 
        self.METERS_PER_CLICK = (math.pi * self.WHEEL_DIAMETER) / self.PULSES_PER_REV if self.PULSES_PER_REV else 0

        self.alpha = 0.3 # EMA smoothing
        self.s_acc_x = 0.0; self.s_acc_y = 0.0; self.s_acc_z = 0.0
        self.s_gyro_z = 0.0
        
        self.gyro_offset_z = 0.0 # Standard drift calibration could go here
        
        self.last_time = time.time()
        
        # Publishers
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odometry', 10)
        
        # Subscriptions (for Navigation and Motors)
        self.create_subscription(Odometry, '/odometry/filtered', self.location_callback, 10)
        self.create_subscription(NavSatFix, '/goal_gps', self.goal_callback, 10)

        # Thread for reading Serial
        self.serial_thread = threading.Thread(target=self.read_serial_loop)
        self.serial_thread.daemon = True
        self.serial_thread.start()
        
        self.get_logger().info("Setup Complete. Listening to Arduino...")

    def read_serial_loop(self):
        while rclpy.ok():
            if self.serial_port.in_waiting > 0:
                line = self.serial_port.readline().decode('utf-8', errors='ignore').strip()
                if line.startswith("RAW,"):
                    self.parse_and_publish_sensors(line)
            else:
                time.sleep(0.005)

    def parse_and_publish_sensors(self, line):
        # Expected format: RAW,accX,accY,accZ,gyroZ,magX,magY,magZ,ticks
        parts = line.split(',')
        if len(parts) != 10: return
        
        try:
            # 1. Math Conversions!
            raw_acc_x = float(parts[1]) / 16384.0 * 9.81
            raw_acc_y = float(parts[2]) / 16384.0 * 9.81
            raw_acc_z = float(parts[3]) / 16384.0 * 9.81
            
            raw_gyro_z = (float(parts[4]) - self.gyro_offset_z) / 131.0 * (math.pi / 180.0)
            
            mag_x = float(parts[5])
            mag_y = float(parts[6])
            
            ticks = int(parts[9])
            
            # 2. Filtering
            self.s_acc_x = (self.alpha * raw_acc_x) + ((1 - self.alpha) * self.s_acc_x)
            self.s_acc_y = (self.alpha * raw_acc_y) + ((1 - self.alpha) * self.s_acc_y)
            self.s_acc_z = (self.alpha * raw_acc_z) + ((1 - self.alpha) * self.s_acc_z)
            self.s_gyro_z = (self.alpha * raw_gyro_z) + ((1 - self.alpha) * self.s_gyro_z)
            
            yaw = math.atan2(mag_y, mag_x)
            if yaw < 0: yaw += 2 * math.pi
            
            now = self.get_clock().now().to_msg()
            
            # --- PUBLISH IMU ---
            imu_msg = Imu()
            imu_msg.header.stamp = now
            imu_msg.header.frame_id = 'imu_link'
            
            # Orientation
            imu_msg.orientation.x = 0.0
            imu_msg.orientation.y = 0.0
            imu_msg.orientation.z = math.sin(yaw/2.0)
            imu_msg.orientation.w = math.cos(yaw/2.0)
            imu_msg.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.05]
            
            # Velocities
            imu_msg.angular_velocity.x = 0.0; imu_msg.angular_velocity.y = 0.0
            imu_msg.angular_velocity.z = self.s_gyro_z
            imu_msg.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
            
            # Accelerations (Though disabled in EKF)
            imu_msg.linear_acceleration.x = self.s_acc_x
            imu_msg.linear_acceleration.y = self.s_acc_y
            imu_msg.linear_acceleration.z = self.s_acc_z
            imu_msg.linear_acceleration_covariance = [0.05, 0.0, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0, 0.05]
            
            self.imu_pub.publish(imu_msg)
            
            # --- PUBLISH ODOMETRY ---
            current_time = time.time()
            dt = current_time - self.last_time
            if dt > 0:
                distance = ticks * self.METERS_PER_CLICK
                speed_x = distance / dt
                
                odom_msg = Odometry()
                odom_msg.header.stamp = now
                odom_msg.header.frame_id = "odom"
                odom_msg.child_frame_id = "base_link"
                odom_msg.twist.twist.linear.x = float(speed_x)
                
                cov = [0.0] * 36
                cov[0] = 0.01 
                odom_msg.twist.covariance = cov
                
                self.odom_pub.publish(odom_msg)
                
            self.last_time = current_time

        except Exception as e:
            self.get_logger().error(f"Failed to parse serial line: {e}")

    # --- MOTOR CONTROL COMMANDS ---
    def send_motor_cmd(self, speed, direction, step):
        """ Sends the command down to the Arduino over USB. """
        if self.serial_port:
            command = f"MOT,{int(speed)},{int(direction)},{int(step)}\n"
            self.serial_port.write(command.encode('utf-8'))

    def location_callback(self, msg):
        pass

    def goal_callback(self, msg):
        self.get_logger().info(f"Target Acquired from Flutter: Lat {msg.latitude}, Lon {msg.longitude}")
        self.drive_to_target()

    def drive_to_target(self):
        self.get_logger().info("Driving motors! (Example: setting PWM speed 150)")
        self.send_motor_cmd(150, 1, 1)

    def cleanup(self):
        self.get_logger().info("Shutting down... Stopping motors...")
        self.send_motor_cmd(0, 0, 0)
        if self.serial_port:
            self.serial_port.close()
        if hasattr(self, 'bridge_process'):
            self.bridge_process.terminate()
        os.system("fuser -k 9090/tcp >/dev/null 2>&1")

def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
