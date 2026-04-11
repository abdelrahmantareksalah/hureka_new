#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix
from gpiozero import DigitalOutputDevice, PWMOutputDevice

import socket
import subprocess
import os
import time
import threading
import math

def get_ip():
    """Returns the primary local IP address of the Pi."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('8.8.8.8', 1))
        IP = s.getsockname()[0]
    except Exception:
        IP = '127.0.0.1'
    finally:
        s.close()
    return IP

class BuggyNetworkAndMain(Node):
    def __init__(self):
        super().__init__('main_control_and_network')
        
        # --- ROSBRIDGE SETUP ---
        self.get_logger().info("Cleaning up zombie rosbridge processes...")
        os.system("fuser -k 9090/tcp >/dev/null 2>&1")
        
        real_ip = get_ip()
        
        # Print the WSL Portproxy instructions for Windows
        print("\n" + "="*60, flush=True)
        print("🌍 WSL TO WINDOWS PORT FORWARDING INSTRUCTIONS:", flush=True)
        print(f"Run this in an Administrator PowerShell on Windows:", flush=True)
        print(f"  netsh interface portproxy add v4tov4 listenport=9090 listenaddress=0.0.0.0 connectport=9090 connectaddress={real_ip}", flush=True)
        print(f"\n📱 PHONE CONNECTION URL:", flush=True)
        print(f"  ws://<YOUR_WINDOWS_WIFI_IP>:9090", flush=True)
        print("="*60 + "\n", flush=True)
        
        self.get_logger().info("Launching ROSBridge WebSocket...")
        cmd = ["ros2", "launch", "rosbridge_server", "rosbridge_websocket_launch.xml"]
        self.bridge_process = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        
        # --- HARDWARE SETUP ---
        self.get_logger().info("Initializing Motors...")
        self.motor_speed = PWMOutputDevice(17) # PWM for variable speed
        self.stepper_dir = DigitalOutputDevice(18)
        self.stepper_step = DigitalOutputDevice(27)
        
        # --- ROS 2 SETUP ---
        self.create_subscription(Odometry, '/odometry/filtered', self.location_callback, 10)
        self.create_subscription(NavSatFix, '/flutter/gps', self.gps_callback, 10)
        self.create_subscription(NavSatFix, '/goal_gps', self.goal_callback, 10)
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_lat = None
        self.current_lon = None
        self.origin_lat = None
        self.origin_lon = None
        self.target_lat = None
        self.target_lon = None
        self.target_x = None
        self.target_y = None
        self.target_set = False
        self.driving = False
        self.steering_active = False
        self.stepper_state = False
        self.stepper_timer = self.create_timer(0.02, self.stepper_pulse)
        self.control_timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info("Buggy Brain Online! Waiting for GPS Target from Flutter App...")

    def location_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        self.current_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def gps_callback(self, msg):
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        if self.origin_lat is None or self.origin_lon is None:
            self.origin_lat = self.current_lat
            self.origin_lon = self.current_lon
            self.get_logger().info(f"GPS origin set: lat={self.origin_lat}, lon={self.origin_lon}")

    def goal_callback(self, msg):
        self.target_lat = msg.latitude
        self.target_lon = msg.longitude
        self.target_set = False
        self.get_logger().info(f"Target Acquired: Lat {self.target_lat}, Lon {self.target_lon}")
        self.drive_to_target()

    def latlon_to_xy(self, lat, lon):
        if self.origin_lat is None or self.origin_lon is None:
            return None, None

        earth_radius = 6371000.0
        dlat = math.radians(lat - self.origin_lat)
        dlon = math.radians(lon - self.origin_lon)
        mean_lat = math.radians((lat + self.origin_lat) / 2.0)
        x = earth_radius * dlon * math.cos(mean_lat)
        y = earth_radius * dlat
        return x, y

    def drive_to_target(self):
        self.get_logger().info("Calculating route and turning on motors...")
        if self.target_lat is None or self.target_lon is None:
            self.get_logger().warn("Goal GPS is not set yet.")
            return

        self.target_x, self.target_y = self.latlon_to_xy(self.target_lat, self.target_lon)
        if self.target_x is None:
            self.get_logger().warn("Cannot convert GPS target to local coordinates until current GPS origin is available.")
            return

        self.target_set = True
        self.driving = True
        self.get_logger().info(f"Target local coordinates: x={self.target_x:.2f}, y={self.target_y:.2f}")

    def control_loop(self):
        if not self.target_set or self.target_x is None or self.target_y is None:
            return

        dx = self.target_x - self.current_x
        dy = self.target_y - self.current_y
        distance = math.hypot(dx, dy)
        goal_angle = math.atan2(dy, dx)
        heading_error = math.atan2(math.sin(goal_angle - self.current_yaw), math.cos(goal_angle - self.current_yaw))

        if distance < 0.5:
            self.get_logger().info(f"Arrived at goal (distance={distance:.2f} m). Stopping.")
            self.target_set = False
            self.driving = False
            self.steering_active = False
            self.motor_speed.off()
            self.stepper_step.off()
            return

        if abs(heading_error) > 0.25:
            self.driving = False
            self.steering_active = True
            self.motor_speed.off()
            self.stepper_dir.value = 1 if heading_error > 0 else 0
            self.get_logger().info(f"Steering toward goal: error={math.degrees(heading_error):.1f} deg")
        else:
            self.steering_active = False
            self.stepper_step.off()
            self.motor_speed.value = min(0.8, 0.4 + 0.4 * (1.0 - abs(heading_error) / 0.25))
            self.driving = True
            self.get_logger().info(f"Driving toward goal: distance={distance:.2f} m, speed={self.motor_speed.value:.2f}")

    def stepper_pulse(self):
        if not self.steering_active:
            self.stepper_step.off()
            return

        self.stepper_state = not self.stepper_state
        if self.stepper_state:
            self.stepper_step.on()
        else:
            self.stepper_step.off()

    def cleanup(self):
        self.get_logger().info("Shutting down motors and released ports...")
        self.target_set = False
        self.driving = False
        self.steering_active = False
        self.motor_speed.off()
        self.stepper_step.off()
        self.stepper_dir.off()
        if hasattr(self, 'bridge_process'):
            self.bridge_process.terminate()
        os.system("fuser -k 9090/tcp >/dev/null 2>&1")

def main(args=None):
    rclpy.init(args=args)
    node = BuggyNetworkAndMain()
    
    try:
        rclpy.spin(node) # Keeps the brain alive and listening
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard Interrupt Detected...")
    finally:
        node.cleanup()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
