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
        self.create_subscription(NavSatFix, '/goal_gps', self.goal_callback, 10)
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.target_lat = None
        self.target_lon = None
        
        self.get_logger().info("Buggy Brain Online! Waiting for GPS Target from Flutter App...")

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
        
    def cleanup(self):
        self.get_logger().info("Shutting down motors and released ports...")
        self.motor_speed.off() 
        self.stepper_step.off()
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
