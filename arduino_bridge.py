import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time
import math
import os

class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        
        # --- Serial Configuration ---
        SERIAL_PORT = '/dev/ttyACM0'
        BAUD_RATE = 9600  # Arduino firmware uses 9600 in provided sketch
        
        try:
            self.serial_conn = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
            time.sleep(2) 
            self.get_logger().info(f"Successfully connected to Arduino on {SERIAL_PORT} at {BAUD_RATE} baud")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to connect to Arduino: {e}")
            raise SystemExit

        # --- ROS2 Subscribers ---
        self.cmd_vel_sub = self.create_subscription(
            Twist, 
            '/cmd_vel', 
            self.cmd_vel_callback, 
            10
        )

        # State tracking for motor control (for simple UART protocol expected by Arduino sketch)
        self.current_state = 'S'  # last sent command char: F,B,L,R,S
        self.current_speed = None
        # Force max speed if environment variable set (useful for diagnostics)
        self.force_max_speed = str(os.environ.get('ARDUINO_FORCE_MAX', '0')).lower() in ('1', 'true', 'yes')
        self.get_logger().info(f"Force max speed: {self.force_max_speed}")
        # Subscribe to explicit speed topic as well
        from std_msgs.msg import Int32
        self.speed_sub = self.create_subscription(Int32, '/robot_speed', self.speed_callback, 10)
        self.get_logger().info("Arduino Bridge ready. Listening to /cmd_vel and /robot_speed (UART 9600).")

    def cmd_vel_callback(self, msg):
        """
        Convert ROS Twist commands to Arduino MOT format.
        MOT format: MOT,speed,dir,step\n
        where:
          - speed: 0-255 PWM value
          - dir: 0=right, 1=left
          - step: 0 or 1 for stepper pulse
        """
        linear_x = msg.linear.x
        angular_z = msg.angular.z
        
        # Convert linear velocity to motor speed (0-255)
        speed = int(abs(linear_x) * 255)
        speed = max(0, min(255, speed))

        # Decide movement char: steering has priority
        if abs(angular_z) > 0.1 and abs(angular_z) > abs(linear_x):
            # Invert mapping: send 'R' for positive angular_z to turn right
            cmd = 'R' if angular_z > 0 else 'L'
        elif linear_x > 0.1:
            cmd = 'F'
        elif linear_x < -0.1:
            cmd = 'B'
        else:
            cmd = 'S'

        # Send speed if changed and if not stopping
        # If forcing max speed, override the computed speed
        if cmd != 'S' and self.force_max_speed:
            speed = 255

        if cmd != 'S' and self.current_speed != speed:
            self.send_speed(speed)
            self.current_speed = speed

        # Send movement command if changed
        if cmd != self.current_state:
            self.send_command(cmd)
            self.current_state = cmd

    def speed_callback(self, msg):
        # Explicit speed setter topic (/robot_speed) — send V<value>
        try:
            speed = int(msg.data)
        except Exception:
            return
        speed = max(0, min(255, speed))
        # honor force-max if set
        if self.force_max_speed:
            speed = 255

        if speed != self.current_speed:
            self.send_speed(speed)
            self.current_speed = speed

    def send_command(self, ch):
        """Send a single-character command expected by the Arduino sketch."""
        if not self.serial_conn or not self.serial_conn.is_open:
            return
        try:
            data = f"{ch}\n".encode('utf-8')
            self.serial_conn.write(data)
            self.serial_conn.flush()
            self.get_logger().info(f"Sent cmd to Arduino: {ch}")
        except Exception as e:
            self.get_logger().error(f"Failed to send cmd to Arduino: {e}")

    def send_speed(self, speed):
        """Send speed using 'V' prefix, e.g. V180"""
        if not self.serial_conn or not self.serial_conn.is_open:
            return
        try:
            data = f"V{int(speed)}\n".encode('utf-8')
            self.serial_conn.write(data)
            self.serial_conn.flush()
            self.get_logger().info(f"Sent speed to Arduino: V{int(speed)}")
        except Exception as e:
            self.get_logger().error(f"Failed to send speed to Arduino: {e}")

def main(args=None):
    rclpy.init(args=args)
    bridge_node = ArduinoBridge()
    
    try:
        rclpy.spin(bridge_node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop the motors before shutting down
        try:
            bridge_node.send_command('S')
            bridge_node.send_speed(0)
        except Exception:
            pass
        if hasattr(bridge_node, 'serial_conn') and bridge_node.serial_conn.is_open:
            bridge_node.serial_conn.close()
        bridge_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()