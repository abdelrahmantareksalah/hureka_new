#!/usr/bin/env python3
import socket
import subprocess
import os
import time.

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

def start_rosbridge():
    """Launches the rosbridge_websocket node as a background process."""
    cmd = ["ros2", "launch", "rosbridge_server", "rosbridge_websocket_launch.xml"]
    process = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    return process

def main():
    # 1. Kill any zombie processes on the ROSBridge port
    os.system("fuser -k 9090/tcp >/dev/null 2>&1")

    # 2. Get IP and Print Banner (NOW WITH FLUSH=TRUE)
    real_ip = get_ip()
    print("="*45, flush=True)
    print(f"📡 KILTED PI IP:     {real_ip}", flush=True)
    print(f"🔗 APP CONNECTION:   ws://{real_ip}:9090", flush=True)
    print("="*45, flush=True)

    # 3. Launch ROSBridge
    print("\n[*] Launching ROSBridge WebSocket...", flush=True)
    bridge = start_rosbridge()

    try:
        print("[READY] Bridge is live. Connect your phone now.", flush=True)
        print("        Press Ctrl+C to stop.", flush=True)
        
        # THIS LOOP KEEPS THE SCRIPT ALIVE!
        while True:
            time.sleep(1)
            
    except KeyboardInterrupt:
        print("\n[!] Shutting down...", flush=True)
    finally:
        if 'bridge' in locals():
            bridge.terminate()
        os.system("fuser -k 9090/tcp >/dev/null 2>&1")
        print("[*] Port 9090 released. System Offline.", flush=True)

if __name__ == '__main__':
    main()

