#!/usr/bin/env python3
from gpiozero import DigitalInputDevice
import time
import math
import os

# --- HARDWARE CONFIGURATION ---
ENCODER_PIN = 22

# IMPORTANT: We doubled this! 20 physical slots * 2 edges (on/off) = 40 ticks
PULSES_PER_REV = 40.0        
WHEEL_DIAMETER_METERS = 0.065 
.
# Math
CIRCUMFERENCE = math.pi * WHEEL_DIAMETER_METERS
METERS_PER_CLICK = CIRCUMFERENCE / PULSES_PER_REV

# Tracking variables
pulse_count = 0
total_distance = 0.0

def encoder_callback():
    """Fires instantly on EVERY state change (on AND off)."""
    global pulse_count
    pulse_count += 1

def main():
    global pulse_count, total_distance
    os.system('clear')
    print("=== WHEEL ENCODER TEST (COUNTING ON & OFF) ===")
    
    # 1. Setup the Pin 
    encoder = DigitalInputDevice(ENCODER_PIN, pull_up=True)
    
    # 2. Attach the interrupt to BOTH edges!
    encoder.when_activated = encoder_callback   # Counts the "ON"
    encoder.when_deactivated = encoder_callback # Counts the "OFF"
    
    print(f"[*] Pin: GPIO {ENCODER_PIN}")
    print(f"[*] Distance per tick: {METERS_PER_CLICK:.5f} meters")
    print("\n[*] Spin the wheel! (Ctrl+C to stop)\n")
    
    try:
        last_time = time.time()
        
        while True:
            time.sleep(0.5) 
            
            current_time = time.time()
            time_elapsed = current_time - last_time
            
            # Grab clicks and reset instantly
            clicks_this_loop = pulse_count
            pulse_count = 0 
            
            # Math
            distance_this_loop = clicks_this_loop * METERS_PER_CLICK
            total_distance += distance_this_loop
            speed_m_s = distance_this_loop / time_elapsed if time_elapsed > 0 else 0.0
            
            print(f"Ticks: {clicks_this_loop:>3} | Speed: {speed_m_s:>5.2f} m/s | Total Distance: {total_distance:>5.2f} m")
            
            last_time = current_time

    except KeyboardInterrupt:
        print("\n[*] Test stopped.")

if __name__ == "__main__":
    main()