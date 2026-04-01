# #!/usr/bin/env python3
# import smbus
# import time
# import os

# # MPU6050 (GY-87 Gyro/Accel chip) I2C Address
# MPU_ADDR = 0x68

# # Initialize I2C Bus (Bus 1 is standard for Raspberry Pi)
# try:.
#     bus = smbus.SMBus(1)
# except Exception as e:
#     print(f"Failed to open I2C bus. Is it enabled? Error: {e}")
#     exit(1)

# def read_word_2c(addr, reg):
#     """Reads 16-bit raw data from the I2C register."""
#     high = bus.read_byte_data(addr, reg)
#     low = bus.read_byte_data(addr, reg + 1)
#     val = (high << 8) + low
#     # Convert to signed 16-bit integer
#     if val >= 0x8000:
#         return -((65535 - val) + 1)
#     return val

# def wake_up_sensor():
#     """Wakes the MPU6050 from sleep mode."""
#     # Write 0 to power management register 1
#     bus.write_byte_data(MPU_ADDR, 0x6B, 0x00)
#     time.sleep(0.1)

# def calibrate_gyro():
#     """Takes 100 samples to find the resting drift."""
#     print("\n[*] KEEP BUGGY PERFECTLY STILL...")
#     time.sleep(1)
    
#     offset_x = 0.0
#     offset_y = 0.0
#     offset_z = 0.0
#     samples = 1000
    
#     for _ in range(samples):
#         # 131.0 is the sensitivity scale factor for the MPU6050 at +/- 250 deg/s
#         offset_x += read_word_2c(MPU_ADDR, 0x43) / 131.0
#         offset_y += read_word_2c(MPU_ADDR, 0x45) / 131.0
#         offset_z += read_word_2c(MPU_ADDR, 0x47) / 131.0
#         time.sleep(0.01)
        
#     return offset_x / samples, offset_y / samples, offset_z / samples

# def main():
#     os.system('clear')
#     print("=== GY-87 GYROSCOPE TEST ===")
#     wake_up_sensor()
    
#     # 1. Get the offsets
#     bias_x, bias_y, bias_z = calibrate_gyro()
#     print(f"[*] Calibration Done!")
#     print(f"[*] Biases -> X: {bias_x:.2f} | Y: {bias_y:.2f} | Z: {bias_z:.2f}")
#     print("\n[*] Streaming live data. Move the buggy around! (Ctrl+C to stop)\n")
#     time.sleep(2)
    
#     # 2. Stream the data
#     try:
#         while True:
#             # Read Raw
#             raw_x = read_word_2c(MPU_ADDR, 0x43) / 131.0
#             raw_y = read_word_2c(MPU_ADDR, 0x45) / 131.0
#             raw_z = read_word_2c(MPU_ADDR, 0x47) / 131.0
            
#             # Apply offsets to get Corrected data
#             corr_x = raw_x - bias_x
#             corr_y = raw_y - bias_y
#             corr_z = raw_z - bias_z
            
#             # Print cleanly
#             print(f"RAW (deg/s)  -> X: {raw_x:>6.1f} | Y: {raw_y:>6.1f} | Z: {raw_z:>6.1f}")
#             print(f"FIXED(deg/s) -> X: {corr_x:>6.1f} | Y: {corr_y:>6.1f} | Z: {corr_z:>6.1f}")
#             print("-" * 55)
            
#             time.sleep(0.2)
            
#     except KeyboardInterrupt:
#         print("\n[*] Test stopped.")

# if __name__ == "__main__":
#     main()



#!/usr/bin/env python3
import smbus
import time
import math
import os

MAG_ADDR = 0x1E
bus = smbus.SMBus(1)

def read_mag_raw():
    # HMC5883L reads in X, Z, Y order
    data = bus.read_i2c_block_data(MAG_ADDR, 0x03, 6)
    def convert(msb, lsb):
        val = (msb << 8) | lsb
        return -((65535 - val) + 1) if val >= 0x8000 else val

    x = convert(data[0], data[1])
    z = convert(data[2], data[3]) 
    y = convert(data[4], data[5])
    return x, y, z

def main():
    os.system('clear')
    bus.write_byte_data(0x68, 0x37, 0x02) # Bypass MPU6050
    bus.write_byte_data(MAG_ADDR, 0x02, 0x00) # Continuous mag mode
    time.sleep(0.1)

    print("=== THE 10-SPIN CALIBRATOR ===")
    print("[*] Start spinning the buggy in circles on the floor...")
    print("[*] Gathering data for 20 seconds. Keep spinning!\n")
    
    x_points, y_points = [], []
    start_time = time.time()
    
    # 1. Plot the points on our virtual graph
    while time.time() - start_time < 20:
        x, y, z = read_mag_raw()
        x_points.append(x)
        y_points.append(y)
        print(f"Plotting... [Points gathered: {len(x_points)}]", end="\r")
        time.sleep(0.02)

    # 2. Find the edges of the circle
    max_x, min_x = max(x_points), min(x_points)
    max_y, min_y = max(y_points), min(y_points)

    # 3. Calculate the True Middle Point
    mid_x = (max_x + min_x) / 2
    mid_y = (max_y + min_y) / 2

    print("\n\n[*] SPINS COMPLETE.")
    print("-" * 40)
    print(f"CIRCLE EDGES -> X: [{min_x} to {max_x}] | Y: [{min_y} to {max_y}]")
    print(f"TRUE MIDDLE  -> X Offset: {mid_x:.1f} | Y Offset: {mid_y:.1f}")
    print("-" * 40)
    print("\n[*] Testing live corrected heading. Point the buggy North!")
    time.sleep(3)

    # 4. Apply the true middle point to live data
    while True:
        raw_x, raw_y, _ = read_mag_raw()
        
        fixed_x = raw_x - mid_x
        fixed_y = raw_y - mid_y
        
        heading_rad = math.atan2(fixed_y, fixed_x)
        heading_deg = math.degrees(heading_rad)
        if heading_deg < 0: heading_deg += 360
            
        print(f"Corrected X: {fixed_x:>6.1f} | Corrected Y: {fixed_y:>6.1f} | 🧭 HEADING: {heading_deg:>5.1f}°")
        time.sleep(0.2)

if __name__ == "__main__":
    main()  