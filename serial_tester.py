#!/usr/bin/env python3
"""
Simple serial tester: finds Arduino device and listens for output,
then sends a single MOT command. Use with caution (wheels may turn).
"""
import glob
import time
import serial
import sys


def find_device():
    cands = glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*')
    return cands[0] if cands else None


def main():
    dev = find_device()
    if not dev:
        print('No serial device found (check USB).')
        sys.exit(1)
    print(f'Using serial device: {dev}')

    try:
        ser = serial.Serial(dev, 115200, timeout=1)
    except Exception as e:
        print('Failed to open serial:', e)
        sys.exit(1)

    print('Listening for Arduino output for 3s (look for RAW, lines)...')
    t0 = time.time()
    while time.time() - t0 < 3:
        line = ser.readline()
        if line:
            try:
                print('ARDUINO:', line.decode('utf-8', errors='ignore').strip())
            except Exception:
                print('ARDUINO: <binary data>')

    print('\nAbout to send safe test commands: V80 then F')
    print('Ensure vehicle is safe and wheels are lifted before proceeding.')
    time.sleep(1)

    try:
        ser.write(b'V80\n')
        ser.flush()
        print('Sent speed: V80')
        time.sleep(0.1)
        ser.write(b'F\n')
        ser.flush()
        print('Sent command: F (forward)')
    except Exception as e:
        print('Write failed:', e)

    print('Listening for Arduino output for 3s after command...')
    t0 = time.time()
    while time.time() - t0 < 3:
        line = ser.readline()
        if line:
            try:
                print('ARDUINO:', line.decode('utf-8', errors='ignore').strip())
            except Exception:
                print('ARDUINO: <binary data>')

    ser.close()

if __name__ == '__main__':
    main()
