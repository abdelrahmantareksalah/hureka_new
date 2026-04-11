# Hureka GPS Buggy Navigation Stack

This repository contains the ROS 2 workspace packages and hardware drivers for the Hureka autonomous buggy. The system runs an EKF (Extended Kalman Filter) through `robot_localization` to tightly couple wheel odometry constraints, a GY-87 IMU, and a Flutter-phone based GPS.

This codebase supports a **Dual Architecture** so you can pick your exact hardware configuration.

---
## To Do
1. add gps calibration 
leave it a stationary postion 
then translate to utm 
then calulcate CEP and 2DRMS (Circular error probable) and (2D Root Mean Square)



## 🏗️ Supported Architectures

### 1. The Raspberry Pi Route (Native GPIO)
Use this if the "Brain" placed physically on the buggy is a Raspberry Pi running Linux natively.
* **Launch:** `ros2 launch buggy_pi.launch.py`
* **Dependencies:** `python3-gpiozero`, `python3-smbus`
* **Drivers:** It uses `gy87_driver.py` and `encoder_driver.py` to directly read the I2C bus and Raspberry Pi GPIO header pins. The `network.py` script opens the `rosbridge` websocket and acts as the master motor controller.

### 2. The Arduino + Windows WSL Route (Serial Bridge)
Use this if the "Brain" is your heavy-lifting WSL Windows Computer logging data remotely, and you want to use a cheap Arduino to just wrangle the sensors/motors.
* **Launch:** `ros2 launch buggy_arduino.launch.py`
* **Dependencies:** `python3-serial`
* **Drivers:** Flash the `arduino_firmware.ino` to your Arduino using the IDE. Plug it into your PC, and route it to WSL using `usbipd`. Start the launch file; the `arduino_bridge.py` node will completely handle bidirectional parsing, complex EMA math, network setup, and publishing on behalf of the Arduino.

---

## ⚙️ Hardware Wiring (Arduino Specifications)

If you are using the Arduino Setup, ensure your `.ino` wiring matches the pinout strictly!

| Component | Pin Type | Arduino Pin | Notes |
| :--- | :--- | :--- | :--- |
| **GY-87 IMU** | I2C SDA | `A4` | MPU6050 and HMC5883L bus. |
| **GY-87 IMU** | I2C SCL | `A5` | |
| **Wheel Encoder** | Digital Interrupt | `D2` | Must be an interrupt-capable pin (Pin 2/3 on an Uno). |
| **Motor PWM (Speed)** | Digital PWM | `D3` | Must be a `~` PWM enabled pin. |
| **Stepper Direction**| Digital Out | `D4` | |
| **Stepper Step** | Digital Out | `D5` | |

---

## 🧮 Software Components & Math

### 1. The EKF (`ekf.yaml`)
Configured to assume a 2D-ground vehicle (`two_d_mode = true`).
Because cheap IMUs drift terribly, the EKF does **not** rely on linear acceleration or Pitch/Roll. It exclusively relies on:
1. `X_velocity` (Odometry)
2. `Yaw` (Continuous absolute heading from the HMC5883L Mag)
3. `Yaw_velocity` (Angular speed from the Gyro)

### 2. GPS Transform (`navsat.yaml`)
Subscribes to `/flutter/gps`, which receives a NavSatFix message directly from the Flutter application connected via WebSockets. It aligns the magnetic declination to Earth's Grid.

### 3. Digital Low Pass Filter (DLPF) & EMA
Both IMU drivers invoke the MPU6050's hardware `0x1A` register to enforce a strict ~10Hz limit hardware filter. On top of that, an Exponential Moving Average (EMA) script irons out vibrational engine bumps.

---

## 🌐 Network & App Setup (WSL Users)

The Hureka stack relies on `rosbridge_suite` to talk to your phone app.

If you are running WSL, the IP address the phone needs to connect to changes every launch, and Windows firewalls the websocket. You must **port forward** it. 

When you launch either of the `buggy` scripts, the console will automatically pause and print a command that looks like this:
```powershell
netsh interface portproxy add v4tov4 listenport=9090 listenaddress=0.0.0.0 connectport=9090 connectaddress=172.X.X.X
```
1. Open a **Windows PowerShell as Administrator**.
2. Paste that command exactly as the script gave it to you.
3. Open your mobile app and connect to `ws://YOUR_WIFI_IP:9090`.

---
## 🚀 Quickstart

1. Edit your `arduino_bridge.py` or `encoder_driver.py` and set your `WHEEL_DIAMETER = 0.08` measuring your wheel size in meters.
2. Build your workspace (if needed) and run:
`sudo apt update && sudo apt install ros-<distro>-robot-localization ros-<distro>-rosbridge-suite -y`
3. Launch!
`ros2 launch buggy_arduino.launch.py`



