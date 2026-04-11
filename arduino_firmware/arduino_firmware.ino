#include <Wire.h>

const int MPU_ADDR = 0x68;
const int MAG_ADDR = 0x1E;

// Arduino Uno Hardware Interrupts are only on Pins 2 and 3!
const int ENCODER_PIN = 2; 

// Motor Pins
const int MOTOR_PWM = 3; 
const int STEPPER_DIR = 4;
const int STEPPER_STEP = 5;

volatile long encoder_ticks = 0;
unsigned long last_time = 0;

void count_tick() {
  encoder_ticks++;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  
  // 1. MPU6050 Wake up
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  
  // 2. MPU6050 DLPF (10Hz Low Pass Filter)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission();
  
  // 3. MPU6050 I2C Bypass Mode (So we can see Mag)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x37);
  Wire.write(0x02);
  Wire.endTransmission();
  delay(10);
  
  // 4. HMC5883L Mag Continuous Mode
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(0x02);
  Wire.write(0x00);
  Wire.endTransmission();
  
  // 5. Pins 
  pinMode(MOTOR_PWM, OUTPUT);
  pinMode(STEPPER_DIR, OUTPUT);
  pinMode(STEPPER_STEP, OUTPUT);
  
  pinMode(ENCODER_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_PIN), count_tick, CHANGE); // Count BOTH edges
}

int16_t read_i2c_word(int addr, int reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, 2, true);
  int16_t val = (Wire.read() << 8) | Wire.read();
  return val;
}

void loop() {
  // Read incoming motor commands if available
  while (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    if (cmd.startsWith("MOT,")) {
      // Expecting: MOT,speed,dir,step
      int first = cmd.indexOf(',');
      int second = cmd.indexOf(',', first+1);
      int third = cmd.indexOf(',', second+1);
      
      int speed = cmd.substring(first+1, second).toInt();
      int dir = cmd.substring(second+1, third).toInt();
      int step = cmd.substring(third+1).toInt();
      
      analogWrite(MOTOR_PWM, speed);
      digitalWrite(STEPPER_DIR, dir);
      digitalWrite(STEPPER_STEP, step);
    }
  }

  // Publish RAW sensors at exactly 50Hz (20ms interval)
  if (millis() - last_time >= 20) {
    last_time = millis();
    
    // Gyro Z
    int16_t gyro_z_raw = read_i2c_word(MPU_ADDR, 0x47);
    
    // Accel X, Y, Z
    int16_t acc_x_raw = read_i2c_word(MPU_ADDR, 0x3B);
    int16_t acc_y_raw = read_i2c_word(MPU_ADDR, 0x3D);
    int16_t acc_z_raw = read_i2c_word(MPU_ADDR, 0x3F);
    
    // Mag X, Z, Y
    Wire.beginTransmission(MAG_ADDR);
    Wire.write(0x03);
    Wire.endTransmission(false);
    Wire.requestFrom(MAG_ADDR, 6, true);
    int16_t mag_x = (Wire.read() << 8) | Wire.read();
    int16_t mag_z = (Wire.read() << 8) | Wire.read();
    int16_t mag_y = (Wire.read() << 8) | Wire.read();
    
    // Grab ticks cleanly
    noInterrupts();
    long current_ticks = encoder_ticks;
    encoder_ticks = 0; // reset
    interrupts();
    
    // Blast CSV String to WSL over USB
    Serial.print("RAW,");
    Serial.print(acc_x_raw); Serial.print(",");
    Serial.print(acc_y_raw); Serial.print(",");
    Serial.print(acc_z_raw); Serial.print(",");
    Serial.print(gyro_z_raw); Serial.print(",");
    Serial.print(mag_x); Serial.print(",");
    Serial.print(mag_y); Serial.print(",");
    Serial.print(mag_z); Serial.print(",");
    Serial.println(current_ticks);
  }
}
