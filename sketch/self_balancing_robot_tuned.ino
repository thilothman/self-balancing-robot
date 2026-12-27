#include <Wire.h>
#include <PID_v1.h>
#include <LMotorController.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#define MIN_ABS_SPEED 30   // Minimum speed to overcome motor deadzone
#define ANGLE_LIMIT 45     // Safety limit - stop motors if robot tilts too far
#define DEADBAND 2.0       // Ignore small errors to prevent jitter

// MPU6050
MPU6050 mpu;
bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];
Quaternion q;
VectorFloat gravity;
float ypr[3];
volatile bool mpuInterrupt = false;

// PID
double input, output;
double setpoint = 177.00;  
double Kp = 20, Ki = 140, Kd = 0.8;  
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

// Motor Pins
int ENA = 11; // PWM
int IN1 = 7;
int IN2 = 6;
int IN3 = 5;
int IN4 = 4;
int ENB = 10; // PWM

double motorSpeedFactorLeft = 0.9;
double motorSpeedFactorRight = 0.9;
LMotorController motorController(ENA, IN1, IN2, ENB, IN3, IN4,
                               motorSpeedFactorLeft, motorSpeedFactorRight);

void dmpDataReady() {
  mpuInterrupt = true;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("Starting Self-Balancing Robot..."));

  Wire.begin();
  TWBR = 24;  // Set I2C speed to 400kHz

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println(F("MPU6050 connection failed!"));
    while (1);
  }

  // === REDUCED SENSITIVITY SETTINGS ===
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_500);     // Gyro ±500 °/s
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_4);     // Accel ±4g
  mpu.setDLPFMode(MPU6050_DLPF_BW_5);                  // Strong filtering (5 Hz)

  devStatus = mpu.dmpInitialize();

  // Calibration offsets - replace with your calibrated values
  mpu.setXGyroOffset(220);    
  mpu.setYGyroOffset(76);     
  mpu.setZGyroOffset(-85);    
  mpu.setZAccelOffset(1688);  

  if (devStatus == 0) {
    Serial.println(F("DMP ready"));
    mpu.setDMPEnabled(true);
    attachInterrupt(0, dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();
    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();

    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(10); // 10ms = 100Hz
    pid.SetOutputLimits(-150, 150); // LIMIT MOTOR SPEED (was -255 to 255)
  } else {
    Serial.print(F("DMP Init failed (code "));
    Serial.print(devStatus);
    Serial.println(")");
    while (1);
  }

  delay(2000);  // Wait for MPU6050 to stabilize

  // Calibration: find initial setpoint
  float angleSum = 0;
  int samples = 0;
  unsigned long calibrationStartTime = millis();
  
  while (millis() - calibrationStartTime < 1000) {
    if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
      mpu.dmpGetQuaternion(&q, fifoBuffer);
      mpu.dmpGetGravity(&gravity, &q);
      mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
      angleSum += ypr[1] * 180 / M_PI;
      samples++;
      delay(10);
    }
  }
  
  if (samples > 0) {
    setpoint = angleSum / samples;
    Serial.print("Calibrated setpoint: ");
    Serial.println(setpoint);
  }
}

void loop() {
  if (!dmpReady) return;

  if (mpuInterrupt || fifoCount >= packetSize) {
    mpuInterrupt = false;
    mpuIntStatus = mpu.getIntStatus();
    fifoCount = mpu.getFIFOCount();

    if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
      mpu.resetFIFO();
      Serial.println(F("FIFO overflow!"));
      return;
    }

    if (mpuIntStatus & 0x02) {
      while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();
      mpu.getFIFOBytes(fifoBuffer, packetSize);
      fifoCount -= packetSize;

      mpu.dmpGetQuaternion(&q, fifoBuffer);
      mpu.dmpGetGravity(&gravity, &q);
      mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

      input = ypr[1] * 180 / M_PI;
      
      if (abs(input - setpoint) > ANGLE_LIMIT) {
        Serial.println("Angle limit exceeded - stopping motors");
        motorController.stopMoving();
        return;
      }

      pid.Compute();
      
      if (abs(output) < DEADBAND) {
        output = 0;
      }
      
      motorController.move(output, MIN_ABS_SPEED);

      Serial.print("Pitch: ");
      Serial.print(input);
      Serial.print(" | Setpoint: ");
      Serial.print(setpoint);
      Serial.print(" | Output: ");
      Serial.println(output);
    }
  }
}