#include <Wire.h>
#include <MadgwickAHRS.h>
#include <Adafruit_Sensor.h>
#include <DFRobot_QMC5883.h> // Magnetometer
#include <Adafruit_ADXL345_U.h> //Accelerometer
#include "ITG3200.h"  // Gyroscope driver
#include <WiFi.h>
#include <WiFiUdp.h>
#define BUTTON_PIN 12  // Change to any GPIO pin of your choice
#define FILTER_SIZE 5

// WiFi and UDP settings
const char* ssid = "Redmi Note 5 Pro";
const char* password = "duckbill";
const char* udpAddress = "192.168.43.124"; // Computer's IP address
const unsigned int udpPort = 12345;
//float angles[6]; // yaw pitch roll
WiFiUDP udp;

Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(1); // ADXl345 Accelerometer
//DFRobot_QMC5883 mag(&Wire, VCM5883L_ADDRESS); // QMC5883L Magnetometer
ITG3200 gyro; // ITG3200 Gyroscope
Madgwick filter; // Sensor fusion filter

// Data Storage 
float ax,ay,az,az1; // Acceleration variables
float wx,wy,wz; // Angular velocity 
float mx,my,mz; // Magnetometer variables
float linVelX =0, linVelY=0, linVelZ=0;
float dt = 0.02;
float roll,pitch,yaw;
float orientation[3]={0};
float refMag =0, magThreshold =50; // Magnetometer reference & threshold 
float accelBias[3]= {0.0, 0.0, 0.0}; // Accelrometer biases
float gyroBias[3] = {0.0, 0.0, 0.0}; // Gyroscope biases
float axBuffer[FILTER_SIZE] = {0}, ayBuffer[FILTER_SIZE] = {0}, azBuffer[FILTER_SIZE] = {0};

bool worldAccCrossedZero[3] = {false, false, false};  // Flags for worldAcc[0], worldAcc[1], worldAcc[2]
float zuptThreshold = 0.2;  // Threshold (in m/s^2) for zero-velocity detection
float z_angThreshold = 1; // Threshold (in rad/s) for zero-angular-velocity detection

unsigned long startAttemptTime = millis();  // Track the time of the connection attempt
unsigned long timeout = 10000;  // Timeout after 10 seconds (adjust as needed)
unsigned long lastCalibrationTime = 0;  // Timer to recalibrate sensors periodically
void setup() {
  // put your setup code here, to run once:
Serial.begin(115200);
pinMode(BUTTON_PIN, INPUT_PULLUP);  // Enable internal pull-up resistor
WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
     if (millis() - startAttemptTime >= timeout) {
        Serial.println("WiFi connection failed, timeout reached.");
        break;  // Exit the loop after the timeout
    }
    delay(1000);
    Serial.println("Connecting to WiFi...");
    }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("Connected to WiFi");
  } else {
    Serial.println("Failed to connect to WiFi.");
  }
    // Initialize UDP
    udp.begin(udpPort);
  

if (!accel.begin()) { 
    Serial.println("ADXL345 not detected!"); 
    while (1); 
  }

  /*while (!mag.begin()) { 
    Serial.println("VCM5883L not detected!"); 
    delay(500); 
  }*/
gyro.init();
gyro.zeroCalibrate(100,10);
filter.begin(50);  //Filter sampling rate
calibrateSensors();
//setMagnetometerReference();

}

void loop() {
  // put your main code here, to run repeatedly:

  readSensors();
  //applyLowPassFilter();
  //az1 = az -9.81;
  filter.updateIMU (wx,wy,wz,ax,ay,az);
  roll = filter.getRoll();
  pitch = filter.getPitch();
  yaw = filter.getYaw();


  // Compute gravity-compensated acceleration in world frame
  float worldAcc[3];
  computeWorldAcceleration(worldAcc);

  // Filter the world acceleration values before they cross zero
  //filterBeforeZeroCrossing(worldAcc);

  // Threshold values for movement detection
  float accThreshold1 = 1.0; // Define a suitable threshold
  float accThreshold2 = 3.0;
  float accThreshold3 = 4.0;

  float n_accThreshold1 = -1.0;
  float n_accThreshold2 = -3.0;
  float n_accThreshold3 = -4.0;
  // Detect movement direction and set linVel values accordingly
  //For +X axis
  if ((worldAcc[0] > accThreshold1) &&  (worldAcc[0] < accThreshold2)){
    linVelX = 0.02;
  } else if ((worldAcc[0] > accThreshold2) &&  (worldAcc[0] < accThreshold3)) {
    linVelX = 0.05;
  } else if (worldAcc[0] > accThreshold3){
    linVelX = 0.12;
  } 
  // FOr -X axis
  else if ( (worldAcc[0] < n_accThreshold1) && (worldAcc[0] > n_accThreshold2)) {
    linVelX = -0.02;
  } else if ( (worldAcc[0] < n_accThreshold2) && (worldAcc[0] > n_accThreshold3)) {
    linVelX = -0.05;
  } else if (worldAcc[0] < n_accThreshold3){
    linVelX = -0.12;
  }

  else 
    linVelX = 0.0;
  
  // For +Y axis
  if ((worldAcc[1] > accThreshold1) &&  (worldAcc[1] < accThreshold2)){
    linVelY = 0.02;
  } else if ((worldAcc[1] > accThreshold2) &&  (worldAcc[1] < accThreshold3)){
    linVelY = 0.05;
  } else if (worldAcc[1] > accThreshold3){
    linVelY = 0.12;
  } 
  // FOr -Y axis
  else if ((worldAcc[1] < n_accThreshold1) && (worldAcc[1] > n_accThreshold2)) {
    linVelY = -0.02;
  } else if ((worldAcc[1] < n_accThreshold2) && (worldAcc[1] > n_accThreshold3)) {
    linVelY = -0.05;
  } else if (worldAcc[1] < n_accThreshold3){
    linVelY = -0.12;
    }
  

  else {
    linVelY = 0.0;
  }

 // For +Z axis
  if ((worldAcc[2] > accThreshold1) &&  (worldAcc[2] < accThreshold2)){
    linVelZ = 0.02;
  } else if ((worldAcc[2] > accThreshold2) &&  (worldAcc[2] < accThreshold3)){
    linVelZ = 0.05;
  } else if (worldAcc[2] > accThreshold3){
    linVelZ = 0.12;
  } 
  // FOr -Z axis
  else if ((worldAcc[2] < n_accThreshold1) && (worldAcc[2] > n_accThreshold2)) {
    linVelZ = -0.02;
  } else if ( (worldAcc[2] < n_accThreshold2) && (worldAcc[2] > n_accThreshold3)) {
    linVelZ = -0.05;
  } else if (worldAcc[2] < n_accThreshold3){
    linVelZ = -0.12;
  }
  

  else {
    linVelZ = 0.0;
  }

 
  // If button is released, set all values to zero
  if (digitalRead(12) == HIGH) {
    linVelX = 0;
    linVelY = 0;
    linVelZ = 0;
    wx = 0;
    wy = 0;
    wz = 0;
    //resetFlags();
  }

/*//Compute the magnitude of the angular velocity
  float rms_angVel = sqrt( wx*wx +  wy*wy + wz*wz);
//Setting minimum threshold for RMS of angular velocity   
if (rms_angVel < z_angThreshold ){
    
    wx = 0;
    wy = 0;
    wz = 0;
}
*/

/*Recalibrating sensor every 60 seconds
if (millis() - lastCalibrationTime > 5000) {  
  recalibrateSensors();
  lastCalibrationTime = millis();
}
*/


  /*//Printing linear velocity
  Serial.print(" X:");
  Serial.print(linVelX);
  Serial.print("  Y:");
  Serial.print(linVelY);
  Serial.print("  Z:");
  Serial.println(linVelZ);
  

  //Printing angular velocity
  Serial.print(" X:");
  Serial.print(wx);
  Serial.print("  Y:");
  Serial.print(wy);
  Serial.print("  Z:");
  Serial.println(wz);
  */
  
  /*//Printing linear world acceleration (m/s^2)
  Serial.print(" X:");
  Serial.print(worldAcc[0]);
  Serial.print("  Y:");
  Serial.print(worldAcc[1]);
  Serial.print("  Z:");
  Serial.println(worldAcc[2]);
  */
  
  //Format data as JSON
  String data = String("{\"ux\":") + linVelX +
                  ",\"uy\":" + linVelY +
                  ",\"uz\":" + linVelZ +
                  ",\"wx\":" + (wx * 3.14/180) +
                  ",\"wy\":" + (wy * 3.14/180) +
                  ",\"wz\":" + (wz * 3.14/180) +
                   "}";

  //Send data via UDP
  udp.beginPacket(udpAddress, udpPort);
  udp.print(data);
  udp.endPacket();
  

  // Debug output
  Serial.println(data);
  //Serial.println(rms_angVel);


  delay(50); 
}

void readSensors() {
  sensors_event_t event;
  accel.getEvent(&event);
 // calibrateSensors();
  ax = event.acceleration.x - accelBias[0];
  ay = event.acceleration.y - accelBias[1];
  az = event.acceleration.z - accelBias[2];
   
  gyro.getAngularVelocity(&wx, &wy, &wz);
  wx -= gyroBias[0];
  wy -= gyroBias[1];
  wz -= gyroBias[2];
}

void calibrateSensors() {
  const int sampleCount = 500;
  float accelSum[3] = {0.0, 0.0, 0.0};
  float gyroSum[3] = {0.0, 0.0, 0.0};
  float buffer=0;
  for (int i = 0; i < sampleCount; i++) {
    sensors_event_t event;
    accel.getEvent(&event);
    accelSum[0] += event.acceleration.x;
    accelSum[1] += event.acceleration.y;
    accelSum[2] += event.acceleration.z;

    float gx, gy, gz;
    gyro.getAngularVelocity(&gx, &gy, &gz);
    gyroSum[0] += gx;
    gyroSum[1] += gy;
    gyroSum[2] += gz;

    delay(5);
  }

  accelBias[0] = accelSum[0] / sampleCount;
  accelBias[1] = accelSum[1] / sampleCount;
  buffer = accelSum[2] / sampleCount; 
  accelBias[2]= buffer - 9.81; // Gravity adjustment

  gyroBias[0] = gyroSum[0] / sampleCount;
  gyroBias[1] = gyroSum[1] / sampleCount;
  gyroBias[2] = gyroSum[2] / sampleCount;
}

void applyLowPassFilter() {
  static int index = 0;
  axBuffer[index] = ax;
  ayBuffer[index] = ay;
  azBuffer[index] = az;
  index = (index + 1) % FILTER_SIZE;

  ax = 0; ay = 0; az = 0;
  for (int i = 0; i < FILTER_SIZE; i++) {
    ax += axBuffer[i];
    ay += ayBuffer[i];
    az += azBuffer[i];
  }
  ax /= FILTER_SIZE;
  ay /= FILTER_SIZE;
  az /= FILTER_SIZE;
}


void computeWorldAcceleration(float *worldAcc) {
  // Compute rotation matrix from Euler angles (convert degrees to radians)
  float cr = cos(roll * DEG_TO_RAD);
  float sr = sin(roll * DEG_TO_RAD);
  float cp = cos(pitch * DEG_TO_RAD);
  float sp = sin(pitch * DEG_TO_RAD);
  float cy = cos(yaw * DEG_TO_RAD);
  float sy = sin(yaw * DEG_TO_RAD);
  
  // Rotation matrix from body frame to world frame (assuming Z is up)
  float R[3][3] = {
    { cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy },
    { cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy },
    { -sp,     sr * cp,                cr * cp }
  };
  
  // Transform body-frame acceleration to world frame and subtract gravity on z-axis
  worldAcc[0] = R[0][0] * ax + R[0][1] * ay + R[0][2] * az;
  worldAcc[1] = R[1][0] * ax + R[1][1] * ay + R[1][2] * az;
  worldAcc[2] = R[2][0] * ax + R[2][1] * ay + R[2][2] * az - 9.81;
}

// Function to reset the zero-crossing flags
/*void resetFlags() {
  for (int i = 0; i < 3; i++) {
    worldAccCrossedZero[i] = false;  // Reset each flag
  }
}
*/
// Function to filter worldAcc values until they cross zero
/*void filterBeforeZeroCrossing(float *worldAcc) {
  // Loop through each axis (X, Y, Z)
  for (int i = 0; i < 3; i++) {
    if (!worldAccCrossedZero[i]) {
      // If the current value is positive, store it and continue
      if (worldAcc[i] > 0) {
        // Still above zero, continue storing the value
        continue;
      }
      // If the value crosses zero (changes sign), stop processing
      else if (worldAcc[i] <= 0) {
        // Set the flag to true indicating that the value crossed zero
        worldAccCrossedZero[i] = true;
      }
    } else {
      // Once the value has crossed zero, don't update it
      worldAcc[i] = 0.0;
    }
  }
}
*/

