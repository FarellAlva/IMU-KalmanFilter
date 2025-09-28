#include <Wire.h>
#include <math.h> // M_PI, atan2, sqrt

const int MPU_ADDR = 0x68; // Alamat I2C MPU-6050
int16_t AcX, AcY, AcZ, Tmp, GyX, GyY, GyZ;


// state Kalman filter Roll
float kalmanRoll = 0.0;
float biasRoll = 0.0;
float P_roll[2][2] = {{0, 0}, {0, 0}};

// state Kalman filter Pitch
float kalmanPitch = 0.0;
float biasPitch = 0.0;
float P_pitch[2][2] = {{0, 0}, {0, 0}};

// Yaw (Giroskop only), 
// can't be applied because acclerometer can't read yaw angle (for that reason, there's no anchor point) 
float yaw = 0.0;

// Parameter tuning Kalman filter
float Q_angle = 0.001;
float Q_gyroBias = 0.003;
float R_measure = 0.03;

uint32_t timer;
float dt;

// Function for Kalman filter 
void kalmanUpdate(float& angle, float& bias, float P[2][2], float newAngle, float newRate, float dt) {
  // Prediksi
  float rate = newRate - bias;
  angle += dt * rate;

  P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
  P[0][1] -= dt * P[1][1];
  P[1][0] -= dt * P[1][1];
  P[1][1] += Q_gyroBias * dt;

  // Koreksi/Update
  float S = P[0][0] + R_measure;
  float K[2];
  K[0] = P[0][0] / S;
  K[1] = P[1][0] / S;

  float y = newAngle - angle;
  angle += K[0] * y;
  bias += K[1] * y;

  float P00_temp = P[0][0];
  float P01_temp = P[0][1];
  
  P[0][0] -= K[0] * P00_temp;
  P[0][1] -= K[0] * P01_temp;
  P[1][0] -= K[1] * P00_temp;
  P[1][1] -= K[1] * P01_temp;
}


void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22); // Inisialisasi I2C pin 21 (SDA), 22 (SCL)
  //initialized sensor mpu manually
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0);    
  Wire.endTransmission(true);
  Serial.println("MPU-6050 found.");
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  AcX = Wire.read() << 8 | Wire.read();
  AcY = Wire.read() << 8 | Wire.read();
  AcZ = Wire.read() << 8 | Wire.read();
  //convert radian into angle degree
  float initial_roll = atan2(AcY, AcZ) * 180.0 / M_PI;
  float initial_pitch = atan2(-AcX, sqrt(AcY * AcY + AcZ * AcZ)) * 180.0 / M_PI;
  
  kalmanRoll = initial_roll;
  kalmanPitch = initial_pitch;
  
  timer = millis();
}


void loop() {
 
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); 
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14, true);
  AcX = Wire.read() << 8 | Wire.read();
  AcY = Wire.read() << 8 | Wire.read();
  AcZ = Wire.read() << 8 | Wire.read();
  Tmp = Wire.read() << 8 | Wire.read();
  GyX = Wire.read() << 8 | Wire.read();
  GyY = Wire.read() << 8 | Wire.read();
  GyZ = Wire.read() << 8 | Wire.read();
  // STEP 1: CALCULATE DELTA TIME (dt)
  dt = (float)(millis() - timer) / 1000.0f;
  timer = millis();

  // STEP 2: CONVERT RAW DATA TO CORRECT UNITS
  // Convert Accelerometer data to angles in degrees
  float roll = atan2(AcY, AcZ) * 180.0 / M_PI;
  float pitch = atan2(-AcX, sqrt(AcY * AcY + AcZ * AcZ)) * 180.0 / M_PI;

  // Convert Gyroscope data to degrees per second (°/s)
  // The division factor 131.0 is for the default sensitivity of ±250°/s
  float gyro_x_dps = GyX / 131.0;
  float gyro_y_dps = GyY / 131.0;
  float gyro_z_dps = GyZ / 131.0;

  // Calculate Yaw by accumulating data from the gyroscope (will drift)
  yaw += gyro_z_dps * dt;

  // STEP 3: RUN THE KALMAN FILTER
  kalmanUpdate(kalmanRoll, biasRoll, P_roll, roll, gyro_x_dps, dt);
  kalmanUpdate(kalmanPitch, biasPitch, P_pitch, pitch, gyro_y_dps, dt);
  
  // SERIAL PLOTTER comparision
  Serial.print(roll);          // Data roll no filter (noisy)
  Serial.print(",");
  Serial.print(kalmanRoll);    // Data roll with filter (Smooth)
  Serial.print(",");
  Serial.print(pitch);         // Data pitch no filter (noisy)
  Serial.print(",");
  Serial.print(kalmanPitch);   // Data pitch will filter (smooth)
  Serial.print(",");
  Serial.println(yaw);         // (Data Yaw only gyro, will drift)

  delay(10);
}
