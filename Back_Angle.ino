#include <Wire.h>
#include <math.h>
#include <LiquidCrystal_I2C.h> // Install "LiquidCrystal I2C" library

// Initialize LCD: Address 0x27 is common, if not working try 0x3F
LiquidCrystal_I2C lcd(0x27, 16, 2);

#define VIB_MOTOR 9

#define MPU_ADDR1 0x68 // 5v 
#define MPU_ADDR2 0x69 //gnd

#define ACCEL_SCALE 16384.0
#define GYRO_SCALE 131.0
#define GYRO_CALIBRATION_SAMPLES 500

#define Q_angle 0.001
#define Q_bias 0.003
#define R_measure 0.03

const int pwmLow = 65;     // ~25%
const int pwmMed = 128;    // ~50%
const int pwmHigh = 190;   //  ~75%
const int pwmHighH = 255;  //  ~100%

int vibPwmValue = pwmMed;

const int durLow = 250;
const int durMed = 500;
const int durHigh = 1000;
const int durHighH = 2000;
unsigned long VIB_DURATION = durMed;

bool autoMode = true;
bool vibActive = false;
bool vibTriggered = false;
bool flag_off = false;
unsigned long vibStartTime = 0;

unsigned long lastUpdateMillis = 0;
unsigned long lastLcdUpdate = 0; // Timer to prevent LCD flickering

unsigned long millisOff = 0;

int angleThreshold = 10;

// Sensor & Kalman globals
float AccX1, AccY1, AccZ1, GyroX1, GyroY1, GyroZ1;
float AccX2, AccY2, AccZ2, GyroX2, GyroY2, GyroZ2;
float GyroX1_offset = 0, GyroY1_offset = 0, GyroZ1_offset = 0;
float GyroX2_offset = 0, GyroY2_offset = 0, GyroZ2_offset = 0;
float kalmanX1_angle = 0, kalmanX1_bias = 0, kalmanY1_angle = 0, kalmanY1_bias = 0;
float kalmanX2_angle = 0, kalmanX2_bias = 0, kalmanY2_angle = 0, kalmanY2_bias = 0;
float kalmanX1_P[2][2] = { { 0, 0 }, { 0, 0 } }, kalmanY1_P[2][2] = { { 0, 0 }, { 0, 0 } };
float kalmanX2_P[2][2] = { { 0, 0 }, { 0, 0 } }, kalmanY2_P[2][2] = { { 0, 0 }, { 0, 0 } };
float AngleX1 = 0, AngleY1 = 0, AngleX2 = 0, AngleY2 = 0;

unsigned long previousTime;

void initializeMPU(int addr);
void calibrateGyroSensor(int addr, float &offsetX, float &offsetY, float &offsetZ);
void readMPU(int addr,
             float &AccX, float &AccY, float &AccZ,
             float &GyroX, float &GyroY, float &GyroZ,
             float offsetX, float offsetY, float offsetZ);
float kalmanFilter(float newAngle, float newRate, float dt,
                   float &angle, float &bias, float P[2][2]);
void updateAnglesSensor1(float dt);
void updateAnglesSensor2(float dt);
int off = 0;


void setup() {
  Wire.begin();
  Serial.begin(9600);

  initializeMPU(MPU_ADDR1);
  initializeMPU(MPU_ADDR2);
  calibrateGyroSensor(MPU_ADDR1, GyroX1_offset, GyroY1_offset, GyroZ1_offset);
  calibrateGyroSensor(MPU_ADDR2, GyroX2_offset, GyroY2_offset, GyroZ2_offset);

  // --- LCD SETUP ---
  lcd.init();
  lcd.backlight();
  
 
  lcd.clear();



  previousTime = millis();
  off = fabs(AngleX2 - AngleX1);
  pinMode(VIB_MOTOR, OUTPUT);
  analogWrite(VIB_MOTOR, 0);

  millisOff = millis();  
}

void loop() {
  if (!flag_off) {
    if (millis() - millisOff >= 5000) {
      off = fabs(AngleX2 - AngleX1);
      flag_off = true;
    }
  }
  if (Serial.available()) {
    char command = Serial.read();
    if (command == 'a') autoMode = true;
    if (command == 'm') autoMode = false;
    


    if (command == '1') vibPwmValue = pwmLow;
    if (command == '2') vibPwmValue = pwmMed;
    if (command == '3') vibPwmValue = pwmHigh;
    if (command == '4') vibPwmValue = pwmHighH;

    if (command == 'q') VIB_DURATION = durLow;
    if (command == 'w') VIB_DURATION = durMed;
    if (command == 'e') VIB_DURATION = durHigh;
    if (command == 'r') VIB_DURATION = durHighH;
  }

  unsigned long currentTime = millis();
  float dt = (currentTime - previousTime) / 1000.0;
  previousTime = currentTime;

  // Read sensors & update angles
  readMPU(MPU_ADDR1, AccX1, AccY1, AccZ1, GyroX1, GyroY1, GyroZ1,
          GyroX1_offset, GyroY1_offset, GyroZ1_offset);
  updateAnglesSensor1(dt);
  readMPU(MPU_ADDR2, AccX2, AccY2, AccZ2, GyroX2, GyroY2, GyroZ2,
          GyroX2_offset, GyroY2_offset, GyroZ2_offset);
  updateAnglesSensor2(dt);

  float diffX = fabs(fabs((AngleX2 - AngleX1)) - off);


  if (millis() - lastUpdateMillis >= 250) {  
    lastUpdateMillis = millis();
    Serial.println(int(diffX));
  }

  if (autoMode) {
    if (!vibTriggered && diffX > angleThreshold) {
      vibTriggered = true;
      vibActive = true;
      vibStartTime = currentTime;
      analogWrite(VIB_MOTOR, vibPwmValue);
    }
    if (vibActive && (currentTime - vibStartTime >= VIB_DURATION)) {
      vibActive = false;
      analogWrite(VIB_MOTOR, 0);
    }
    if (vibTriggered && diffX < angleThreshold) {
      vibTriggered = false;
    }
  }
  if (!autoMode) {
    vibActive = false;
    analogWrite(VIB_MOTOR, 0);
  }

  // --- LCD DISPLAY UPDATE ---
  // We update the LCD every 150ms to prevent flickering
  if (millis() - lastLcdUpdate > 150) {
    lastLcdUpdate = millis();
    
    // Row 0: Angle and Indicators
    lcd.setCursor(6, 0);
    // Pad with space if number < 10 to clean previous characters
    if (diffX < 10) lcd.print(" "); 
    lcd.print(int(diffX));
    lcd.print((char)223); // Degree symbol
    
    // Visual warning (Arrows) if threshold exceeded
    if (diffX > angleThreshold) {
      lcd.setCursor(0, 0);
      lcd.print("<<"); 
      lcd.setCursor(14, 0);
      lcd.print(">>");
    } else {
      // Clear arrows
      lcd.setCursor(0, 0);
      lcd.print("  ");
      lcd.setCursor(14, 0);
      lcd.print("  ");
    }

    // Row 1: Status info
    lcd.setCursor(0, 1);
    lcd.print("M:"); // Mode
    if(autoMode) lcd.print("AUTO ");
    else lcd.print("MAN  ");
    
    lcd.print("V:"); // Vibration status
    if(vibActive) lcd.print("ON ");
    else lcd.print("OFF");
  }
}

// Initialize the MPU6050 sensor
void initializeMPU(int addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B);
  Wire.write(0);
  Wire.endTransmission(true);
}

// Calibrate the gyro sensor offsets
void calibrateGyroSensor(int addr, float &offsetX, float &offsetY, float &offsetZ) {
  float sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++) {
    Wire.beginTransmission(addr);
    Wire.write(0x43);
    Wire.endTransmission(false);
    Wire.requestFrom(addr, 6, true);
    int16_t rawX = (Wire.read() << 8) | Wire.read();
    int16_t rawY = (Wire.read() << 8) | Wire.read();
    int16_t rawZ = (Wire.read() << 8) | Wire.read();
    sumX += rawX / GYRO_SCALE;
    sumY += rawY / GYRO_SCALE;
    sumZ += rawZ / GYRO_SCALE;
    delay(2);
  }
  offsetX = sumX / GYRO_CALIBRATION_SAMPLES;
  offsetY = sumY / GYRO_CALIBRATION_SAMPLES;
  offsetZ = sumZ / GYRO_CALIBRATION_SAMPLES;
}

// Read accelerometer and gyroscope data
void readMPU(int addr,
             float &AccX, float &AccY, float &AccZ,
             float &GyroX, float &GyroY, float &GyroZ,
             float offsetX, float offsetY, float offsetZ) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, 6, true);
  AccX = ((Wire.read() << 8) | Wire.read()) / ACCEL_SCALE;
  AccY = ((Wire.read() << 8) | Wire.read()) / ACCEL_SCALE;
  AccZ = ((Wire.read() << 8) | Wire.read()) / ACCEL_SCALE;

  Wire.beginTransmission(addr);
  Wire.write(0x43);
  Wire.endTransmission(false);
  Wire.requestFrom(addr, 6, true);
  GyroX = (((Wire.read() << 8) | Wire.read()) / GYRO_SCALE) - offsetX;
  GyroY = (((Wire.read() << 8) | Wire.read()) / GYRO_SCALE) - offsetY;
  GyroZ = (((Wire.read() << 8) | Wire.read()) / GYRO_SCALE) - offsetZ;
}

// Kalman filter implementation for angle estimation
float kalmanFilter(float newAngle, float newRate, float dt,
                   float &angle, float &bias, float P[2][2]) {
  float rate = newRate - bias;
  angle += dt * rate;
  P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
  P[0][1] -= dt * P[1][1];
  P[1][0] -= dt * P[1][1];
  P[1][1] += Q_bias * dt;

  float S = P[0][0] + R_measure;
  float K0 = P[0][0] / S;
  float K1 = P[1][0] / S;

  float y = newAngle - angle;
  angle += K0 * y;
  bias += K1 * y;

  float P00 = P[0][0], P01 = P[0][1];
  P[0][0] -= K0 * P00;
  P[0][1] -= K0 * P01;
  P[1][0] -= K1 * P00;
  P[1][1] -= K1 * P01;

  return angle;
}

void updateAnglesSensor1(float dt) {
  float AccAngleX = atan2(AccY1, AccZ1) * 180 / PI;
  float AccAngleY = atan2(-AccX1, AccZ1) * 180 / PI;
  AngleX1 = kalmanFilter(AccAngleX, GyroX1, dt,
                         kalmanX1_angle, kalmanX1_bias, kalmanX1_P);
  AngleY1 = kalmanFilter(AccAngleY, GyroY1, dt,
                         kalmanY1_angle, kalmanY1_bias, kalmanY1_P);
}

void updateAnglesSensor2(float dt) {
  float AccAngleX = atan2(AccY2, AccZ2) * 180 / PI;
  float AccAngleY = atan2(-AccX2, AccZ2) * 180 / PI;
  AngleX2 = kalmanFilter(AccAngleX, GyroX2, dt,
                         kalmanX2_angle, kalmanX2_bias, kalmanX2_P);
  AngleY2 = kalmanFilter(AccAngleY, GyroY2, dt,
                         kalmanY2_angle, kalmanY2_bias, kalmanY2_P);
}