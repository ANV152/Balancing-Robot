#ifndef IMU_HPP
#define IMU_HPP

#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

class IMUConsole {
public:
  IMUConsole(float dt)
    : started(false), dt(dt),
    accelX(0), 
    accelY(0), accelZ(0), gyroX(0), gyroY(0), gyroZ(0), temperature(0), accPitchAngle(0),  predictionUncertainty(1.0f), gyroOffsetY(0), lastUpdateMicros(0) {}

struct ComplementaryOutput{
    float angleX = 0.0f;
    float angleY = 0.0f;
    float angleZ = 0.0f;
  };
  struct KalmanOutput{
    float angleX = 0.0f;
    float angleY = 0.0f;
    float angleZ = 0.0f;
  };
  
  enum FilterType{
    COMPLEMENTARY,
    KALMAN
  } which_filter = COMPLEMENTARY;
  bool start() {
    if (!mpu.begin()) {
      started = false;
      return false;
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_10_HZ);

    started = true;
    lastUpdateMicros = micros();
    updateSensors();
    complementaryAngle.angleY = accPitchAngle;
    kalmanAngle.angleY = accPitchAngle;
    return true;
  }

  bool updateSensors() {
    if (!started) {
      return false;
    }

    mpu.getEvent(&accelEvent, &gyroEvent, &tempEvent);
    /*ik deel door zwaarte kracht om met genormaliseerde waardes te werken
    en de offset zijn bepaald door het kijken naar de waardes die ik zag tijdens het kantelen van de sensor
    op iedere as
    */ 
    accelX = accelEvent.acceleration.x/9.80665F - 0.04;
    accelY = accelEvent.acceleration.y/9.80665F - 0.02;
    accelZ = accelEvent.acceleration.z/9.80665F + 0.02;

    gyroX = gyroEvent.gyro.x - gyroOffsetX; // Assuming gyroOffsetX is the offset for the X-axis
    gyroY = gyroEvent.gyro.y - gyroOffsetY; 
    gyroZ = gyroEvent.gyro.z - gyroOffsetZ; 

    temperature = tempEvent.temperature;
    processAngleCalc();
    
    return true;
  }

  void processAngleCalc() {
    unsigned long now = micros();
    // float dt = lastUpdateMicros ? (now - lastUpdateMicros) * 1e-6f : 0.0f;
    lastUpdateMicros = now;
    accPitchAngle = atan2f(-accelX, sqrtf(accelY * accelY + accelZ * accelZ)) * (180.0f / 3.14159265f);
    
    
  }
  void setFilterParams(float alpha){
    filterParams.alpha = alpha;
  }
  void setFilterParams(float stdv_model_uncertainty, float stdv_measurement_uncertainty){
    filterParams.stdv_model_uncertainty = stdv_model_uncertainty;
    filterParams.stdv_measurement_uncertainty = stdv_measurement_uncertainty;
  }

  void calibrateGyro() {
    const int calibrationSamples = 500;
    float gyroSumY, gyroSumX, gyroSumZ = 0;

    for (int i = 0; i < calibrationSamples; i++) {
      mpu.getEvent(&accelEvent, &gyroEvent, &tempEvent);
      gyroSumZ += gyroEvent.gyro.z;
      gyroSumY += gyroEvent.gyro.y;
      gyroSumX += gyroEvent.gyro.x;
      delay(10);
    }
    gyroOffsetY = gyroSumY / calibrationSamples;
    gyroOffsetX = gyroSumX / calibrationSamples;
    gyroOffsetZ = gyroSumZ / calibrationSamples;
  }


  IMUConsole::ComplementaryOutput applyComplementaryFilter() {
    // complementaryAngle.angleX = complementaryAngle.angleX * alpha + accel * (1.0f - alpha);//gyro x
    float gyroPitchAngle = (gyroY  * 180.0f / 3.14159265f) * dt;
    complementaryAngle.angleY += gyroPitchAngle;
    complementaryAngle.angleY = complementaryAngle.angleY * filterParams.alpha + accPitchAngle * (1.0f - filterParams.alpha);//gyro y
    // complementaryAngle.angleZ = complementaryAngle.angleZ * alpha + gyroPitchAngle * (1.0f - alpha);//gyro z
    return complementaryAngle;
  }

  IMUConsole::KalmanOutput applyOneDimensionKalmanFilter() {
    // unsigned long now = micros();
    // float dt = lastUpdateMicros ? (now - lastUpdateMicros) * 1e-6f : 0.0f;
    // lastUpdateMicros = now;
    float gyroRate = (gyroY  * 180.0f / 3.14159265f) * dt;
    kalmanAngle.angleY += gyroRate * dt;// gyro Y
    predictionUncertainty += dt * dt * filterParams.stdv_model_uncertainty * filterParams.stdv_model_uncertainty;

    float measurementVariance = filterParams.stdv_measurement_uncertainty * filterParams.stdv_measurement_uncertainty;
    float kalmanGain = predictionUncertainty / (predictionUncertainty + measurementVariance);

    kalmanAngle.angleY += kalmanGain * (accPitchAngle - kalmanAngle.angleY);
    predictionUncertainty = (1.0f - kalmanGain) * predictionUncertainty;

    return kalmanAngle;
  }

  
  float accelX;
  float accelY;
  float accelZ;

  float gyroX;
  float gyroY;
  float gyroZ;

  float temperature;

private:
  Adafruit_MPU6050 mpu;
  bool started;
  float accPitchAngle;
//   float gyroPitchAngle;
  IMUConsole::ComplementaryOutput complementaryAngle;
  IMUConsole::KalmanOutput kalmanAngle;
    struct FilterParms{
    float alpha = 0.9997;
    float stdv_model_uncertainty = 3.0;
    float stdv_measurement_uncertainty = 0.8;
  } filterParams;

  float predictionUncertainty;
  float gyroOffsetX;    
  float gyroOffsetY;
  float gyroOffsetZ;
  float accOffsetX;
  float dt;
  unsigned long lastUpdateMicros;
  sensors_event_t accelEvent;
  sensors_event_t gyroEvent;
  sensors_event_t tempEvent;


};

#endif // IMU_HPP
