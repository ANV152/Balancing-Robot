#include <Arduino.h>
#include <Wire.h>
#include "BluetoothSerial.h"
#include <Adafruit_MPU6050.h>
#include <math.h>
#include "PID_Controller.hpp"
#include <AccelStepper.h>
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include "esp_system.h"
#include <ArduinoJson.h>
// #include "ps4_controller.hpp"
// #include <PS4Controller.h>
#include "battery_task.hpp"
#include "Globals.hpp"


//*SERVER
AsyncWebServer server(80);
//WIFI
const char* ap_ssid = "TuningPID";
const char* ap_password = "123456789";

//* STEPPER MOTOR
AccelStepper stepper(AccelStepper::DRIVER, STEP_0, DIR_0);
AccelStepper stepper1(AccelStepper::DRIVER, STEP_1, DIR_1);

//* GYRO EN ACCELEROMETER VARIABLES
float RateRoll, RatePitch, RateYaw;
float RateCalibrationRoll, RateCalibrationPitch,RateCalibrationYaw = 0.0;
int RateCalibrationIteration;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;
uint32_t LoopTimer;
float KalmanAngleRoll=0, KalmanUncertaintyAngleRoll=2*2; //This value is only for the first iteration. The robot could be between thse angles
float KalmanAnglePitch=0, KalmanUncertaintyAnglePitch=2*2;
float Kalman1DOutput[]={0,0};
float angle_gyro;
bool started = false;


// float dt = 0.01; // 10ms 
// Hierboven heb ik eerst met 0.01 seconden geprobeerd, maar dat veroorzaakt vertraging in de loop. 
// Daarom heb ik het aangepast naar 0.004s, 4ms dus.
float measurementRate = 250;
float dt = 1/measurementRate;// 250hz measurement rate in seconds

Adafruit_MPU6050 mpu;
sensors_event_t accel, gyroscope, temp;

unsigned long lastTime = 0;
// const int STEPS_PER_REV = 400;
// const int REVOLUTIONS_PER_SEC = 2;
// const int STEPS_PER_SEC = STEPS_PER_REV * REVOLUTIONS_PER_SEC; 
// const int DELAY_IN_MILLISECONDS = (1000/STEPS_PER_SEC) ; // 1ms delay between steps
// const int STEP_DELAY =  DELAY_IN_MILLISECONDS * 1000;

//*PS4 CONTROLLER VAR
//*Bluetooth

//*BLUETOOTH ESP MAC ADDRESS 40:22:D8:77:5D:DA
//*BLUETOOTH MAC ADDRESS OF CONTROLLER 54:54:49:05:06:07


PID_Controller PID(kp, ki, kd, dt);

int x_dir, y_dir = 0;

bool saveStoredValues() {
  File file = LittleFS.open("/stored_values.json", "w");
  if (!file) {
    Serial.println("Failed to open /stored_values.json for writing");
    return false;
  }

  file.printf("{\n");
  file.printf("    \"kp\": %.6f,\n", kp);
  file.printf("    \"ki\": %.6f,\n", ki);
  file.printf("    \"kd\": %.6f,\n", kd);
  file.printf("    \"setpoint\": %.6f\n", setpoint);
  file.printf("}\n");
  file.close();
  return true;
}

void setupWiFiAP() {
  WiFi.mode(WIFI_AP);

  bool result = WiFi.softAP(ap_ssid, ap_password);

  if (!result) {
    Serial.println("AP start failed");
  } else {
    Serial.println("AP started");
    Serial.print("IP address: ");
    Serial.println(WiFi.softAPIP());  // usually 192.168.4.1
  }
}
void setupServer(){
  
  server.on("/", HTTP_GET, [](AsyncWebServerRequest * request){
    request->send(LittleFS, "/index.html", "text/html");
  });
  server.on("/setPID", HTTP_GET, [](AsyncWebServerRequest *request){
    //tO HANDLE PID  VALUES
    if(request->hasParam("kp"))
    {
      String kp_param = request->getParam("kp")->value();
      kp = kp_param.toFloat();
    }
    if(request->hasParam("ki"))
    {
      String ki_param = request->getParam("ki")->value();
      ki = ki_param.toFloat();
    }
    if(request->hasParam("kd"))
    {
      String kd_param = request->getParam("kd")->value();
      kd = kd_param.toFloat();
    }
    saveStoredValues();
    request->send(200, "text/plain", "PID values updated and stored");
    PID.setTunings(kp, ki, kd);
  });
  server.on("/setSetpoint", HTTP_GET, [](AsyncWebServerRequest *request){
    //TO HANDLE SETPOINT VALUE
    if(request->hasParam("setpoint"))
    {
      String setpoint_param = request->getParam("setpoint")->value();
      setpoint = setpoint_param.toFloat();
    }
    saveStoredValues();
    request->send(200, "text/plain", "Setpoint updated and stored");
  });
  // server.on("/stepoint", HTTP_GET, [](AsyncWebServerRequest *request){
  //   if(request->hasParam("setpoint"))
  //   {
  //     String setpoint_param = request->getParam("setpoint")->value();
  //     setpoint = setpoint_param.toFloat();
  //   }
  //   saveStoredValues();
  //   request->send(200, "text/plain", "Setpoint updated and stored");
  // });
  server.serveStatic("/", LittleFS, "/");
  server.begin();
}
void ARDUINO_ISR_ATTR onTimer(){

  // this is for Left motor
  if(counter_r >= new_counter_number_r){
    counter_r = 0;
    portENTER_CRITICAL_ISR(&timerMux);// moet binnen deze if-statement, anders laat off_pulse_tme bijna nooit los
    new_counter_number_r =   abs(off_pulse_time_r);
    // new_counter_number = 380;
    portEXIT_CRITICAL_ISR(&timerMux);
    
  }
  else{
    digitalWrite(STEP_0, LOW);
  }

  if(off_pulse_time_r > 0){
      digitalWrite(DIR_0, LOW); //Right motor?      
    }
  else{
    digitalWrite(DIR_0, HIGH);
  }
  if(counter_r == 0){    
    digitalWrite(STEP_0, HIGH);
  }
  else if(counter_r == 1){
    digitalWrite(STEP_0, LOW);
  }

  if(counter_l >= new_counter_number_l)
  {
    counter_l = 0;
    portENTER_CRITICAL_ISR(&timerMux);
    new_counter_number_l =   abs(off_pulse_time_l);
    // new_counter_number = 380;
    portEXIT_CRITICAL_ISR(&timerMux);

  }
  else{
    digitalWrite(STEP_1, LOW);
  }
  if(off_pulse_time_l > 0){
      digitalWrite(DIR_1, HIGH);    
    }
  else{
    digitalWrite(DIR_1, LOW);
  }
  if(counter_l == 0){    
    digitalWrite(STEP_1, HIGH);
  }
  else if(counter_l == 1){
    digitalWrite(STEP_1, LOW);
  }

  counter_r++;
  counter_l++;
}
// void ARDUINO_ISR_ATTR slow_down_motors(){
//   for(int decreament = 30; decreament > 300; decreament += 30)
//   {    
//     portENTER_CRITICAL(&timerMux);
//     off_pulse_time = decreament;
//     portEXIT_CRITICAL(&timerMux);
//     delay(100);
//   }
//   off_pulse_time = 0;
// }

float mapf(float value, float in_min, float in_max, float out_min, float out_max){
  return (value - in_min) * (out_max - out_min) / (in_max - in_max) + out_min;
}

void update_k_terms() {
  float pot_pin = analogRead(POT_PIN);
  float alpha = 0.1;
  if(digitalRead(Kp_Button) == LOW){
    float kpa = float(map(pot_pin, 0, 4095, 30, 70));
    kp = std::round(kp + alpha * (kpa - kp)); // y[n] = y[n-1] + a * (x[n] - y[n-1])
    PID.setTunings(kp, ki, kd);
    Serial.print(" | Kp: ");
    Serial.print(kp);
    Serial.print(" | ");

  }
  else if(digitalRead(Ki_Button) == LOW){
    float kia = mapf(pot_pin, 0, 4095, 0.001, 0.05);
    ki = ki + alpha* (kia - ki);
    PID.setTunings(kp, ki, kd);
    Serial.print(" | Kp: ");
    Serial.print(kp);
    Serial.print(" | Ki: ");
    Serial.print(ki);
    Serial.print(" | Kd: ");
    Serial.println(kd);
  }
  else if(digitalRead(Kd_Button) == LOW){
    float kda = mapf(pot_pin, 0, 4095, 0.0, 0.5);
    kd = kd + alpha * (kda - kd);
    PID.setTunings(kp, ki, kd);
    Serial.print(" | Kd: ");
    Serial.print(kd);
    Serial.print(" | ");
  }  
 
}

void kalman_1d(float &KalmanState,
                float &KalmanUncertainty, float KalmanInput,
                float KalmanMeasurement) {
// Integration of Rotation Rate
  KalmanState = KalmanState + dt * KalmanInput;
  KalmanUncertainty = KalmanUncertainty + dt * dt * 30.0;

  float KalmanGain = KalmanUncertainty / ( KalmanUncertainty + 1.0);
  // Feedback to correct state
  KalmanState = KalmanState + KalmanGain * (KalmanMeasurement - KalmanState);
  // Update kalman uncertainty
  KalmanUncertainty = (1 - KalmanGain) * KalmanUncertainty;

  Kalman1DOutput[0] = KalmanState;
  Kalman1DOutput[1] = KalmanUncertainty;
}


void setup()
{

  //sda, scl
  Wire.begin(21,22, 400000);
  Serial.begin(115200);

  //Start Bluetooth
  SerialBT.begin("ESP32_RECEIVER");
  Serial.println("Receiver ready. Pair with sender.");

  //FreeRTOS tasks
  /*Deze taken kunnen worden vervangen door een timer, maar met het doel om met FreeRTOS te oefenen voeg ik deze taken toe*/
  blinkMutex = xSemaphoreCreateMutex(); 
  xTaskCreate(voltage_Task,"Battery Task",2048,NULL,2,NULL);
  xTaskCreate(blink_task,"Blink Task",1024,NULL,1,NULL);

  // Note: MAC address must be unicast
  // PS4.begin();
  Serial.println("Ready.");
  
  pinMode(STEP_0, OUTPUT);
  pinMode(DIR_0, OUTPUT);

  pinMode(STEP_1,OUTPUT);
  pinMode(DIR_1, OUTPUT);

  
  uint8_t btMAC[6];
  esp_read_mac((uint8_t*)&btMAC, ESP_MAC_BT);
  for(int i = 0; i < 6; i++){
    Serial.printf("%02X", (uint8_t)(btMAC[i]));
    if(i < 5) Serial.print(":");
  }
  Serial.println();
  if(!LittleFS.begin(true))
  {
    Serial.println("LittleFS mount failed");
    return;
  }
  
  //setup buttons
  // pinMode(Kp_Button, INPUT_PULLUP);
  // pinMode(Ki_Button, INPUT_PULLUP);
  // pinMode(Kd_Button, INPUT_PULLUP);

  // stepper.setMaxSpeed(2000);// 360 °/s with a 800 steps/rev = 0.45°/step
  // stepper.setAcceleration(800);

  // stepper1.setMaxSpeed(2000);
  // stepper1.setAcceleration(800);
  // for the DVR885 stepper we need the min pulse is 1.9 microsec.
  // stepper1.setMinPulseWidth(20);
  // stepper.setMinPulseWidth(20);
  Serial.println("MPU6050 Basic Example");
  // formula => timer frequency = hardware clock frequency / prescaler
  //* Het moet een 2 zijn volgens de documentatie. dus de max freq die we van de hw clock uit kunnen halen is 40Mhz
  timer = timerBegin(0, 2, true);//* Hardware tiicking clock of ESP32 is 80 MHz so prescaler is 1 

  timerAttachInterrupt(timer, &onTimer, true);
  
  //* IMPORTANT: In Platformio heb je Arduino esp32 core 2.x (ALLEN Compatibel met esp-idf4.x) 
  //* maar geen 3.x die minstens compatible is met ESP-IDF 5.1
  //* Daaarom maak ik gebruik van de oude functies van Arduino esp-IDF 4.4.7
  timerAlarmWrite(timer, 800, true); // every 20 microseconds -> 50 kHz 
  timerAlarmEnable(timer);
    
  if(!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) {
      delay(10);
    }
  }
  
  mpu.setGyroRange(mpu6050_gyro_range_t::MPU6050_RANGE_500_DEG);
  mpu.setAccelerometerRange(mpu6050_accel_range_t::MPU6050_RANGE_4_G);
  mpu.setFilterBandwidth(mpu6050_bandwidth_t::MPU6050_BAND_10_HZ);
  // alpha = <0.982 for 21hz
  // alpha for  
  
  delay(100);
  // Calibrate Gyroscope
  for(int RateCalibrationIteration = 0; RateCalibrationIteration < 600; RateCalibrationIteration++){
    mpu.getEvent(&accel, &gyroscope, &temp);
    RateCalibrationRoll += gyroscope.gyro.x * 180 / M_PI;// This were in rad/s. then we converted them to degrees/s
    RateCalibrationPitch += gyroscope.gyro.y * 180 / M_PI;// This were in rad/s. then we converted them to degrees/s
    RateCalibrationYaw += gyroscope.gyro.z * 180 / M_PI;// This were in rad/s. then we converted them to degrees/s
    delay(1);
  }
  RateCalibrationPitch /= 2000;
  RateCalibrationRoll /= 2000;
  RateCalibrationYaw /= 2000;
  /*
  Rate Calibration Pitch: 0.09
  Rate Calibration Roll: 0.27
  Rate Calibration Yaw: -1.67
  */
  Serial.print("Rate Calibration Pitch: ");
  Serial.println(RateCalibrationPitch);
  Serial.print("Rate Calibration Roll: ");
  Serial.println(RateCalibrationRoll);
  Serial.print("Rate Calibration Yaw: ");
  Serial.println(RateCalibrationYaw);
   
  LoopTimer=micros(); 
  
  //Load from Flash  Ki,Kp,Kd
  File file = LittleFS.open("/stored_values.json", "r");
  if(!file){
    Serial.println("Failed to open /stored_values.json");
  }
  else{
    String fileContent = file.readString();
    file.close();
    //Parse JSON
    DynamicJsonDocument doc(1024);
    DeserializationError error = deserializeJson(doc, fileContent);
    if(error){
      Serial.println("Failed to parse JSON");
    
    }
    else{
      kp = doc["kp"] | kp; // Use existing value if key is not found
      ki = doc["ki"] | ki;
      kd = doc["kd"] | kd;
      setpoint = doc["setpoint"] | setpoint;
      PID.setTunings(kp, ki, kd);
      Serial.print("Loaded Kp: ");
      Serial.print(kp);
      Serial.print(" | Ki: ");
      Serial.print(ki);
      Serial.print(" | Kd: ");
      Serial.print(kd);
      Serial.print(" | Setpoint: ");
      Serial.println(setpoint);
    }
  }

  setupWiFiAP();
  setupServer();


}

void loop()
{
  uint32_t start_time = millis();
  if(SerialBT.available()){
    int len = SerialBT.readBytes((uint8_t*)&j1_bl_packet, sizeof(j1_bl_packet));
    uint32_t end_time_read = millis();    
    if(len == 0)
    {
      Serial.print("Got nothing! \n");
    }
    uint32_t end_time = millis();
    // Serial.print(" Bluetooth read time: ");
    // Serial.print(end_time_read - start_time);// around 20 microsec
    // Serial.print(" Scanning buffer time: ");
    // Serial.print(end_time - end_time_read);// around 20 microsec
    // Serial.print(" Total Time: ");
    // Serial.print(end_time - start_time);
    // Serial.println(" ");
  }
 
  unsigned long firstTime = micros(); //this loop takes about 3ms to execute
  
  mpu.getEvent(&accel, &gyroscope, &temp);
  
  // float gyro_Pitch_x = ((gyroscope.gyro.x * 180 / M_PI) + RateCalibrationPitch)*dt;
  float gyro_Pitch_y = ((gyroscope.gyro.y * 180 / M_PI) - RateCalibrationRoll )*dt;
  // float gyro_Yaw_z = (gyroscope.gyro.z * 180 / M_PI) - RateCalibrationYaw;

  float accX = (accel.acceleration.x / 9.80665F) - 0.04;
  float accY = (accel.acceleration.y /9.80665F) - 0.02;
  float accZ = (accel.acceleration.z /9.80665F) + 0.02;
  
  float AccAnglePitch = atan2(-accX, sqrt(accY*accY + accZ*accZ)) * 180 / M_PI;
  // float AccAngleRoll = atan2(accY, sqrt(accX * accX + accZ * accZ)) * 180 / M_PI;
  // float total_vector = sqrt(accY*accY + accZ*accZ + accX*accX);
  // float AccAnglePitch = asin((float) accY/total_vector) * 180/M_PI;

  //   gyro_Pitch_x = gyro_Pitch_x * 0.9996 + AccAnglePitch * 0.0004;
  // Serial.print("Angle Pitch with complementary filter: "); 

  if(!started && AccAnglePitch < 0.5 && AccAnglePitch > -0.4){
    angle_gyro = AccAnglePitch;
    started = true;
    PID.restart();
  }
  float alpha = 0.9997; 
  angle_gyro  += gyro_Pitch_y;  
  angle_gyro = angle_gyro * alpha + AccAnglePitch * 0.0003;
  Serial.print(angle_gyro);
  Serial.print(" ");
    // Serial.println("AccelPitch\tAccelRoll");
    // Serial.print("Acc Angle Pitch: ");
    //* Kalman filter implementation
    // Serial.print(AccAnglePitch);Serial.print(" ");
    // Serial.print(" | Acc Angle Roll: ");
    // Serial.print(AccAngleRoll);
    // Serial.print("\t");
    // kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, gyro_Pitch_x, AccAnglePitch);
    // KalmanAnglePitch = Kalman1DOutput[0];

    // kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, gyro_Roll_y, AccAngleRoll);
    // KalmanAngleRoll = Kalman1DOutput[0];
    // KalmanUncertaintyAngleRoll = Kalman1DOutput[1];

    // Serial.print("Kalman Angle Pitch: ");
    // Serial.print(KalmanAnglePitch); Serial.print("\t");
    // Serial.print(" | Kalman Angle Roll: ");
    // // Serial.print(KalmanAngleRoll);

    // float pid_output = PID.compute(setpoint, KalmanAnglePitch);
    // int int_angle_gyro = (int) (angle_gyro * 10.0) ;
    // float converted_angle_gyro = float(int_angle_gyro) / 10.0;
    //  Serial.print(converted_angle_gyro);
    // float pid_output = PID.compute(setpoint, KalmanAnglePitch );
    
    //Update new setpoint 
    new_x_setpoint = j1_bl_packet.x;
    new_y_setpoint = j1_bl_packet.y;
    Serial.printf(" new_x: %.2f, new_y: %.2f | \t", new_x_setpoint, new_y_setpoint);

    float pid_output = PID.compute(setpoint, angle_gyro , new_x_setpoint);
    // pid_output *= -1.0;
     
     if(-5 < pid_output && pid_output < 5)
    {
      pid_output = 0.0;
    }
  
    left_m_pid_out = pid_output;
    right_m_pid_out = pid_output;
 
    left_m_pid_out = left_m_pid_out - new_y_setpoint;
    right_m_pid_out = right_m_pid_out + new_y_setpoint;  
    
    // NON-LINEAR BEHAVIOR COMPENSATION
    // Left motor compensation
    if(left_m_pid_out > 0){      
      left_m_pid_out = 405 - (1/(left_m_pid_out + 9)) * 5500;
    }
    else if(left_m_pid_out < 0){
      left_m_pid_out = -405 - (1/(left_m_pid_out - 9)) * 5500;
    }

    if (left_m_pid_out > 0)
    {
      left_m_speed = 400 - left_m_pid_out;
    }
    else if (left_m_pid_out < 0)
    {
        left_m_speed = -400 - left_m_pid_out;
    }
    else{
      left_m_speed = 0;
    }
     
    //Right motor compensation
    if(right_m_pid_out > 0){      
      right_m_pid_out = 405 - (1/(right_m_pid_out + 9)) * 5500;
    }
    else if(right_m_pid_out < 0){
      right_m_pid_out = -405 - (1/(right_m_pid_out - 9)) * 5500;
    }

    if(right_m_pid_out > 0){      
      right_m_speed = 400 - right_m_pid_out ;    
    }
    else if(right_m_pid_out < 0){
      right_m_speed = -400 - right_m_pid_out;
    }    
    else{
      right_m_speed = 0;
    }

 

    Serial.printf("left motor speed: %d, right motor speed: %d \n", left_m_speed, right_m_speed);
    
    if(angle_gyro > 21 || angle_gyro < -21){
      off_pulse_time_l = 0;
      off_pulse_time_r = 0;
      stepper_speed = 0;
      pid_output = 0;
      started = false;
      PID.stop();
      // Serial.print(" | OUT OF RANGE! ");
    }
    if(started){
      portENTER_CRITICAL(&timerMux);
      off_pulse_time_r = right_m_speed;
      off_pulse_time_l = left_m_speed;
      portEXIT_CRITICAL(&timerMux);
    }
    // Serial.print(" | STEP DELAY: ");
    // Serial.print(" ");
    // Serial.print(stepper_speed);

  // update_k_terms();

  lastTime = micros();

  // float aantal_revoluties_s_coefficient = 1.0; // 1 rev/s as default (adjust as needed)
  // uint32_t modulation_t = int(1/(1600 * aantal_revoluties_s_coefficient) *1e6);
  // Serial.print(lastTime - firstTime);
  // Serial.print("loop time (us): ");
  // Serial.print("\n");// Serial.print(angle_gyro);
  if((dt*1000000) - (lastTime-firstTime) > 0){
    delayMicroseconds((dt*1000000) - (lastTime-firstTime));
  }
  else{
    delayMicroseconds(10);
  }

    // delayMicroseconds(10);
}
