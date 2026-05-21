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
#include "Motor.hpp"
#include "IMU.hpp"
//*SERVER
AsyncWebServer server(80);
//WIFI
const char* ap_ssid = "TuningPID";
const char* ap_password = "123456789";

//* STEPPER MOTOR
// AccelStepper stepper(AccelStepper::DRIVER, STEP_0, DIR_0);
// AccelStepper stepper1(AccelStepper::DRIVER, STEP_1, DIR_1);
StepperMotor rightMotor(STEP_0, DIR_0, false);
StepperMotor leftMotor(STEP_1, DIR_1, true);

//* GYRO EN ACCELEROMETER VARIABLES
float RateRoll, RatePitch, RateYaw;
float RateCalibrationRoll, RateCalibrationPitch,RateCalibrationYaw = 0.0;
int RateCalibrationIteration;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;
uint32_t LoopTimer;
float KalmanAngleRoll=0, KalmanUncertaintyAngleRoll=1*1; //This value is only for the first iteration. The robot could be between thse angles
float pitch_kalman_angle=0, KalmanUncertaintyAnglePitch=3*3;
float Kalman1DOutput[]={0,0};
float pitch_complementary_angle;
bool started = false;


// float dt = 0.01; // 10ms 
// Hierboven heb ik eerst met 0.01 seconden geprobeerd, maar dat veroorzaakt vertraging in de loop. 
// Daarom heb ik het aangepast naar 0.004s, 4ms dus.
float measurementRate = 250;
float dt = 1/measurementRate;// 250hz measurement rate in seconds

//* IMU object
IMUConsole imu(dt);
// Adafruit_MPU6050 mpu;
// sensors_event_t accel, gyroscope, temp;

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
  server.on("/setFilterParams", HTTP_GET, [](AsyncWebServerRequest *request){
    if(request->hasParam("filter-complementary")){
      imu.which_filter = IMUConsole::COMPLEMENTARY;
      if(request->hasParam("alpha")){
        float alpha = request->getParam("alpha")->value().toFloat();
        imu.setFilterParams(alpha);
      }
    }
    else if(request->hasParam("filter-kalman")){
      imu.which_filter = IMUConsole::KALMAN;
      if(request->hasParam("stdv_model_uncertainty") && request->hasParam("stdv_measurement_uncertainty")){
        float stdv_model_uncertainty = request->getParam("stdv_model_uncertainty")->value().toFloat();
        float stdv_measurement_uncertainty = request->getParam("stdv_measurement_uncertainty")->value().toFloat();
        imu.setFilterParams(stdv_model_uncertainty, stdv_measurement_uncertainty);
      }
    }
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
  Serial.println("MPU6050 Basic Example");
  // formula => timer frequency = hardware clock frequency / prescaler
  //* Het moet een 2 zijn volgens de documentatie. dus de max freq die we van de hw clock uit kunnen halen is 40Mhz
  StepperMotor::beginTimer(800);
    
  // if(!mpu.begin()) {
  //   Serial.println("Failed to find MPU6050 chip");
  //   while (1) {
  //     delay(10);
  //   }
  // }
  
  //*start IMU*/
  delay(100);
  if (!imu.start()) {
    Serial.println("Failed to initialize IMU");
    while (true) {
      delay(100);
    }
  }
  imu.calibrateGyro();
   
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
 
  }
 
  unsigned long firstTime = micros(); //this loop takes about 3ms to execute

  if (!imu.updateSensors()) {
    Serial.println("IMU read failed");
  }

  IMUConsole::ComplementaryOutput imuComplementary = imu.applyComplementaryFilter();
  IMUConsole::KalmanOutput imuKalman = imu.applyOneDimensionKalmanFilter(3.0f, 0.971f);

  if(!started && imuComplementary.angleY < 1 && imuComplementary.angleY > -1){//imuComplementary[1] is gyroY
    pitch_complementary_angle = imuComplementary.angleY;
    started = true;
    PID.restart();
  }




  Serial.printf("complementary_angle:%.2f,Angle_Kalman:%.2f", pitch_complementary_angle, pitch_kalman_angle);
  // Update setpoint BEFORE PID computation
  new_x_setpoint = j1_bl_packet.x;
  new_y_setpoint = j1_bl_packet.y;        
    // Serial.printf(" new_x: %.2f, new_y: %.2f | \n", new_x_setpoint, new_y_setpoint);
  float pid_output = 0.0;
  switch(imu.which_filter){
    case IMUConsole::COMPLEMENTARY:
      pitch_complementary_angle = imuComplementary.angleY;
      pid_output = PID.compute(setpoint, pitch_complementary_angle , new_x_setpoint);
      break;
    case IMUConsole::KALMAN:
      pitch_kalman_angle = imuKalman.angleY;
      pid_output = PID.compute(setpoint, pitch_kalman_angle , new_x_setpoint);
      break;
  }
  
  pid_output *= -1.0;
    
    if(-5 < pid_output && pid_output < 5)
  {
    pid_output = 0.0;
  }

  left_m_pid_out = pid_output;
  right_m_pid_out = pid_output;

  left_m_pid_out = left_m_pid_out - new_y_setpoint;
  right_m_pid_out = right_m_pid_out + new_y_setpoint;  
  Serial.printf(" PID output=%.2f left motor speed: %.2f, right motor speed: %.2f |", pid_output, left_m_pid_out, right_m_pid_out);

  // Serial.printf("left motor speed: %d, right motor speed: %d \n", left_m_speed, right_m_speed);
  if(pitch_complementary_angle > 21 || pitch_complementary_angle < -21){
  // if(pitch_kalman_angle > 21 || pitch_kalman_angle < -21){
    left_m_pid_out = 0;
    right_m_pid_out = 0;
    stepper_speed = 0;
    pid_output = 0;
    started = false;
    PID.stop();
    leftMotor.setSpeed(0.0);
    rightMotor.setSpeed(0.0);
    // Serial.print(" | OUT OF RANGE! ");
  }
  else
  {
    stepper_speed = int(pid_output);
    leftMotor.setSpeed(left_m_pid_out);
    rightMotor.setSpeed(right_m_pid_out);
    
  }
  // Serial.print(" | STEP DELAY: ");
  // Serial.print(" ");
  // Serial.print(stepper_speed);


  Serial.print("\n");
  // update_k_terms();

  lastTime = micros();
  if((dt*1000000) - (lastTime-firstTime) > 0){
    delayMicroseconds((dt*1000000) - (lastTime-firstTime));
  }
  else{
    delayMicroseconds(10);
  }

    // delayMicroseconds(10);
}
