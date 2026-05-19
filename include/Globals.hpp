#include <math.h>
#include "PID_Controller.hpp"
#include <AccelStepper.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
//* MOTOR VARIABLES
const int DIR_0 = 12;// Rechte motor Q MET DE DRIVERS AAN DE RECHTER KANT
const int STEP_0 = 14;// S
const int DIR_1 = 26;// Linker motor P
const int STEP_1 = 25;// P 
const int  steps_per_rev = 800;
float left_m_pid_out, right_m_pid_out = 0;
//*BLUETOOTH VARIABLES
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to and enable it
#endif
BluetoothSerial SerialBT;
//* PID controller variables
float kp = 15.0; // 35°/s per degreefloat ki = 2.5;
float ki = 0.;//start from 0 and increase it. 
// float kd = 35.0;
float kd = 35;
float setpoint = 0.0; // Desired angle
float new_x_setpoint = 0.0;
float new_y_setpoint = 0.0;
struct JoystickPacket{
  float x;
  float y;
} j1_bl_packet;



//* Potentiometers PINS
const int POT_PIN = 36;
const int Kp_Button = 5;
const int Ki_Button = 32;
const int Kd_Button = 18;

int stepper_speed;