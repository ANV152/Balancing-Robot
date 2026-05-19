#include "PID_Controller.hpp"
PID_Controller::PID_Controller(float kp, float ki, float kd, float dt) {
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
    this->dt = dt;
    integral = 0;
    last_error = 0;
}
void PID_Controller::setTunings(float kp, float ki, float kd)
{
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
}
int PID_Controller::compute(float setpoint, float input, float new_setpoint) {
   
    float error = (new_setpoint + setpoint - input );
    // if(pid_output > 10 || pid_output < -10)error += pid_output * 0.015 ;
    integral += error  ;
    if(integral < -400) integral = -400;
    else if(integral > 400) integral = 400;
    
    float derivative = (error - last_error);
    last_error = error;
    pid_output = kp * error + ki * integral + kd * derivative;
    if (pid_output > 400) pid_output = 400;
    else if (pid_output < -400) pid_output = -400;
    return pid_output;
}
  ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
  //Motor pulse calculations
  ///////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//   //To compensate for the non-linear behaviour of the stepper motors the folowing calculations are needed to get a linear speed behaviour.
//   if(pid_output_left > 0)pid_output_left = 405 - (1/(pid_output_left + 9)) * 5500;
//   else if(pid_output_left < 0)pid_output_left = -405 - (1/(pid_output_left - 9)) * 5500;

//   if(pid_output_right > 0)pid_output_right = 405 - (1/(pid_output_right + 9)) * 5500;
//   else if(pid_output_right < 0)pid_output_right = -405 - (1/(pid_output_right - 9)) * 5500;

//   //Calculate the needed pulse time for the left and right stepper motor controllers
//   if(pid_output_left > 0)left_motor = 400 - pid_output_left;
//   else if(pid_output_left < 0)left_motor = -400 - pid_output_left;
//   else left_motor = 0;

//   if(pid_output_right > 0)right_motor = 400 - pid_output_right;
//   else if(pid_output_right < 0)right_motor = -400 - pid_output_right;
//   else right_motor = 0;
