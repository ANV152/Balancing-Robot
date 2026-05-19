#include <Arduino.h>
#include "Motor.hpp"

StepperMotor* StepperMotor::left_motor = nullptr;
StepperMotor* StepperMotor::right_motor = nullptr;
bool StepperMotor::left_motor_exists = false;
hw_timer_t* StepperMotor::timer = NULL;
portMUX_TYPE StepperMotor::timerMux = portMUX_INITIALIZER_UNLOCKED;

StepperMotor::StepperMotor(int step_pin, int dir_pin, bool is_left)
    : step_pin(step_pin),
      dir_pin(dir_pin),
      is_left(is_left),
      counter(0),
      new_counter(0),
      off_pulse_time(0)
{
    pinMode(step_pin, OUTPUT);
    pinMode(dir_pin, OUTPUT);

    if (is_left) {
        if (left_motor_exists) {
            this->is_left = false;
        } else {
            left_motor_exists = true;
            // this stores the address of the current instance
            // to left_motor pointer so we can call  
            left_motor = this;
        }
    } else {
        right_motor = this;
    }
}

void StepperMotor::beginTimer(uint32_t alarmValue)
{
    if (timer != NULL) {
        return;
    }

    timer = timerBegin(0, 2, true);
    timerAttachInterrupt(timer, &StepperMotor::onTimer, true);
    timerAlarmWrite(timer, alarmValue, true);
    timerAlarmEnable(timer);
}

void ARDUINO_ISR_ATTR StepperMotor::onTimer()
{
    if (left_motor) {
        left_motor->handleTimerTick();
    }
    if (right_motor) {
        right_motor->handleTimerTick();
    }
}

void ARDUINO_ISR_ATTR StepperMotor::handleTimerTick()
{    
    if (counter >= abs(new_counter)) {
        counter = 0;    
        portENTER_CRITICAL_ISR(&timerMux);
        new_counter = abs(off_pulse_time);
        portEXIT_CRITICAL_ISR(&timerMux);
    } else {
        digitalWrite(step_pin, LOW);
    }
    if (new_counter == 0) {
        digitalWrite(step_pin, LOW);
        counter = 0;
        new_counter = 0;
        return;
    }
    if (off_pulse_time > 0) {
        digitalWrite(dir_pin, is_left ? LOW : HIGH);
    } else {
        digitalWrite(dir_pin, is_left ? HIGH : LOW);
    }

    if (counter == 0) {
        digitalWrite(step_pin, HIGH);
    } else if (counter == 1) {
        digitalWrite(step_pin, LOW);
    }

    counter++;
}

int StepperMotor::convert_speed_to_delay(float speed)
{
    if (speed > 0) {
        int converted_speed = (int)(405.0f - (1.0f / (speed + 9.0f)) * 5500.0f);
        // Serial.printf("Speed: %.2f, Converted Speed: %d", speed, converted_speed);
        converted_speed = 400 - converted_speed;
        return converted_speed;
    }
    else if (speed < 0) {
        int converted_speed = (int)(-405.0f - (1.0f / (speed - 9.0f) )* 5500.0f);
        // Serial.printf("Speed: %.2f, Converted Speed: %d", speed, converted_speed);
        converted_speed = -400 - converted_speed;
        return converted_speed;
    }
    // Serial.printf("Speed: %.2f, Converted Speed: %d", speed, (int)(405.0f - (1.0f / (speed + 9.0f)) * 5500.0f));
    return 0;
}

void StepperMotor::setSpeed(float speed)
{
    speed = convert_speed_to_delay(speed);
    portENTER_CRITICAL(&timerMux);
    off_pulse_time = speed;
    portEXIT_CRITICAL(&timerMux);
}
