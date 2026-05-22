#ifndef _STEPPER_MOTOR_HPP_
#define _STEPPER_MOTOR_HPP_

#include <Arduino.h>

class StepperMotor {
private:
    int step_pin;
    int dir_pin;
    bool is_left;
    volatile int counter;
    volatile int new_counter;
    volatile int current_speed;

    static StepperMotor* left_motor;
    static StepperMotor* right_motor;
    static bool left_motor_exists;
    static hw_timer_t* timer;
    static portMUX_TYPE timerMux;

public:
    StepperMotor(int step_pin, int dir_pin, bool is_left = true);

    static void beginTimer(uint32_t alarmValue = 800);
    static void ARDUINO_ISR_ATTR onTimer();
    void ARDUINO_ISR_ATTR handleTimerTick();

    int convert_speed_to_delay(float speed);
    void setSpeed(int speed);
    void setSpeed(int speed);
};

#endif
