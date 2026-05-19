#ifndef BATTERY_TASK_HPP
#define BATTERY_TASK_HPP

#include <Arduino.h>
#include <freertos/semphr.h>

extern bool blink_now;
extern SemaphoreHandle_t blinkMutex;
// extern BluetoothSerial SerialBT;


void blink_task(void *parameter);
void voltage_Task(void *parameter);

#endif