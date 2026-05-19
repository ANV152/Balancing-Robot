#include <Arduino.h>
#include "battery_task.hpp"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#define LED_PIN 2
//* BATTERY
const int analogPin = 34;
bool blink_now = false;
SemaphoreHandle_t blinkMutex =  xSemaphoreCreateMutex();

void blink_task(void * parameter){
  //*Battery
  for(;;){    
    bool blink_now_copy;
    xSemaphoreTake(blinkMutex, portMAX_DELAY);
    blink_now_copy = blink_now;
    xSemaphoreGive(blinkMutex);
    
    
    if(blink_now_copy){
      // Serial.println("Battery level is low, please recharge the battery.");
      pinMode(LED_PIN, OUTPUT);
      digitalWrite(LED_PIN, HIGH);
      delay(200);
      digitalWrite(LED_PIN, LOW);
      delay(200);   
    }  
    else{
      digitalWrite(LED_PIN, LOW);
      delay(1000);
    }    
  }
}
void voltage_Task( void *p ){
  for(;;)
  {
    int rawVal = analogRead(analogPin);
    float measured_voltage = rawVal * (3.3/4095);
    Serial.print("Battery voltage: ");
    Serial.println(measured_voltage);
    // voltage divider with 2.33kOhm and 6.4kOm 
    //omdat ik geen diode daar gebruik hoef ik geen 0.5V niet te compenseren.
    float converted_voltage = (measured_voltage * 3.746);  
    xSemaphoreTake(blinkMutex, portMAX_DELAY);
    if(converted_voltage <= 11.3){
      blink_now = true;
    }
    else{
      blink_now = false;
    }  
    xSemaphoreGive(blinkMutex);
    vTaskDelay(pdMS_TO_TICKS(10000)); // delay for 10 seconds
  }
        
}
