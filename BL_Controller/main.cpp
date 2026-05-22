#include <Arduino.h>
#include "BluetoothSerial.h"

const int ADC_MAX = 4095;
const float VREF = 2.8f;

const int j1_pinX = 34;
const int j1_pinY = 35;
float calibration_x_offset;
float calibration_y_offset ;
int new_ADC_MAX;
BluetoothSerial SerialBT;
// Small averaging for more stable readings
int readAveragedADC(uint8_t pin, uint8_t samples = 8) {
	int sum = 0;
	for (uint8_t i = 0; i < samples; ++i) {
		sum += analogRead(pin);
	}
	return (sum / samples);
}
struct JoystickPacket{
	float x;
	float y;
} j1_packet;
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;

}

int mapAxis(float v) {
    if (v < 0.4) {
        return (v < 0.07) ? -2 : -1;
    } else if (v > 0.6) {
        return (v >= 1) ? 2 : 1;
    } else {
        return 0;
    }
}
float floor_var(float var){
	return var > -0.1 && var < 0.1? 0.0 : var; 
}

float roundTo(float v, int decimals = 2)
{
	float factor = pow(10, decimals);
	float  new_float = round(v*factor) / factor;
	return floor_var(new_float);
}
void setup() {
	Serial.begin(115200);
	pinMode(j1_pinX, INPUT);
	pinMode(j1_pinY, INPUT);

	SerialBT.begin("ESP32_SENDER",true);
	Serial.print("Bluetooth started, waiting for connection...");
	
	if(SerialBT.connect("ESP32_RECEIVER")){
		Serial.println("Connected succesfully");
	} else{
		Serial.println("Connection failed!");
	}

	// ESP32 ADC configuration
	analogReadResolution(12);               // 0..4095
	analogSetPinAttenuation(j1_pinX, ADC_ATTENDB_MAX); // Full-scale near 3.3V
	analogSetPinAttenuation(j1_pinY, ADC_ATTENDB_MAX);
	delay(300);
	Serial.println("ESP32 joystick reader on GPIO34 started");

	//calibrating joystick
	calibration_x_offset = ADC_MAX/2 - static_cast<float>(readAveragedADC(j1_pinX,10)) ;
	calibration_y_offset = ADC_MAX/2 - static_cast<float>(readAveragedADC(j1_pinY,10));
	
	new_ADC_MAX = ADC_MAX * 2.7 / 3.3;
}

void loop() {
	const int j1_x_raw = readAveragedADC(j1_pinX);
	const int j1_y_raw = readAveragedADC(j1_pinY);

	const float j1_voltage_x = (static_cast<float>(j1_x_raw) / ADC_MAX) * VREF;
    const float j1_voltage_y = (static_cast<float>(j1_y_raw) / ADC_MAX) * VREF;
	
	float corrected_value_x = (static_cast<float>(j1_x_raw)) / (ADC_MAX + (calibration_x_offset*2));
	float corrected_value_y = (static_cast<float>(j1_y_raw) ) / (ADC_MAX + (calibration_y_offset*2));

	j1_packet.x = mapFloat(corrected_value_x, 0.0, 1.0, -3.0, 3.0 );
	j1_packet.y = mapFloat(corrected_value_y, 0.0, 1.0, -30.0, 30.0 );
	
	j1_packet.x = roundTo(j1_packet.x);
	j1_packet.y = roundTo(j1_packet.y);
	
	Serial.printf(" Floats sent X: %f , Y: %f \n", j1_packet.x,j1_packet.y);

	Serial.print("raw offset X= ");
	Serial.print(j1_x_raw);
	Serial.print(", raw Y= ");
	Serial.print(j1_y_raw);
	Serial.print("raw  X= ");
	// Serial.print(dir_value_x);
	// Serial.print(", raw Y= ");
	// Serial.println(dir_value_y);
	// Serial.printf(" Offset Y: %f , Offset X: %f\n", calibration_y_offset, calibration_x_offset);
	
	if(SerialBT.connected()){
		if (corrected_value_x != 0 || corrected_value_x != 0)
		{
			SerialBT.write((uint8_t*)&j1_packet, sizeof(j1_packet));
		}						
	} 
	else{		
		SerialBT.connect("ESP32_RECEIVER");
		Serial.print("ESP is not connected \n");
	};
	// Serial.print("  voltage X= ");
	// Serial.print(j1_voltage_x, 3);
	// Serial.print("  voltage y= ");
	// Serial.println(j1_voltage_y, 3);
	delay(100);
}
