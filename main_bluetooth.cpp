#include <Arduino.h>
#include "BluetoothSerial.h"
#include <esp_system.h>
// Check if Bluetooth is available
#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to enable it
#endif

BluetoothSerial SerialBT;

void setup() {
  // Initialize Serial Monitor
  Serial.begin(115200);
  delay(1000);
  esp_read_mac()
  Serial.println("Starting Bluetooth...");
  
  // Initialize Bluetooth with device name
  if(!SerialBT.begin("ESP32_Robot")) {
    Serial.println("An error occurred initializing Bluetooth");
    while(1);
  }
  
  Serial.println("Bluetooth initialized successfully!");
  Serial.println("Device name: ESP32_Robot");
  
  // Get and print MAC address
  String macAddress = SerialBT.getBtAddressString();
  Serial.print("Bluetooth MAC Address: ");
  Serial.println(macAddress);
  
  // Also print WiFi MAC (base MAC address)
  uint8_t baseMac[6];
  esp_read_mac(baseMac, ESP_MAC_BT);
  Serial.print("BT MAC (raw): ");
  for(int i = 0; i < 6; i++) {
    Serial.printf("%02X", baseMac[i]);
    if(i < 5) Serial.print(":");
  }
  Serial.println();
  
  Serial.println("\nBluetooth is ready for pairing!");
  Serial.println("You can now connect to 'ESP32_Robot' from your device");
}

void loop() {
  // Check if data is available from Bluetooth
  if (SerialBT.available()) {
    String received = SerialBT.readStringUntil('\n');
    Serial.print("Received via BT: ");
    Serial.println(received);
    
    // Echo back
    SerialBT.print("Echo: ");
    SerialBT.println(received);
  }
  
  // Check if data is available from Serial Monitor
  if (Serial.available()) {
    String toSend = Serial.readStringUntil('\n');
    SerialBT.println(toSend);
    Serial.print("Sent via BT: ");
    Serial.println(toSend);
  }
  
  delay(20);
}
