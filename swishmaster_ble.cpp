#include <ArduinoLog.h>
#include <ArduinoBLE.h>
#include "swishmaster_ble.hpp"

#define BLE_WAITCONN_TIMEOUT_MS 60000

///////////////////////////////////////////////////////////////////////////////////
// BLE
// Define custom BLE service for position (read-only)
BLEService posService("95ff7bf8-aa6f-4671-82d9-22a8931c5387");
// Ball height. This is a string with the following format: <reading sensor1>,<reading sensor 2>
// When a shot "starts", the value "B" is sent 
// When a shot "ends", the value "E" is sent 
BLEStringCharacteristic pos("8f0e70fc-2a4b-4fd3-b487-6babf2e220e1", BLERead | BLENotify, 30);
// Parabola "A" parameter, sent after every shot
BLEStringCharacteristic paramA("9f8e4a3b-b5a2-4c19-80f2-23d61b94b1cd", BLERead | BLENotify, 10);
// Parabola "B" parameter, sent after every shot
BLEStringCharacteristic paramB("d19a2f4f-8e2c-4e7c-9a08-44a6b82fbb3d", BLERead | BLENotify, 10);
// Parabola "B" parameter, sent after every shot
BLEStringCharacteristic paramC("a32efc19-f3f9-4a15-8a6f-6e5eab9911d2", BLERead | BLENotify, 10);
// Maximum height, sent after every shot
BLEStringCharacteristic maxHeight("c04b882e-d318-46fa-a8e4-dc5c2b6e9cf1", BLERead | BLENotify, 10);
// Angle of entry, sent after every shot
BLEStringCharacteristic angle("e3a7b2df-4d9c-46e7-9a5b-b61d24c8e05a", BLERead | BLENotify, 10);


bool SwishMasterBle::setup()
{
  // Initialize BLE
  if(!BLE.begin()) {
    // Failed to initialize BLE, blink the internal LED
    Serial.println("SwishMasterBle: Failed initializing BLE");
    return false;
  }

  // Set advertised local name and services UUID
  BLE.setDeviceName("Arduino Nano 33 IoT");
  BLE.setLocalName("SwishM");

  posService.addCharacteristic(pos);
  posService.addCharacteristic(paramA);
  posService.addCharacteristic(paramB);
  posService.addCharacteristic(paramC);
  posService.addCharacteristic(maxHeight);
  posService.addCharacteristic(angle);
  BLE.addService(posService);

  // Start advertising
  BLE.advertise();
  return true;
}

void SwishMasterBle::start()
{
  if (!BLE.connected())
    return;

  pos.writeValue("B");
}

void SwishMasterBle::stop()
{
  if (!BLE.connected())
    return;

  pos.writeValue("E");
}

void SwishMasterBle::point(float h1, float h2)
{
  /*
  if (millis() > BLE_WAITCONN_TIMEOUT_MS)  
  {
    if (!BLE.connected())
      return;
  }
  */
  
  if (!BLE.connected())
    return;

  // Write values on BLE
  String s;

  s += "A;";
  s += String(h1, 3);
  s += ";";
  s += String(h2, 3);
  s += ";";

  pos.writeValue(s);
  //Serial.println(s);
}

void SwishMasterBle::result(double a, double b, double c, double h, double an)
{
  char str[30];

  sprintf(str, "%f", a);
  paramA.writeValue(str);

  sprintf(str, "%f", b);
  paramB.writeValue(str);
  
  sprintf(str, "%f", c);
  paramC.writeValue(str);

  sprintf(str, "%f", h);
  maxHeight.writeValue(str);
  
  sprintf(str, "%f", an);
  angle.writeValue(str);
}
