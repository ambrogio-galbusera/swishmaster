#include <ArduinoBLE.h>
#include <ArduinoLog.h>
#include <JC_Button.h>
#include <Arduino_LSM6DS3.h>
#include <TDK_USSM.h>
#include <tdk_ussm_config.h>
#include <tdk_ussm_defs.h>
#include <tdk_ussm_hal.h>
#include <tdk_ussm_platform.h>

#include "swishmaster_ble.hpp"
#include "swishmaster_display.hpp"
#include "swishmaster_parabola.hpp"
#include "swishmaster_databuffer.hpp"

#define APP_STATUS_RUN    0
#define APP_STATUS_CALIB  1
#define APP_STATUS_LEVEL  2

#define STATUS_IDLE       0
#define STATUS_ACQUIRING  1

#define USE_LOG
#define USE_BUTTONS
#define USE_DISPLAY
#define USE_SENSORS

SwishMasterBle ble;
SwishMasterParabola parabola;
SwishMasterDataBuffer dataBuffer;

#ifdef USE_DISPLAY
SwishMasterDisplay display;
#endif

#ifdef USE_BUTTONS
#define GPIO_BUTTON_1   10
#define GPIO_BUTTON_2   8

Button button1(GPIO_BUTTON_1, 100, true, true);  // pin, activeLow, internalPullup, debounce(ms)
Button button2(GPIO_BUTTON_2, 100, true, true);  // pin, activeLow, internalPullup, debounce(ms)
#endif

int appStatus = APP_STATUS_CALIB;

int status = STATUS_IDLE;
int prevMillis;
int ledCounter;

#ifdef USE_SENSORS
/////////////////////////// USSM /////////////////////////// 
// USSM status variables
#define N_SENSORS         2
const int IoPins[N_SENSORS] = {16, 14};

TDK_USSM TdkUssm(IoPins, N_SENSORS);

bool dataReady = false;
long heights[N_SENSORS];

long ussmGetSample(int sensor)
{
  #define NUM_USSM_SAMPLES    5
  long min = 0x0FFFFFFF;
  long max = 0;
  long sum = 0;

#ifdef USE_LOG
  char str[60];
#endif

  long sample = TdkUssm.GetDistanceCm(sensor);
  return sample;

  for(int i=0; i<NUM_USSM_SAMPLES; i++)
  {
    long sample = TdkUssm.GetDistanceCm(sensor);
    if (sample < min)
      min = sample;
    if (sample > max)
      max = sample;

#ifdef USE_LOG
    sprintf(str, "Sample %d: %ld", i, sample);
    Log.verboseln("%s", str);
#endif

    sum += sample;
  }

#ifdef USE_LOG
  sprintf(str, "Samples sum %ld, min %ld, max %ld", sum, min, max);
  Log.verboseln("%s", str);
#endif

  sum = sum - min - max;
  return sum / (NUM_USSM_SAMPLES-2);
}

void ussmRead()
{
  #define NUM_USSM_SAMPLES    5
  long min[NUM_SENSORS] = {0x0FFFFFFF, 0x0FFFFFFF};
  long max[NUM_SENSORS] = {0,0};
  long sum[NUM_SENSORS] = {0,0};

#ifdef USE_LOG
  char str[60];
#endif

  for(int i=0; i<NUM_USSM_SAMPLES; i++)
  {
    for (int sensor=0; sensor<NUM_SENSORS; sensor++)
    {
      long sample = TdkUssm.GetDistanceCm(sensor);
      if (sample < min[sensor])
        min[sensor] = sample;
      if (sample > max[sensor])
        max[sensor] = sample;

#ifdef USE_LOG
      sprintf(str, "Sample %d-%d: %ld", sensor, i, sample);
      Log.verboseln("%s", str);
#endif

      sum[sensor] += sample;
    }

    delay(10);
  }

  for (int sensor=0; sensor<NUM_SENSORS; sensor++)
  {
    heights[sensor] = (sum[sensor]-max[sensor]-min[sensor]) / (NUM_USSM_SAMPLES-2);
#ifdef USE_LOG
    sprintf(str, "Samples %d sum %ld, min %ld, max %ld ---> %ld", sensor, sum[sensor], min[sensor], max[sensor], heights[sensor]);
    Log.verboseln("%s", str);
#endif

    if (heights[sensor] < 10 || heights[sensor] > 190)
      heights[sensor] = 0;
  }

  dataReady = heights[0] != 0 || heights[1] != 0;
}

bool ussmDataAvailable(long& h1, long& h2)
{
  if (!dataReady)
    return false;

  h1 = heights[0];
  h2 = heights[1];

  dataReady = false;
  return true;
}
//////////////////////////////////////////////////////////// 
#endif

#ifdef USE_LOG
//////////////////////////////////////////////////////////// 
// Log utilities
void printTimestamp(Print* _logOutput)
{
  // Division constants
  const unsigned long MSECS_PER_SEC       = 1000;
  const unsigned long SECS_PER_MIN        = 60;
  const unsigned long SECS_PER_HOUR       = 3600;
  const unsigned long SECS_PER_DAY        = 86400;

  // Total time
  const unsigned long msecs               =  millis();
  const unsigned long secs                =  msecs / MSECS_PER_SEC;

  // Time in components
  const unsigned long MilliSeconds        =  msecs % MSECS_PER_SEC;
  const unsigned long Seconds             =  secs  % SECS_PER_MIN ;
  const unsigned long Minutes             = (secs  / SECS_PER_MIN) % SECS_PER_MIN;
  const unsigned long Hours               = (secs  % SECS_PER_DAY) / SECS_PER_HOUR;

  // Time as string
  char timestamp[20];
  sprintf(timestamp, "%02d:%02d:%02d.%03d ", Hours, Minutes, Seconds, MilliSeconds);
  _logOutput->print(timestamp);
}

void printPrefix(Print* _logOutput, int logLevel) {
  printTimestamp(_logOutput);
}
//////////////////////////////////////////////////////////// 
#endif

///////////////////////// VALIDATOR ////////////////////////
bool isAOk(float a)
{
   return fabs(a) > +0.015;
}

float isHeightOk(float h)
{
   return h > 130;
}

float isAngleOk(float angle)
{
  return fabs(angle) >= 40 && fabs(angle) < 65;
}

void appIdle()
{
  ble.point(0,0);
  delay(100);
}

void appLevel()
{
#ifdef USE_IMU
  float aX, aY, aZ, gX, gY, gZ;
  int iaY;

  if (IMU.accelerationAvailable() && IMU.gyroscopeAvailable()) {
    // read the acceleration and gyroscope data
    IMU.readAcceleration(aX, aY, aZ);
    IMU.readGyroscope(gX, gY, gZ);

    char str[40];
    sprintf(str, "Accel X: %.3f, Y: %.3f, Z: %.3f", aX, aY, aZ);
    Log.verboseln("%s", str);
    sprintf(str, "Gyro X: %f, Y: %f, Z: %f", gX, gY, gZ);
    Log.verboseln("%s", str);

    display.showLevel(aY);
  }
#endif

  ble.point(0,0);
}

int calibMillis = 0;

void appCalib()
{
  long h1, h2;
  Log.traceln("appCalib");

  ussmRead();
  if (ussmDataAvailable(h1, h2))
  {
    Log.verboseln("H1: %d, H2: %d", h1, h2);    
#ifdef USE_DISPLAY
    display.showCalib(h1, h2);
    //display.showHeight(h1, h2);
#endif    
  }
  else
  {
    // no readings
    Log.traceln("No readings");    
#ifdef USE_DISPLAY
    display.showCalib(0, 0);
#endif    
  }
  
  ble.point(h1, h2);
}

void appRun()
{
  long h1 = 0;
  long h2 = 0;

  //Log.traceln("appRun %d", status);

  ussmRead();
  if (ussmDataAvailable(h1, h2))
  {
    if (status == STATUS_IDLE)
    {
      status = STATUS_ACQUIRING;

      ble.start();
      dataBuffer.clear();
      parabola.clear();
#ifdef USE_DISPLAY
      display.showAcquiring();
#endif
    }
    
    if (h1 != 0)
      dataBuffer.update(0, h1);
    if (h2 != 0)
      dataBuffer.update(1, h2);

#ifdef USE_DISPLAY
    Log.verboseln("H1: %d, H2: %d", h1, h2);    
    display.showHeight(h1, h2);
#endif
  }
  else
  {
    if (status == STATUS_ACQUIRING)
    {
      status = STATUS_IDLE;

      ble.stop();

      dataBuffer.done();
      for (int i=0; i<dataBuffer.numSamples(); i++)
      {
        Point p = dataBuffer.getSample(i);
        parabola.update(p.x, p.y);
      }
      
      Parabola p = parabola.fit();
      float angle = parabola.angle(p);
      long maxH = parabola.maxHeight();
#ifdef USE_DISPLAY      
      display.showResult(isAOk(p.a), isHeightOk(maxH), isAngleOk(angle));
      display.showData(p.a, maxH, angle);
#endif

      ble.result(p.a, p.b, p.c, maxH, angle);
    }
  }

  ble.point(h1, h2);
}

typedef void (*AppFnc)();
AppFnc appFunctions[4] = { appRun, appCalib, appLevel, appIdle };

#ifdef USE_BUTTONS  
void setupButtons()
{
  Log.info("Setting up buttons...");
  button1.begin();
  button2.begin();
  Log.infoln("DONE");
}
#endif

#ifdef USE_IMU  
void setupIMU() {
  // Initialize IMU
  Log.info("Setting up IMU...");
  if (!IMU.begin()) {
    // Failed to initialize IMU, blink the internal LED
    Log.errorln("Failed initializing IMU");
    while (1) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(100);
      digitalWrite(LED_BUILTIN, LOW);
      delay(100);
    }
  }
  Log.infoln("DONE");
}
#endif  

void setupBLE()
{
  Log.info("Setting up BLE...");
  ble.setup();
  Log.infoln("DONE");
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT); // initialize the built-in LED pin to indicate when a central is connected
  digitalWrite(LED_BUILTIN, HIGH);
  
#ifdef USE_BUTTONS
  setupButtons();
#endif

#ifdef USE_DISPLAY
  display.setup();
  display.showLogo();
#endif  

  delay(3000);
  
  Serial.begin(115200);

#ifdef USE_LOG
  Log.begin(LOG_LEVEL_VERBOSE, &Serial);
  Log.setPrefix(printPrefix);
  
  Log.infoln("System starting up...");
#endif

#ifdef USE_IMU
  setupIMU();
#endif

  setupBLE();

  randomSeed(analogRead(0));
}

void loop() 
{
  int currMillis = millis();
  int delta = currMillis - prevMillis;

  //Log.traceln("Loop %d", appStatus);
  
#ifdef USE_BUTTONS  
  button1.read();
  button2.read();

  if (button1.pressedFor(2000)) // 2000 ms = long press
  {
    Log.infoln("Button 1 - Long Press Detected");
    if (appStatus == APP_STATUS_RUN)
    {
      Log.infoln("Entering levelling mode");
      appStatus = APP_STATUS_LEVEL;
    }
  }
  else if (button1.wasPressed())
  {
    Log.infoln("Button 1 - Press Detected");
    if (appStatus == APP_STATUS_LEVEL)
    {
      Log.infoln("Exiting levelling mode");
      appStatus = APP_STATUS_RUN;
    }
  }

  if (button2.pressedFor(2000)) // 2000 ms = long press
  {
    Log.infoln("Button 2 - Long Press Detected");
    if (appStatus == APP_STATUS_RUN)
    {
      Log.infoln("Entering calibration mode");
      appStatus = APP_STATUS_CALIB;
    }
  }
  else if (button2.wasPressed())
  {
    Log.infoln("Button 2 - Press Detected");

    if (appStatus == APP_STATUS_CALIB)
    {
      Log.infoln("Exiting calibration mode");
      appStatus = APP_STATUS_RUN;
    }
  }
#endif
  
  appFunctions[appStatus]();

  if (delta > 100)
  {  
    prevMillis = currMillis;

    ledCounter ++;
    if (ledCounter == 10)
    {
      digitalWrite(LED_BUILTIN, LOW);
      ledCounter = 0;
    }
    else if (ledCounter == 5)
    {
      digitalWrite(LED_BUILTIN, HIGH);
    }

    prevMillis = currMillis;
  }
}
