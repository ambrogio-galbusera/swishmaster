#ifndef __SWISHMASTERBLE__
#define __SWISHMASTERBLE__

#include <Arduino.h>

class SwishMasterBle {
public:
  SwishMasterBle ()
  {}
  
  // Empty destructor
  ~SwishMasterBle() = default; 

  bool setup();
  // Send the "start of shot" message
  void start();
  // Send the "end of shot" message
  void stop();
  // Send sensors readings
  void point(float h1, float h2);
  // Send shot parameters
  void result(double a, double b, double c, double h, double an);
  
private:
};

#endif
