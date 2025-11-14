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
  void start();
  void stop();
  void point(float h1, float h2);
  void result(double a, double b, double c, double h, double an);
  
private:
};

#endif
