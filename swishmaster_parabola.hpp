#ifndef __SWISHMASTERPARABOLA__
#define __SWISHMASTERPARABOLA__

#include <Arduino.h>

#define SENSOR_1      0 // sensor closer to the player
#define SENSOR_2      1 // sensor closer to the basket
#define MAX_SAMPLES   100

struct Parabola {
  float a;
  float b;
  float c;
};

class SwishMasterParabola {
public:
  SwishMasterParabola ();
  
  // Empty destructor
  ~SwishMasterParabola() = default; 

  bool setup();
  void clear();
  void update(float x, float _y);
  Parabola fit();
  float angle(Parabola p);
  float maxHeight();
  
private:
  Parabola _fit();

  int n;
  float x[MAX_SAMPLES];
  float y[MAX_SAMPLES];
  float maxY;
};

#endif
