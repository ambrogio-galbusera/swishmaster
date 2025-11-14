#include <ArduinoBLE.h>
#include <ArduinoLog.h>
#include "swishmaster_parabola.hpp"


SwishMasterParabola::SwishMasterParabola()
{  
}

bool SwishMasterParabola::setup()
{
  Log.traceln("SwishMasterParabola::setup");

  clear();
  return true;
}

void SwishMasterParabola::clear()
{
  Log.traceln("SwishMasterParabola::clear");
  n = 0;
}

void SwishMasterParabola::update(float _x, float _y)
{
  char str[60];
  sprintf(str, "SwishMasterParabola::update %d: %f, %f", n, _x, _y); 
  Log.traceln("%s", str);

  x[n] = _x;
  y[n] = _y;
  n ++;

  if (_y > maxY)
    maxY = _y;
}

float SwishMasterParabola::angle(Parabola p)
{
  Log.traceln("SwishMasterParabola::angle");

  float x0 = x[n-1];
  
  // slope = derivative at x0
  float m = 2.0f * p.a * x0 + p.b;

  // angle in radians
  float theta = atan(m);

  // convert to degrees
  float degrees = theta * 180.0 / PI;

  char str[40];
  sprintf(str, "Angle: %f", degrees);
  Log.infoln("%s", str);

  return degrees;
}

float SwishMasterParabola::maxHeight()
{
  char str[40];
  sprintf(str, "Max height: %f", maxY);
  Log.infoln("%s", str);

  return maxY;
}

Parabola SwishMasterParabola::fit()
{
  // Summations
  double Sx=0, Sx2=0, Sx3=0, Sx4=0;
  double Sy=0, Sxy=0, Sx2y=0;

  for (int i=0; i<n; i++) {
    double xi = x[i];
    double yi = y[i];
    double xi2 = xi*xi;

    Sx   += xi;
    Sx2  += xi2;
    Sx3  += xi2*xi;
    Sx4  += xi2*xi2;
    Sy   += yi;
    Sxy  += xi*yi;
    Sx2y += xi2*yi;
  }

  // Build matrices for solving
  double denom = (Sx4*(Sx2*n - Sx*Sx) 
                - Sx3*(Sx3*n - Sx*Sx2) 
                + Sx2*(Sx3*Sx - Sx2*Sx2));

  double a = ( (Sx2y*(Sx2*n - Sx*Sx)) 
             - (Sxy*(Sx3*n - Sx*Sx2)) 
             + (Sy*(Sx3*Sx - Sx2*Sx2)) ) / denom;

  double b = ( (Sx4*(Sxy*n - Sy*Sx)) 
             - (Sx3*(Sx2y*n - Sy*Sx2)) 
             + (Sx2*(Sx2y*Sx - Sxy*Sx2)) ) / denom;

  double c = ( (Sx4*(Sx2*Sy - Sx*Sxy)) 
             - (Sx3*(Sx3*Sy - Sx2*Sxy)) 
             + (Sx2*(Sx3*Sx2y - Sx2*Sx2y)) ) / denom;

  Parabola p = { (float)a, (float)b, (float)c };

  char str[60];
  sprintf(str, "Parabola parameters a: %f, b: %f, c: %f", a, b, c);
  Log.infoln("%s", str);

  return p;  
}
