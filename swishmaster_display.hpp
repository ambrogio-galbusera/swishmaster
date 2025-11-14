#ifndef __SWISHMASTERDISPLAY__
#define __SWISHMASTERDISPLAY__

#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define BITMAP_ERROR      0
#define BITMAP_SUCCESS    1

class SwishMasterDisplay {
public:
  SwishMasterDisplay ();
  
  // Empty destructor
  ~SwishMasterDisplay() = default; 

  bool setup();
  Adafruit_SSD1306& display() { return _display; }
  void drawBitmap(int x, int y, int bitmap);
  void clear();
  void update();
  void showHeight(long h1, long h2);
  void showAcquiring();
  void showData(float a, float h, float angle);
  void showResult(bool aOk, bool hOk, bool angleOk);
  void showLevel(float angle);
  void showCalib(long h1, long h2);
  void showLogo();
  
private:
  Adafruit_SSD1306 _display;
};

#endif
