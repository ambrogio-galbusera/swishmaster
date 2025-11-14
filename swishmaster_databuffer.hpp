#ifndef __SWISHMASTERDATABUFFER__
#define __SWISHMASTERDATABUFFER__

#include <Arduino.h>

#define NUM_SENSORS   2
#define SENSOR_1      0 // sensor closer to the player
#define SENSOR_2      1 // sensor closer to the basket
#define MAX_SAMPLES   100

typedef struct {
  float x;
  float y;
} Point;

typedef struct {
  int n;
  Point points[MAX_SAMPLES];
} DataBuffer;

class SwishMasterDataBuffer {
public:
  SwishMasterDataBuffer ();
  
  // Empty destructor
  ~SwishMasterDataBuffer() = default; 

  bool setup();
  void clear();
  void update(int sensor, long _y);
  void done();
  int numSamples();
  Point getSample(int index);
  
private:
  void applyCorrections(int sensor, DataBuffer* buffer);
  float averageHeight(DataBuffer* buffer);
  float computeWidth(float y);
  void printBuffer(DataBuffer* buffer);
  void sortCoords(DataBuffer* buffer);

  DataBuffer buffers[NUM_SENSORS];
  DataBuffer corrected;
};

#endif
