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
  // clear all samples in the buffer
  void clear();
  // store a sample for the given sensor (0 or 1)
  void update(int sensor, long _y);
  // no more samples, apply corrections
  void done();
  // return number of samples in the final buffer
  int numSamples();
  // return the sample at the given index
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
