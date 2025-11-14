#include <ArduinoLog.h>
#include "swishmaster_databuffer.hpp"


const int NUM_POINTS = 4;
const Point AREA_POINTS[NUM_POINTS] = {
  {0, 0},
  {70, 140},
  {70, 180},
  {0, 190}
};

#define _DEG_TO_RAD 0.017453292519943295  // π / 180
const float ANGLES[NUM_SENSORS] = {
  +25 * _DEG_TO_RAD,
  -25 * _DEG_TO_RAD
};

const float X_OFFSET_CM[NUM_SENSORS] = {
  +2.5,
  -2.5
};

SwishMasterDataBuffer::SwishMasterDataBuffer()
{  
}

bool SwishMasterDataBuffer::setup()
{
  Log.traceln("SwishMasterDataBuffer::setup");
  
  clear();
  return true;
}

void SwishMasterDataBuffer::clear()
{
  Log.traceln("SwishMasterDataBuffer::clear");

  for (int i=0; i<NUM_SENSORS; i++)
  {
    buffers[i].n = 0;
  }

  corrected.n = 0;
}

void SwishMasterDataBuffer::update(int sensor, long _y)
{
  int n = buffers[sensor].n;
  Log.traceln("SwishMasterDataBuffer::update sensor %d, y %d, n %d", sensor, _y, n);

  if (n >= MAX_SAMPLES)
    return;
  
  buffers[sensor].points[n].x = n;
  buffers[sensor].points[n].y = _y;
  buffers[sensor].n ++;
}

void SwishMasterDataBuffer::done()
{
  Log.traceln("SwishMasterDataBuffer::done");

  for (int i=0; i<NUM_SENSORS; i++)
  {
    Log.verboseln("Sensor %d", i);
    printBuffer(&buffers[i]);

    applyCorrections(i, &buffers[i]);      
  }

  sortCoords(&corrected);

  Log.verboseln("Corrected sorted");
  printBuffer(&corrected);
}

int SwishMasterDataBuffer::numSamples()
{
  return corrected.n;
}

Point SwishMasterDataBuffer::getSample(int index)
{
  return corrected.points[index];
}

void SwishMasterDataBuffer::applyCorrections(int sensor, DataBuffer* buffer)
{
  Log.traceln("SwishMasterDataBuffer::applyCorrections sensor %d", sensor);

  char str[40];
  
  // compute average height
  float y = averageHeight(buffer);
  sprintf(str, "averageHeight %f", y);
  Log.verboseln("%s", str);
  
  // compute the width of the covered area at the given height
  float w = computeWidth(y);
  sprintf(str, "computeWidth %f", w);
  Log.verboseln("%s", str);
  
  // compute horizontal distance between samples
  float step = w / buffer->n;
  sprintf(str, "step %f, n %d", step, buffer->n);
  Log.verboseln("%s", str);
  
  // apply Pitagora theorem to Y values
  int base = corrected.n;
  for (int i=0; i<buffer->n; i++)
  {
    corrected.points[base+i].x = (step > 0)? step * i : i;
    corrected.points[base+i].y = sqrt((corrected.points[base+i].x * corrected.points[base+i].x) + (buffer->points[i].y * buffer->points[i].y));
  }

  corrected.n += buffer->n;

  Log.verboseln("Corrected data (step 1)");
  printBuffer(&corrected);
  
  // rotate axis
  for (int i=0; i<buffer->n; i++)
  {
    float x = corrected.points[base+i].x;
    float y = corrected.points[base+i].y;
    
    corrected.points[base+i].x = x * cos(ANGLES[sensor]) - y * sin(ANGLES[sensor]);
    corrected.points[base+i].y = x * sin(ANGLES[sensor]) + y * cos(ANGLES[sensor]);
  }

  Log.verboseln("Corrected data (step 2)");
  printBuffer(&corrected);
  
  // translate axis
  for (int i=0; i<buffer->n; i++)
  {
    corrected.points[base+i].x += X_OFFSET_CM[sensor];
  }

  Log.verboseln("Corrected data (step 3)");
  printBuffer(&corrected);
}

float SwishMasterDataBuffer::averageHeight(DataBuffer* buffer)
{
  float sum = 0;
  for (int i=0; i<buffer->n; i++)
  {
    sum += buffer->points[i].y;
  }

  return sum / buffer->n;
}

float SwishMasterDataBuffer::computeWidth(float y)
{
  char str[40];
    
  for (int i=0; i<NUM_POINTS-1;i++)
  {
    sprintf(str, "Point %d %f < %f < %f", i, AREA_POINTS[i].y, y, AREA_POINTS[i+1].y); 
    Log.verboseln("%s", str);
    if (AREA_POINTS[i].y <= y && y<= AREA_POINTS[i+1].y)
    {
      float fy = (float)y;
      float fw = (fy - AREA_POINTS[i].y) / (AREA_POINTS[i+1].y - AREA_POINTS[i].y) * (AREA_POINTS[i+1].x - AREA_POINTS[i].x) + AREA_POINTS[i].x;

      sprintf(str, "fw %f", fw); 
      Log.verboseln("%s", str);

      return fw;
    }
  }

  return 0;
}

void SwishMasterDataBuffer::printBuffer(DataBuffer* buffer)
{
  Log.verboseln("  num samples: %d", buffer->n);

  for (int i=0; i<buffer->n; i++)
  {
    char str[40];
    sprintf(str, "  {%f, %f}", buffer->points[i].x, buffer->points[i].y);
    Log.verboseln("%s", str);
  }

  Log.verboseln("");
}

void SwishMasterDataBuffer::sortCoords(DataBuffer* buffer)
{
  for (int i = 0; i < buffer->n - 1; i++)
  {
    for (int j = 0; j < buffer->n - i - 1; j++)
    {
      if (buffer->points[j].x > buffer->points[j + 1].x)
      {
        Point temp = buffer->points[j];
        buffer->points[j] = buffer->points[j + 1];
        buffer->points[j + 1] = temp;
      }
    }
  }
}
