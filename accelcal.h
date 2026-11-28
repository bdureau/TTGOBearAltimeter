/***********************************************************

   Description:
   Accelerometer calibration of the TTGOBearAltimeter (command j), adapted from the
   calibration of RocketFlightLogger 2.5 (accelero.cpp) for a single 3-axis sensor:
   ADXL345 (Adafruit_ADXL345_Unified accel345 of the main sketch, +/-16g,
   full resolution, values in m/s2).

   - command j: the board is put on its 6 faces, in any order (the face is detected
     on the axis that sees 1g). On each face the board must not move during 0.5s,
     then the sensor is averaged during 1s. A short beep for each face, a long beep at the end,
     5 short beeps if it failed.
   - offset = (up + down) / 2, gain = (up - down) / 2g, for each axis
   - the result is checked (gain 0.85..1.15, offset < 1.5 m/s2, each corrected face
     must give 1g +/- 3%), then saved in the ESP32 Preferences (namespace "accelcal")
   - any character received during the calibration stops it
   - the messages are the same as RocketFlightLogger, the BearConsole Android
     application reads them to show the progress:
       "Accelerometer calibration", "Put the board on its 6 faces in any order...",
       "X up OK (1/6)", "Calibration saved", "Calibration failed...",
       "Calibration stopped"
   - accelReadCorrected() gives the corrected acceleration:
     corrected = (measure - offset) / gain. It is used for the display, the
     telemetry and the flight logger, so the units sent are unchanged
     (m/s2, the telemetry and the logger send 1000 x m/s2).
 **********************************************************/
#ifndef _ACCELCAL_H
#define _ACCELCAL_H

#include <Arduino.h>

// calibration: corrected = (measure - offset) / gain, measure and offset in m/s2
struct AccelCalStruct {
  uint32_t magic;          // ACCEL_CAL_MAGIC when the calibration is valid
  float off[3];
  float gain[3];
};

extern AccelCalStruct accelCal;
extern bool accelCalibrated;   // a calibration has been loaded from the Preferences

// read the saved calibration, call it once in setup() after the sensor init
void accelCalLoad();
// corrected acceleration in m/s2, return false if no new sample could be read
bool accelReadCorrected(float &x, float &y, float &z);
// 6 faces calibration (command j), blocking, return true if a new calibration has been saved
bool accelCalibrate();
// print the calibration values on the console
void accelPrintCalibration();

#endif // _ACCELCAL_H
