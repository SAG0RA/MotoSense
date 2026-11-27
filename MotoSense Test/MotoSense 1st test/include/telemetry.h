#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <Arduino.h>

struct TelemetrySample {

    uint32_t timestamp_ms;

    // MPU6050
    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

    // GPS
    double latitude;
    double longitude;
    float speed_kmh;

    bool gps_valid;
};

TelemetrySample generateMockSample(uint32_t timestamp);

void printCSVHeader();

void printSampleCSV(const TelemetrySample &sample);

#endif