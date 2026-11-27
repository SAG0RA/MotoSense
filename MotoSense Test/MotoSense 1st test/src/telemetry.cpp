#include "telemetry.h"
#include <math.h>

TelemetrySample generateMockSample(uint32_t timestamp)
{
    TelemetrySample sample;

    float t = timestamp / 1000.0f;

    sample.timestamp_ms = timestamp;

    // Simulación del acelerómetro
    sample.ax = 0.15f * sin(2.0f * PI * 0.5f * t);
    sample.ay = 0.10f * cos(2.0f * PI * 0.3f * t);
    sample.az = 1.0f + 0.03f * sin(2.0f * PI * 1.0f * t);

    // Simulación del giroscopio
    sample.gx = 10.0f * sin(t);
    sample.gy = 5.0f * cos(t);
    sample.gz = 20.0f * sin(t * 0.5f);

    // Simulación del GPS
    sample.latitude = 9.86444 + (0.00001 * t);
    sample.longitude = -83.91944 + (0.00001 * t);

    sample.speed_kmh =
        40.0f + 5.0f * sin(t * 0.2f);

    sample.gps_valid = true;

    return sample;
}


void printCSVHeader()
{
    Serial.println(
        "time_ms,"
        "ax_g,ay_g,az_g,"
        "gx_dps,gy_dps,gz_dps,"
        "latitude,longitude,"
        "speed_kmh,gps_valid"
    );
}


void printSampleCSV(const TelemetrySample &sample)
{
    Serial.print(sample.timestamp_ms);
    Serial.print(",");

    Serial.print(sample.ax, 4);
    Serial.print(",");
    Serial.print(sample.ay, 4);
    Serial.print(",");
    Serial.print(sample.az, 4);
    Serial.print(",");

    Serial.print(sample.gx, 2);
    Serial.print(",");
    Serial.print(sample.gy, 2);
    Serial.print(",");
    Serial.print(sample.gz, 2);
    Serial.print(",");

    Serial.print(sample.latitude, 6);
    Serial.print(",");
    Serial.print(sample.longitude, 6);
    Serial.print(",");

    Serial.print(sample.speed_kmh, 2);
    Serial.print(",");

    Serial.println(
        sample.gps_valid ? 1 : 0
    );
}