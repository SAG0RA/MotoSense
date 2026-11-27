#pragma once
#include <Arduino.h>

namespace Config {
    // IMU I2C (pines ya probados en MotoSense)
    constexpr uint8_t IMU_ADDRESS = 0x68;
    constexpr int IMU_SDA = 18;
    constexpr int IMU_SCL = 19;

    // GPS UART2; GPS TX -> ESP32 GPIO16. GPS RX desconectado.
    constexpr int GPS_RX = 16;
    constexpr uint32_t GPS_BAUD = 9600;
    constexpr uint32_t MAX_GPS_AGE_MS = 3000;

    // microSD: bus HSPI con pines remapeados (NO usar 18/19).
    constexpr int SD_SCK = 25;
    constexpr int SD_MISO = 26;
    constexpr int SD_MOSI = 27;
    constexpr int SD_CS = 33;
    constexpr uint32_t SD_SPI_HZ = 4000000;

    // Adquisicion inercial 50 Hz y registro local.
    constexpr uint32_t IMU_PERIOD_US = 20000;
    constexpr uint32_t STATUS_PERIOD_MS = 5000;
    constexpr uint32_t SD_SYNC_PERIOD_MS = 1000;
    constexpr size_t SD_BUFFER_BYTES = 4096;

    // Reposo obligatorio al arrancar: aprox. 3 segundos.
    constexpr uint16_t CALIBRATION_SAMPLES = 150;
    constexpr uint16_t CALIBRATION_PERIOD_MS = 20;

    // Acelerometro +/-4g (8192 LSB/g); gyro +/-500 dps (65.5 LSB/dps).
    constexpr float ACCEL_LSB_PER_G = 8192.0f;
    constexpr float GYRO_LSB_PER_DPS = 65.5f;
    constexpr float GRAVITY = 9.80665f;
}
