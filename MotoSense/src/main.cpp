#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <FS.h>
#include <SD.h>
#include <TinyGPSPlus.h>
#include <cstring>
#include <cstdio>
#include "MotoSenseConfig.h"

// =============================================================
// MotoSense v1.0 | ESP32 WROOM-32 | MPU6515/MPU6050 + NEO-6M + SD
// C++ / Arduino Framework / PlatformIO
// =============================================================

HardwareSerial gpsPort(2);
TinyGPSPlus gps;
SPIClass sdSpi(HSPI);
File session;

struct RawIMU {
    int16_t ax, ay, az;
    int16_t temperature;
    int16_t gx, gy, gz;
};

struct Statistics {
    uint32_t imuSamples = 0;
    uint32_t imuErrors = 0;
    uint32_t missedSlots = 0;
    uint32_t recordsQueued = 0;
    uint32_t sdErrors = 0;
} stats;

bool imuReady = false;
bool sdReady = false;
bool loggingEnabled = false;
uint8_t imuChipId = 0;
float gyroOffsetX = 0.0f, gyroOffsetY = 0.0f, gyroOffsetZ = 0.0f;
uint32_t nextImuUs = 0;
uint32_t lastStatusMs = 0;
uint32_t lastSyncMs = 0;
char sdBuffer[Config::SD_BUFFER_BYTES];
size_t sdUsed = 0;
char sessionName[24] = "";
RawIMU lastImu = {};
bool lastImuValid = false;

static bool imuWrite(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(Config::IMU_ADDRESS);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

static bool imuReadReg(uint8_t reg, uint8_t &value) {
    Wire.beginTransmission(Config::IMU_ADDRESS);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(Config::IMU_ADDRESS, (uint8_t)1) != 1) return false;
    value = (uint8_t)Wire.read();
    return true;
}

static int16_t readSigned16() {
    const uint16_t high = (uint8_t)Wire.read();
    const uint16_t low = (uint8_t)Wire.read();
    return (int16_t)((high << 8) | low);
}

static bool readIMU(RawIMU &s) {
    Wire.beginTransmission(Config::IMU_ADDRESS);
    Wire.write(0x3B);             // ACCEL_XOUT_H; bloque de 14 bytes
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(Config::IMU_ADDRESS, (uint8_t)14) != 14) return false;
    s.ax = readSigned16();
    s.ay = readSigned16();
    s.az = readSigned16();
    s.temperature = readSigned16();
    s.gx = readSigned16();
    s.gy = readSigned16();
    s.gz = readSigned16();
    return true;
}

static bool startIMU() {
    if (!imuReadReg(0x75, imuChipId)) return false;  // WHO_AM_I
    Serial.printf("[IMU] WHO_AM_I = 0x%02X\n", imuChipId);
    if (imuChipId != 0x74 && imuChipId != 0x68) return false;

    // Clock PLL, +/-4g, +/-500 dps, DLPF (aprox 20 Hz)
    if (!imuWrite(0x6B, 0x01)) return false;
    delay(100);
    if (!imuWrite(0x1C, 0x08)) return false;
    if (!imuWrite(0x1B, 0x08)) return false;
    if (!imuWrite(0x1A, 0x04)) return false;
    if (imuChipId == 0x74 && !imuWrite(0x1D, 0x04)) return false;
    // Con DLPF activo, 1000 / (1 + 19) = 50 Hz
    if (!imuWrite(0x19, 19)) return false;
    return true;
}

static void pollGPS() {
    while (gpsPort.available() > 0) {
        gps.encode((char)gpsPort.read());
    }
}

static bool calibrateGyroscope() {
    Serial.println("[IMU] Calibrando giroscopio: NO MOVER el sensor (~3 s)...");
    double sx = 0, sy = 0, sz = 0;
    uint16_t valid = 0;
    for (uint16_t i = 0; i < Config::CALIBRATION_SAMPLES; ++i) {
        RawIMU sample;
        if (readIMU(sample)) {
            sx += sample.gx;
            sy += sample.gy;
            sz += sample.gz;
            ++valid;
        }
        pollGPS();
        delay(Config::CALIBRATION_PERIOD_MS);
    }
    if (valid < Config::CALIBRATION_SAMPLES * 9 / 10) {
        Serial.printf("[IMU] Calibracion fallida: %u/%u lecturas.\n",
                      valid, Config::CALIBRATION_SAMPLES);
        return false;
    }
    gyroOffsetX = (float)(sx / valid / Config::GYRO_LSB_PER_DPS);
    gyroOffsetY = (float)(sy / valid / Config::GYRO_LSB_PER_DPS);
    gyroOffsetZ = (float)(sz / valid / Config::GYRO_LSB_PER_DPS);
    Serial.printf("[IMU] Offsets dps: X=%.3f Y=%.3f Z=%.3f\n",
                  gyroOffsetX, gyroOffsetY, gyroOffsetZ);
    return true;
}

static bool gpsFixRecent() {
    return gps.location.isValid() && gps.location.age() <= Config::MAX_GPS_AGE_MS;
}

static bool flushSD(bool syncToCard) {
    if (!sdReady || !session) return false;
    if (sdUsed > 0) {
        const size_t count = session.write((const uint8_t *)sdBuffer, sdUsed);
        if (count != sdUsed) {
            ++stats.sdErrors;
            Serial.println("[SD] ERROR: Escritura incompleta. Grabacion detenida.");
            sdUsed = 0;
            loggingEnabled = false;
            sdReady = false;
            session.close();
            return false;
        }
        sdUsed = 0;
    }
    if (syncToCard) {
        session.flush();
        lastSyncMs = millis();
    }
    return true;
}

static bool appendSD(const char *line, size_t length) {
    if (!loggingEnabled || !sdReady || length >= sizeof(sdBuffer)) return false;
    if (sdUsed + length > sizeof(sdBuffer)) {
        if (!flushSD(false)) return false;
    }
    memcpy(sdBuffer + sdUsed, line, length);
    sdUsed += length;
    ++stats.recordsQueued;
    return true;
}

static bool beginNewSession() {
    if (!sdReady) {
        pinMode(Config::SD_CS, OUTPUT);
        digitalWrite(Config::SD_CS, HIGH);
        sdSpi.begin(Config::SD_SCK, Config::SD_MISO,
                    Config::SD_MOSI, Config::SD_CS);
        if (!SD.begin(Config::SD_CS, sdSpi, Config::SD_SPI_HZ)) {
            Serial.println("[SD] ERROR: tarjeta no detectada o lector sin acceso.");
            return false;
        }
        sdReady = true;
        const uint64_t mb = SD.cardSize() / (1024ULL * 1024ULL);
        Serial.printf("[SD] Tarjeta detectada: %llu MiB\n", (unsigned long long)mb);
    }

    // Nombre nuevo para evitar sobrescribir sesiones anteriores.
    bool availableName = false;
    for (unsigned i = 1; i <= 9999; ++i) {
        snprintf(sessionName, sizeof(sessionName), "/MS%04u.CSV", i);
        if (!SD.exists(sessionName)) {
            availableName = true;
            break;
        }
    }
    if (!availableName) {
        Serial.println("[SD] ERROR: no hay nombres de sesion disponibles.");
        return false;
    }

    session = SD.open(sessionName, FILE_WRITE);
    if (!session) {
        Serial.println("[SD] ERROR: no se pudo crear el archivo.");
        return false;
    }
    const char *header =
        "t_ms,ax_ms2,ay_ms2,az_ms2,gx_dps,gy_dps,gz_dps,"
        "latitude,longitude,speed_kmh,altitude_m,satellites,"
        "gps_valid,gps_age_ms,utc_date,utc_time\n";
    if (session.print(header) != strlen(header)) {
        Serial.println("[SD] ERROR escribiendo cabecera CSV.");
        session.close();
        return false;
    }
    session.flush();
    sdUsed = 0;
    loggingEnabled = true;
    lastSyncMs = millis();
    Serial.printf("[SD] Grabando sesion en %s\n", sessionName);
    return true;
}

static void stopSession() {
    if (!loggingEnabled) return;
    const bool ok = flushSD(true);
    if (session) session.close();
    loggingEnabled = false;
    Serial.printf("[SD] Sesion cerrada (%s): %s\n", sessionName,
                  ok ? "OK" : "con errores");
}

static void onSerialCommand() {
    while (Serial.available() > 0) {
        const char cmd = (char)Serial.read();
        if (cmd == 's' || cmd == 'S') {
            stopSession();
        } else if ((cmd == 'n' || cmd == 'N') && !loggingEnabled) {
            beginNewSession();
        }
    }
}

static void makeDataRow(uint32_t tMs, const RawIMU &imu,
                        char *out, size_t capacity) {
    const float ax = (imu.ax / Config::ACCEL_LSB_PER_G) * Config::GRAVITY;
    const float ay = (imu.ay / Config::ACCEL_LSB_PER_G) * Config::GRAVITY;
    const float az = (imu.az / Config::ACCEL_LSB_PER_G) * Config::GRAVITY;
    const float gx = (imu.gx / Config::GYRO_LSB_PER_DPS) - gyroOffsetX;
    const float gy = (imu.gy / Config::GYRO_LSB_PER_DPS) - gyroOffsetY;
    const float gz = (imu.gz / Config::GYRO_LSB_PER_DPS) - gyroOffsetZ;

    // Campos vacios se interpretan como NaN al importar el CSV en pandas.
    char lat[24] = "", lon[24] = "", speed[20] = "", altitude[20] = "";
    char satellites[12] = "", age[12] = "", date[16] = "", utc[20] = "";
    const bool fix = gpsFixRecent();
    if (fix) {
        snprintf(lat, sizeof(lat), "%.6f", gps.location.lat());
        snprintf(lon, sizeof(lon), "%.6f", gps.location.lng());
        snprintf(age, sizeof(age), "%lu", (unsigned long)gps.location.age());
        if (gps.speed.isValid() && gps.speed.age() <= Config::MAX_GPS_AGE_MS)
            snprintf(speed, sizeof(speed), "%.2f", gps.speed.kmph());
        if (gps.altitude.isValid() && gps.altitude.age() <= Config::MAX_GPS_AGE_MS)
            snprintf(altitude, sizeof(altitude), "%.2f", gps.altitude.meters());
    }
    if (gps.satellites.isValid() && gps.satellites.age() <= Config::MAX_GPS_AGE_MS)
        snprintf(satellites, sizeof(satellites), "%lu", (unsigned long)gps.satellites.value());
    if (gps.date.isValid() && gps.date.age() <= Config::MAX_GPS_AGE_MS)
        snprintf(date, sizeof(date), "%04u-%02u-%02u",
                 gps.date.year(), gps.date.month(), gps.date.day());
    if (gps.time.isValid() && gps.time.age() <= Config::MAX_GPS_AGE_MS)
        snprintf(utc, sizeof(utc), "%02u:%02u:%02u.%02u",
                 gps.time.hour(), gps.time.minute(), gps.time.second(),
                 gps.time.centisecond());

    snprintf(out, capacity,
             "%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
             "%s,%s,%s,%s,%s,%u,%s,%s,%s\n",
             (unsigned long)tMs, ax, ay, az, gx, gy, gz,
             lat, lon, speed, altitude, satellites,
             fix ? 1U : 0U, age, date, utc);
}

static void printStatus() {
    Serial.printf("[STATUS] IMU=%lu ok / %lu errores / %lu saltos | GPS=%lu bytes / "
                  "%lu NMEA ok / %lu checksum malos | Fix=%s",
                  (unsigned long)stats.imuSamples,
                  (unsigned long)stats.imuErrors,
                  (unsigned long)stats.missedSlots,
                  (unsigned long)gps.charsProcessed(),
                  (unsigned long)gps.passedChecksum(),
                  (unsigned long)gps.failedChecksum(),
                  gpsFixRecent() ? "SI" : "NO");
    if (gpsFixRecent()) {
        Serial.printf(" (%.6f, %.6f)", gps.location.lat(), gps.location.lng());
    }
    if (lastImuValid) {
        const float az = (lastImu.az / Config::ACCEL_LSB_PER_G) * Config::GRAVITY;
        const float gz = (lastImu.gz / Config::GYRO_LSB_PER_DPS) - gyroOffsetZ;
        Serial.printf(" | IMU Az=%.2f m/s2 Gz=%.2f dps", az, gz);
    }
    Serial.printf(" | SD=%s | CSV=%lu filas generadas | SD errores=%lu\n",
                  loggingEnabled ? sessionName : "NO GRABANDO",
                  (unsigned long)stats.recordsQueued,
                  (unsigned long)stats.sdErrors);
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n========== MOTOSENSE v1.0 ==========");
    Serial.println("GPS TX->GPIO16 | IMU SDA18 SCL19 | SD CLK25 DO26 DI27 CS33");
    Serial.println("Comandos por monitor serial: 's' cerrar CSV; 'n' nueva sesion.");

    gpsPort.setRxBufferSize(2048);
    gpsPort.begin(Config::GPS_BAUD, SERIAL_8N1, Config::GPS_RX, -1);
    Serial.println("[GPS] UART2 inicializado a 9600 baudios.");

    Wire.begin(Config::IMU_SDA, Config::IMU_SCL);
    Wire.setClock(100000);
    Wire.setTimeOut(50);
    imuReady = startIMU();
    if (imuReady) {
        Serial.println("[IMU] Sensor inicializado (+/-4g, +/-500 dps, 50 Hz).");
        if (!calibrateGyroscope()) {
            Serial.println("[IMU] ATENCION: offsets no confiables; reinicie inmovil.");
        }
    } else {
        Serial.println("[IMU] ERROR de identificacion o configuracion. Revisar I2C.");
    }

    if (!beginNewSession()) {
        Serial.println("[SD] SIN REGISTRO: revisar tarjeta FAT32 y cableado.");
    }
    lastStatusMs = millis();
    nextImuUs = micros() + Config::IMU_PERIOD_US;
}

void loop() {
    pollGPS();
    onSerialCommand();
    const uint32_t nowMs = millis();

    if (sdReady && loggingEnabled && (uint32_t)(nowMs - lastSyncMs) >=
            Config::SD_SYNC_PERIOD_MS) {
        flushSD(true);
    }
    if ((uint32_t)(nowMs - lastStatusMs) >= Config::STATUS_PERIOD_MS) {
        lastStatusMs = nowMs;
        printStatus();
    }
    if (!imuReady) {
        delay(1);
        return;
    }

    const uint32_t nowUs = micros();
    if ((int32_t)(nowUs - nextImuUs) < 0) return;
    nextImuUs += Config::IMU_PERIOD_US;
    if ((int32_t)(nowUs - nextImuUs) >= 0) {
        const uint32_t skipped =
            (uint32_t)(nowUs - nextImuUs) / Config::IMU_PERIOD_US + 1;
        nextImuUs += skipped * Config::IMU_PERIOD_US;
        stats.missedSlots += skipped;
    }

    RawIMU raw;
    if (!readIMU(raw)) {
        ++stats.imuErrors;
        return;
    }
    ++stats.imuSamples;
    lastImu = raw;
    lastImuValid = true;

    if (loggingEnabled) {
        char row[280];
        makeDataRow(millis(), raw, row, sizeof(row));
        const size_t length = strnlen(row, sizeof(row));
        if (length == sizeof(row) || !appendSD(row, length)) {
            ++stats.sdErrors;
        }
    }
}
