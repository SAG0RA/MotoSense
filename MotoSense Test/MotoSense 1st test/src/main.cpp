#include <Arduino.h>
#include <Wire.h>
#include <TinyGPSPlus.h>

// =============================================
// MotoSense v0.8
// ESP32 + MPU6515 + GPS NEO-6M
// =============================================

// ---------- MPU6515 ----------

#define MPU_ADDR 0x68

#define SDA_PIN 18
#define SCL_PIN 19

// ---------- GPS ----------

#define GPS_RX 16
#define GPS_BAUD 9600

HardwareSerial gpsSerial(2);
TinyGPSPlus gps;

// ---------- Muestreo ----------

#define SAMPLE_INTERVAL_US 20000UL  // 50 Hz

uint32_t nextSampleTime = 0;
uint32_t lastStatusTime = 0;

uint32_t imuSamples = 0;
uint32_t imuErrors = 0;

bool imuReady = false;

// =============================================
// Estructura IMU
// =============================================

struct IMUData
{
    int16_t ax;
    int16_t ay;
    int16_t az;

    int16_t temperature;

    int16_t gx;
    int16_t gy;
    int16_t gz;
};

// =============================================
// Escritura de registros
// =============================================

bool writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(MPU_ADDR);

    Wire.write(reg);
    Wire.write(value);

    return Wire.endTransmission() == 0;
}

// =============================================
// Lectura de un registro
// =============================================

bool readRegister(uint8_t reg, uint8_t &value)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
        return false;

    if (Wire.requestFrom((uint8_t)MPU_ADDR,
                         (uint8_t)1) != 1)
        return false;

    value = Wire.read();

    return true;
}

// =============================================
// Convertir dos bytes a int16
// =============================================

int16_t read16()
{
    uint16_t high = Wire.read();
    uint16_t low = Wire.read();

    return (int16_t)((high << 8) | low);
}

// =============================================
// Leer MPU6515
// =============================================

bool readIMU(IMUData &data)
{
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);

    if (Wire.endTransmission(false) != 0)
        return false;

    if (Wire.requestFrom((uint8_t)MPU_ADDR,
                         (uint8_t)14) != 14)
        return false;

    data.ax = read16();
    data.ay = read16();
    data.az = read16();

    data.temperature = read16();

    data.gx = read16();
    data.gy = read16();
    data.gz = read16();

    return true;
}

// =============================================
// Inicializar IMU
// =============================================

bool initializeIMU()
{
    Serial.println("# Inicializando MPU...");

    uint8_t whoAmI = 0;

    if (!readRegister(0x75, whoAmI))
    {
        Serial.println("# ERROR: No se pudo leer WHO_AM_I.");
        return false;
    }

    Serial.printf(
        "# WHO_AM_I: 0x%02X\n",
        whoAmI
    );

    // MPU6050 o MPU6515
    if (whoAmI != 0x68 && whoAmI != 0x74)
    {
        Serial.println("# ERROR: IMU no reconocida.");
        return false;
    }

    // Despertar sensor
    if (!writeRegister(0x6B, 0x01))
        return false;

    delay(100);

    // Acelerometro +/- 2g
    if (!writeRegister(0x1C, 0x00))
        return false;

    // Giroscopio +/- 250 grados/s
    if (!writeRegister(0x1B, 0x00))
        return false;

    // Filtro digital
    if (!writeRegister(0x1A, 0x04))
        return false;

    // Divisor de frecuencia
    if (!writeRegister(0x19, 19))
        return false;

    Serial.println("# IMU inicializada correctamente.");

    return true;
}

// =============================================
// Procesar GPS
// =============================================

void updateGPS()
{
    while (gpsSerial.available() > 0)
    {
        char c = (char)gpsSerial.read();

        gps.encode(c);
    }
}

// =============================================
// Imprimir estado del GPS
// =============================================

void printGPSStatus()
{
    Serial.println();
    Serial.println("# ===== GPS STATUS =====");

    Serial.printf(
        "# Caracteres recibidos: %lu\n",
        (unsigned long)gps.charsProcessed()
    );

    Serial.printf(
        "# Sentencias validas: %lu\n",
        (unsigned long)gps.passedChecksum()
    );

    Serial.printf(
        "# Errores checksum: %lu\n",
        (unsigned long)gps.failedChecksum()
    );

    bool gpsFix =
        gps.location.isValid() &&
        gps.location.age() < 5000;

    Serial.printf(
        "# Fix GPS: %s\n",
        gpsFix ? "VALIDO" : "NO DISPONIBLE"
    );

    if (gps.satellites.isValid())
    {
        Serial.printf(
            "# Satelites: %lu\n",
            (unsigned long)gps.satellites.value()
        );
    }
    else
    {
        Serial.println("# Satelites: desconocido");
    }

    if (gpsFix)
    {
        Serial.printf(
            "# Latitud: %.6f\n",
            gps.location.lat()
        );

        Serial.printf(
            "# Longitud: %.6f\n",
            gps.location.lng()
        );
    }

    Serial.println("# ======================");

    Serial.printf(
        "# IMU muestras: %lu | errores: %lu\n",
        (unsigned long)imuSamples,
        (unsigned long)imuErrors
    );
}

// =============================================
// Imprimir muestra combinada
// =============================================

void printTelemetry(
    uint32_t timestamp,
    const IMUData &data
)
{
    // Aceleracion m/s2
    float ax = (data.ax / 16384.0f) * 9.80665f;
    float ay = (data.ay / 16384.0f) * 9.80665f;
    float az = (data.az / 16384.0f) * 9.80665f;

    // Giroscopio grados/s
    float gx = data.gx / 131.0f;
    float gy = data.gy / 131.0f;
    float gz = data.gz / 131.0f;

    // Datos IMU
    Serial.printf(
        "%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,",
        (unsigned long)timestamp,
        ax, ay, az,
        gx, gy, gz
    );

    // Posicion GPS reciente
    bool gpsFix =
        gps.location.isValid() &&
        gps.location.age() < 5000;

    if (gpsFix)
    {
        Serial.printf(
            "%.6f,%.6f,",
            gps.location.lat(),
            gps.location.lng()
        );
    }
    else
    {
        // Dos columnas vacias
        Serial.print(",,");
    }

    // Velocidad GPS reciente
    if (gps.speed.isValid() &&
        gps.speed.age() < 5000 &&
        gpsFix)
    {
        Serial.print(gps.speed.kmph(), 2);
    }

    Serial.print(",");

    // Satelites
    if (gps.satellites.isValid())
    {
        Serial.print(gps.satellites.value());
    }

    Serial.print(",");

    // Estado del fix
    Serial.println(gpsFix ? 1 : 0);
}

// =============================================
// SETUP
// =============================================

void setup()
{
    Serial.begin(115200);
    delay(1500);

    Serial.println();
    Serial.println("# ===============================");
    Serial.println("#       MotoSense v0.8");
    Serial.println("#       IMU + GPS TEST");
    Serial.println("# ===============================");

    // Inicializar I2C
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);
    Wire.setTimeOut(50);

    imuReady = initializeIMU();

    if (!imuReady)
    {
        Serial.println(
            "# ADVERTENCIA: IMU no disponible."
        );
    }

    // Inicializar GPS
    gpsSerial.begin(
        GPS_BAUD,
        SERIAL_8N1,
        GPS_RX,
        -1
    );

    Serial.println("# GPS UART inicializado.");

    Serial.println("# Iniciando adquisición conjunta...");

    // Encabezado CSV
    Serial.println(
        "t_ms,ax_ms2,ay_ms2,az_ms2,"
        "gx_dps,gy_dps,gz_dps,"
        "latitude,longitude,speed_kmh,"
        "satellites,gps_valid"
    );

    nextSampleTime = micros();
    lastStatusTime = millis();
}

// =============================================
// LOOP
// =============================================

void loop()
{
    // GPS se procesa constantemente
    updateGPS();

    // Estado cada 5 segundos
    if (millis() - lastStatusTime >= 5000)
    {
        lastStatusTime = millis();

        printGPSStatus();
    }

    // Adquisicion IMU cada 20 ms
    uint32_t now = micros();

    if ((int32_t)(now - nextSampleTime) < 0)
        return;

    nextSampleTime += SAMPLE_INTERVAL_US;

    // Recuperar temporizacion
    if ((int32_t)(now - nextSampleTime) >= 0)
    {
        nextSampleTime = now + SAMPLE_INTERVAL_US;
    }

    if (!imuReady)
        return;

    IMUData data;

    if (!readIMU(data))
    {
        imuErrors++;

        if (imuErrors % 50 == 1)
        {
            Serial.println(
                "# ERROR: Fallo de lectura IMU."
            );
        }

        return;
    }

    imuSamples++;

    printTelemetry(millis(), data);
}