# MotoSense — Firmware integrado v1.0 (ESP32-WROOM-32)

Firmware C++ para PlatformIO + Arduino: IMU identificada como MPU6515 (`WHO_AM_I = 0x74`), GNSS u-blox NEO-6M mediante UART2 y almacenamiento FAT32 en microSD mediante SPI remapeado. También acepta MPU6050 auténtico (`0x68`) en el conjunto básico de registros.

## Conexiones físicas

| Módulo | Señal | GPIO ESP32 |
| --- | --- | --- |
| IMU | SDA | 18 |
| IMU | SCL | 19 |
| IMU | VCC / GND | 3V3 / GND |
| NEO-6M | TX | 16 (RX2) |
| NEO-6M | RX | sin conectar |
| NEO-6M | VCC | Según regulador y especificaciones del breakout, no asumir 5V |
| NEO-6M | GND | GND |
| microSD | SCK/CLK | 25 |
| microSD | MISO/DO | 26 |
| microSD | MOSI/DI | 27 |
| microSD | CS/SS | 33 |
| microSD | VCC | Según el módulo: comprobar si acepta 3.3 V o 5 V, y niveles de lógica |
| microSD | GND | GND |

**La IMU y la SD NO comparten los pines SPI tradicionales 18 y 19; se usa HSPI remapeado.** La tarjeta debe estar insertada y, normalmente, formateada FAT32. Para microSD de gran capacidad, asegúrate de que el formato sea compatible con tu lector y la biblioteca `SD.h`.

## Compilación y grabación

Abrir esta carpeta como proyecto PlatformIO en VS Code. Desde su directorio raíz:

```bash
pio run
pio run -t upload
pio device monitor -p /dev/ttyUSB0 -b 115200
```

El código no necesita la biblioteca Adafruit; utiliza `Wire.h` y una sola dependencia externa, `TinyGPSPlus`.

## Comportamiento

- Al arrancar: identifica la IMU y configura acelerómetro ±4g, giroscopio ±500 °/s y el muestreo objetivo de 50 Hz.
- Calibra únicamente el **offset de giro** durante unos 3 segundos. **No muevas la placa** en ese periodo; se asume el sensor inmóvil.
- El GPS decodifica tramas NMEA continuamente a 9600 baudios. Las coordenadas solo se registran si el fix tiene ≤3 s; de lo contrario quedan vacías en el CSV.
- La SD crea archivos nuevos `/MS0001.CSV`, `/MS0002.CSV`... y evita sobreescribir sesiones antiguas. Se almacenan datos con buffer en RAM y sincronización a la tarjeta aprox. cada segundo.
- Comandos desde monitor serial: `s` para sincronizar y cerrar una sesión, `n` para iniciar otra sesión nueva. Es necesario enviar caracteres mediante el monitor (`Ctrl+T`, luego `Ctrl+H`, para ayuda de los comandos del monitor).
- El monitor no imprime cada muestra para evitar saturar el puerto. Cada 5 segundos muestra estado de IMU, GPS y microSD.
- Si el GPS no tiene fix, la IMU continúa registrándose con las columnas GNSS vacías.
- Si la SD no se detecta, el sistema seguirá procesando sensores y reportará `SD: SIN REGISTRO`; **los datos no se almacenan hasta corregir la SD e iniciar una sesión nueva**.

## Formato CSV

`t_ms,ax_ms2,ay_ms2,az_ms2,gx_dps,gy_dps,gz_dps,latitude,longitude,speed_kmh,altitude_m,satellites,gps_valid,gps_age_ms,utc_date,utc_time`

- `t_ms`: tiempo monotónico de ESP32 desde el arranque, no es UTC.
- La IMU se registra a frecuencia objetivo 50 Hz (un periodo cada 20 ms).
- El GNSS convencional de este módulo suele actualizar aproximadamente 1 Hz, por lo que sus datos se pueden repetir entre varias filas IMU. `gps_age_ms` indica la antigüedad de la posición.
- La fecha y la hora UTC provienen del GPS si son válidas y recientes; inicialmente pueden estar vacías.
- La IMU se usa sin compensación de gravedad ni calibración del acelerómetro. Los giros en °/s sí se ajustan mediante promedio de reposo inicial.

## Advertencias y límites

**Sin validación física realizada aquí:** el código se ha preparado para el mapa de pines indicado, pero debe compilarse y probarse con tu placa, módulo microSD y cableado real. El comportamiento temporal puede variar por bloqueos de escritura SD. Se incluye un contador de ranuras perdidas en el mensaje de estado.

**Seguridad eléctrica:** los GPIO del ESP32 son de 3.3 V. No conectar directamente los 12 V de la motocicleta; usar power bank USB de 5 V o un convertidor DC-DC automotriz con protección. Colocar el sistema en una caja aislada y asegurar la IMU rígidamente al soporte durante pruebas reales.

**Pérdida por apagado inesperado:** sincronizar cada segundo reduce el riesgo, pero no garantiza que un archivo sobreviva a un corte de alimentación durante una escritura. Para una versión final incorporar botón de parada/cierre y, si corresponde, reserva de energía.
