# Proyectos con micrófono INMP441 + ESP32

Colección de proyectos con el micrófono omnidireccional MEMS I2S **INMP441**.

## Conexión (igual para todos los proyectos)

| INMP441 | ESP32 | Nota |
|---------|-------|------|
| VDD | 3.3V | ⚠️ NUNCA 5V |
| GND | GND | |
| SCK | GPIO 32 | Reloj de bits |
| WS | GPIO 25 | Selector de palabra |
| SD | GPIO 33 | Datos |
| L/R | GND | Canal izquierdo |

> Nota técnica: aunque L/R va a GND (canal izquierdo), el driver I2S del
> ESP32 entrega los datos en la ranura del canal **derecho** — todos los
> sketches ya usan `I2S_CHANNEL_FMT_ONLY_RIGHT` por eso.

## Proyectos

### Medición y visualización

| Proyecto | Qué hace | Salida |
|----------|----------|--------|
| **Microfono** | Detecta la frecuencia fundamental (125–5000 Hz, ~93 lecturas/s) con algoritmo YIN | Serial Plotter |
| **PotenciaSonido** | Mide potencia en dB SPL y LED (GPIO 2) que brilla según el volumen | Serial Plotter + LED |
| **DerivadaSonido** | LED que reacciona a la *derivada* del nivel: destella con los golpes de la música, no con el volumen | Serial Plotter + LED |
| **PotenciaRapida** | Versión optimizada sin serial (~187 act/s) con **calibración automática**: los primeros 30 s pon una canción y ajusta solo su rango | LED |

### Interruptores por sonido

| Proyecto | Qué hace | Salida |
|----------|----------|--------|
| **DetectorAplausos** | Doble aplauso = encender/apagar (GPIO 2, sirve para relé) | LED/relé + Serial |
| **ControlSilbido** | Silbido agudo sostenido 0.7 s = conmutar salida. Inmune a voz y música | LED/relé + Serial |

### Vigilancia y transmisión

| Proyecto | Qué hace | Cómo usar |
|----------|----------|-----------|
| **RegistroEventos** | Bitácora de ruidos fuertes: hora, duración y pico de cada evento | Monitor Serie: `L` lista, `B` borra |
| **MonitorRuidoWiFi** | Dashboard web con gráfica de dB en tiempo real | Conectarse a red WiFi `Microfono-ESP32` (clave `12345678`) y abrir `http://192.168.4.1` |
| **MicrofonoWiFi** | Streaming de audio en vivo por UDP (monitor de bebé) | Conectarse a la red y correr el `receptor.py` incluido en el comentario del sketch |

### Con componentes externos (listos para cuando lleguen las piezas)

| Proyecto | Componente extra | Conexión del componente |
|----------|-----------------|------------------------|
| **EspectroLED** | Tira WS2812B (16 LEDs) | DIN→GPIO 13, VCC→5V, GND→GND |
| **VuMetroOLED** | Pantalla OLED SSD1306 128x64 (I2C) | SDA→GPIO 21, SCL→GPIO 22, VCC→3.3V |
| **AfinadorOLED** | Pantalla OLED SSD1306 128x64 (I2C) | SDA→GPIO 21, SCL→GPIO 22, VCC→3.3V |
| **GrabadoraSD** | Módulo microSD (SPI), tarjeta FAT32 | CS→5, SCK→18, MOSI→23, MISO→19 |

- **EspectroLED**: cada LED es una banda de frecuencia (graves rojos → agudos azules) con ganancia automática. FFT de 1024 puntos.
- **VuMetroOLED**: 16 barras de espectro con marcadores de pico + dB + frecuencia dominante.
- **AfinadorOLED**: nota en grande, frecuencia y aguja de afinación (YIN, 60-1000 Hz).
- **GrabadoraSD**: graba WAV 16 kHz activado por sonido (VOX); archivos REC_001.WAV numerados solos; LED encendido mientras graba.

Librerías (ya instaladas): Adafruit NeoPixel, Adafruit SSD1306, Adafruit GFX, arduinoFFT.

### Asistente de voz

| Proyecto | Qué hace | Requiere |
|----------|----------|----------|
| **JarvisVoz** | Di "jarvis" + "encender"/"apagar" para controlar una luz (GPIO 26 para relé). Offline, sin internet | Entrenar el modelo en Edge Impulse (pasos detallados en el propio sketch) |

Flujo: grabar muestras de voz (clases `jarvis`, `encender`, `apagar`, `ruido`) →
entrenar → exportar como librería Arduino (.zip) → instalarla en el IDE →
ajustar el `#include` del sketch → subir. No compila hasta instalar la librería
exportada de tu proyecto.

## Detalles técnicos comunes

- Frecuencia de muestreo: 48 kHz (16 kHz en MicrofonoWiFi para ahorrar ancho de banda)
- El INMP441 entrega 24 bits útiles en la parte alta de la palabra de 32 bits (`muestra >> 14` deja 18 bits)
- Calibración dB SPL: sensibilidad nominal -26 dBFS @ 94 dB SPL (`DB_OFFSET = 120`)
- Acumuladores en `float` (nunca `double`): la FPU del ESP32 solo acelera precisión simple
- Piso de ruido medido en silencio: ~42-49 dB (ruido propio del mic + ambiente)

## Subir un sketch

```
arduino-cli compile --fqbn esp32:esp32:esp32 <carpeta>
arduino-cli upload --fqbn esp32:esp32:esp32 -p COM8 <carpeta>
```

O desde el IDE: abrir el `.ino`, placa "ESP32 Dev Module", puerto COM8.
Si falla la conexión al subir: mantener presionado el botón BOOT de la placa.
