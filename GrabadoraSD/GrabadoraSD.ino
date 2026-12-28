/*
 * ============================================================
 *  Grabadora WAV en microSD activada por sonido (VOX)
 *  ESP32 + Micrófono I2S INMP441 + módulo microSD (SPI)
 * ============================================================
 *
 *  Vigila el ambiente y cuando detecta sonido fuerte graba un
 *  archivo WAV en la tarjeta SD hasta que vuelve el silencio.
 *  Los archivos se numeran solos: REC_001.WAV, REC_002.WAV...
 *  Se escuchan en cualquier PC o celular.
 *
 *  El LED integrado (GPIO 2) se enciende mientras graba.
 *
 *  COMPONENTE EXTRA: módulo lector microSD por SPI
 *  (tarjeta formateada en FAT32)
 *
 *  Conexión del módulo SD:
 *    VCC  -> 5V (módulos con regulador) o 3.3V (sin regulador)
 *    GND  -> GND
 *    CS   -> GPIO 5
 *    SCK  -> GPIO 18
 *    MOSI -> GPIO 23
 *    MISO -> GPIO 19
 *
 *  Conexiones INMP441 -> ESP32:
 *    VDD->3.3V  GND->GND  SCK->GPIO32  WS->GPIO25
 *    SD->GPIO33  L/R->GND
 *
 *  Formato: WAV PCM 16 bits, mono, 16 kHz (~2 MB por minuto)
 */

#include <driver/i2s.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>

// ---------------- Pines ----------------
const int PIN_I2S_SCK = 32;
const int PIN_I2S_WS  = 25;
const int PIN_I2S_SD  = 33;
const int PIN_SD_CS   = 5;
const int PIN_LED     = 2;

// ---------------- Audio ----------------
const i2s_port_t I2S_PORT = I2S_NUM_0;
const int SAMPLE_RATE     = 16000;  // suficiente para voz/ambiente
const int BLOCK_SAMPLES   = 512;    // 32 ms por bloque

// ---------------- Calibración dB ----------------
const float FULL_SCALE = 131072.0f;
const float DB_OFFSET  = 120.0f;
const float DB_FLOOR   = 25.0f;

// ---------------- VOX (activación por sonido) ----------------
const float VOX_START_DB = 60.0f;   // nivel que dispara la grabación
const unsigned long VOX_SILENCE_MS = 2000;  // silencio que la detiene
const unsigned long REC_MAX_MS     = 60000; // duración máxima por archivo

// ---------------- Estado ----------------
int32_t rawSamples[BLOCK_SAMPLES];
int16_t pcmSamples[BLOCK_SAMPLES];
File wavFile;
bool isRecording = false;
unsigned long recStartMs = 0;
unsigned long lastLoudMs = 0;
uint32_t dataBytes = 0;
int fileNumber = 0;

// ============================================================
void setupI2S() {
  i2s_config_t config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_RX),
    .sample_rate = SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_32BIT,
    .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,
    .communication_format = I2S_COMM_FORMAT_STAND_I2S,
    .intr_alloc_flags = ESP_INTR_FLAG_LEVEL1,
    .dma_buf_count = 8,
    .dma_buf_len = 256,
    .use_apll = false,
    .tx_desc_auto_clear = false,
    .fixed_mclk = 0
  };
  i2s_pin_config_t pins = {
    .bck_io_num = PIN_I2S_SCK,
    .ws_io_num = PIN_I2S_WS,
    .data_out_num = I2S_PIN_NO_CHANGE,
    .data_in_num = PIN_I2S_SD
  };
  if (i2s_driver_install(I2S_PORT, &config, 0, NULL) != ESP_OK ||
      i2s_set_pin(I2S_PORT, &pins) != ESP_OK) {
    Serial.println("Error configurando I2S");
    while (true) delay(1000);
  }
}

// ============================================================
//  Cabecera WAV de 44 bytes. Se escribe con tamaños en 0 y se
//  corrige al cerrar el archivo.
// ============================================================
void writeWavHeader(File& f, uint32_t dataSize) {
  uint32_t sampleRate = SAMPLE_RATE;
  uint32_t byteRate   = SAMPLE_RATE * 2;   // mono, 16 bits
  uint32_t chunkSize  = 36 + dataSize;

  f.write((const uint8_t*)"RIFF", 4);
  f.write((uint8_t*)&chunkSize, 4);
  f.write((const uint8_t*)"WAVE", 4);
  f.write((const uint8_t*)"fmt ", 4);
  uint32_t fmtSize = 16;   f.write((uint8_t*)&fmtSize, 4);
  uint16_t format = 1;     f.write((uint8_t*)&format, 2);    // PCM
  uint16_t channels = 1;   f.write((uint8_t*)&channels, 2);
  f.write((uint8_t*)&sampleRate, 4);
  f.write((uint8_t*)&byteRate, 4);
  uint16_t align = 2;      f.write((uint8_t*)&align, 2);
  uint16_t bits = 16;      f.write((uint8_t*)&bits, 2);
  f.write((const uint8_t*)"data", 4);
  f.write((uint8_t*)&dataSize, 4);
}

// ============================================================
//  Busca el siguiente número de archivo libre
// ============================================================
void findNextFileNumber() {
  char name[20];
  while (fileNumber < 999) {
    fileNumber++;
    snprintf(name, sizeof(name), "/REC_%03d.WAV", fileNumber);
    if (!SD.exists(name)) return;
  }
}

// ============================================================
void startRecording() {
  char name[20];
  snprintf(name, sizeof(name), "/REC_%03d.WAV", fileNumber);
  wavFile = SD.open(name, FILE_WRITE);
  if (!wavFile) {
    Serial.println("Error creando archivo en la SD");
    return;
  }
  writeWavHeader(wavFile, 0);
  dataBytes = 0;
  isRecording = true;
  recStartMs = millis();
  digitalWrite(PIN_LED, HIGH);
  Serial.printf("GRABANDO %s ...\n", name);
}

void stopRecording() {
  // Corregir los tamaños en la cabecera
  uint32_t chunkSize = 36 + dataBytes;
  wavFile.seek(4);
  wavFile.write((uint8_t*)&chunkSize, 4);
  wavFile.seek(40);
  wavFile.write((uint8_t*)&dataBytes, 4);
  wavFile.close();

  isRecording = false;
  digitalWrite(PIN_LED, LOW);
  Serial.printf("Guardado: %.1f segundos (%.1f KB)\n",
                dataBytes / 2.0f / SAMPLE_RATE, dataBytes / 1024.0f);
  findNextFileNumber();
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  if (!SD.begin(PIN_SD_CS)) {
    Serial.println("No se encontro la tarjeta SD (revisa conexion y formato FAT32)");
    while (true) delay(1000);
  }
  Serial.printf("SD lista: %.1f MB libres\n",
                (SD.totalBytes() - SD.usedBytes()) / 1048576.0f);

  findNextFileNumber();
  setupI2S();
  Serial.printf("Esperando sonido (> %.0f dB) para grabar...\n", VOX_START_DB);
}

void loop() {
  // Capturar bloque y convertir a PCM 16 bits calculando el nivel
  size_t bytesRead = 0;
  i2s_read(I2S_PORT, rawSamples, sizeof(rawSamples), &bytesRead, portMAX_DELAY);
  int count = bytesRead / sizeof(int32_t);
  if (count == 0) return;

  float sum = 0, sumSquares = 0;
  for (int i = 0; i < count; i++) {
    float s = (float)(rawSamples[i] >> 14);
    sum += s;
    sumSquares += s * s;
    pcmSamples[i] = (int16_t)(rawSamples[i] >> 16);
  }
  float mean = sum / count;
  float variance = sumSquares / count - mean * mean;
  float db = DB_FLOOR;
  if (variance >= 1.0f) {
    db = 10.0f * log10f(variance / (FULL_SCALE * FULL_SCALE)) + DB_OFFSET;
    if (db < DB_FLOOR) db = DB_FLOOR;
  }

  unsigned long now = millis();
  if (db >= VOX_START_DB) lastLoudMs = now;

  if (!isRecording) {
    if (db >= VOX_START_DB) startRecording();
    return;
  }

  // Grabando: escribir el bloque
  wavFile.write((uint8_t*)pcmSamples, count * sizeof(int16_t));
  dataBytes += count * sizeof(int16_t);

  // Parar por silencio prolongado o duración máxima
  if (now - lastLoudMs >= VOX_SILENCE_MS || now - recStartMs >= REC_MAX_MS) {
    stopRecording();
  }
}
